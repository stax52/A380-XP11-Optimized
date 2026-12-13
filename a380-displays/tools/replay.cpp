// a380disp_replay: replays a recorded flight into the displays the way the X-Plane plugin feeds
// them, on the plugin's render threads, and reports draw time, library caches and process memory
// as the flight goes on.
//
// The flight is the plugin's state dumps (Output/.../state-dumps/session-*/dump-*.tsv: every
// variable every 3600 frames). Between two dumps a value moves in a straight line (ARINC 429 words
// by their value, whole numbers such as modes and switches change half way), so speeds, altitudes,
// engine figures and headings move every frame as in flight. Each display reads the variables of
// its read set (the plugin's src/native_displays/read_sets.txt) and gets only the ones that changed,
// as the plugin's LiveInputs does.
//
// usage: a380disp_replay --html-ui DIR --dumps DIR --read-sets FILE [--fonts DIR] [--minutes M]
//          [--fps 20] [--slow-fps 15] [--threads 4] [--speed 1] [--report-s 60]
//          [--screens pfd-1,pfd-2,nd-1,nd-2,ewd,sd,fcu,isislegacy,snd]
//          [--snapshots 5,30 --snapshot-dir DIR [--snapshot-screens pfd-1,nd-1,ewd]]
//
// --snapshots writes each listed screen as DIR/<screen>-m<minute>.bmp at those replay minutes.
// --set "NAME=VALUE;..." gives every display those variables as well, once at the start
// (values the flight does not have, such as the plugin's own L:A32NX_XP_* ones).
//
// Screens are given to threads as the plugin does: full-rate ones (the PFDs) first, then the rest
// in turn. PFDs draw every frame; the others at most --slow-fps.

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

#ifdef _WIN32
#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <windows.h>
#include <psapi.h>
#endif

#include "a380/c_api.h"

namespace fs = std::filesystem;

namespace {

struct Flight {
    std::vector<double> times;
    std::unordered_map<std::string, int> column;
    std::vector<std::vector<double>> rows;
};

std::vector<std::string> split(const std::string& s, char sep) {
    std::vector<std::string> out;
    size_t at = 0;
    for (;;) {
        size_t next = s.find(sep, at);
        out.push_back(s.substr(at, next == std::string::npos ? std::string::npos : next - at));
        if (next == std::string::npos) return out;
        at = next + 1;
    }
}

bool load_flight(const std::string& dir, Flight& flight) {
    std::vector<std::pair<double, fs::path>> files;
    for (const auto& e : fs::directory_iterator(dir)) {
        if (e.path().extension() != ".tsv") continue;
        std::ifstream f(e.path());
        std::string first;
        std::getline(f, first);
        double t = 0;
        if (std::sscanf(first.c_str(), "# sim time %lf", &t) != 1) continue;
        files.emplace_back(t, e.path());
    }
    std::sort(files.begin(), files.end());
    for (const auto& [t, path] : files) {
        std::ifstream f(path);
        std::string line;
        std::vector<std::pair<int, double>> row;
        while (std::getline(f, line)) {
            if (line.empty() || line[0] == '#' || line.rfind("name\t", 0) == 0) continue;
            auto p = split(line, '\t');
            if (p.size() < 2) continue;
            char* end = nullptr;
            double v = std::strtod(p[1].c_str(), &end);
            if (end == p[1].c_str()) continue;
            auto [it, fresh] = flight.column.emplace(p[0], (int)flight.column.size());
            row.emplace_back(it->second, v);
        }
        flight.times.push_back(t);
        std::vector<double> values(flight.column.size(), std::nan(""));
        for (auto [c, v] : row) values[c] = v;
        flight.rows.push_back(std::move(values));
    }
    for (auto& r : flight.rows) r.resize(flight.column.size(), std::nan(""));
    return flight.times.size() >= 2;
}

constexpr double kWord = 4294967296.0;

double arinc_value(double w, int* ssm) {
    double hi = std::floor(w / kWord);
    uint32_t lo = (uint32_t)(w - hi * kWord);
    float f;
    std::memcpy(&f, &lo, 4);
    *ssm = (int)hi;
    return f;
}

double arinc_word(int ssm, float v) {
    uint32_t lo;
    std::memcpy(&lo, &v, 4);
    return ssm * kWord + lo;
}

double blend(double a, double b, double f) {
    if (std::isnan(a)) return b;
    if (std::isnan(b) || a == b) return a;
    if (a == std::floor(a) && b == std::floor(b)) {
        if (a >= kWord && b >= kWord && a < 4 * kWord && b < 4 * kWord) {
            int sa = 0, sb = 0;
            double va = arinc_value(a, &sa), vb = arinc_value(b, &sb);
            if (std::isfinite(va) && std::isfinite(vb)) return arinc_word(f < 0.5 ? sa : sb, (float)(va + (vb - va) * f));
        }
        return f < 0.5 ? a : b;
    }
    return a + (b - a) * f;
}

struct Var {
    std::string name, unit;
    int column = -1;
    int synth = 0;  // 1 E:ABSOLUTE TIME, 2 E:SIMULATION TIME
    uint64_t last = 0;
    bool sent = false;
};

struct Layer {
    std::string id, variant, read_set;
    a380d_display* display = nullptr;
    a380d_inputs* inputs = nullptr;
    std::vector<Var> vars;
    std::vector<std::string> env;
};

struct Screen {
    std::string label;
    std::vector<Layer> layers;
    bool full_rate = false;
    int w = 0, h = 0;
    double dpr = 1, credit = 1;
    std::vector<uint8_t> rgba;
    double ms = 0, ms_max = 0;
    int draws = 0, failures = 0;
    size_t next_snapshot = 0;
    bool snapshots = false;
};

struct Options {
    std::string html_ui, fonts, dumps, read_sets;
    double minutes = 60, fps = 20, slow_fps = 15, speed = 1, report_s = 60;
    int threads = 4;
    std::vector<std::string> screens{"pfd-1", "pfd-2", "nd-1", "nd-2", "ewd", "sd", "fcu", "isislegacy", "snd"};
    std::vector<double> snapshots;
    std::string snapshot_dir;
    std::vector<std::string> snapshot_screens{"pfd-1", "nd-1", "ewd"};
    std::vector<std::pair<std::string, double>> fixed;
};

// Premultiplied RGBA on an opaque page, written as a top-down 32-bit BMP.
void write_bmp(const std::string& path, const std::vector<uint8_t>& rgba, int w, int h) {
    std::ofstream f(path, std::ios::binary);
    auto u32 = [&](uint32_t v) { f.write(reinterpret_cast<const char*>(&v), 4); };
    auto u16 = [&](uint16_t v) { f.write(reinterpret_cast<const char*>(&v), 2); };
    const uint32_t bytes = (uint32_t)w * (uint32_t)h * 4;
    f.write("BM", 2);
    u32(54 + bytes), u32(0), u32(54);
    u32(40), u32((uint32_t)w), u32((uint32_t)-h), u16(1), u16(32), u32(0), u32(bytes), u32(2835), u32(2835), u32(0), u32(0);
    std::vector<uint8_t> bgra(rgba.size());
    for (size_t i = 0; i + 3 < rgba.size(); i += 4) {
        bgra[i] = rgba[i + 2];
        bgra[i + 1] = rgba[i + 1];
        bgra[i + 2] = rgba[i];
        bgra[i + 3] = 255;
    }
    f.write(reinterpret_cast<const char*>(bgra.data()), (std::streamsize)bgra.size());
}

std::mutex g_print;

void say(const std::string& line) {
    std::lock_guard<std::mutex> lock(g_print);
    std::fputs(line.c_str(), stdout);
    std::fputc('\n', stdout);
    std::fflush(stdout);
}

std::unordered_map<std::string, std::vector<std::vector<std::string>>> load_read_sets(const std::string& path) {
    std::unordered_map<std::string, std::vector<std::vector<std::string>>> sets;
    std::ifstream f(path);
    std::string line;
    while (std::getline(f, line)) {
        if (!line.empty() && line.back() == '\r') line.pop_back();
        auto p = split(line, '\t');
        if (p.size() >= 3) sets[p[0]].push_back(p);
    }
    return sets;
}

// (screen label) -> (layers as display id, variant), and its pixel size in the cockpit
struct ScreenDef {
    const char* label;
    std::vector<std::pair<const char*, const char*>> layers;
    int pixel_w;
    bool full_rate;
};

const std::vector<ScreenDef>& screen_defs() {
    static const std::vector<ScreenDef> defs = {
        {"pfd-1", {{"pfd", "1"}}, 1152, true},  {"pfd-2", {{"pfd", "2"}}, 1152, true},  {"nd-1", {{"nd", "1"}}, 1152, false},
        {"nd-2", {{"nd", "2"}}, 1152, false},   {"ewd", {{"ewd", ""}}, 1152, false},     {"sd", {{"sd", ""}, {"sdv2", ""}}, 1152, false},
        {"fcu", {{"fcu", ""}}, 2560, false},     {"isislegacy", {{"isislegacy", ""}}, 768, false}, {"snd", {{"snd", ""}}, 768, false},
    };
    return defs;
}

std::string read_set_name(const std::string& id, const std::string& variant) {
    if (id == "nd" || id == "pfd" || id == "rmp" || id == "oit") return id + "-" + variant;
    return id;
}

void render_thread(int index, std::vector<const ScreenDef*> defs, const Options& o, const Flight& flight,
                   const std::unordered_map<std::string, std::vector<std::vector<std::string>>>& sets, std::atomic<int>& done,
                   std::atomic<long long>& progress) {
    int gpu = a380d_gpu_init();
    std::vector<Screen> screens;
    for (const ScreenDef* def : defs) {
        Screen s;
        s.label = def->label;
        s.full_rate = def->full_rate;
        for (auto [id, variant] : def->layers) {
            Layer l;
            l.id = id;
            l.variant = variant;
            l.read_set = read_set_name(id, variant);
            l.display = a380d_create(id, variant);
            if (!l.display) {
                say(std::string("thread ") + std::to_string(index) + ": cannot create " + id + " " + variant + ": " + a380d_last_error());
                continue;
            }
            l.inputs = a380d_inputs_new();
            for (const auto& [name, value] : o.fixed) a380d_set_var(l.inputs, name.c_str(), "number", value);
            int found = 0, wanted = 0;
            if (auto it = sets.find(l.read_set); it != sets.end()) {
                for (const auto& p : it->second) {
                    if (p[1] == "env") {
                        l.env.push_back(p[2]);
                        continue;
                    }
                    if (p[1] != "var") continue;
                    wanted++;
                    Var v;
                    v.name = p[2];
                    v.unit = p.size() > 3 ? p[3] : "";
                    if (v.name == "E:ABSOLUTE TIME") v.synth = 1;
                    else if (v.name == "E:SIMULATION TIME") v.synth = 2;
                    else {
                        std::string key = v.name.size() > 2 && v.name[1] == ':' ? v.name.substr(2) : v.name;
                        auto c = flight.column.find(key);
                        if (c == flight.column.end()) continue;
                        v.column = c->second;
                    }
                    found++;
                    l.vars.push_back(std::move(v));
                }
            }
            say("thread " + std::to_string(index) + ": " + s.label + " layer " + l.read_set + " reads " + std::to_string(found) + " of " +
                std::to_string(wanted) + " variables from the flight");
            s.layers.push_back(std::move(l));
        }
        if (s.layers.empty()) continue;
        int css_w = 0, css_h = 0;
        a380d_size(s.layers[0].display, &css_w, &css_h);
        if (css_w <= 0 || css_h <= 0) continue;
        s.dpr = (double)def->pixel_w / css_w;
        s.w = def->pixel_w;
        s.h = (int)std::lround(css_h * s.dpr);
        s.rgba.resize((size_t)s.w * s.h * 4);
        s.snapshots = !o.snapshot_dir.empty() &&
                      std::find(o.snapshot_screens.begin(), o.snapshot_screens.end(), s.label) != o.snapshot_screens.end();
        screens.push_back(std::move(s));
    }
    {
        std::string line = "thread " + std::to_string(index) + (gpu == 1 ? " (GPU):" : " (CPU):");
        for (auto& s : screens) line += " " + s.label + " " + std::to_string(s.w) + "x" + std::to_string(s.h);
        say(line);
    }
    const long long frames = (long long)(o.minutes * 60 * o.fps);
    const long long report_every = std::max(1LL, (long long)(o.report_s * o.fps));
    const double t0 = flight.times.front(), span = flight.times.back() - t0;
    const double epoch_ms = 1.7e12;
    size_t seg = 0;
    for (long long k = 0; k < frames; k++) {
        const double sim_s = k / o.fps;
        double t = t0 + std::fmod(sim_s * o.speed, span);
        if (t < flight.times[seg]) seg = 0;
        while (seg + 2 < flight.times.size() && flight.times[seg + 1] <= t) seg++;
        const double f = std::clamp((t - flight.times[seg]) / (flight.times[seg + 1] - flight.times[seg]), 0.0, 1.0);
        const auto& a = flight.rows[seg];
        const auto& b = flight.rows[seg + 1];
        for (auto& s : screens) {
            if (!s.full_rate) {
                s.credit = std::min(s.credit + o.slow_fps / o.fps, 1.5);
                if (s.credit < 1) continue;
                s.credit -= 1;
            }
            for (auto& l : s.layers) {
                for (auto& v : l.vars) {
                    double value = v.synth == 1 ? epoch_ms / 1000 + sim_s : v.synth == 2 ? sim_s : blend(a[v.column], b[v.column], f);
                    if (std::isnan(value)) continue;
                    uint64_t bits;
                    std::memcpy(&bits, &value, 8);
                    if (v.sent && bits == v.last) continue;
                    v.sent = true;
                    v.last = bits;
                    a380d_set_var(l.inputs, v.name.c_str(), v.unit.c_str(), value);
                }
                for (const auto& e : l.env) {
                    if (e == "connectedAt.perf") a380d_set_env_number(l.inputs, e.c_str(), 0);
                    else if (e == "connectedAt.date") a380d_set_env_number(l.inputs, e.c_str(), epoch_ms);
                    else if (e == "frozenAt.date") a380d_set_env_number(l.inputs, e.c_str(), epoch_ms + sim_s * 1000);
                    else if (e == "frozenAt.perf") a380d_set_env_number(l.inputs, e.c_str(), sim_s * 1000);
                    else if (e == "frozenAt.frames") a380d_set_env_number(l.inputs, e.c_str(), (double)k);
                    else if (e == "dpr") a380d_set_env_number(l.inputs, e.c_str(), s.dpr);
                }
                a380d_set_now(l.inputs, sim_s * 1000);
                a380d_set_dpr(l.inputs, s.dpr);
            }
            auto started = std::chrono::steady_clock::now();
            int rc;
            if (s.layers.size() == 1) {
                rc = a380d_draw(s.layers[0].display, s.layers[0].inputs, s.rgba.data(), s.w, s.h, s.w * 4);
            } else {
                std::vector<a380d_display*> ds;
                std::vector<const a380d_inputs*> ins;
                for (auto& l : s.layers) {
                    ds.push_back(l.display);
                    ins.push_back(l.inputs);
                }
                rc = a380d_draw_layers(ds.data(), ins.data(), (int)ds.size(), s.rgba.data(), s.w, s.h, s.w * 4);
            }
            double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - started).count();
            if (rc < 0 && s.failures++ < 3) say("thread " + std::to_string(index) + ": " + s.label + " draw failed: " + a380d_last_error());
            s.ms += ms;
            s.ms_max = std::max(s.ms_max, ms);
            s.draws++;
            if (s.snapshots && rc >= 0 && s.next_snapshot < o.snapshots.size() && sim_s / 60 >= o.snapshots[s.next_snapshot]) {
                char name[160];
                std::snprintf(name, sizeof name, "%s/%s-m%02d.bmp", o.snapshot_dir.c_str(), s.label.c_str(), (int)o.snapshots[s.next_snapshot]);
                write_bmp(name, s.rgba, s.w, s.h);
                s.next_snapshot++;
            }
        }
        if ((k + 1) % report_every == 0) {
            char head[96];
            std::snprintf(head, sizeof head, "flight %6.1f min (replay t %6.1f s) thread %d:", sim_s / 60, t - t0, index);
            std::string line = head;
            for (auto& s : screens) {
                char part[96];
                std::snprintf(part, sizeof part, " %s %.2f ms (max %.1f, %d draws)", s.label.c_str(), s.draws ? s.ms / s.draws : 0.0, s.ms_max,
                              s.draws);
                line += part;
                s.ms = s.ms_max = 0;
                s.draws = 0;
            }
            say(line);
        }
        progress++;
    }
    for (auto& s : screens)
        for (auto& l : s.layers) {
            a380d_inputs_free(l.inputs);
            a380d_destroy(l.display);
        }
    done++;
}

std::string memory_line() {
#ifdef _WIN32
    PROCESS_MEMORY_COUNTERS_EX pmc{};
    pmc.cb = sizeof pmc;
    if (GetProcessMemoryInfo(GetCurrentProcess(), (PROCESS_MEMORY_COUNTERS*)&pmc, sizeof pmc)) {
        char line[160];
        std::snprintf(line, sizeof line, "private %.0f MB, working set %.0f MB (peak %.0f MB)", pmc.PrivateUsage / 1048576.0,
                      pmc.WorkingSetSize / 1048576.0, pmc.PeakWorkingSetSize / 1048576.0);
        return line;
    }
    return "memory unknown";
#else
    std::ifstream f("/proc/self/status");
    std::string line, out;
    while (std::getline(f, line))
        if (line.rfind("VmRSS", 0) == 0 || line.rfind("VmData", 0) == 0) out += line + " ";
    return out;
#endif
}

}  // namespace

int main(int argc, char** argv) {
    Options o;
    for (int i = 1; i + 1 < argc; i += 2) {
        std::string k = argv[i], v = argv[i + 1];
        if (k == "--html-ui") o.html_ui = v;
        else if (k == "--fonts") o.fonts = v;
        else if (k == "--dumps") o.dumps = v;
        else if (k == "--read-sets") o.read_sets = v;
        else if (k == "--minutes") o.minutes = std::atof(v.c_str());
        else if (k == "--fps") o.fps = std::atof(v.c_str());
        else if (k == "--slow-fps") o.slow_fps = std::atof(v.c_str());
        else if (k == "--speed") o.speed = std::atof(v.c_str());
        else if (k == "--report-s") o.report_s = std::atof(v.c_str());
        else if (k == "--threads") o.threads = std::max(1, std::atoi(v.c_str()));
        else if (k == "--screens") o.screens = split(v, ',');
        else if (k == "--snapshots") {
            for (const auto& m : split(v, ','))
                if (!m.empty()) o.snapshots.push_back(std::atof(m.c_str()));
            std::sort(o.snapshots.begin(), o.snapshots.end());
        } else if (k == "--snapshot-dir") o.snapshot_dir = v;
        else if (k == "--snapshot-screens") o.snapshot_screens = split(v, ',');
        else if (k == "--set") {
            for (const auto& kv : split(v, ';')) {
                size_t eq = kv.find('=');
                if (eq != std::string::npos) o.fixed.emplace_back(kv.substr(0, eq), std::atof(kv.c_str() + eq + 1));
            }
        }
        else {
            std::fprintf(stderr, "unknown option %s\n", k.c_str());
            return 2;
        }
    }
    if (o.html_ui.empty() || o.dumps.empty() || o.read_sets.empty()) {
        std::fprintf(stderr, "usage: a380disp_replay --html-ui DIR --dumps DIR --read-sets FILE [--fonts DIR] [--minutes M] [--fps F] "
                             "[--slow-fps F] [--speed X] [--threads N] [--report-s S] [--screens a,b,...]\n");
        return 2;
    }
    if (a380d_abi_version() != A380D_ABI_VERSION) {
        std::fprintf(stderr, "library ABI %d, expected %d\n", a380d_abi_version(), A380D_ABI_VERSION);
        return 1;
    }
    a380d_set_asset_dir("html_ui", o.html_ui.c_str());
    if (!o.fonts.empty()) a380d_set_asset_dir("fonts", o.fonts.c_str());
    Flight flight;
    if (!load_flight(o.dumps, flight)) {
        std::fprintf(stderr, "fewer than two state dumps in %s\n", o.dumps.c_str());
        return 1;
    }
    auto sets = load_read_sets(o.read_sets);
    std::printf("flight: %zu dumps, %zu variables, %.1f to %.1f s; replaying %.0f min at %.0f fps (slow screens %.0f fps), speed %.1fx, %d threads\n",
                flight.times.size(), flight.column.size(), flight.times.front(), flight.times.back(), o.minutes, o.fps, o.slow_fps, o.speed,
                o.threads);
    std::vector<const ScreenDef*> order;
    for (const auto& def : screen_defs())
        if (std::find(o.screens.begin(), o.screens.end(), def.label) != o.screens.end()) order.push_back(&def);
    std::stable_sort(order.begin(), order.end(), [](const ScreenDef* a, const ScreenDef* b) { return a->full_rate && !b->full_rate; });
    const int n = std::min<int>(o.threads, (int)order.size());
    std::vector<std::vector<const ScreenDef*>> groups(n);
    for (size_t k = 0; k < order.size(); k++) groups[k % n].push_back(order[k]);
    std::atomic<int> done{0};
    std::atomic<long long> progress{0};
    std::vector<std::thread> threads;
    auto started = std::chrono::steady_clock::now();
    say("start: " + memory_line());
    for (int g = 0; g < n; g++) threads.emplace_back(render_thread, g, groups[g], std::cref(o), std::cref(flight), std::cref(sets), std::ref(done),
                                                     std::ref(progress));
    const long long total = (long long)(o.minutes * 60 * o.fps) * n;
    std::vector<char> diag(256 * 1024);
    while (done.load() < n) {
        std::this_thread::sleep_for(std::chrono::seconds(10));
        int got = a380d_host_diag(diag.data(), (int)diag.size());
        if (got > 0) {
            std::istringstream lines(std::string(diag.data(), (size_t)got));
            std::string line;
            while (std::getline(lines, line))
                if (!line.empty()) say("library: " + line);
        }
        double wall = std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();
        char head[96];
        std::snprintf(head, sizeof head, "wall %6.0f s, %5.1f%% done: ", wall, 100.0 * (double)progress.load() / (double)total);
        say(head + memory_line());
    }
    for (auto& t : threads) t.join();
    int got = a380d_host_diag(diag.data(), (int)diag.size());
    if (got > 0) say("library: " + std::string(diag.data(), (size_t)got));
    say("end: " + memory_line());
    return 0;
}
