//! Where the plugin's time goes on X-Plane's main thread: the frame's work
//! split at its `[slot ...]` markers, and the screens' draw callbacks,
//! summed and written to the log every ten seconds as milliseconds per frame.

use std::cell::RefCell;
use std::time::{Duration, Instant};

const REPORT_EVERY: Duration = Duration::from_secs(10);
/// How often [`memory_report`] writes its line.
const MEMORY_EVERY: Duration = Duration::from_secs(60);

/// Chromium renderer processes by pid: their `--renderer-client-id`, which
/// Chromium hands out in the order the views were created (the screen host
/// log lists that order), filled in by `diag::chromium_process_times`.
static RENDERERS: std::sync::Mutex<Vec<(u32, String)>> = std::sync::Mutex::new(Vec::new());

/// Notes a renderer process's command line, once per pid.
pub(crate) fn note_renderer(pid: u32, command_line: &str) {
    let mut map = RENDERERS.lock().unwrap_or_else(|e| e.into_inner());
    if map.iter().any(|(p, _)| *p == pid) {
        return;
    }
    let id = command_line.split_whitespace().find_map(|a| a.trim_matches('"').strip_prefix("--renderer-client-id=")).unwrap_or("?");
    map.push((pid, format!("renderer #{id}")));
}

fn renderer_label(pid: u32) -> String {
    RENDERERS.lock().unwrap_or_else(|e| e.into_inner()).iter().find(|(p, _)| *p == pid).map_or_else(|| format!("pid {pid}"), |(_, l)| l.clone())
}

/// The three renderer processes that used the most CPU since the last
/// report, with their private memory: "renderer #12 85% 420 MB, ...". A
/// renderer stuck near 100% while its screen paints slowly is a page whose
/// own script cannot keep up; low CPU there points at the GPU process.
fn busiest_renderers(before: &[(u32, String, u64)], now: &[(u32, String, u64)], wall_s: f64, label: impl Fn(u32) -> String, private_mb: impl Fn(u32) -> Option<u64>) -> String {
    let mut used: Vec<(u32, u64)> = now
        .iter()
        .filter(|(_, kind, _)| kind == "renderer")
        .map(|(pid, _, cpu)| (*pid, cpu.saturating_sub(before.iter().find(|b| b.0 == *pid).map_or(*cpu, |b| b.2))))
        .collect();
    used.sort_by(|a, b| b.1.cmp(&a.1));
    used.iter()
        .take(3)
        .map(|(pid, cpu)| {
            let mem = private_mb(*pid).map_or(String::new(), |mb| format!(" {mb} MB"));
            format!("{} {:.0}%{mem}", label(*pid), *cpu as f64 / 1e7 / wall_s * 100.)
        })
        .collect::<Vec<_>>()
        .join(", ")
}

thread_local! {
    static MEMORY_AT: RefCell<Option<Instant>> = const { RefCell::new(None) };
}

/// Once a minute: X-Plane's private memory and the native screens' shared
/// change log, so a long flight's log shows what grows. Both are cheap reads
/// (the line logs its own cost); nothing here may walk a heap.
fn memory_report() {
    let due = MEMORY_AT.with(|m| {
        let mut m = m.borrow_mut();
        let due = m.map_or(true, |t| t.elapsed() >= MEMORY_EVERY);
        if due {
            *m = Some(Instant::now());
        }
        due
    });
    if !due {
        return;
    }
    let started = Instant::now();
    let mut parts = Vec::new();
    if let Some(private) = crate::diag::own_private_mb() {
        parts.push(format!("X-Plane private {private} MB"));
    }
    parts.push(format!("plugin Rust heap {:.0} MB", crate::mem_census::rust_live_mb()));
    // The address-space walk runs on its own thread; its text comes with the next line.
    if let Some(census) = crate::mem_census::take_line() {
        parts.push(census);
    }
    crate::mem_census::start();
    #[cfg(feature = "native-displays")]
    if let Some(log) = crate::native_displays::inputs::log_stats() {
        parts.push(format!("native screens' input log {log}"));
    }
    if !parts.is_empty() {
        crate::log(&format!("memory: {} ({:.1} ms)", parts.join("; "), started.elapsed().as_secs_f64() * 1000.));
    }
}

/// Screen pixels copied into X-Plane's textures since the last report.
pub static UPLOADED_BYTES: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);
/// X-Plane's reads of our datarefs (object animations, other plugins), each a call into this plugin.
pub static DATAREF_READS: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);

thread_local! {
    static SCREEN_BYTES: RefCell<Vec<(&'static str, u64)>> = const { RefCell::new(Vec::new()) };
}

/// Pixels one screen copied into its texture, for the report's per-screen split.
pub fn screen_bytes(id: &'static str, bytes: u64) {
    SCREEN_BYTES.with(|s| {
        let mut s = s.borrow_mut();
        match s.iter_mut().find(|(i, _)| *i == id) {
            Some(e) => e.1 += bytes,
            None => s.push((id, bytes)),
        }
    });
}

struct Laps {
    last: Option<(Instant, &'static str)>,
    totals: Vec<(&'static str, Duration)>,
    frames: u32,
    since: Instant,
}

thread_local! {
    static LAPS: RefCell<Laps> = RefCell::new(Laps { last: None, totals: Vec::new(), frames: 0, since: Instant::now() });
}

/// X-Plane's own frame and GPU times over the report, and the processes' CPU time at the last report.
struct SimFrames {
    refs: Option<(Option<crate::xp::DataRef>, Option<crate::xp::DataRef>)>,
    frame_s: f64,
    gpu_s: f64,
    worst_s: f64,
    frames: u32,
    cpu: Option<(Instant, Vec<u64>)>,
    /// XPHFBW's processes at the last report: pid, Chromium process type, CPU time.
    chromium: Vec<(u32, String, u64)>,
}

thread_local! {
    static SIM: RefCell<SimFrames> = const { RefCell::new(SimFrames { refs: None, frame_s: 0., gpu_s: 0., worst_s: 0., frames: 0, cpu: None, chromium: Vec::new() }) };
}

/// Samples X-Plane's frame and GPU time once per frame, for the report.
pub fn sim_frame(xplm: &crate::xp::Xplm) {
    SIM.with(|s| {
        let mut s = s.borrow_mut();
        let (frame, gpu) = *s.refs.get_or_insert_with(|| (xplm.find("sim/time/framerate_period"), xplm.find("sim/time/gpu_time_per_frame_sec_approx")));
        if let Some(d) = frame {
            let v = xplm.get_f(d) as f64;
            s.frame_s += v;
            s.worst_s = s.worst_s.max(v);
        }
        if let Some(d) = gpu {
            s.gpu_s += xplm.get_f(d) as f64;
        }
        s.frames += 1;
    });
}

#[cfg(windows)]
const CPU_PROCESSES: [&str; 3] = ["X-Plane.exe", "XPHFBW.exe", "cefclient.exe"];

fn sim_report() -> String {
    SIM.with(|s| {
        let mut s = s.borrow_mut();
        let n = s.frames.max(1) as f64;
        #[allow(unused_mut)]
        let mut out = format!(
            "X-Plane {:.1} fps (frame {:.1} ms, GPU {:.1} ms, worst frame {:.1} ms)",
            if s.frame_s > 0. { n / s.frame_s } else { 0. },
            s.frame_s * 1000. / n,
            s.gpu_s * 1000. / n,
            s.worst_s * 1000.
        );
        #[cfg(windows)]
        {
            let now = Instant::now();
            let cpu: Vec<u64> = crate::diag::process_stats(&CPU_PROCESSES).iter().map(|t| t.2).collect();
            let chromium = crate::diag::chromium_process_times("XPHFBW.exe");
            if let Some((then, before)) = &s.cpu {
                let wall = now.duration_since(*then).as_secs_f64().max(1e-3);
                let parts: Vec<String> = CPU_PROCESSES
                    .iter()
                    .zip(cpu.iter().zip(before))
                    .map(|(name, (a, b))| format!("{} {:.0}% of a core", name.trim_end_matches(".exe"), a.saturating_sub(*b) as f64 / 1e7 / wall * 100.))
                    .collect();
                out.push_str(&format!(", CPU {}", parts.join(", ")));
                let split = chromium_split(&s.chromium, &chromium, wall);
                if !split.is_empty() {
                    out.push_str(&format!(" (XPHFBW by process: {split})"));
                }
                let busiest = busiest_renderers(&s.chromium, &chromium, wall, renderer_label, crate::diag::process_private_mb);
                if !busiest.is_empty() {
                    out.push_str(&format!(" (busiest renderers: {busiest})"));
                }
            }
            s.cpu = Some((now, cpu));
            s.chromium = chromium;
        }
        s.frame_s = 0.;
        s.gpu_s = 0.;
        s.worst_s = 0.;
        s.frames = 0;
        out
    })
}

/// Each Chromium process type's share of a core since the last report, busiest first: "gpu-process 120%, renderer x24 180%".
fn chromium_split(before: &[(u32, String, u64)], now: &[(u32, String, u64)], wall_s: f64) -> String {
    let mut kinds: Vec<(String, u32, u64)> = Vec::new();
    for (pid, kind, cpu) in now {
        let was = before.iter().find(|b| b.0 == *pid).map_or(0, |b| b.2);
        let used = cpu.saturating_sub(was);
        match kinds.iter_mut().find(|k| k.0 == *kind) {
            Some(k) => {
                k.1 += 1;
                k.2 += used;
            }
            None => kinds.push((kind.clone(), 1, used)),
        }
    }
    kinds.sort_by(|a, b| b.2.cmp(&a.2));
    kinds
        .iter()
        .map(|(kind, n, used)| format!("{kind}{} {:.0}%", if *n > 1 { format!(" x{n}") } else { String::new() }, *used as f64 / 1e7 / wall_s * 100.))
        .collect::<Vec<_>>()
        .join(", ")
}

fn add(totals: &mut Vec<(&'static str, Duration)>, label: &'static str, d: Duration) {
    match totals.iter_mut().find(|(l, _)| *l == label) {
        Some(entry) => entry.1 += d,
        None => totals.push((label, d)),
    }
}

/// A part of another section's time, listed on its own.
pub fn note(label: &'static str, d: Duration) {
    LAPS.with(|l| add(&mut l.borrow_mut().totals, label, d));
}

/// Ends the section before this point and starts `label`'s.
/// The section the frame is in now (the last [`lap`] label), for tracing.
pub fn current_section() -> &'static str {
    LAPS.with(|l| l.borrow().last.map_or("before the first lap", |(_, label)| label))
}

pub fn lap(label: &'static str) {
    LAPS.with(|l| {
        let mut l = l.borrow_mut();
        let now = Instant::now();
        if let Some((start, previous)) = l.last {
            add(&mut l.totals, previous, now - start);
        }
        l.last = Some((now, label));
    });
}

/// Ends the frame's last section; reports now and then.
pub fn end_frame() {
    memory_report();
    LAPS.with(|l| {
        let mut l = l.borrow_mut();
        if let Some((start, previous)) = l.last.take() {
            add(&mut l.totals, previous, start.elapsed());
        }
        l.frames += 1;
        if l.since.elapsed() >= REPORT_EVERY {
            let frames = l.frames.max(1) as f64;
            let mut totals = std::mem::take(&mut l.totals);
            totals.sort_by(|a, b| b.1.cmp(&a.1));
            let sum: f64 = totals.iter().filter(|(label, _)| !label.starts_with("of the ")).map(|(_, d)| d.as_secs_f64()).sum::<f64>() * 1000. / frames;
            let top: Vec<String> =
                totals.iter().filter(|(_, d)| d.as_secs_f64() * 1000. / frames >= 0.02).map(|(label, d)| format!("{label} {:.2}", d.as_secs_f64() * 1000. / frames)).collect();
            let fps = frames / l.since.elapsed().as_secs_f64();
            let mb = UPLOADED_BYTES.swap(0, std::sync::atomic::Ordering::Relaxed) as f64 / frames / 1_048_576.;
            let mut screens = SCREEN_BYTES.with(|s| std::mem::take(&mut *s.borrow_mut()));
            screens.sort_by(|a, b| b.1.cmp(&a.1));
            let screens: Vec<String> = screens.iter().take(6).map(|(id, b)| format!("{} {:.1}", id.trim_start_matches("SCREEN_"), *b as f64 / frames / 1_048_576.)).collect();
            let reads = DATAREF_READS.swap(0, std::sync::atomic::Ordering::Relaxed) as f64 / frames;
            crate::log(&format!("perf: {}, {}; {fps:.1} plugin frames/s, {sum:.2} ms per frame in the plugin, {reads:.0} reads of our datarefs per frame, {mb:.1} MB of screen pixels uploaded per frame ({}); ms per frame: {}", sim_report(), crate::flight_deck_view::take_view_share(), screens.join(", "), top.join(", ")));
            l.frames = 0;
            l.since = Instant::now();
        }
    });
}

/// Times one call (a draw callback) into the current report.
pub fn time<R>(label: &'static str, f: impl FnOnce() -> R) -> R {
    let start = Instant::now();
    let r = f();
    let d = start.elapsed();
    crate::diag::DRAW_NS.fetch_add(d.as_nanos() as u64, std::sync::atomic::Ordering::Relaxed);
    LAPS.with(|l| add(&mut l.borrow_mut().totals, label, d));
    r
}

#[cfg(test)]
mod chromium_split_tests {

    #[test]
    fn renderers_are_named_by_client_id_and_ranked_by_cpu() {
        note_renderer(4242, "XPHFBW.exe --type=renderer --lang=en-US --renderer-client-id=9 --time-ticks-at-unix-epoch=-1");
        note_renderer(4343, "\"XPHFBW.exe\" \"--type=renderer\" \"--renderer-client-id=10\"");
        note_renderer(4242, "--renderer-client-id=99");
        note_renderer(4444, "XPHFBW.exe --type=renderer");
        assert_eq!(renderer_label(4242), "renderer #9", "first command line kept");
        assert_eq!(renderer_label(4343), "renderer #10");
        assert_eq!(renderer_label(4444), "renderer #?");
        assert_eq!(renderer_label(1), "pid 1");
        let r = |pid: u32, cpu: u64| (pid, "renderer".to_string(), cpu);
        let before = vec![r(1, 0), r(2, 0), r(3, 0), r(4, 0), (5, "gpu-process".to_string(), 0)];
        let now = vec![r(1, 10_000_000), r(2, 50_000_000), r(3, 20_000_000), r(4, 0), (5, "gpu-process".to_string(), 90_000_000), r(6, 99_000_000)];
        let line = busiest_renderers(&before, &now, 1.0, |p| format!("p{p}"), |p| (p == 2).then_some(420));
        assert_eq!(line, "p2 500% 420 MB, p3 200%, p1 100%");
    }

    use super::{busiest_renderers, chromium_split, note_renderer, renderer_label};

    #[test]
    fn processes_are_summed_by_type_busiest_first_and_a_new_process_counts_from_zero() {
        let before = vec![(1, "main".to_string(), 0), (2, "gpu-process".to_string(), 0), (3, "renderer".to_string(), 10_000_000)];
        let now = vec![(1, "main".to_string(), 5_000_000), (2, "gpu-process".to_string(), 30_000_000), (3, "renderer".to_string(), 20_000_000), (4, "renderer".to_string(), 10_000_000)];
        assert_eq!(chromium_split(&before, &now, 1.0), "gpu-process 300%, renderer x2 200%, main 50%");
    }
}
