#include "a380/env.h"

#include <cstdlib>
#ifdef _WIN32
#include <windows.h>
#endif
#include <optional>
#include <string>
#include <string_view>
#include <unordered_map>

namespace a380 {

namespace {

struct Hash {
    using is_transparent = void;
    size_t operator()(std::string_view s) const { return std::hash<std::string_view>{}(s); }
};

}  // namespace

const char* getenv_cached(const char* key) {
    if (!key) return nullptr;
    thread_local std::unordered_map<std::string, std::optional<std::string>, Hash, std::equal_to<>> cache;
    auto it = cache.find(std::string_view(key));
    if (it == cache.end()) {
        const char* v = std::getenv(key);
        std::optional<std::string> value = v ? std::optional<std::string>(v) : std::nullopt;
#ifdef _WIN32
        // The C runtime copies the environment at start; a host (the X-Plane plugin) that sets a
        // variable later does it in the process environment, read here.
        if (!value) {
            char buf[512];
            DWORD n = GetEnvironmentVariableA(key, buf, sizeof buf);
            if (n > 0 && n < sizeof buf) value = std::string(buf, n);
        }
#endif
        it = cache.emplace(key, std::move(value)).first;
    }
    return it->second ? it->second->c_str() : nullptr;
}

}  // namespace a380
