// GpsArrows on VISE: the plugin entry (vise_plugin_init / vise_plugin_shutdown) and the ViceHook-style calls
// gpsarrows.cpp uses (sdk/main.h), on top of the VISE C ABI (vise.h, ABI 1.4+: fibers, keyboard, HUD).
#include <windows.h>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstring>
#include <mutex>
#include <string>

#include <vise.h>

#include "main.h"

// gpsarrows.cpp
void gpsSetDir(const std::string& dir);
void gpsMain();  // the script: loops forever with WAIT
void gpsKey(DWORD vk);
bool gpsDebugOn();
void gpsShutdown();  // the plugin is being unloaded: write what must outlive it

namespace {

const vise_host_api_v1* g_host = nullptr;
vise_handle_t g_fiber{}, g_keyH{}, g_hudH{};
uint64_t g_imageBase = 0;
uint32_t g_imageStamp = 0;

vise_str_view_t view(const char* s) { return vise_str_view_t{s, s ? strlen(s) : 0}; }

void hostLog(vise_log_level_t lvl, const char* s) {
    if (g_host && g_host->log) g_host->log(g_host->ctx, lvl, view(s));
}

void logfmt(const char* fmt, ...) {
    char b[600], line[700];
    va_list a;
    va_start(a, fmt);
    vsnprintf(b, sizeof b, fmt, a);
    va_end(a);
    snprintf(line, sizeof line, "GpsArrows: %s", b);
    hostLog(VISE_LOG_INFO, line);
}

// ------------------------------------------------------------------ natives

vise_native_ctx_v1 g_call;
uint64_t g_callId = 0;
bool g_callOverflow = false;
uint64_t g_ret[16];

// ------------------------------------------------------------------ debug overlay line (Debug=1 only)

std::mutex g_textMu;
std::string g_debugText;

void VISE_CALL onHud(void*, const vise_draw_api_v1* d) {
    if (!d || !d->draw_rect || !d->draw_text || !gpsDebugOn()) return;
    std::string t;
    {
        std::lock_guard<std::mutex> l(g_textMu);
        t = g_debugText;
    }
    if (t.empty()) return;
    float w = d->viewport_width, h = d->viewport_height;
    d->draw_rect(d->ctx, 0.f, h * 0.925f, w, h * 0.03f, 0.f, 0.f, 0.f, 0.63f, 0.f);
    t = "GpsArrows  " + t;
    float scale = std::max(0.25f, h * 0.02f / 16.f);
    d->draw_text(d->ctx, w * 0.5f, h * 0.928f, vise_str_view_t{t.data(), t.size()}, scale, 1.f, 1.f, 1.f, 1.f,
                 VISE_TEXT_ALIGN_CENTER);
}

void VISE_CALL onKey(void*, uint32_t vk, int32_t down, uint32_t mods) {
    if (down && !(mods & VISE_KEY_MOD_REPEAT)) gpsKey(vk);
}

void VISE_CALL fiberMain(void*) { gpsMain(); }

constexpr uint32_t kBuild = 1794606036;  // build 1.0.2.1 (the image's COFF time stamp)

}  // namespace

// =========================================================================================== sdk/main.h

uint64_t gameImageBase() { return g_imageStamp == kBuild ? g_imageBase : 0; }

bool readGameMemoryFast(uint64_t address, void* out, size_t n) {
    if (address < 0x10000 || address + n < address) return false;
    __try {
        memcpy(out, reinterpret_cast<void*>(address), n);
        return true;
    } __except (EXCEPTION_EXECUTE_HANDLER) {
        return false;
    }
}
void nativeInit(uint64_t id) {
    memset(&g_call, 0, sizeof g_call);
    g_call.size = sizeof g_call;
    g_callId = id;
    g_callOverflow = false;
}

void nativePush64(uint64_t cell) {
    if (g_call.arg_count < VISE_NATIVE_MAX_ARGS) g_call.args[g_call.arg_count++] = cell;
    else g_callOverflow = true;
}

// time spent in each native since the last nativeStats (for the debug log)
struct NativeTime { uint64_t id; uint32_t calls; double ms; };
NativeTime g_ntimes[96];
int g_nntimes = 0;

void noteNativeTime(uint64_t id, double ms) {
    for (int i = 0; i < g_nntimes; i++)
        if (g_ntimes[i].id == id) { g_ntimes[i].calls++; g_ntimes[i].ms += ms; return; }
    if (g_nntimes < 96) g_ntimes[g_nntimes++] = {id, 1, ms};
}

std::string nativeStats(int top) {
    std::sort(g_ntimes, g_ntimes + g_nntimes, [](const NativeTime& a, const NativeTime& b) { return a.ms > b.ms; });
    double total = 0;
    uint32_t calls = 0;
    for (int i = 0; i < g_nntimes; i++) { total += g_ntimes[i].ms; calls += g_ntimes[i].calls; }
    char b[160];
    snprintf(b, sizeof b, "%u natives, %.1f ms;", calls, total);
    std::string s = b;
    for (int i = 0; i < g_nntimes && i < top; i++) {
        snprintf(b, sizeof b, " %016llX x%u %.1f ms", (unsigned long long)g_ntimes[i].id, g_ntimes[i].calls, g_ntimes[i].ms);
        s += b;
    }
    g_nntimes = 0;
    return s;
}

uint64_t* nativeCall() {
    memset(g_ret, 0, sizeof g_ret);
    if (!g_host || !g_host->invoke_native || g_callOverflow) return g_ret;
    LARGE_INTEGER t0, t1, fq;
    QueryPerformanceCounter(&t0);
    vise_status_t st = g_host->invoke_native(g_host->ctx, g_callId, &g_call);
    QueryPerformanceCounter(&t1);
    QueryPerformanceFrequency(&fq);
    noteNativeTime(g_callId, (t1.QuadPart - t0.QuadPart) * 1000.0 / fq.QuadPart);
    if (st == VISE_OK) {
        memcpy(g_ret, g_call.returns, std::min<uint32_t>(g_call.return_count, VISE_NATIVE_MAX_RETURNS) * 8);
    } else {
        // say so once per native
        static uint64_t said[64];
        static int nsaid = 0;
        bool known = false;
        for (int i = 0; i < nsaid; i++) known |= said[i] == g_callId;
        if (!known) {
            if (nsaid < 64) said[nsaid++] = g_callId;
            logfmt("native 0x%016llX failed: %s", (unsigned long long)g_callId, vise_status_name(st));
        }
    }
    return g_ret;
}

void scriptWait(DWORD ms) {
    if (g_host && g_host->script_wait) g_host->script_wait(g_host->ctx, (double)std::min<DWORD>(ms, 60000));
}

void logLine(const char* utf8) { hostLog(VISE_LOG_INFO, utf8); }

void setDebugText(const char* utf8) {
    std::lock_guard<std::mutex> l(g_textMu);
    g_debugText = utf8 ? utf8 : "";
}

// VISE::_SHOW_HINT(title buf, body buf, seconds f32, 0, 0, 0, 0) -> message id: the game's own hint box.
void showNotification(const char* utf8, float seconds) {
    logfmt("%s", utf8);
    if (!g_host || !g_host->resolve_native_name) return;
    static uint64_t hint = 0;
    static bool looked = false;
    if (!looked) {
        looked = true;
        if (g_host->resolve_native_name(g_host->ctx, view("VISE::_SHOW_HINT"), &hint) != VISE_OK) hint = 0;
        if (!hint) logfmt("VISE::_SHOW_HINT is not offered: messages only go to vise.log");
    }
    if (!hint) return;
    static char title[] = "GpsArrows";
    static char body[256];
    snprintf(body, sizeof body, "%s", utf8);
    float secs = seconds;
    uint32_t sb;
    memcpy(&sb, &secs, 4);
    nativeInit(hint);
    nativePush64(reinterpret_cast<uint64_t>(title));
    nativePush64(reinterpret_cast<uint64_t>(body));
    nativePush64(sb);
    for (int i = 0; i < 4; i++) nativePush64(0);
    nativeCall();
}

// =========================================================================================== VISE entry

VISE_PLUGIN_ENTRY(const vise_host_api_v1* host, vise_plugin_info_v1* info) {
    if (!vise_host_compatible(host)) return VISE_ERR_ABI_MISMATCH;
    if (!info || !host->log || !host->register_script || !host->script_wait || !host->invoke_native)
        return VISE_ERR_NOT_SUPPORTED;
    if (g_host) return VISE_ERR_ALREADY_REGISTERED;
    g_host = host;

    vise_target_image_info_v1 ti{};
    ti.size = sizeof ti;
    if (host->target_image && host->target_image(host->ctx, &ti) == VISE_OK) {
        g_imageBase = ti.base_address;
        g_imageStamp = ti.coff_timestamp;
    }

    // the plugin's folder (for GpsArrows.ini); a hot-reload shadow copy lives in plugins\.vise-hot\ .
    char path[MAX_PATH] = {};
    HMODULE self = nullptr;
    GetModuleHandleExA(GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS | GET_MODULE_HANDLE_EX_FLAG_UNCHANGED_REFCOUNT,
                       reinterpret_cast<LPCSTR>(&fiberMain), &self);
    GetModuleFileNameA(self, path, MAX_PATH);
    std::string dir = path;
    dir = dir.substr(0, dir.find_last_of("\\/") + 1);
    const std::string hot = ".vise-hot\\";
    if (dir.size() > hot.size() && _stricmp(dir.c_str() + dir.size() - hot.size(), hot.c_str()) == 0)
        dir.resize(dir.size() - hot.size());
    gpsSetDir(dir);

    vise_status_t st = host->register_script(host->ctx, fiberMain, nullptr, &g_fiber);
    if (st != VISE_OK) {
        g_host = nullptr;
        return st;
    }
    if (host->register_key) host->register_key(host->ctx, onKey, nullptr, &g_keyH);
    if (host->register_hud) host->register_hud(host->ctx, onHud, nullptr, &g_hudH);

    static const char kName[] = "GpsArrows", kVer[] = GPSARROWS_VERSION, kAuthor[] = "GpsArrows";
    info->size = sizeof *info;
    info->abi_major = VISE_ABI_MAJOR;
    info->abi_minor = VISE_ABI_MINOR;
    info->name = view(kName);
    info->version = view(kVer);
    info->author = view(kAuthor);
    logfmt("GpsArrows %s loaded from %s (game image 0x%llX, build stamp %u)", GPSARROWS_VERSION, dir.c_str(), (unsigned long long)g_imageBase, g_imageStamp);
    return VISE_OK;
}

VISE_PLUGIN_SHUTDOWN(const vise_host_api_v1* host) {
    if (host != g_host) return;
    if (vise_handle_valid(g_hudH) && host->unregister_hud) host->unregister_hud(host->ctx, g_hudH);
    if (vise_handle_valid(g_keyH) && host->unregister_key) host->unregister_key(host->ctx, g_keyH);
    if (vise_handle_valid(g_fiber) && host->unregister_script) host->unregister_script(host->ctx, g_fiber);
    gpsShutdown();
    g_hudH = g_keyH = g_fiber = vise_handle_t{};
    g_host = nullptr;
}
