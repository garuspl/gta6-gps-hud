// GpsArrows on VISE: the plugin entry (vise_plugin_init / vise_plugin_shutdown) and the ViceHook-style calls
// gpsarrows.cpp uses (sdk/main.h), on top of the VISE C ABI (vise.h, ABI 1.4+: fibers, keyboard, HUD).
//
// spawnObject is ViceHook's (MIT, Copyright (c) 2026 Ethan Aldrich, plugins-src/vicehook/src/spawn.cpp), cut down to
// objects: VISE has no object-spawning call of its own, and its menu (plugins/vise-menu, scarlett_runtime.cpp) uses
// the same technique. CREATE_OBJECT_NO_OFFSET must get the calling script program's token for the game's object task
// type in its last cell (0 there faults in the game, see the vise-menu notes), returns a task that has to be pinned
// until it finishes, and the object is read out of the finished task. Addresses are for build 1.0.2.1 only.
#include <windows.h>
#include <intrin.h>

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

// ------------------------------------------------------------------ spawning (from ViceHook's spawn.cpp)

constexpr uint32_t kBuild = 1794606036;
constexpr size_t kPinRva = 0x381A110, kUnpinRva = 0x205D410;  // strong handle helpers: (holder, object) / (holder)
constexpr uint64_t kObjectTask = 0x5A67CA801EB43EC7ull;          // task type, as the record hash at +0x10
constexpr uint64_t kCreateObjectNoOffset = 0xB5D931480F975EE7ull;
constexpr uint64_t kClosestObjectOfType = 0xB6C9BC961EBC05DDull;
constexpr int kMaxFrames = 300;

bool readable(uint64_t p, size_t n) {
    MEMORY_BASIC_INFORMATION mi;
    if (p < 0x10000 || p + n < p) return false;
    for (uint64_t q = p & ~0xFFFull; q < p + n; q += 0x1000)
        if (!VirtualQuery(reinterpret_cast<void*>(q), &mi, sizeof(mi)) || mi.State != MEM_COMMIT ||
            (mi.Protect & (PAGE_GUARD | PAGE_NOACCESS)) || !(mi.Protect & 0xEE))
            return false;
    return true;
}

bool rd(uint64_t p, void* out, size_t n) {
    if (!readable(p, n)) return false;
    __try {
        memcpy(out, reinterpret_cast<void*>(p), n);
        return true;
    } __except (EXCEPTION_EXECUTE_HANDLER) {
        return false;
    }
}

bool inGame(uint64_t p) {
    if (!g_imageBase) return false;
    auto base = reinterpret_cast<uint8_t*>(g_imageBase);
    auto nt = reinterpret_cast<IMAGE_NT_HEADERS64*>(base + reinterpret_cast<IMAGE_DOS_HEADER*>(base)->e_lfanew);
    return p >= g_imageBase && p < g_imageBase + nt->OptionalHeader.SizeOfImage;
}

// The game's TLS block for this thread: the runner redirects the game's gs:[0x58] loads to its own TLS slot, whose
// index differs between runners, so it is found (the slot whose block has a script context at +0x1478 that gives a
// program with type ranges) and cached.
int g_slot = -1;

uint8_t* blockAt(int slot) {
    uint64_t b = 0;
    return rd(__readgsqword(0x58) + uint64_t(slot) * 8, &b, 8) ? reinterpret_cast<uint8_t*>(b) : nullptr;
}

uint64_t callGetter(uint64_t fn, uint64_t ctx) {
    __try {
        return reinterpret_cast<uint64_t (*)(uint64_t)>(fn)(ctx);
    } __except (EXCEPTION_EXECUTE_HANDLER) {
        return 0;
    }
}

uint64_t programVia(int slot) {
    uint8_t* blk = blockAt(slot);
    uint64_t ctx = 0, vt = 0, f4 = 0;
    if (!blk || !rd(reinterpret_cast<uint64_t>(blk) + 0x1478, &ctx, 8) || !ctx || !rd(ctx, &vt, 8) || !inGame(vt) ||
        !rd(vt + 0x20, &f4, 8) || !inGame(f4))
        return 0;
    uint64_t prog = callGetter(f4, ctx);
    uint32_t count = 0;
    uint64_t tab = 0;
    if (!prog || !rd(prog + 0x144, &count, 4) || count == 0 || !rd(prog + 0x148, &tab, 8) || !readable(tab, 24))
        return 0;
    return prog;
}

uint64_t scriptProgram() {
    if (g_slot >= 0)
        if (uint64_t p = programVia(g_slot)) return p;
    for (int k = 0; k < 128; ++k)
        if (uint64_t p = programVia(k)) {
            if (k != g_slot) logfmt("the game's TLS slot is %d", k);
            g_slot = k;
            return p;
        }
    return 0;
}

// This program's token for a task type: its type ranges are 24-byte entries {module, ?, first token, end}, at
// program +0x148 (count at +0x144); a module's 136-byte type records are at [module + 0x30].
uint32_t tokenFor(uint64_t typeHash) {
    static uint64_t cachedProgram, cachedHash;
    static uint32_t cachedToken;
    uint64_t prog = scriptProgram(), tab = 0;
    if (prog && prog == cachedProgram && typeHash == cachedHash) return cachedToken;
    uint32_t count = 0;
    if (!prog || !rd(prog + 0x148, &tab, 8) || !rd(prog + 0x144, &count, 4)) return 0;
    static uint8_t buf[136 * 4096];
    for (uint32_t i = 0; i < count && i < 64; i++) {
        struct { uint64_t mod, x; uint32_t base, end; } e;
        uint64_t recs = 0;
        if (!rd(tab + i * 24ull, &e, 24) || !rd(e.mod + 0x30, &recs, 8)) continue;
        if (e.end <= e.base || e.end - e.base > 200000) continue;
        for (uint32_t first = e.base; first < e.end; first += 4096) {
            uint32_t n = e.end - first < 4096 ? e.end - first : 4096;
            if (!rd(recs + (first - e.base) * 136ull, buf, n * 136ull)) break;
            for (uint32_t k = 0; k < n; k++)
                if (*reinterpret_cast<uint64_t*>(buf + k * 136 + 0x10) == typeHash) {
                    cachedProgram = prog, cachedHash = typeHash, cachedToken = first + k;
                    return cachedToken;
                }
        }
    }
    return 0;
}

DWORD engineCall(size_t rva, void* a, void* b) {
    __try {
        reinterpret_cast<void (*)(void*, void*)>(g_imageBase + rva)(a, b);
        return 0;
    } __except (EXCEPTION_EXECUTE_HANDLER) {
        return GetExceptionCode();
    }
}

// Where a strong handle points now (the GC moves objects): [block + 0x1470] -> [+0x1610] + slot * [+0x161C],
// each slot `object | 1 << 56`.
uint64_t resolveStrong(uint32_t handle) {
    uint8_t* blk = g_slot >= 0 ? blockAt(g_slot) : nullptr;
    uint64_t ctx = 0, slots = 0, v = 0;
    uint32_t stride = 0;
    if (!blk || !rd(reinterpret_cast<uint64_t>(blk) + 0x1470, &ctx, 8) || !rd(ctx + 0x1610, &slots, 8) ||
        !rd(ctx + 0x161C, &stride, 4) || stride < 8 || stride > 0x1000)
        return 0;
    if (!rd(slots + ((handle >> 4) & 0xFFFFFF) * static_cast<uint64_t>(stride), &v, 8)) return 0;
    return v & 0x00FFFFFFFFFFFFFFull;
}

// Fallback for a finished task whose entity cell is empty: the object of this model nearest the spawn point
// (OBJECT::GET_CLOSEST_OBJECT_OF_TYPE, cell 4 unread).
bool closestObject(uint64_t modelKey, const Vector3& pos, Object* out) {
    nativeInit(kClosestObjectOfType);
    uint64_t c[2];
    memcpy(c, &pos, 16);
    nativePush64(c[0]);
    nativePush64(c[1]);
    float r = 3.f;
    uint32_t rb;
    memcpy(&rb, &r, 4);
    nativePush64(rb);
    nativePush64(modelKey);
    nativePush64(0);
    nativePush64(0);
    uint64_t* q = nativeCall();
    out->a = q[0], out->b = q[1];
    return out->valid();
}

}  // namespace

// =========================================================================================== sdk/main.h

uint64_t gameImageBase() { return g_imageStamp == kBuild ? g_imageBase : 0; }
bool readGameMemory(uint64_t address, void* out, size_t n) { return rd(address, out, n); }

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
void showNotification(const char* utf8) {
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
    float secs = 2.5f;
    uint32_t sb;
    memcpy(&sb, &secs, 4);
    nativeInit(hint);
    nativePush64(reinterpret_cast<uint64_t>(title));
    nativePush64(reinterpret_cast<uint64_t>(body));
    nativePush64(sb);
    for (int i = 0; i < 4; i++) nativePush64(0);
    nativeCall();
}

BOOL spawnObject(uint64_t modelKey, Vector3 pos, Object* out) {
    if (!out) return FALSE;
    *out = Object{};
    if (!g_imageBase || g_imageStamp != kBuild) {
        logfmt("spawnObject: spawning only knows build 1.0.2.1 (this one is %u)", g_imageStamp);
        return FALSE;
    }
    uint32_t token = tokenFor(kObjectTask);
    if (!token) {
        logfmt("spawnObject: no object task type in this script program (TLS slot %d)", g_slot);
        return FALSE;
    }
    // CREATE_OBJECT_NO_OFFSET: model, position (2 cells), net 0, host 1, (unread), dynamic 0, force 0, flags 0,
    // cancel token 0, the task type's token
    uint64_t cells[11] = {modelKey, 0, 0, 0, 1, 0, 0, 0, 0, 0, token};
    memcpy(&cells[1], &pos, 16);
    nativeInit(kCreateObjectNoOffset);
    for (uint64_t c : cells) nativePush64(c);
    uint64_t task = nativeCall()[0];

    uint64_t holder[4] = {};
    if (!readable(task, 0x40) || engineCall(kPinRva, holder, reinterpret_cast<void*>(task)) ||
        !static_cast<uint32_t>(holder[0])) {
        logfmt("spawnObject: the create native gave no task it could hold (0x%llX)", (unsigned long long)task);
        return FALSE;
    }
    // task layout: +0x00 type record, status byte +0x12 (3 running, 5 done), +0x20 error (0 when none),
    // +0x28 the 16-byte entity reference
    uint64_t q[8] = {};
    for (int frame = 0; frame < kMaxFrames; frame++) {
        uint64_t at = resolveStrong(static_cast<uint32_t>(holder[0]));
        if (at && rd(at, q, sizeof(q))) {
            uint32_t status = (q[2] >> 16) & 0xFF;
            if (status >= 5) {
                engineCall(kUnpinRva, holder, nullptr);  // released only once done: an early release corrupts the heap
                if (status != 5 || q[4]) {
                    logfmt("spawnObject: the game refused model 0x%016llX (status %u)", (unsigned long long)modelKey, status);
                    return FALSE;
                }
                memcpy(out, &q[5], sizeof(Entity));
                if (!out->valid()) closestObject(modelKey, pos, out);
                return out->valid();
            }
        }
        scriptWait(0);
    }
    // a task still running stays pinned for good (a small leak): releasing a running task corrupts the heap
    logfmt("spawnObject: not done after %d frames", kMaxFrames);
    return FALSE;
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
