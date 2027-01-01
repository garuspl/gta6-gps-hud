// GpsArrows: the update check (update_check.h). One GET of GitHub's "latest release" API, made with WinHTTP on a
// thread of its own: the game never waits for the network. Nothing is sent but the request itself (the user agent
// says "GpsArrows/<version>"). The thread only writes the state file and leaves its answer for the script fiber,
// which does the logging and the showing (VISE's host calls are made from the fiber only).
#include <windows.h>
#include <winhttp.h>

#include <atomic>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <mutex>
#include <string>

#include "update_check.h"

namespace {

const wchar_t kApiHost[] = L"api.github.com";
const wchar_t kApiPath[] = L"/repos/garuspl/gta6-gps-hud/releases/latest";
const char kReleasesUrl[] = "https://github.com/garuspl/gta6-gps-hud/releases/latest";
constexpr long long kRecheckSeconds = 24 * 3600;
constexpr size_t kMaxResponse = 1 << 20;

std::string g_stateFile, g_current;
bool g_started = false;
HMODULE g_self = nullptr;          // a reference to this module, held by the thread and let go as it ends
std::atomic<bool> g_stopping{false};

std::mutex g_mu;                   // the answer, from the thread to the script fiber
bool g_done = false, g_taken = false;
std::string g_log, g_newer;

void finish(const std::string& log, const std::string& newer) {
    std::lock_guard<std::mutex> l(g_mu);
    g_log = log;
    g_newer = newer;
    g_done = true;
}

std::string stateGet(const char* key) {
    char b[128] = {};
    GetPrivateProfileStringA("Update", key, "", b, sizeof b, g_stateFile.c_str());
    return b;
}
void statePut(const char* key, const std::string& v) {
    WritePrivateProfileStringA("Update", key, v.c_str(), g_stateFile.c_str());
}

bool parseVersion(const char* s, int v[4]) {
    if (!s) return false;
    if (*s == 'v' || *s == 'V') s++;
    int n = 0;
    v[0] = v[1] = v[2] = v[3] = 0;
    while (n < 4) {
        if (*s < '0' || *s > '9') return false;
        char* end;
        long x = strtol(s, &end, 10);
        if (x < 0 || x > 1000000) return false;
        v[n++] = (int)x;
        s = end;
        if (*s != '.') break;
        s++;
    }
    return n >= 2 && *s == 0;
}

// The release's tag from the API's answer: the first "tag_name" (the release's own; the objects inside it, the
// author and the assets, have none).
std::string tagFrom(const std::string& json) {
    size_t k = json.find("\"tag_name\"");
    if (k == std::string::npos) return "";
    size_t q = json.find('"', json.find(':', k) + 1);
    if (q == std::string::npos) return "";
    size_t e = json.find('"', q + 1);
    if (e == std::string::npos || e - q > 40) return "";
    return json.substr(q + 1, e - q - 1);
}

// GETs the latest release. Returns its tag, or "" with *err saying why.
std::string fetchLatestTag(std::string* err) {
    wchar_t ua[64];
    swprintf(ua, 64, L"GpsArrows/%hs", g_current.c_str());
    HINTERNET s = WinHttpOpen(ua, WINHTTP_ACCESS_TYPE_AUTOMATIC_PROXY, WINHTTP_NO_PROXY_NAME, WINHTTP_NO_PROXY_BYPASS, 0);
    if (!s) s = WinHttpOpen(ua, WINHTTP_ACCESS_TYPE_DEFAULT_PROXY, WINHTTP_NO_PROXY_NAME, WINHTTP_NO_PROXY_BYPASS, 0);
    HINTERNET c = nullptr, r = nullptr;
    std::string body, tag;
    DWORD status = 0, size = sizeof status;
    char b[64];
    if (!s) goto fail;
    WinHttpSetTimeouts(s, 5000, 5000, 5000, 10000);
    c = WinHttpConnect(s, kApiHost, INTERNET_DEFAULT_HTTPS_PORT, 0);
    if (!c) goto fail;
    r = WinHttpOpenRequest(c, L"GET", kApiPath, nullptr, WINHTTP_NO_REFERER, WINHTTP_DEFAULT_ACCEPT_TYPES, WINHTTP_FLAG_SECURE);
    if (!r) goto fail;
    if (!WinHttpSendRequest(r, L"Accept: application/vnd.github+json\r\n", (DWORD)-1L, WINHTTP_NO_REQUEST_DATA, 0, 0, 0) ||
        !WinHttpReceiveResponse(r, nullptr))
        goto fail;
    if (!WinHttpQueryHeaders(r, WINHTTP_QUERY_STATUS_CODE | WINHTTP_QUERY_FLAG_NUMBER, WINHTTP_HEADER_NAME_BY_INDEX, &status,
                             &size, WINHTTP_NO_HEADER_INDEX))
        goto fail;
    for (;;) {
        DWORD avail = 0, got = 0;
        if (!WinHttpQueryDataAvailable(r, &avail)) goto fail;
        if (!avail || body.size() + avail > kMaxResponse || g_stopping) break;
        size_t at = body.size();
        body.resize(at + avail);
        if (!WinHttpReadData(r, &body[at], avail, &got)) goto fail;
        body.resize(at + got);
        if (!got) break;
    }
    WinHttpCloseHandle(r);
    WinHttpCloseHandle(c);
    WinHttpCloseHandle(s);
    if (status != 200) {
        snprintf(b, sizeof b, "GitHub answered HTTP %lu", (unsigned long)status);
        *err = b;
        return "";
    }
    tag = tagFrom(body);
    if (tag.empty()) *err = "no release tag in GitHub's answer";
    return tag;

fail:
    snprintf(b, sizeof b, "could not reach GitHub (WinHTTP error %lu)", (unsigned long)GetLastError());
    *err = b;
    if (r) WinHttpCloseHandle(r);
    if (c) WinHttpCloseHandle(c);
    if (s) WinHttpCloseHandle(s);
    return "";
}

void check() {
    long long now = (long long)time(nullptr);
    long long last = _atoi64(stateGet("LastCheck").c_str());
    std::string latest = stateGet("Latest"), how;
    int cmp;
    if (last > 0 && last <= now && now - last < kRecheckSeconds && compareVersions(latest.c_str(), "0.0", &cmp)) {
        char b[48];
        snprintf(b, sizeof b, "checked %lld h ago", (now - last) / 3600);
        how = b;
    } else {
        std::string err;
        std::string tag = fetchLatestTag(&err);
        if (tag.empty() || !compareVersions(tag.c_str(), "0.0", &cmp)) {
            finish("update check: " + (tag.empty() ? err : "the latest release's tag, " + tag + ", is not a version") +
                       "; trying again next time the game starts", "");
            return;
        }
        latest = tag;
        statePut("LastCheck", std::to_string(now));
        statePut("Latest", latest);
        how = "asked GitHub";
    }
    compareVersions(latest.c_str(), g_current.c_str(), &cmp);
    if (cmp > 0)
        finish("update check: GPS HUD " + latest + " is out, this is " + g_current + " (" + how + "). Get it from " +
                   kReleasesUrl, latest);
    else
        finish("update check: up to date, the latest release is " + latest + " (" + how + ")", "");
}

DWORD WINAPI threadMain(void*) {
    check();
    FreeLibraryAndExitThread(g_self, 0);
}

}  // namespace

bool compareVersions(const char* a, const char* b, int* result) {
    int va[4], vb[4];
    if (!parseVersion(a, va) || !parseVersion(b, vb)) return false;
    *result = 0;
    for (int i = 0; i < 4 && !*result; i++) *result = va[i] < vb[i] ? -1 : va[i] > vb[i] ? 1 : 0;
    return true;
}

void updateCheckStart(const std::string& stateFile, const char* current) {
    if (g_started) return;
    g_started = true;
    g_stateFile = stateFile;
    g_current = current ? current : "";
    int cmp;
    if (!compareVersions(g_current.c_str(), "0.0", &cmp)) {
        finish("update check: not for a build without a version number (" + g_current + ")", "");
        return;
    }
    // the thread holds the module loaded until it ends, so an unload (or hot reload) meanwhile is safe
    if (!GetModuleHandleExW(GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS, reinterpret_cast<LPCWSTR>(&threadMain), &g_self)) {
        finish("update check: could not start", "");
        return;
    }
    HANDLE t = CreateThread(nullptr, 0, threadMain, nullptr, 0, nullptr);
    if (!t) {
        FreeLibrary(g_self);
        finish("update check: could not start", "");
        return;
    }
    CloseHandle(t);
}

bool updateCheckTake(std::string* logLine, std::string* newer) {
    std::lock_guard<std::mutex> l(g_mu);
    if (!g_done || g_taken) return false;
    g_taken = true;
    *logLine = g_log;
    *newer = g_newer;
    return true;
}

bool updateAnnounced(const std::string& tag) { return _stricmp(stateGet("Announced").c_str(), tag.c_str()) == 0; }
void updateMarkAnnounced(const std::string& tag) { statePut("Announced", tag); }

void updateCheckStop() { g_stopping = true; }
