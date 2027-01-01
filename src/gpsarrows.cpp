// GpsArrows: route arrows for GTA VI (VISE plugin, plugins\GpsArrows.asi), after GPS HUD for GTA IV
// (https://github.com/garuspl/gta4-gps-hud). Written for ViceHook first; the VISE glue (plugin entry, fiber, natives,
// keys) is in vise_host.cpp, behind the ViceHook-style calls of sdk/main.h.
//
// Like GPS HUD it draws nothing itself: the arrows are the game's own race chevrons (engine markers), placed along the
// route, so they never lag the camera. They lie flat on the road, tilted to its slope, tip along the route (GPS HUD's
// look). Before a sharp turn one more, bigger chevron floats high above the turn, upright and facing the driver,
// pointing left or right ([TurnSigns]); a row of upright chevrons can instead sweep round the corner itself,
// from the edge of the road the car comes in on across to the far edge of the road it leaves on ([TurnSweep]).
// The nearest few can light the road around them with a light drawn by
// DRAW_LIGHT_WITH_RANGE ([Arrows] Glow, GPS HUD's orange glow).
//
// The route: only ever the minimap's own GPS route, read from the game's GPS slots. Without one, nothing is shown.
//
// Facts this relies on, checked in game on build 1.0.2.1:
//   - rotations are radians, (x, y, z) building Rz(z)*Rx(x)*Ry(y) (as SET_ENTITY_ROTATION)
//   - GET_GROUND_Z_AND_NORMAL_FOR_3D_COORD(pos, float*, Vector3*) and GET_MODEL_DIMENSIONS(key, min*, max*) work
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <initializer_list>
#include <string>
#include <vector>
#include "natives.h"
#include "vise_menu_ext.h"
#include "update_check.h"

namespace {

// =========================================================================================== small math

struct V3 {
    float x = 0, y = 0, z = 0;
    V3() {}
    V3(float a, float b, float c) : x(a), y(b), z(c) {}
    V3 operator+(const V3& o) const { return V3(x + o.x, y + o.y, z + o.z); }
    V3 operator-(const V3& o) const { return V3(x - o.x, y - o.y, z - o.z); }
    V3 operator*(float k) const { return V3(x * k, y * k, z * k); }
    V3 operator-() const { return V3(-x, -y, -z); }
};
float dot(const V3& a, const V3& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
V3 cross(const V3& a, const V3& b) { return V3(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x); }
float len(const V3& v) { return sqrtf(dot(v, v)); }
V3 norm(const V3& v) { float l = len(v); return l > 1e-5f ? v * (1.f / l) : V3(); }
V3 flat(const V3& v) { return V3(v.x, v.y, 0); }
float dist2d(const V3& a, const V3& b) { return len(flat(a - b)); }
V3 lerp(const V3& a, const V3& b, float t) { return a + (b - a) * t; }
float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
const float kPi = 3.14159265f, kDeg = kPi / 180.f;
V3 fromVec(const Vector3& v) { return V3(v.x, v.y, v.z); }
Vector3 toVec(const V3& v) { Vector3 o; o.x = v.x; o.y = v.y; o.z = v.z; return o; }

// 3x3 rotation, columns = world images of the local axes
struct M3 {
    float m[3][3];
    V3 col(int c) const { return V3(m[0][c], m[1][c], m[2][c]); }
    static M3 cols(const V3& a, const V3& b, const V3& c) {
        M3 r;
        const V3* v[3] = {&a, &b, &c};
        for (int j = 0; j < 3; j++) { r.m[0][j] = v[j]->x; r.m[1][j] = v[j]->y; r.m[2][j] = v[j]->z; }
        return r;
    }
    M3 mul(const M3& o) const {
        M3 r;
        for (int i = 0; i < 3; i++)
            for (int j = 0; j < 3; j++) r.m[i][j] = m[i][0] * o.m[0][j] + m[i][1] * o.m[1][j] + m[i][2] * o.m[2][j];
        return r;
    }
    M3 transpose() const { M3 r; for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) r.m[i][j] = m[j][i]; return r; }
    V3 apply(const V3& v) const {
        return V3(m[0][0] * v.x + m[0][1] * v.y + m[0][2] * v.z, m[1][0] * v.x + m[1][1] * v.y + m[1][2] * v.z,
                  m[2][0] * v.x + m[2][1] * v.y + m[2][2] * v.z);
    }
};

// Euler angles (radians) for a marker's rotation: R = Rz*Rx*Ry, as SET_ENTITY_ROTATION order 2 builds it.
V3 toEuler(const M3& r) {
    float sx = clampf(r.m[2][1], -1.f, 1.f);
    float x = asinf(sx);
    if (fabsf(sx) > 0.9999f) return V3(x, 0.f, atan2f(r.m[1][0], r.m[0][0]));  // gimbal: y folded into z
    return V3(x, atan2f(-r.m[2][0], r.m[2][2]), atan2f(-r.m[0][1], r.m[1][1]));
}

// =========================================================================================== natives

uint64_t fc(float f) { uint32_t u; memcpy(&u, &f, 4); return u; }
uint64_t xy(float x, float y) { uint64_t c; float v[2] = {x, y}; memcpy(&c, v, 8); return c; }
uint64_t* raw(uint64_t id, std::initializer_list<uint64_t> cells) {
    nativeInit(id);
    for (uint64_t c : cells) nativePush64(c);
    return nativeCall();
}
struct Buf {
    alignas(16) uint64_t c[4];
    Buf() { memset(c, 0, sizeof(c)); }
    uint64_t p() { return (uint64_t)c; }
    float f(int i) const { float v; memcpy(&v, (const char*)c + 4 * i, 4); return v; }
};

void logf(const char* fmt, ...) {
    char b[900], line[1000];
    va_list a;
    va_start(a, fmt);
    vsnprintf(b, sizeof(b), fmt, a);
    va_end(a);
    snprintf(line, sizeof(line), "GpsArrows: %s", b);
    logLine(line);
}

bool groundAt(float x, float y, float zFrom, float* z, V3* n) {
    Buf bz, bn;
    uint64_t* r = raw(0x9CE61954D5D63565ull, {xy(x, y), fc(zFrom), bz.p(), bn.p()});  // GET_GROUND_Z_AND_NORMAL
    if ((r[0] & 0xFF) == 0) return false;
    *z = bz.f(0);
    if (n) *n = V3(bn.f(0), bn.f(1), bn.f(2));
    return true;
}

// Whether a place is on a road, as the game's traffic knows them (IS_POINT_ON_ROAD with no vehicle, as the game's
// own scripts pass it). Used to find where a road's edges are for the turn sweep.
bool pointOnRoad(const V3& p) { return vh::invoke<bool>(0x03AC94F6EDA40B54ull, toVec(p), Entity()); }

bool modelDims(uint64_t key, V3* mn, V3* mx) {
    Buf a, b;
    raw(0x2FAB58182347222Aull, {key, a.p(), b.p()});  // GET_MODEL_DIMENSIONS
    *mn = V3(a.f(0), a.f(1), a.f(2));
    *mx = V3(b.f(0), b.f(1), b.f(2));
    return len(*mx - *mn) > 0.01f;
}

uint64_t entityModel(const Entity& e) { return vh::invoke<uint64_t>(0x6DEF2C9A2589560Cull, e); }  // GET_ENTITY_MODEL, all 64 bits

// The model the race chevron draws: where its tip and face point, and its size.
struct ModelInfo {
    uint64_t key = 0;
    V3 tip = V3(0, 0, 1), face = V3(0, -1, 0);
    bool ready = false;
    V3 mn, mx;
    V3 anchor() const { return (mn + mx) * 0.5f; }
};

// =========================================================================================== settings

std::string g_dir;  // the plugin's folder, with a trailing slash

struct Settings {
    bool enabled = true;
    int toggleKey = VK_F7;
    int debugKey = 0;
    bool debug = false;
    bool roadOnly = true;  // hide in boats, jet skis, helicopters, planes and trains
    bool checkUpdates = true;  // once a day, ask GitHub whether a newer release is out (update_check.cpp)
    // route
    float arriveDistance = 20.f;
    // the arrows on the road
    float height = 0.03f;      // the arrow's bottom above the road
    float sink = 0.f;          // fraction of the arrow's thickness pushed into the road
    float spacing = 18.f, minDistance = 15.f, maxDistance = 65.f;
    float spacingSeconds = 0.8f;   // at speed, at least this many seconds of driving between arrows
    int maxCount = 10;
    float curveTurnDegrees = 15.f;
    float speedLookahead = 2.f, speedMaxDistance = 160.f;
    float arrowMarkerScale = 1.5f;
    float arrowMarkerOpacity = 1.f;
    float arrowMarkerThickness = 0.2f;  // the road chevrons this thick, a share of their own thickness (flatter)
    float arrowMarkerTilt = 0.f;        // degrees the road chevrons lean back toward the car (tip up)
    // turn signs: a chevron floating above each sharp turn ahead
    float signMarkerScale = 3.f;
    float signMarkerOpacity = 1.f;
    std::string waypointColor = "COLOR_PERSONAL", missionColor = "COLOR_PINK";
    bool turnSigns = true;
    bool signsFromGame = true;     // at the minimap route's own turn instructions (else, or without them: its shape)
    bool keepSigns = true;         // ... also at "keep left / right"
    float keepAngle = 30.f;        // ... pointing this many degrees down from sideways, toward the lane
    float turnDegrees = 60.f;      // the route's turn (heading TurnLook metres before vs after) that makes a sign
    float turnLook = 15.f;
    float signHeight = 5.f;        // the floating arrow's centre above the road
    float signMaxDistance = 130.f; // how far ahead signs are shown (plus SpeedLookahead seconds of driving)
    float signMinDistance = 8.f;   // a sign goes once the car is this close to the turn
    // turn sweep: a row of upright chevrons sweeping round a sharp turn, at its outside
    bool sweep = false;  // off by default: existing installs see no change until it is switched on
    float sweepMarkerScale = 2.2f;
    float sweepMarkerOpacity = 1.f;
    float sweepSpacing = 2.8f;      // metres between the sweep's arrows
    float sweepMaxDistance = 160.f; // how far ahead the row comes up (plus SpeedLookahead seconds of driving)
    float sweepMinDistance = -8.f;  // ... and goes once the car is this far past the turn
    bool fade = true;
    int fadeTimeMs = 400;      // arrows fade in when placed and out when dropped
    float keepDistance = 18.f; // an arrow is dropped this far ahead of the car (negative: once behind it)
    bool glow = false;
    int glowR = 255, glowG = 110, glowB = 0;
    float glowIntensity = 5.f, glowRange = 5.f, glowOffset = 0.6f;
    int glowMaxLights = 3;
} S;

int keyFromName(const char* s, int def) {
    std::string k;
    for (const char* p = s; *p; p++) if (*p != ' ' && *p != '\t') k += (char)toupper((unsigned char)*p);
    if (k.empty() || k == "NONE") return 0;
    if (k[0] == 'F' && k.size() > 1 && isdigit((unsigned char)k[1])) { int n = atoi(k.c_str() + 1); if (n >= 1 && n <= 24) return VK_F1 + n - 1; }
    if (k.size() == 1 && (isalnum((unsigned char)k[0]))) return k[0];
    if (k.rfind("0X", 0) == 0) return (int)strtol(k.c_str() + 2, nullptr, 16);
    if (k.rfind("NUMPAD", 0) == 0 && k.size() == 7) return VK_NUMPAD0 + (k[6] - '0');
    struct { const char* n; int v; } named[] = {{"INSERT", VK_INSERT}, {"DELETE", VK_DELETE}, {"HOME", VK_HOME}, {"END", VK_END},
        {"PRIOR", VK_PRIOR}, {"NEXT", VK_NEXT}, {"PAGEUP", VK_PRIOR}, {"PAGEDOWN", VK_NEXT}, {"MULTIPLY", VK_MULTIPLY},
        {"ADD", VK_ADD}, {"SUBTRACT", VK_SUBTRACT}, {"DIVIDE", VK_DIVIDE}, {"DECIMAL", VK_DECIMAL}};
    for (auto& n : named) if (k == n.n) return n.v;
    return def;
}

const char* kDefaultIni =
    "; GpsArrows settings. Delete this file to get the defaults back. Saving it re-reads it (within a second).\n"
    "[General]\n"
    "Enabled=1\n"
    "ToggleKey=F7            ; F1..F24, A..Z, 0..9, NUMPAD0..9, HOME, END, ... or 0xNN\n"
    "DebugKey=NONE\n"
    "Debug=0                 ; 1: route info on screen and in vise.log\n"
    "RoadVehiclesOnly=1      ; hide the arrows in boats, jet skis, helicopters, planes and trains\n"
    "CheckForUpdates=1       ; once a day, ask GitHub whether a newer version is out (nothing else is sent)\n"
    "\n"
    "[Route]\n"
    "; the arrows follow the minimap's own GPS route, and only that: with none, they hide\n"
    "ArriveDistance=20       ; hide the arrows this close to the waypoint\n"
    "\n"
    "[Arrows]\n"
    "; the arrows are the game's glowing race chevrons, lying on the road\n"
    "Height=0.03             ; the arrow's bottom above the road\n"
    "Sink=0                  ; share of the arrow's thickness pushed into the road (0..0.9)\n"
    "Spacing=18              ; metres between arrows ...\n"
    "SpacingSeconds=0.8      ; ... or at speed, this many seconds of driving (0: always Spacing)\n"
    "MinDistance=15          ; no arrows closer to the car than this\n"
    "MaxDistance=65          ; ... or further than this (more at speed, below)\n"
    "MaxCount=10\n"
    "CurveTurnDegrees=15     ; arrows bunch up in bends, at most this much heading change between two\n"
    "SpeedLookahead=2        ; seconds of driving added to MaxDistance (and to [TurnSigns] MaxDistance)\n"
    "SpeedMaxDistance=160\n"
    "Fade=1                 ; fade the arrows and turn signs in when placed and out when dropped ...\n"
    "FadeTimeMs=400          ; ... over this many milliseconds\n"
    "KeepDistance=           ; drop an arrow when it is this close ahead (negative: behind the car). Empty: MinDistance\n"
    "MarkerScale=1.5         ; the chevrons this big (1: the race chevron's own size)\n"
    "MarkerOpacity=1         ; ... this opaque (0 to 1)\n"
    "MarkerThickness=0.2     ; ... and this thick, a share of the chevron's own thickness (lower: flatter on the road)\n"
    "MarkerTilt=0            ; ... and leaning back toward you this many degrees, tip up (easier to see the shape)\n"
    "WaypointColor=COLOR_PERSONAL ; ... coloured by this colour name on the way to your map waypoint (your waypoint colour)\n"
    "MissionColor=COLOR_PINK ; ... and by this one on the game's own routes (missions). Also COLOR_RED, COLOR_BLUE, ...\n"
    "Glow=0                  ; 1: the nearest arrows light the road around them\n"
    "GlowColor=255,110,0\n"
    "GlowIntensity=5\n"
    "GlowRange=5\n"
    "GlowOffset=0.6          ; the light this high above the arrow\n"
    "GlowMaxLights=3\n"
    "\n"
    "[TurnSigns]\n"
    "; Before a sharp turn, a bigger chevron floats high above the turn, facing you and pointing left or right.\n"
    "Enabled=1\n"
    "Source=Game             ; Game: where the game's own directions say turn (the minimap route). Shape: wherever the\n"
    "                        ; route bends sharply (also used when the game gives no directions)\n"
    "Keep=1                  ; Game: a sign at \"keep left / right\" too\n"
    "KeepAngle=30            ; ... pointing this many degrees down from sideways, toward the lane (0: like a turn)\n"
    "MarkerScale=3           ; the sign this big\n"
    "MarkerOpacity=1         ; ... this opaque (0 to 1)\n"
    "TurnDegrees=60          ; Shape: how sharp a turn needs a sign: the route's heading before it vs after it, each over\n"
    "TurnLook=15             ; ... the stretch TurnLook to 2 x TurnLook metres from the turn\n"
    "Height=5                ; the floating arrow's centre above the road\n"
    "MaxDistance=130         ; signs show for turns this far ahead (more at speed)\n"
    "MinDistance=8           ; ... and go once the car is this close to the turn\n"
    "\n"
    "[TurnSweep]\n"
    "; At a sharp turn, a row of upright chevrons sweeps round the corner: it starts at the edge of the road you\n"
    "; come in on, across the junction to the far edge of the road you leave on, and on along it. Where a turn\n"
    "; gets a sweep, its floating turn sign ([TurnSigns]) is not shown. Off until switched on.\n"
    "Enabled=0\n"
    "MarkerScale=2.2         ; the sweep arrows this big\n"
    "MarkerOpacity=1         ; ... this opaque (0 to 1)\n"
    "Spacing=2.8             ; metres between the sweep's arrows\n"
    "MaxDistance=160         ; the sweep shows for turns this far ahead (more at speed)\n"
    "MinDistance=-8          ; ... and goes once the car is this far past the turn\n";

uint32_t g_markerColor = 0;  // the race markers' colour now: a colour name's hash (WaypointColor or MissionColor)
uint32_t g_waypointColor = 0, g_missionColor = 0;
// Rockstar's 32-bit name hash (Jenkins one-at-a-time, lower case)
uint32_t joaat(const char* s) {
    uint32_t h = 0;
    for (; *s; s++) { h += (uint8_t)tolower((unsigned char)*s); h += h << 10; h ^= h >> 6; }
    h += h << 3; h ^= h >> 11; h += h << 15;
    return h;
}

std::string iniPath() { return g_dir + "GpsArrows.ini"; }

std::string iniStr(const char* sec, const char* key, const char* def) {
    char b[256];
    GetPrivateProfileStringA(sec, key, def, b, sizeof(b), iniPath().c_str());
    std::string s(b);
    size_t c = s.find(';');
    if (c != std::string::npos) s = s.substr(0, c);
    while (!s.empty() && (s.back() == ' ' || s.back() == '\t')) s.pop_back();
    return s;
}
float iniF(const char* sec, const char* key, float def) {
    std::string s = iniStr(sec, key, "");
    return s.empty() ? def : (float)atof(s.c_str());
}
int iniI(const char* sec, const char* key, int def) {
    std::string s = iniStr(sec, key, "");
    return s.empty() ? def : atoi(s.c_str());
}

void loadSettings() {
    std::string p = iniPath();
    if (GetFileAttributesA(p.c_str()) == INVALID_FILE_ATTRIBUTES) {
        FILE* f = fopen(p.c_str(), "wb");
        if (f) { fputs(kDefaultIni, f); fclose(f); logf("wrote the default %s", p.c_str()); }
    }
    S.enabled = iniI("General", "Enabled", 1) != 0;
    S.toggleKey = keyFromName(iniStr("General", "ToggleKey", "F7").c_str(), VK_F7);
    S.debugKey = keyFromName(iniStr("General", "DebugKey", "NONE").c_str(), 0);
    S.debug = iniI("General", "Debug", 0) != 0;
    S.roadOnly = iniI("General", "RoadVehiclesOnly", 1) != 0;
    S.checkUpdates = iniI("General", "CheckForUpdates", 1) != 0;

    S.arriveDistance = iniF("Route", "ArriveDistance", S.arriveDistance);

    if (iniI("Arrows", "Marker", 1) == 0 || iniI("TurnSigns", "Marker", 1) == 0)
        logf("the LED arrow props are gone: Marker=0 is ignored, the arrows are always race chevrons");
    S.height = iniF("Arrows", "Height", 0.03f);
    S.sink = clampf(iniF("Arrows", "Sink", 0.f), 0.f, 0.9f);
    S.spacing = std::max(2.f, iniF("Arrows", "Spacing", 18.f));
    S.spacingSeconds = clampf(iniF("Arrows", "SpacingSeconds", 0.8f), 0.f, 5.f);
    S.minDistance = iniF("Arrows", "MinDistance", 15.f);
    S.maxDistance = std::max(S.minDistance + 5.f, iniF("Arrows", "MaxDistance", 65.f));
    S.maxCount = std::max(1, std::min(30, iniI("Arrows", "MaxCount", 10)));
    S.curveTurnDegrees = clampf(iniF("Arrows", "CurveTurnDegrees", 15.f), 0.f, 90.f);
    S.speedLookahead = clampf(iniF("Arrows", "SpeedLookahead", 2.f), 0.f, 10.f);
    S.speedMaxDistance = iniF("Arrows", "SpeedMaxDistance", 160.f);
    S.fade = iniI("Arrows", "Fade", 1) != 0;
    S.fadeTimeMs = std::max(1, iniI("Arrows", "FadeTimeMs", 400));
    S.keepDistance = std::min(S.minDistance, iniF("Arrows", "KeepDistance", S.minDistance));
    S.glow = iniI("Arrows", "Glow", 0) != 0;
    int r = 255, g = 110, b = 0;
    if (sscanf(iniStr("Arrows", "GlowColor", "255,110,0").c_str(), "%d,%d,%d", &r, &g, &b) == 3) { S.glowR = r; S.glowG = g; S.glowB = b; }
    S.glowIntensity = clampf(iniF("Arrows", "GlowIntensity", 5.f), 0.f, 2000.f);
    S.glowRange = clampf(iniF("Arrows", "GlowRange", 5.f), 0.5f, 40.f);
    S.glowOffset = iniF("Arrows", "GlowOffset", 0.6f);
    S.glowMaxLights = std::max(0, iniI("Arrows", "GlowMaxLights", 3));
    S.arrowMarkerScale = clampf(iniF("Arrows", "MarkerScale", 1.5f), 0.2f, 10.f);
    S.arrowMarkerOpacity = clampf(iniF("Arrows", "MarkerOpacity", 1.f), 0.f, 1.f);
    S.arrowMarkerThickness = clampf(iniF("Arrows", "MarkerThickness", 0.2f), 0.05f, 1.f);
    S.arrowMarkerTilt = clampf(iniF("Arrows", "MarkerTilt", 0.f), 0.f, 80.f);
    S.waypointColor = iniStr("Arrows", "WaypointColor", "COLOR_PERSONAL");
    S.missionColor = iniStr("Arrows", "MissionColor", "COLOR_PINK");
    g_waypointColor = joaat(S.waypointColor.c_str());
    g_missionColor = joaat(S.missionColor.c_str());
    if (joaat("COLOR_RED") != 0x333FC632u) logf("BUG: the colour name hash is wrong (COLOR_RED gives %08X)", joaat("COLOR_RED"));
    S.turnSigns = iniI("TurnSigns", "Enabled", 1) != 0;
    S.signMarkerScale = clampf(iniF("TurnSigns", "MarkerScale", 3.f), 0.2f, 10.f);
    S.signMarkerOpacity = clampf(iniF("TurnSigns", "MarkerOpacity", 1.f), 0.f, 1.f);
    S.signsFromGame = _stricmp(iniStr("TurnSigns", "Source", "Game").c_str(), "Shape") != 0;
    S.keepSigns = iniI("TurnSigns", "Keep", 1) != 0;
    S.keepAngle = clampf(iniF("TurnSigns", "KeepAngle", 30.f), 0.f, 80.f);
    S.turnDegrees = clampf(iniF("TurnSigns", "TurnDegrees", 60.f), 10.f, 170.f);
    S.turnLook = clampf(iniF("TurnSigns", "TurnLook", 15.f), 4.f, 60.f);
    S.signHeight = clampf(iniF("TurnSigns", "Height", 5.f), 0.5f, 30.f);
    S.signMaxDistance = clampf(iniF("TurnSigns", "MaxDistance", 130.f), 20.f, 400.f);
    S.signMinDistance = clampf(iniF("TurnSigns", "MinDistance", 8.f), -20.f, 100.f);
    S.sweep = iniI("TurnSweep", "Enabled", 0) != 0;
    S.sweepMarkerScale = clampf(iniF("TurnSweep", "MarkerScale", 2.2f), 0.2f, 10.f);
    S.sweepMarkerOpacity = clampf(iniF("TurnSweep", "MarkerOpacity", 1.f), 0.f, 1.f);
    S.sweepSpacing = clampf(iniF("TurnSweep", "Spacing", 2.8f), 1.f, 8.f);
    S.sweepMaxDistance = clampf(iniF("TurnSweep", "MaxDistance", 160.f), 20.f, 500.f);
    S.sweepMinDistance = clampf(iniF("TurnSweep", "MinDistance", -8.f), -20.f, 100.f);
    logf("settings: %d chevrons every %.0f m, turn signs %s, turn sweep %s, toggle key 0x%X",
         S.maxCount, S.spacing, S.turnSigns ? "on" : "off", S.sweep ? "on" : "off", S.toggleKey);
}

// =========================================================================================== route

struct Route {
    std::vector<V3> pts;
    std::vector<float> cum;
    float length = 0;
    bool endsAtDest = false;
    bool fromGps = false;  // read from the minimap (an empty Route: none)
    bool toWaypoint = true; // to the map waypoint (else the game's own route: a mission's, say)
    V3 dest;
    int id = 0;
};

V3 pointAt(const Route& r, float s) {
    if (s <= 0.f) return r.pts.front();
    if (s >= r.length) return r.pts.back();
    size_t lo = 0, hi = r.cum.size() - 1;
    while (hi - lo > 1) { size_t mid = (lo + hi) / 2; if (r.cum[mid] <= s) lo = mid; else hi = mid; }
    float seg = r.cum[hi] - r.cum[lo];
    return lerp(r.pts[lo], r.pts[hi], seg > 1e-4f ? (s - r.cum[lo]) / seg : 0.f);
}
V3 headingAt(const Route& r, float s) { return norm(flat(pointAt(r, s + 1.5f) - pointAt(r, s - 1.5f))); }
float signedTurn(const V3& a, const V3& b) {  // positive: b is to the left of a
    if (len(a) < 0.1f || len(b) < 0.1f) return 0.f;
    return atan2f(a.x * b.y - a.y * b.x, clampf(dot(a, b), -1.f, 1.f));
}

// s along the route, 2D distance off it; the closest part is chosen with height so a bridge stays a bridge
// The route segment index holding distance s along it.
size_t segmentAt(const Route& r, float s) {
    if (r.cum.size() < 2 || s <= 0.f) return 0;
    size_t i = (size_t)(std::upper_bound(r.cum.begin(), r.cum.end(), s) - r.cum.begin());
    return i == 0 ? 0 : std::min(i - 1, r.cum.size() - 2);
}

// The nearest point of the route to p (only the part between sFrom and sTo along it, by default all of it):
// *s how far along the route, *off how far from it.
void project(const Route& r, const V3& p, float* s, float* off, float sFrom = -1.f, float sTo = 1e30f) {
    float best = 1e30f;
    *s = 0; *off = 1e30f;
    V3 q = flat(p);
    size_t first = sFrom > 0.f ? segmentAt(r, sFrom) : 0;
    size_t last = sTo < r.length ? segmentAt(r, sTo) + 1 : r.pts.size() - 1;
    for (size_t i = first; i < last && i + 1 < r.pts.size(); i++) {
        V3 a = flat(r.pts[i]), b = flat(r.pts[i + 1]), ab = b - a;
        float L = len(ab);
        float t = L > 1e-3f ? clampf(dot(q - a, ab) / (L * L), 0.f, 1.f) : 0.f;
        float d = len(q - (a + ab * t));
        float z = r.pts[i].z + (r.pts[i + 1].z - r.pts[i].z) * t;
        float score = d + std::max(0.f, fabsf(p.z - z) - 4.f);
        if (score < best) { best = score; *off = d; *s = r.cum[i] + L * t; }
    }
}

int g_routeId = 0;

// The rotation that turns model `mi` so its tip points along T and its face looks along F.
M3 orientationFor(const V3& T, const V3& F, const ModelInfo& mi) {
    V3 t = norm(T), f = norm(F - t * dot(F, t));
    M3 world = M3::cols(t, f, cross(t, f));
    M3 local = M3::cols(mi.tip, mi.face, cross(mi.tip, mi.face));
    return world.mul(local.transpose());
}

// =========================================================================================== race markers

// The pink glowing race chevrons are engine markers, not props: GRAPHICS::_CREATE_MARKER (0x3EE3A8EDB00C611A) takes
// a pointer to a typed script struct and returns a handle; _REMOVE_MARKER (0xAD5DE3C4D6CD6A2C) removes it. A marker
// can't be changed in place: _MODIFY_MARKER (0xF328ABEBE20D5E19) only takes four small one-value structs of its own
// and refuses this one, so a marker that moves, fades or changes colour is made again. The struct's first qword points at a type descriptor whose
// +0x10 is the struct type's id; for a model marker (0x5BEAAD65474B79D6): +0x08 the marker type's hash, +0x18 its
// position, +0x28 a colour name's hash, +0x38 its rotation (radians, as SET_ENTITY_ROTATION), +0x48 its scale, +0x58
// its opacity (0 to 1). The engine reads 16-byte fields aligned, so the struct sits at 8 mod 16. Marker type 0x0C5B4035 draws
// prop_am_ic_cr_arrow_1 (tip +Z, face -Y) with the race glow. The engine has 64 markers, shared with its own races.
// Checked in game on build 1.0.2.1.
ModelInfo g_markerModel;
std::vector<int> g_liveMarkers;        // handles, also in %TEMP%\GpsArrows.markers so a reload removes them


std::string markerFile() {
    char t[MAX_PATH];
    GetTempPathA(MAX_PATH, t);
    return std::string(t) + "GpsArrows.markers";
}
// The file is written when VISE unloads the plugin (gpsShutdown), which is when a new load needs it, and otherwise at
// most every 10 s while markers change (in case the plugin goes without that call). Never at every change: a fade
// remakes a marker eight times, and a file write each time cost far more than the markers themselves.
bool g_markersDirty = false;
ULONGLONG g_markersSavedAt = 0;
void saveMarkers() { g_markersDirty = true; }
void flushMarkers(bool now) {
    if (!g_markersDirty) return;
    ULONGLONG t = GetTickCount64();
    if (!now && t - g_markersSavedAt < 10000) return;
    g_markersDirty = false;
    g_markersSavedAt = t;
    FILE* f = fopen(markerFile().c_str(), "w");
    if (!f) return;
    fprintf(f, "pid %lu\n", (unsigned long)GetCurrentProcessId());  // handles only mean something in this game session
    for (int h : g_liveMarkers) fprintf(f, "%d\n", h);
    fclose(f);
}
// Removes the markers a previous load of the plugin left (hot reload, or a settings change it did not see). Only from
// this game session: the file starts with the game's process id, and after a restart the same handles may be the
// game's own markers. (A file without that line is from a build before it, which only ran in this session.)
void removeLeftMarkers() {
    FILE* f = fopen(markerFile().c_str(), "r");
    if (!f) return;
    unsigned long pid = 0;
    bool thisGame = fscanf(f, " pid %lu", &pid) != 1 || pid == (unsigned long)GetCurrentProcessId();
    int h, n = 0;
    while (thisGame && fscanf(f, "%d", &h) == 1) { vh::invoke<int>(0xAD5DE3C4D6CD6A2Cull, h); n++; }
    fclose(f);
    remove(markerFile().c_str());
    if (!thisGame) logf("the marker list is from another game session (process %lu): left alone", pid);
    else if (n) logf("removed %d markers left by the last load", n);
}

bool markerModelReady() {
    if (!g_markerModel.ready) {
        g_markerModel.key = 0xCD9410AF4AF8A0C9ull;  // prop_am_ic_cr_arrow_1
        g_markerModel.tip = V3(0, 0, 1);
        g_markerModel.face = V3(0, -1, 0);
        // The game only knows a model's size once something loaded it, and nothing may have loaded this one yet (the
        // markers load it themselves): then its size as measured on build 1.0.2.1.
        bool measured = modelDims(g_markerModel.key, &g_markerModel.mn, &g_markerModel.mx);
        if (!measured) {
            g_markerModel.mn = V3(-0.499f, -0.175f, -0.325f);
            g_markerModel.mx = V3(0.499f, -0.017f, 0.336f);
        }
        g_markerModel.ready = true;
        logf("marker model%s: min (%.3f %.3f %.3f) max (%.3f %.3f %.3f)", measured ? "" : " (not loaded yet, its known size)",
             g_markerModel.mn.x, g_markerModel.mn.y, g_markerModel.mn.z, g_markerModel.mx.x, g_markerModel.mx.y, g_markerModel.mx.z);
    }
    return g_markerModel.ready;
}

// Creates a race chevron at `pos` (the model's origin), turned by R, scaled, this opaque. Given a handle, that marker
// is replaced (removed, then made again in the same frame). Returns the new handle (0: failed).
int markerAt(int handle, const V3& pos, const M3& R, float scale, float thick, float opacity) {
    alignas(16) static uint64_t desc[4] = {0, 0, 0x5BEAAD65474B79D6ull, 0};
    alignas(16) static unsigned char buf[0x80];
    memset(buf, 0, sizeof buf);
    unsigned char* s = buf + 8;
    auto v4 = [&](int off, V3 v, float w) { float q[4] = {v.x, v.y, v.z, w}; memcpy(s + off, q, 16); };
    uint64_t d = (uint64_t)desc;
    memcpy(s, &d, 8);
    uint32_t type = 0x0C5B4035u;
    memcpy(s + 0x08, &type, 4);
    v4(0x18, pos, 0.f);
    memcpy(s + 0x28, &g_markerColor, 4);
    v4(0x38, toEuler(R), 0.f);
    v4(0x48, V3(scale, scale * thick, scale), scale);  // per model axis: the chevron's thickness is along y
    memcpy(s + 0x58, &opacity, 4);  // the opacity (1 by default)
    if (handle) {
        vh::invoke<int>(0xAD5DE3C4D6CD6A2Cull, handle);
        g_liveMarkers.erase(std::remove(g_liveMarkers.begin(), g_liveMarkers.end(), handle), g_liveMarkers.end());
    }
    int h = vh::invoke<int>(0x3EE3A8EDB00C611Aull, (uint64_t)s);
    if (h) g_liveMarkers.push_back(h);
    if (h || handle) saveMarkers();
    return h;
}
void removeMarker(int handle) {
    if (!handle) return;
    vh::invoke<int>(0xAD5DE3C4D6CD6A2Cull, handle);
    g_liveMarkers.erase(std::remove(g_liveMarkers.begin(), g_liveMarkers.end(), handle), g_liveMarkers.end());
    saveMarkers();
}

// --------------------------------------------------------------------------------- placements

struct Placement {
    V3 road;      // route point on the road surface
    V3 pos;       // the marker's position (its model's origin)
    V3 up;
    M3 rot;
    V3 fwd;       // the route's heading there
    float s = 0;  // along the route, re-projected every frame
    bool posed = false;  // pos is worked out (needs the model's size)
    int alpha = -1;      // the fade step (0..8) the marker was last made with
    float fade = 0.f;    // 0..1, toward 1 while kept, toward 0 once leaving
    bool leaving = false;
    int dir = 0;         // turn signs: +1 a left turn, -1 a right one
    bool keep = false;   // turn signs: a "keep left / right", pointing down toward the lane (KeepAngle)
    int marker = 0;      // the race marker's handle (0: none yet)
    float scale = 1.f;   // the size
    float opacity = 1.f; // how opaque
    float thick = 1.f;   // how thick, a share of the model's thickness
    int idx = -1;        // turn sweep: which arrow of its row (0: the first, on the incoming road)
    float turnS = 0.f;   // ... where along the route its turn is
    V3 tip;              // turn sweep: the way the arrow's tip points
    V3 face;             // ... and the way its face points (toward the driver who is to see it)
    bool seen = true;    // turn sweep: seen from the car now (with hysteresis, so it does not blink)
    bool onGround = true; // turn sweep: `road` is on the ground found there (false: not streamed in yet, look again)
};
std::vector<Placement> g_places;  // the arrows on the road
std::vector<Placement> g_signs;   // the turn signs above sharp turns
std::vector<Placement> g_sweeps;  // the rows of upright arrows sweeping round sharp turns

// Finds the ground nearest `expectedZ` so arrows stay on the road the car is on, not a bridge above or a road below.
bool roadSurface(const V3& p, float* z, V3* n) {
    const float probes[] = {0.5f, 1.5f, 3.f, 6.f, 12.f};
    float best = 4.f;
    bool found = false;
    for (float d : probes) {
        float g; V3 gn;
        if (!groundAt(p.x, p.y, p.z + d, &g, &gn)) continue;
        if (g == 0.f) continue;
        float e = fabsf(g - p.z);
        if (e < best) { best = e; *z = g; *n = gn; found = true; }
        if (e < 0.6f) break;
    }
    return found;
}

// The rotation of an arrow on the road: along the route, in the road's slope, leaning back toward the car by
// MarkerTilt (tip up).
void orient(Placement& p) {
    V3 n = p.up;
    V3 t = norm(p.fwd - n * dot(p.fwd, n));
    float a = S.arrowMarkerTilt * kDeg;
    p.rot = orientationFor(t * cosf(a) + n * sinf(a), n * cosf(a) - t * sinf(a), g_markerModel);
}

// The position of an arrow on the road: its bottom `Height` above the road and `Sink` of its thickness under it.
bool posePlacement(Placement& p) {
    if (!markerModelReady()) return false;
    const ModelInfo& mi = g_markerModel;
    V3 k(p.scale, p.scale * p.thick, p.scale);  // per model axis, as markerAt
    auto scaled = [&](const V3& c) { return V3(c.x * k.x, c.y * k.y, c.z * k.z); };
    V3 n = p.up;
    float lo = 1e9f, hi = -1e9f;
    for (int i = 0; i < 8; i++) {
        V3 c((i & 1) ? mi.mx.x : mi.mn.x, (i & 2) ? mi.mx.y : mi.mn.y, (i & 4) ? mi.mx.z : mi.mn.z);
        float h = dot(p.rot.apply(scaled(c)), n);
        lo = std::min(lo, h); hi = std::max(hi, h);
    }
    V3 centre = p.rot.apply(scaled(mi.anchor()));
    centre = centre - n * dot(centre, n);
    p.pos = p.road - centre + n * (-lo - (hi - lo) * S.sink + S.height);
    p.posed = true;
    return true;
}

bool place(const Route& r, float s, float expectedZ, Placement* out, bool* grounded) {
    V3 road = pointAt(r, s);
    V3 fwd = headingAt(r, s);
    if (len(fwd) < 0.5f) return false;
    road.z = expectedZ;
    float gz; V3 n(0, 0, 1);
    *grounded = roadSurface(road, &gz, &n);
    if (*grounded) road.z = gz;
    if (n.z < 0.7f) n = V3(0, 0, 1);
    n = norm(n);
    Placement p;
    p.road = road;
    p.fwd = fwd;
    p.s = s;
    p.up = n;
    p.scale = S.arrowMarkerScale;
    p.opacity = S.arrowMarkerOpacity;
    p.thick = S.arrowMarkerThickness;
    orient(p);
    posePlacement(p);
    *out = p;
    return true;
}

float g_spacing = 18.f;  // this frame's spacing: [Arrows] Spacing, or more at speed

float arrowStep(const Route& r, float s) {
    float maxTurn = S.curveTurnDegrees * kDeg;
    if (maxTurn <= 0.f) return g_spacing;
    float probe = std::min(g_spacing, r.length - s);
    if (probe < 0.5f) return g_spacing;
    auto change = [&](float a) {
        V3 h1 = headingAt(r, a), h2 = headingAt(r, a + probe);
        return fabsf(signedTurn(h1, h2));
    };
    float turn = std::max(change(s), change(s - probe));
    if (turn < 1e-3f) return g_spacing;
    float minStep = std::min(g_spacing, std::max(2.5f, g_spacing * 0.5f));
    return std::min(g_spacing, std::max(minStep, probe * maxTurn / turn));
}

void releasePlace(Placement& p) {
    if (p.marker) { removeMarker(p.marker); p.marker = 0; }
}

void hideAll() {
    for (auto& p : g_places) releasePlace(p);
    g_places.clear();
    for (auto& p : g_signs) releasePlace(p);
    g_signs.clear();
    for (auto& p : g_sweeps) releasePlace(p);
    g_sweeps.clear();
}

// A race marker's fade, in eighths: it is made again at each step, not every frame
int markerFadeStep(float fade) { return (int)roundf(clampf(fade, 0.f, 1.f) * 8.f); }

// Makes a marker for each placement in `list` that has none: where it stands, see-through, then faded in
// (fadePlacements).
void showPlacements(std::vector<Placement>& list, size_t maxLive = 64) {
    for (auto& p : list) {
        if (g_liveMarkers.size() >= maxLive) break;  // the engine has 64, shared with the game's own races
        if (p.marker || p.leaving || !p.posed || !p.seen) continue;
        if (p.alpha < 0) p.fade = S.fade ? 0.f : 1.f;  // a sweep arrow coming back into view keeps its fade
        p.alpha = markerFadeStep(p.fade);
        p.marker = markerAt(0, p.pos, p.rot, p.scale, p.thick, p.opacity * p.fade);
    }
}

// Fades placements in when placed and out when leaving, over FadeTimeMs, and drops those faded out. A marker fades by
// its opacity (MarkerOpacity times the fade), made again at each of a few steps (it can't be changed in place).
void fadePlacements(std::vector<Placement>& list, float dt) {
    float step = S.fade ? dt * 1000.f / S.fadeTimeMs : 1.f;
    for (int i = (int)list.size() - 1; i >= 0; i--) {
        Placement& p = list[i];
        if (!p.marker) {
            if (p.leaving) list.erase(list.begin() + i);  // nothing shown yet: goes at once
            continue;
        }
        p.fade = clampf(p.fade + (p.leaving ? -step : step), 0.f, 1.f);
        if (p.leaving && p.fade <= 0.f) { releasePlace(p); list.erase(list.begin() + i); continue; }
        int step8 = markerFadeStep(p.fade);
        if (step8 == p.alpha) continue;
        p.marker = markerAt(p.marker, p.pos, p.rot, p.scale, p.thick, p.opacity * step8 / 8.f);
        p.alpha = step8;
    }
}

// --------------------------------------------------------------------------------- turn signs

// The minimap route's turn-by-turn instructions (what the HUD shows), read with the route. In the slot header: the
// number of live entries (dword) at +0x84 and a pointer to them at +0x88, 16 bytes each: the route point's index,
// the type (2: coming up; 1: the one being done now, or the destination), the code (0 straight on, 2 turn, 3 keep,
// 4 and 5 other turns, of 25 to 100 degrees (their HUD wording not checked),
// 6 U-turn, 7 arrive) and the side (1 right, 2 left, 0 none). Checked in game on build 1.0.2.1.
struct GpsInstruction { V3 at; int code; int side; };
std::vector<GpsInstruction> g_gpsInstr;
bool g_gpsInstrOk = false;

struct Turn {  // where along the route, +1 left / -1 right, the heading coming up to it, the stretch of route it covers
    float s; int dir; V3 in; float from, to;
    bool keep = false;  // a "keep left / right" (the game's directions), not a turn
    bool uturn = false; // the game's directions call it a U-turn
};

// How much the route turns at `s` (radians, positive left): from its heading 2 x TurnLook to TurnLook metres before
// `s` to its heading TurnLook to 2 x TurnLook metres after. Measuring away from `s` spans a corner the minimap's route
// cuts with a short diagonal. The heading is followed through the stretch between, a few metres at a time, so a U-turn
// adds up to about 180 degrees one way instead of flipping between left and right. Near either end of the route the
// stretches are shorter (at least 5 m); false when there is not enough route there. `in`: the heading before.
bool turnAt(const Route& r, float s, float* a, V3* in) {
    const float L = S.turnLook;
    float b1 = std::max(0.f, s - 2.f * L), b0 = std::min(s, std::max(s - L, b1 + 5.f));
    float a1 = std::min(r.length, s + 2.f * L), a0 = std::max(s, std::min(s + L, a1 - 5.f));
    if (b0 - b1 < 3.f || a1 - a0 < 3.f) return false;
    V3 h1 = norm(flat(pointAt(r, b0) - pointAt(r, b1))), h2 = norm(flat(pointAt(r, a1) - pointAt(r, a0)));
    if (len(h1) < 0.5f || len(h2) < 0.5f) return false;
    float total = 0.f;
    V3 prev = h1;
    for (float x = b0; x <= a0; x += 3.f) {
        V3 h = headingAt(r, x);
        if (len(h) < 0.5f) continue;
        total += signedTurn(prev, h);
        prev = h;
    }
    total += signedTurn(prev, h2);
    *a = total;
    if (in) *in = h1;
    return true;
}

// The sharp turns between `from` and `to` along the route: the stretches where turnAt is at least TurnDegrees, one
// turn each, in the stretch's middle. Stretches the same way less than TurnLook apart are one turn.
std::vector<Turn> findTurns(const Route& r, float from, float to) {
    std::vector<Turn> out;
    const float lim = S.turnDegrees * kDeg;
    to = std::min(to, r.length);
    bool in = false;
    int dir = 0;
    float start = 0.f, last = 0.f;
    auto close = [&]() {
        in = false;
        if (!out.empty() && out.back().dir == dir && start - out.back().to < S.turnLook) start = out.back().from, out.pop_back();
        Turn t;
        t.from = start;
        t.to = last;
        t.s = (start + last) * 0.5f;
        t.dir = dir;
        float a;
        if (!turnAt(r, t.s, &a, &t.in)) t.in = norm(flat(pointAt(r, t.s) - pointAt(r, std::max(0.f, t.s - S.turnLook))));
        if (len(t.in) > 0.5f) out.push_back(t);
    };
    for (float s = std::max(0.f, from); s <= to; s += 2.f) {
        float a = 0.f;
        bool sharp = turnAt(r, s, &a, nullptr) && fabsf(a) >= lim;
        int d = a > 0.f ? 1 : -1;
        if (in && (!sharp || d != dir)) close();
        if (sharp) {
            if (!in) { in = true; dir = d; start = s; }
            last = s;
        }
    }
    if (in) close();
    return out;
}

// For the debug log: the sharpest turn of the route over the next 150 m, as findTurns measures it.
std::string turnDebug(const Route& r, float s0) {
    float best = 0.f, bestS = 0.f;
    for (float s = s0; s <= std::min(s0 + 150.f, r.length); s += 2.f) {
        float a;
        if (turnAt(r, s, &a, nullptr) && fabsf(a) > fabsf(best)) { best = a; bestS = s; }
    }
    char b[160];
    snprintf(b, sizeof b, "sharpest turn in the next 150 m: %.0f deg %s at s=%.1f (a sign takes %.0f), route %.0f m",
             fabsf(best) / kDeg, best > 0 ? "left" : "right", bestS, S.turnDegrees, r.length);
    return b;
}

// A turn sign: the arrow upright `Height` above the turn, its face toward the driver coming up to it, its tip
// pointing the way the route turns.
bool poseSign(Placement& p) {
    if (!markerModelReady()) return false;
    const ModelInfo& mi = g_markerModel;
    V3 k(p.scale, p.scale * p.thick, p.scale);
    V3 left = norm(cross(V3(0, 0, 1), p.fwd)), side = p.dir > 0 ? left : -left;
    float down = p.keep ? S.keepAngle * kDeg : 0.f;  // a "keep left / right" points down toward the lane, as road signs do
    p.rot = orientationFor(side * cosf(down) - V3(0, 0, 1) * sinf(down), -p.fwd, mi);
    V3 a = mi.anchor();
    p.pos = p.road + V3(0, 0, S.signHeight) - p.rot.apply(V3(a.x * k.x, a.y * k.y, a.z * k.z));
    p.posed = true;
    return true;
}

// The turns the game's own directions give between `lo` and `hi` along the minimap route: turn, U-turn and (with
// Keep) keep left / right. With `merge`, two the same way close together (a U-turn the game gives as two) are one, at
// the first.
std::vector<Turn> instructionTurns(const Route& r, float lo, float hi, bool merge) {
    std::vector<Turn> out;
    for (const GpsInstruction& in : g_gpsInstr) {
        if ((in.side != 1 && in.side != 2) || in.code == 0 || in.code == 7 || (in.code == 3 && !S.keepSigns)) continue;
        float s, d;
        project(r, in.at, &s, &d, lo - 50.f, hi + 50.f);
        if (d > 5.f || s < lo || s > hi) continue;
        Turn t;
        t.s = t.from = t.to = s;
        t.dir = in.side == 2 ? 1 : -1;
        t.keep = in.code == 3;
        t.uturn = in.code == 6;
        t.in = norm(flat(pointAt(r, s) - pointAt(r, std::max(0.f, s - S.turnLook))));
        if (len(t.in) < 0.5f) continue;
        out.push_back(t);
    }
    std::sort(out.begin(), out.end(), [](const Turn& a, const Turn& b) { return a.s < b.s; });
    if (!merge) return out;
    std::vector<Turn> merged;
    for (const Turn& t : out) {
        if (!merged.empty() && merged.back().dir == t.dir && t.s - merged.back().to < 2.f * S.turnLook) { merged.back().to = t.s; continue; }
        merged.push_back(t);
    }
    return merged;
}

// The turns between `lo` and `hi` along the route: where the game's own directions say turn (or, with
// [TurnSigns] Source=Shape, or without them, wherever the route bends sharply). The turn signs take
// two close turns the same way as one (`merge`), the turn sweep each on its own.
std::vector<Turn> turnsAhead(const Route& r, float lo, float hi, bool merge) {
    if (S.signsFromGame && r.fromGps && g_gpsInstrOk) return instructionTurns(r, lo, hi, merge);
    std::vector<Turn> out;
    // scanned wider than lo..hi, so a turn running over either end still has its whole stretch measured
    for (const Turn& t : findTurns(r, lo - 2.f * S.turnLook, hi + 2.f * S.turnLook))
        if (t.s >= lo && t.s <= hi) out.push_back(t);
    return out;
}

// Keeps a sign over each turn (from the game's directions, or the route's shape) from MinDistance to MaxDistance (plus
// the speed lookahead) ahead of the car. The turns in `swept` got a turn sweep instead: no sign there.
void updateSigns(const Route& r, float s0, float speedExtra, const std::vector<Turn>& swept) {
    std::vector<Turn> turns;
    if (S.turnSigns) {
        float lo = s0 + S.signMinDistance, hi = s0 + std::min(S.signMaxDistance + speedExtra, S.speedMaxDistance + 100.f);
        for (const Turn& t : turnsAhead(r, lo, hi, true)) {
            bool covered = false;
            for (const Turn& w : swept) covered = covered || (w.dir == t.dir && fabsf(w.s - t.s) < 5.f);
            if (!covered) turns.push_back(t);
        }
    }
    // each turn keeps the sign it had: the nearest one the same way within the turn's stretch (or 25 m), even one
    // already fading out. A sign whose turn has moved (the route's end of it is measured again as the car comes
    // closer) moves with it, instead of a second sign appearing.
    auto turnPoint = [&](const Turn& t) {
        V3 q = pointAt(r, t.s);
        float gz; V3 n;
        if (roadSurface(q, &gz, &n)) q.z = gz;
        return q;
    };
    std::vector<int> owner(turns.size(), -1);
    std::vector<bool> used(g_signs.size(), false);
    for (size_t k = 0; k < turns.size(); k++) {
        V3 c = pointAt(r, turns[k].s);
        float reach = std::max(25.f, (turns[k].to - turns[k].from) * 0.5f + 10.f), best = reach;
        for (size_t i = 0; i < g_signs.size(); i++) {
            if (used[i] || g_signs[i].dir != turns[k].dir) continue;
            float d = dist2d(c, g_signs[i].road);
            if (d < best) { best = d; owner[k] = (int)i; }
        }
        if (owner[k] >= 0) used[owner[k]] = true;
    }
    for (size_t k = 0; k < turns.size(); k++) {
        if (owner[k] < 0) continue;
        Placement& p = g_signs[owner[k]];
        p.s = turns[k].s;
        p.leaving = false;
        V3 c = pointAt(r, turns[k].s);
        if (dist2d(c, p.road) > 2.f || len(turns[k].in - p.fwd) > 0.15f || p.keep != turns[k].keep) {
            p.road = turnPoint(turns[k]);
            p.fwd = turns[k].in;
            p.keep = turns[k].keep;
            if (poseSign(p) && p.marker) p.marker = markerAt(p.marker, p.pos, p.rot, p.scale, p.thick, p.opacity * p.alpha / 8.f);
        } else if (!p.posed) {
            poseSign(p);
        }
    }
    for (int i = (int)g_signs.size() - 1; i >= 0; i--) {
        if (used[i] || g_signs[i].leaving) continue;
        Placement& p = g_signs[i];
        if (!p.marker || !S.fade) { releasePlace(p); g_signs.erase(g_signs.begin() + i); }
        else p.leaving = true;
    }
    for (size_t k = 0; k < turns.size(); k++) {
        if (owner[k] >= 0) continue;
        Placement p;
        p.s = turns[k].s;
        p.dir = turns[k].dir;
        p.keep = turns[k].keep;
        p.scale = S.signMarkerScale;
        p.opacity = S.signMarkerOpacity;
        p.road = turnPoint(turns[k]);
        p.fwd = turns[k].in;
        p.up = V3(0, 0, 1);
        poseSign(p);
        g_signs.push_back(p);
    }
    showPlacements(g_signs);
}

// --------------------------------------------------------------------------------- turn sweep

// A row of upright race chevrons sweeping round a sharp turn, as in the game's own races. The row starts
// at the outside edge of the road the car comes in on, sweeps across the junction to the far edge of the
// road it leaves on, and goes on along that edge; every arrow is turned a little more toward the way out
// as the row goes round, and the first ones are turned toward the lane the car is in, so they can be read
// from behind the wheel. At a bend that is no street corner the row follows the route itself, moved to
// the outside of the bend. (The idea, and the corner geometry, follow DriveHUD's "Route in world" by
// evaildev; this is written for this mod's route and markers.)
struct SweepArrow {
    V3 at;    // on the road, at the route's height there
    V3 tip;   // the way the arrow's tip points (horizontal)
    V3 face;  // the way its face points (horizontal, toward the driver coming up to the turn)
};
struct SweepCache {
    V3 at;         // where the turn is: the route is read anew (another id, other distances) as the car drives along it
    int dir;
    V3 in, out;    // the ways into and out of it: another route through the same junction is another turn
    bool sure;     // the road's edges were found (not when the roads there are not loaded yet: looked at again)
    ULONGLONG builtAt;
    std::vector<SweepArrow> arrows;  // empty: this turn gets no sweep (looked at, and failed)
};
std::vector<SweepCache> g_sweepCache;

V3 rot2(const V3& v, float rad) { float c = cosf(rad), s = sinf(rad); return V3(v.x * c - v.y * s, v.x * s + v.y * c, 0); }
float cross2(const V3& a, const V3& b) { return a.x * b.y - a.y * b.x; }

// An arrow at `progress` (0..1) along the row: its tip turns steadily, like the arrows developers place
// along a race corner, each turned a little more than the one before instead of all pointing the same way.
// It starts 35 degrees back from sideways, so the first arrows face the lane the car is in more squarely,
// and ends halfway from sideways toward the way out: along the road out itself on a right-angle turn, and
// slightly toward it on a shallower or sharper one. (The end is past the start for any turn over 20 degrees.)
void sweepOrient(const V3& dIn, float angleDeg, int dir, float progress, V3* tip, V3* face) {
    float start = 90.f - 35.f;
    float end = 45.f + fabsf(angleDeg) * 0.5f;
    float rot = (start + (end - start) * clampf(progress, 0.f, 1.f)) * kDeg;
    *tip = rot2(norm(flat(dIn)), dir * rot);
    *face = rot2(*tip, dir * 90.f * kDeg);
}

// The ways into and out of a turn, measured on the straights before and after it as turnAt does (at the turn itself
// the route is still going round), but not past the turns before and after it.
struct SweepWays {
    V3 in, out;    // the headings
    V3 pIn, pOut;  // a point of the route on each
    float angle;   // how much the route turns in between (degrees, positive left), followed the whole way round
};
bool sweepWays(const Route& r, float from, float to, float prevS, float nextS, SweepWays* w) {
    const float L = S.turnLook;
    float b1 = std::max(std::max(0.f, from - 2.f * L), prevS + 1.f), b0 = std::min(from, std::max(from - L, b1 + 5.f));
    float a1 = std::min(std::min(r.length, to + 2.f * L), nextS - 1.f), a0 = std::max(to, std::min(to + L, a1 - 5.f));
    if (b0 - b1 < 2.f || a1 - a0 < 2.f) return false;
    w->pIn = pointAt(r, b0);
    w->pOut = pointAt(r, a0);
    w->in = norm(flat(w->pIn - pointAt(r, b1)));
    w->out = norm(flat(pointAt(r, a1) - w->pOut));
    if (len(w->in) < 0.5f || len(w->out) < 0.5f) return false;
    float total = 0.f;
    V3 prev = w->in;
    for (float x = b0; x <= a0; x += 3.f) {
        V3 h = headingAt(r, x);
        if (len(h) < 0.5f) continue;
        total += signedTurn(prev, h);
        prev = h;
    }
    w->angle = (total + signedTurn(prev, w->out)) / kDeg;
    return true;
}

// A row's points are `step` metres apart along a line: at most this many, so a low Spacing still leaves markers
constexpr int kSweepCurveMax = 16, kSweepTail = 6, kSweepRowMax = 20, kSweepBendMax = 14;
struct SweepLinePt { V3 at; float len; };  // a point of a line, and the metres along it
V3 sweepLineAt(const std::vector<SweepLinePt>& line, float want) {
    size_t k = 1;
    while (k + 1 < line.size() && line[k].len < want) k++;
    const SweepLinePt &a = line[k - 1], &b = line[k];
    return lerp(a.at, b.at, b.len > a.len ? clampf((want - a.len) / (b.len - a.len), 0.f, 1.f) : 0.f);
}

// How far the road goes out from p in direction n: the last metre that is road, probing on the road as
// the game knows it. -1: no edge found within reach (a very wide road, or the game cannot tell there).
float roadWide(const V3& from, const V3& n, float z) {
    float last = -1.f;
    for (int k = 1; k <= 14; k++) {
        V3 q = from + n * (float)k;
        q.z = z;
        if (pointOnRoad(q)) last = (float)k;
        else if (last >= 0.f || k > 3) break;
    }
    return last >= 0.f && last < 14.f ? clampf(last + 0.5f, 3.5f, 12.f) : -1.f;
}
// ... looked at twice, away from the crossing itself: the narrower one is the road.
float edgeWide(const V3& p, const V3& along, const V3& n, float z) {
    float a = roadWide(p + along * 18.f, n, z), b = roadWide(p + along * 27.f, n, z);
    if (a < 0.f) return b;
    return b < 0.f ? a : std::min(a, b);
}

// The sweep at a street corner: from the outside edge of the incoming road, where the crossing road
// begins, in a curve across to its far edge, and on along that. The corner is where the two straight
// ways (before the turn and after it) meet, and the route must pass near it.
bool streetSweep(const Route& r, const Turn& t, const SweepWays& w, bool* sure, std::vector<SweepArrow>* out) {
    const V3 dIn = w.in, dOut = w.out;
    float cr = cross2(dIn, dOut);
    if (fabsf(cr) < 0.05f) return false;
    V3 a0 = w.pIn, rel = w.pOut - a0;
    float sAlong = cross2(rel, dOut) / cr;
    float uAlong = cross2(rel, dIn) / cr;
    if (sAlong < 0.f || sAlong > 60.f || uAlong < -60.f || uAlong > 0.f) return false;
    V3 p = a0 + dIn * sAlong;
    float nearD = 1e30f, nearZ = p.z;
    for (float s = std::max(0.f, t.s - 30.f); s <= std::min(r.length, t.s + 30.f); s += 1.f) {
        V3 q = pointAt(r, s);
        float d = dist2d(q, p);
        if (d < nearD) { nearD = d; nearZ = q.z; }
    }
    if (nearD > 9.f) return false;
    p.z = nearZ;
    float side = -90.f * t.dir * kDeg;  // the outside of the turn is opposite to the way it turns
    V3 nIn = rot2(dIn, side), nOut = rot2(dOut, side);
    float wIn = edgeWide(p, -dIn, nIn, p.z);
    *sure = wIn >= 0.f;
    if (wIn < 0.f) wIn = 6.f;
    float wFar = edgeWide(p, dOut, nOut, p.z);
    *sure = *sure && wFar >= 0.f;
    if (wFar < 0.f) wFar = 6.5f;
    float wNear = edgeWide(p, dOut, -nOut, p.z);
    *sure = *sure && wNear >= 0.f;
    if (wNear < 0.f) wNear = wFar;
    // the edge the car comes in along, the crossing road's far edge and its near one
    V3 pe = p + nIn * wIn, po = p + nOut * wFar, pn = p - nOut * wNear;
    pe.z = po.z = pn.z = p.z;
    float begin = clampf(cross2(pn - pe, dOut) / cr, -16.f, -4.f);
    float farAlong = clampf(cross2(po - pe, dOut) / cr, 0.f, 16.f);
    V3 s0p = pe + dIn * begin, c0 = pe + dIn * farAlong, t0 = po;
    // the sweep curve, with the metres along it
    std::vector<SweepLinePt> line;
    for (int i = 0; i <= 48; i++) {
        float u = (float)i / 48.f;
        V3 at = s0p * ((1.f - u) * (1.f - u)) + c0 * (2.f * u * (1.f - u)) + t0 * (u * u);
        at.z = p.z;
        float acc = line.empty() ? 0.f : line.back().len + dist2d(at, line.back().at);
        line.push_back({at, acc});
    }
    float whole = line.back().len;
    if (whole < 4.f) return false;
    int count = std::max(3, std::min(kSweepCurveMax, (int)lroundf(whole / S.sweepSpacing)));
    int tail = std::min(kSweepTail, kSweepRowMax - count);
    float step = whole / count;  // Spacing, or as near to it as fits the curve; the far edge goes on with the same
    // the row's whole length, curve and far edge together: the tips turn by progress along all of it
    float rowLen = whole + (tail - 1) * step;
    for (int i = 0; i < count + tail; i++) {
        float want = i * step;
        SweepArrow sw;
        sw.at = i < count ? sweepLineAt(line, want) : t0 + dOut * (want - whole);
        sw.at.z = p.z;
        sweepOrient(dIn, w.angle, t.dir, want / rowLen, &sw.tip, &sw.face);
        out->push_back(sw);
    }
    return true;
}

// The sweep at a bend that is no street corner: along the route's line, moved to the outside of the
// turn (a little at first, more where it has turned), the arrows turned as the turn gets done. Where the
// bend is longer than the row, the row sits at its middle.
bool bendSweep(const Route& r, const Turn& t, const SweepWays& w, std::vector<SweepArrow>* out) {
    std::vector<SweepLinePt> line;
    float angleRad = fabsf(w.angle) * kDeg, middle = -1.f;
    for (float s = std::max(0.f, t.s - 30.f); s <= std::min(r.length, t.s + 30.f); s += 1.f) {
        V3 h = headingAt(r, s);
        if (len(h) < 0.5f) continue;
        float done = angleRad > 1e-3f ? clampf(fabsf(signedTurn(w.in, h)) / angleRad, 0.f, 1.f) : 0.f;
        V3 at = pointAt(r, s) + rot2(norm(flat(h)), -t.dir * 90.f * kDeg) * (4.f + 2.5f * done);
        float acc = line.empty() ? 0.f : line.back().len + dist2d(at, line.back().at);
        line.push_back({at, acc});
        if (middle < 0.f && done >= 0.5f) middle = acc;
    }
    if (line.size() < 3 || line.back().len < 6.f) return false;
    float whole = line.back().len;
    if (middle < 0.f) middle = whole * 0.5f;
    float rowLen = std::min(whole, (kSweepBendMax - 1) * S.sweepSpacing);
    float begin = clampf(middle - rowLen * 0.5f, 0.f, whole - rowLen);
    int count = std::max(3, std::min(kSweepBendMax, (int)(rowLen / S.sweepSpacing + 0.01f) + 1));
    float step = rowLen / (count - 1);
    for (int i = 0; i < count; i++) {
        SweepArrow sw;
        sw.at = sweepLineAt(line, begin + i * step);
        sweepOrient(w.in, w.angle, t.dir, i * step / rowLen, &sw.tip, &sw.face);
        out->push_back(sw);
    }
    return true;
}

// The sweep's arrows at turn ts[i], spread so none heaps behind the one before it seen from 35 m before
// the turn (where the car reads the row). Cached per turn, by where it is: probing the road's edges is too
// many natives to repeat every frame, and the row stands still while the car drives toward it. Built again
// only while the turn is still ahead and the road's edges there were not found (once a second).
// A U-turn gets none: a row that leads round a corner would point down the wrong road.
bool buildSweep(const Route& r, const std::vector<Turn>& ts, size_t i, float s0, std::vector<SweepArrow>* out) {
    const Turn& t = ts[i];
    const float kFar = 1e9f, kPair = 2.f * S.turnLook;
    size_t p = i, n = i;  // the turns before and after it (not the same one given twice)
    while (p > 0 && t.s - ts[p].s < 3.f) p--;
    while (n + 1 < ts.size() && ts[n].s - t.s < 3.f) n++;
    bool hasPrev = t.s - ts[p].s >= 3.f, hasNext = ts[n].s - t.s >= 3.f;
    SweepWays w;
    bool ok = sweepWays(r, t.s, t.s, hasPrev ? ts[p].s : -kFar, hasNext ? ts[n].s : kFar, &w);
    V3 at = pointAt(r, t.s);
    float ahead = t.s - s0;
    bool close = ahead < kPair + 10.f;  // the way in is being driven (and the route behind may be gone): not measured again
    ULONGLONG now = GetTickCount64();
    for (size_t k = 0; k < g_sweepCache.size(); k++) {
        const SweepCache& c = g_sweepCache[k];
        if (c.dir != t.dir || dist2d(c.at, at) > 5.f || fabsf(c.at.z - at.z) > 4.f) continue;
        if (!close && ok && (dot(c.in, w.in) < 0.96f || dot(c.out, w.out) < 0.96f)) continue;
        if (!close && !c.sure && now - c.builtAt > 1000) { g_sweepCache.erase(g_sweepCache.begin() + k); break; }
        *out = c.arrows;
        return !out->empty();
    }
    std::vector<SweepArrow> pts;
    bool sure = true;
    ok = ok && !t.uturn && w.angle * t.dir >= 35.f && w.angle * t.dir <= 150.f;
    SweepWays both;  // with the turn before or after it, the same way and close: a U-turn in two
    if (ok && hasNext && ts[n].dir == t.dir && ts[n].s - t.s < kPair &&
        sweepWays(r, t.s, ts[n].s, hasPrev ? ts[p].s : -kFar, kFar, &both) && fabsf(both.angle) > 150.f) ok = false;
    if (ok && hasPrev && ts[p].dir == t.dir && t.s - ts[p].s < kPair &&
        sweepWays(r, ts[p].s, t.s, -kFar, hasNext ? ts[n].s : kFar, &both) && fabsf(both.angle) > 150.f) ok = false;
    if (ok && !streetSweep(r, t, w, &sure, &pts)) {
        pts.clear();
        sure = true;
        ok = bendSweep(r, t, w, &pts);
    }
    if (ok) {
        V3 eye = at - w.in * 35.f;
        std::vector<SweepArrow> kept;
        for (const SweepArrow& a : pts) {
            if (!kept.empty()) {
                V3 toPrev = flat(kept.back().at - eye), toThis = flat(a.at - eye);
                float dPrev = std::max(1.f, len(toPrev)), dThis = std::max(1.f, len(toThis));
                float sep = fabsf(signedTurn(norm(toPrev), norm(toThis)));
                float need = 0.55f * S.sweepMarkerScale / dThis;
                bool deeper = dThis >= dPrev * 1.3f || dPrev >= dThis * 1.3f;
                if (sep < need && !deeper) continue;  // one heap: it would read as one arrow behind the other
            }
            kept.push_back(a);
        }
        pts = kept;
        ok = pts.size() >= 3;
    }
    if (!ok) pts.clear();
    if (g_sweepCache.size() >= 16) g_sweepCache.erase(g_sweepCache.begin());
    g_sweepCache.push_back({at, t.dir, w.in, w.out, sure, now, pts});
    *out = pts;
    return ok;
}

bool poseSweep(Placement& p) {
    if (!markerModelReady()) return false;
    p.rot = orientationFor(p.tip, p.face, g_markerModel);
    return posePlacement(p);
}

// Whether a sweep arrow is to be seen from `eye`: from in front of its face, and not right beside the
// car. One that shows stays a little longer than it takes to come up, so nothing blinks at the edges.
bool sweepSeen(const Placement& p, const V3& eye, bool now) {
    V3 to = flat(eye - p.road);
    float d = len(to);
    if (d < 0.01f) return false;
    float front = dot(to * (1.f / d), norm(flat(p.face)));
    return front > (now ? 0.2f : 0.35f) && d > (now ? 8.f : 11.f);
}

// Keeps a row of arrows at the next sharp turn (and the one after it, when it follows so closely that
// both are one move), from MinDistance to MaxDistance (plus the speed lookahead) ahead of the car.
// Returns the turns that got a sweep (their floating signs then step aside).
constexpr size_t kSweepMarkers = 48;     // a second row only while all of the mod's markers stay within this many ...
constexpr size_t kSweepMarkersMax = 56;  // ... and no sweep arrow is ever made past this many (the engine has 64)
std::vector<Turn> updateSweeps(const Route& r, float s0, float speedExtra, const V3& eye) {
    std::vector<Turn> swept;
    struct Desired { SweepArrow a; float turnS; int dir; int idx; };
    std::vector<Desired> desired;
    if (S.sweep) {
        float lo = s0 + S.sweepMinDistance, hi = s0 + std::min(S.sweepMaxDistance + speedExtra, S.speedMaxDistance + 100.f);
        // looked for wider than lo..hi: a turn is measured up to the ones before and after it
        std::vector<Turn> ahead = turnsAhead(r, lo - 2.f * S.turnLook, hi + 2.f * S.turnLook, false);
        std::vector<int> pick;
        for (size_t i = 0; i < ahead.size() && pick.size() < 2; i++) {
            if (ahead[i].keep || ahead[i].s < lo || ahead[i].s > hi) continue;
            if (!pick.empty() && ahead[i].s - ahead[pick.back()].s >= 45.f) break;
            pick.push_back((int)i);
        }
        for (int ti : pick) {
            std::vector<SweepArrow> pts;
            if (!buildSweep(r, ahead, ti, s0, &pts)) continue;
            size_t first = desired.size();
            if (first) {
                // the second row: only with markers to spare (a few more once it is there, so it does not come and go)
                static ULONGLONG shownAt = 0;
                ULONGLONG now = GetTickCount64();
                size_t others = g_signs.size() + g_places.size();
                if (others + first + pts.size() > kSweepMarkers + (now - shownAt < 500 ? 6 : 0)) continue;
                shownAt = now;
            }
            swept.push_back(ahead[ti]);
            for (size_t j = 0; j < pts.size(); j++) {
                // the first row's end runs along the edge the second one starts on: one arrow there, not two
                bool taken = false;
                for (size_t k = 0; k < first; k++) taken = taken || dist2d(desired[k].a.at, pts[j].at) < S.sweepSpacing * 0.7f;
                if (!taken) desired.push_back({pts[j], ahead[ti].s, ahead[ti].dir, (int)j});
            }
        }
    }
    auto ground = [](Placement& p, const V3& at) {
        float gz;
        V3 gn(0, 0, 1);
        p.road = at;
        p.onGround = roadSurface(at, &gz, &gn);
        if (p.onGround) p.road.z = gz;
        p.up = gn.z < 0.7f ? V3(0, 0, 1) : norm(gn);
    };
    // the ground far ahead is not streamed in yet when a row comes up: looked for again until it is
    static ULONGLONG groundAgainAt = 0;
    ULONGLONG tick = GetTickCount64();
    bool groundAgain = tick - groundAgainAt >= 250;
    if (groundAgain) groundAgainAt = tick;
    // each arrow keeps the one it had: the nearest unused one of the same row and place in it
    std::vector<int> owner(desired.size(), -1);
    std::vector<char> used(g_sweeps.size(), 0);
    for (size_t k = 0; k < desired.size(); k++) {
        float best = 25.f;
        for (size_t i = 0; i < g_sweeps.size(); i++) {
            if (used[i] || g_sweeps[i].dir != desired[k].dir || g_sweeps[i].idx != desired[k].idx) continue;
            float d = dist2d(desired[k].a.at, g_sweeps[i].road);
            if (d < best) { best = d; owner[k] = (int)i; }
        }
        if (owner[k] >= 0) used[owner[k]] = 1;
    }
    for (size_t k = 0; k < desired.size(); k++) {
        if (owner[k] < 0) continue;
        Placement& p = g_sweeps[owner[k]];
        p.s = desired[k].turnS;
        p.turnS = desired[k].turnS;
        p.leaving = false;
        bool moved = dist2d(desired[k].a.at, p.road) > 2.f || len(desired[k].a.tip - p.tip) > 0.05f || len(desired[k].a.face - p.face) > 0.05f;
        bool found = false;
        if (!moved && !p.onGround && groundAgain) {
            ground(p, desired[k].a.at);
            found = p.onGround;
        }
        if (moved || found) {
            if (moved) ground(p, desired[k].a.at);
            p.tip = desired[k].a.tip;
            p.face = desired[k].a.face;
            if (poseSweep(p) && p.marker) p.marker = markerAt(p.marker, p.pos, p.rot, p.scale, p.thick, p.opacity * std::max(p.alpha, 0) / 8.f);
        } else if (!p.posed) {
            poseSweep(p);
        }
    }
    for (int i = (int)g_sweeps.size() - 1; i >= 0; i--) {
        if (used[i] || g_sweeps[i].leaving) continue;
        Placement& p = g_sweeps[i];
        if (!p.marker || !S.fade) { releasePlace(p); g_sweeps.erase(g_sweeps.begin() + i); }
        else p.leaving = true;
    }
    for (size_t k = 0; k < desired.size(); k++) {
        if (owner[k] >= 0) continue;
        Placement p;
        p.s = desired[k].turnS;
        p.turnS = desired[k].turnS;
        p.dir = desired[k].dir;
        p.idx = desired[k].idx;
        p.tip = desired[k].a.tip;
        p.face = desired[k].a.face;
        p.scale = S.sweepMarkerScale;
        p.opacity = S.sweepMarkerOpacity;
        p.thick = 1.f;
        ground(p, desired[k].a.at);
        poseSweep(p);
        g_sweeps.push_back(p);
    }
    for (auto& p : g_sweeps) {
        if (p.leaving) continue;
        p.seen = sweepSeen(p, eye, p.seen);
        if (!p.seen && p.marker) releasePlace(p);  // hidden for now; it comes back when seen again
    }
    showPlacements(g_sweeps, kSweepMarkersMax);
    return swept;
}

// =========================================================================================== frame

Route g_route;
float g_speedExtra = 0.f;
float g_speedSmooth = 0.f;  // the car's speed, smoothed (m/s)
std::atomic<bool> g_toggle{false}, g_debugToggle{false};  // set by onKey (another thread)
std::string g_status;
float g_s0 = 0.f;

// ------------------------------------------------------------------ the minimap's own GPS route
// Read straight from the GPS manager (build 1.0.2.1, from _GET_POINT_OF_ROUTE_IN_GPS_SLOT's code): the pointer at
// image + 0x7BC7E88, its slot array at +0x30, 0x2FB90 bytes a slot; in a slot the point count (dword) at +0x10 and
// the points (16 bytes: x, y, z, w) from +0xA0 on, the route's length (float) at +0x2FA78. The waypoint's route is
// the slot whose route ends nearest the waypoint.
constexpr uint64_t kGpsMgrRva = 0x7BC7E88, kGpsSlotSize = 0x2FB90;
constexpr int kGpsSlots = 8, kGpsMaxPoints = (int)((0x2F990 - 0x90) / 16);
uint64_t g_gpsSig = 0;          // what the route in g_route was made from (count, ends), to rebuild only on change
int g_gpsSlot = -1;
ULONGLONG g_gpsReadAt = 0;
bool g_gpsMissLogged = false;

// The slot array, looked up again once a second (reads go without page checks: VirtualQuery is slow under the
// runner, and these are the game's own structures).
uint64_t g_gpsSlots = 0;
ULONGLONG g_gpsSlotsAt = 0, g_gpsScanAt = 0;  // ... and when all slots were last looked through
uint64_t gpsSlotAddr(int i, ULONGLONG now) {
    if (!g_gpsSlots || now - g_gpsSlotsAt > 1000) {
        g_gpsSlotsAt = now;
        uint64_t base = gameImageBase(), mgr = 0, slots = 0;
        bool ok = base && readGameMemoryFast(base + kGpsMgrRva, &mgr, 8) && mgr && readGameMemoryFast(mgr + 0x30, &slots, 8);
        g_gpsSlots = ok ? slots : 0;
    }
    return g_gpsSlots ? g_gpsSlots + uint64_t(i) * kGpsSlotSize : 0;
}

// Slot i's route: how far its nearer end is from ref, and its point count. False: no route there.
bool gpsSlotFit(int i, const V3& ref, ULONGLONG now, float* end, uint32_t* count) {
    uint64_t sl = gpsSlotAddr(i, now);
    uint32_t n = 0;
    float a[4], b[4];
    if (!sl || !readGameMemoryFast(sl + 0x10, &n, 4) || n < 2 || n > (uint32_t)kGpsMaxPoints ||
        !readGameMemoryFast(sl + 0xA0, a, 16) || !readGameMemoryFast(sl + 0xA0 + uint64_t(n - 1) * 16, b, 16))
        return false;
    *end = std::min(dist2d(V3(a[0], a[1], a[2]), ref), dist2d(V3(b[0], b[1], b[2]), ref));
    *count = n;
    return true;
}

// The minimap's route into g_route. With a map waypoint: the slot whose route ends nearest it. Without one (a
// mission's GPS route, say): the slot whose route starts nearest the car; its far end is the destination.
// False: there is none (or it isn't readable): use the planner / road walker.

// Reads the minimap route's instructions (g_gpsInstr) from slot `sl`, whose `count` route points are in `raw`.

void readGpsInstructions(uint64_t sl, const std::vector<float>& raw, uint32_t count) {
    g_gpsInstr.clear();
    g_gpsInstrOk = false;
    uint32_t live = 0, cap = 0;
    uint64_t p = 0;
    if (!readGameMemoryFast(sl + 0x80, &cap, 4) || !readGameMemoryFast(sl + 0x84, &live, 4) ||
        !readGameMemoryFast(sl + 0x88, &p, 8) || !p || cap > 64 || live > cap)
        return;
    uint32_t d[64 * 4];
    if (live && !readGameMemoryFast(p, d, live * 16)) return;
    for (uint32_t i = 0; i < live; i++) {
        uint32_t idx = d[i * 4], type = d[i * 4 + 1], code = d[i * 4 + 2], side = d[i * 4 + 3];
        if (type != 2 || idx >= count) continue;
        g_gpsInstr.push_back({V3(raw[idx * 4], raw[idx * 4 + 1], raw[idx * 4 + 2]), (int)code, (int)side});
    }
    g_gpsInstrOk = true;
}
bool updateGpsRoute(const V3& car, const V3& wp, bool hasWp, ULONGLONG now) {
    if (g_route.fromGps && g_route.pts.size() >= 2 && now - g_gpsReadAt < 250) return true;
    g_gpsReadAt = now;
    // the route's end must be this near the waypoint (it ends on the road nearest it); its start this near the car
    const V3& ref = hasWp ? wp : car;
    const float limit = hasWp ? 250.f : 150.f;
    int best = -1;
    float bestEnd = limit, e;
    uint32_t bestCount = 0, n;
    std::string slotsLog;
    // the slot in use while it still fits; all of them when it doesn't, and every 2 s (another may fit better)
    if (g_gpsSlot >= 0 && now - g_gpsScanAt < 2000 && gpsSlotFit(g_gpsSlot, ref, now, &e, &n) && e < limit) {
        best = g_gpsSlot;
        bestEnd = e;
        bestCount = n;
    } else {
        g_gpsScanAt = now;
        for (int i = 0; i < kGpsSlots; i++) {
            if (!gpsSlotFit(i, ref, now, &e, &n)) {
                if (S.debug) slotsLog += " -";
                continue;
            }
            if (S.debug) { char t[48]; snprintf(t, sizeof t, " %u pts (end %.0f m)", n, e); slotsLog += t; }
            if (e < bestEnd) { bestEnd = e; best = i; bestCount = n; }
        }
    }
    // a waypoint off the roads: the GPS route ends on the road it can reach, which may be further away. Then the
    // route that starts at the car and ends nearest the waypoint
    if (best < 0 && hasWp) {
        float bestFar = 1e9f, farEnd;
        uint32_t m;
        for (int i = 0; i < kGpsSlots; i++)
            if (gpsSlotFit(i, car, now, &e, &n) && e < 150.f && gpsSlotFit(i, wp, now, &farEnd, &m) && farEnd < bestFar) {
                bestFar = farEnd;
                best = i;
                bestCount = n;
            }
        if (best >= 0 && S.debug && best != g_gpsSlot) logf("no GPS route ends near the waypoint: slot %d starts at the car and ends %.0f m from it", best, bestFar);
    }
    if (best < 0) {
        if (!g_gpsMissLogged && hasWp) { g_gpsMissLogged = true; logf("no minimap route to this waypoint in the GPS slots:%s", slotsLog.c_str()); }
        return false;
    }
    uint64_t sl = gpsSlotAddr(best, now);
    std::vector<float> raw(size_t(bestCount) * 4);
    if (!readGameMemoryFast(sl + 0xA0, raw.data(), raw.size() * sizeof(float))) return false;
    uint64_t sig = bestCount;
    for (int k : {0, 1, (int)bestCount * 4 - 4, (int)bestCount * 4 - 3, (int)bestCount * 2}) {
        uint32_t u;
        memcpy(&u, &raw[k], 4);
        sig = sig * 1000003ull ^ u;
    }
    readGpsInstructions(sl, raw, bestCount);
    if (g_route.fromGps && sig == g_gpsSig && best == g_gpsSlot && g_route.pts.size() >= 2) return true;
    Route r;
    r.dest = wp;
    r.pts.reserve(bestCount + 1);
    for (uint32_t k = 0; k < bestCount; k++) {
        V3 q(raw[k * 4], raw[k * 4 + 1], raw[k * 4 + 2]);
        if (!r.pts.empty() && dist2d(r.pts.back(), q) < 0.05f) continue;
        r.pts.push_back(q);
    }
    if (r.pts.size() < 2) return false;
    // from the car to the destination
    bool backwards = hasWp ? dist2d(r.pts.front(), car) > dist2d(r.pts.back(), car) && dist2d(r.pts.back(), wp) > dist2d(r.pts.front(), wp)
                           : dist2d(r.pts.front(), car) > dist2d(r.pts.back(), car);
    if (backwards)
        std::reverse(r.pts.begin(), r.pts.end());
    r.cum.assign(r.pts.size(), 0.f);
    for (size_t k = 1; k < r.pts.size(); k++) r.cum[k] = r.cum[k - 1] + dist2d(r.pts[k - 1], r.pts[k]);
    r.length = r.cum.back();
    if (!hasWp) r.dest = r.pts.back();
    r.toWaypoint = hasWp;
    r.endsAtDest = true;
    r.fromGps = true;
    r.id = ++g_routeId;
    // logged when new: another slot, another end, or longer than the last one less what was driven (a reroute)
    bool first = !g_route.fromGps || best != g_gpsSlot || dist2d(g_route.pts.back(), r.pts.back()) > 1.f ||
                 r.length > g_route.length + 5.f;
    g_route = r;
    g_gpsSig = sig;
    g_gpsSlot = best;
    g_gpsMissLogged = false;
    if (first)
        logf("minimap route (GPS slot %d%s): %d points, %.0f m, from (%.0f %.0f) to (%.0f %.0f); slots:%s", best,
             hasWp ? "" : ", no map waypoint", (int)r.pts.size(), r.length, r.pts.front().x, r.pts.front().y, r.pts.back().x, r.pts.back().y, slotsLog.c_str());
    return true;
}

// where update()'s time goes, for the debug log: route, keeping arrows, new arrows, markers, the rest
double g_sectionMs[5];
LARGE_INTEGER g_lapAt;
void lapStart() { QueryPerformanceCounter(&g_lapAt); }
void lap(int section) {
    LARGE_INTEGER t, fq;
    QueryPerformanceCounter(&t);
    QueryPerformanceFrequency(&fq);
    g_sectionMs[section] += (t.QuadPart - g_lapAt.QuadPart) * 1000.0 / fq.QuadPart;
    g_lapAt = t;
}

// Not a boat, jet ski, helicopter, plane or train (VEHICLE::IS_THIS_MODEL_A_*, 64-bit model keys). Asked once per
// vehicle model.
bool isRoadVehicle(const Vehicle& v) {
    static uint64_t lastModel = 0;
    static bool lastRoad = true;
    uint64_t m = entityModel(v);
    if (m == lastModel) return lastRoad;
    const uint64_t notRoad[] = {0xA48BC4EA86630383ull /* BOAT */, 0xB9874E62FB539C94ull /* JETSKI */,
                                0x6241EB3F464A92E9ull /* HELI */, 0x535078529427C5E3ull /* PLANE */,
                                0x3E120E8B03F73707ull /* TRAIN */};
    bool road = true;
    for (uint64_t n : notRoad) road = road && !vh::invoke<bool>(n, m);
    lastModel = m;
    lastRoad = road;
    return road;
}

bool shouldShow(Vehicle* veh, std::string* why) {
    if (!S.enabled) { *why = "off (toggle key)"; return false; }
    Ped me = PLAYER::PLAYER_PED_ID();
    if (!me.valid() || ENTITY::IS_ENTITY_DEAD(me)) { *why = "no player"; return false; }
    Vehicle v = PED::GET_VEHICLE_PED_IS_USING(me, FALSE);
    if (!v.valid()) { *why = "not in a vehicle"; return false; }
    if (S.roadOnly && !isRoadVehicle(v)) { *why = "not a road vehicle"; return false; }
    if (CAM::IS_SCREEN_FADED_OUT()) { *why = "screen faded"; return false; }
    *veh = v;
    return true;
}

void update() {
    Vehicle veh;
    std::string why;
    if (!shouldShow(&veh, &why)) {
        hideAll();
        g_route = Route();
        g_status = why;
        return;
    }
    lapStart();
    ULONGLONG now = GetTickCount64();
    V3 car = fromVec(ENTITY::GET_ENTITY_COORDS(veh, FALSE));
    // the map waypoint; without one, the minimap's GPS route if there is one (a mission's destination, say)
    bool hasWp = HUD::IS_WAYPOINT_ACTIVE();
    V3 wp = hasWp ? fromVec(MAP::_GET_WAYPOINT_COORDS()) : V3();
    // only ever the minimap's route: the arrows show what the game shows, or nothing
    if (!updateGpsRoute(car, wp, hasWp, now)) {
        hideAll();
        g_route = Route();
        g_status = hasWp ? "no minimap route to the waypoint" : "no waypoint or GPS route";
        return;
    }
    if (!hasWp) wp = g_route.dest;

    if (dist2d(car, wp) < S.arriveDistance) { hideAll(); g_status = "arrived"; return; }

    if (!markerModelReady()) { g_status = "loading the marker model"; return; }

    const Route& r = g_route;
    lap(0);

    // the car: near where it was along this route last frame (a full search on a new route, or when that misses)
    float s0 = 0.f, off = 1e30f;
    static int s0Route = -1;
    if (r.id == s0Route) project(r, car, &s0, &off, g_s0 - 150.f, g_s0 + 400.f);
    if (r.id != s0Route || off > 20.f) project(r, car, &s0, &off);
    // going back along the route (reversing): its distance along this route went down since last frame
    static ULONGLONG backAt = 0;
    if (r.id == s0Route && s0 < g_s0 - 0.05f) backAt = now;
    bool goingBack = backAt && now - backAt < 3000;
    s0Route = r.id;
    g_s0 = s0;
    if (off > 20.f) { g_status = "off the route"; hideAll(); return; }

    float dt = clampf(MISC::GET_FRAME_TIME(), 0.f, 0.2f);
    float speed = ENTITY::GET_ENTITY_SPEED(veh);
    g_speedExtra += (std::max(0.f, speed) * S.speedLookahead - g_speedExtra) * (1.f - expf(-dt * 1.5f));
    g_speedSmooth += (std::max(0.f, speed) - g_speedSmooth) * (1.f - expf(-dt * 1.5f));
    g_spacing = std::max(S.spacing, g_speedSmooth * S.spacingSeconds);
    float maxDist = std::max(S.maxDistance, std::min(S.maxDistance + g_speedExtra, S.speedMaxDistance));
    int nominal = S.maxCount + (int)ceilf((maxDist - S.maxDistance) / g_spacing);
    int maxCount = std::min(30, (int)ceilf(nominal * 1.6f));
    float end = std::min(s0 + maxDist, r.endsAtDest ? r.length - 3.f : r.length - 1.f);

    // the markers' colour follows the route's: your waypoint's, or the mission's
    uint32_t colour = r.toWaypoint ? g_waypointColor : g_missionColor;
    if (colour != g_markerColor) {
        g_markerColor = colour;
        for (auto* v : {&g_places, &g_signs, &g_sweeps})
            for (auto& p : *v) if (p.marker) p.marker = markerAt(p.marker, p.pos, p.rot, p.scale, p.thick, p.opacity * p.alpha / 8.f);
    }

    // keep every arrow still on the route and in range (an arrow keeps its world position); one that is not
    // fades out, then goes
    for (int i = (int)g_places.size() - 1; i >= 0; i--) {
        Placement& p = g_places[i];
        float ps, pd;
        project(r, p.road, &ps, &pd, s0 - 100.f, end + g_spacing + 100.f);  // arrows are only kept in this stretch
        p.s = ps;
        if (p.leaving) continue;
        if (pd > 2.f || ps < s0 + S.keepDistance || ps > end + g_spacing) {
            if (!p.marker || !S.fade || pd > 2.f) { releasePlace(p); g_places.erase(g_places.begin() + i); }
            else p.leaving = true;
            continue;
        }
    }
    std::sort(g_places.begin(), g_places.end(), [](const Placement& a, const Placement& b) { return a.s < b.s; });
    int kept = 0;
    const Placement* last = nullptr;   // the furthest kept arrow
    const Placement* first = nullptr;  // ... and the nearest
    for (auto& p : g_places) {
        if (p.leaving) continue;
        if (kept >= maxCount) { p.leaving = true; continue; }
        kept++;
        if (!first) first = &p;
        last = &p;
    }
    // (copied: adding arrows below can move g_places)
    bool haveFirst = first != nullptr;
    float firstS = first ? first->s : 0.f, firstZ = first ? first->road.z : 0.f;

    lap(1);
    // new arrows continue one step after the last
    float refS, refZ;
    if (last) { refS = last->s; refZ = last->road.z; }
    else {
        refS = s0 + S.minDistance;
        float gz; V3 n;
        refZ = groundAt(car.x, car.y, car.z + 1.f, &gz, &n) && fabsf(gz - car.z) < 3.f ? gz : car.z - 0.7f;
    }
    float next = !last ? s0 + S.minDistance + 1.f : refS + arrowStep(r, refS);
    // the car went back along the route (reversing, or in the last 3 s): arrows again between it and the nearest one, a
    // step at a time back from that one. Only then: driving on, a step measured back from the nearest arrow in a bend can
    // come out shorter than the one it was placed with, and an arrow would appear just ahead of the one being dropped.
    // Past MaxCount here, the furthest are dropped next frame (the nearest are kept).
    if (haveFirst && goingBack) {
        float lo = s0 + S.minDistance + 1.f, bS = firstS, bZ = firstZ;
        float prev = bS - arrowStep(r, std::max(0.f, bS - g_spacing));
        while (prev >= lo && kept < 30) {
            Placement p;
            bool grounded;
            if (!place(r, prev, bZ + pointAt(r, prev).z - pointAt(r, bS).z, &p, &grounded)) break;
            g_places.push_back(p);
            kept++;
            bS = prev;
            bZ = p.road.z;
            prev -= arrowStep(r, std::max(0.f, prev - g_spacing));
        }
    }
    while (next <= end && kept < maxCount) {
        float expectedZ = refZ + pointAt(r, next).z - pointAt(r, refS).z;
        Placement p;
        bool grounded;
        if (!place(r, next, expectedZ, &p, &grounded)) break;
        if (!grounded && dist2d(p.road, car) > 40.f) break;  // collision not streamed in there yet
        g_places.push_back(p);
        kept++;
        refS = next;
        refZ = p.road.z;
        next += arrowStep(r, next);
    }

    lap(2);
    // the sweep first (it replaces the floating sign where it covers a turn), then the turn signs (there are few, and
    // they matter most), then markers for the road arrows
    std::vector<Turn> swept = updateSweeps(r, s0, g_speedExtra, car + V3(0, 0, 1.3f));
    updateSigns(r, s0, g_speedExtra, swept);
    for (auto& p : g_places) if (!p.posed && !p.leaving) posePlacement(p);
    showPlacements(g_places);

    lap(3);
    fadePlacements(g_places, dt);
    fadePlacements(g_signs, dt);
    fadePlacements(g_sweeps, dt);

    // glow on the nearest few
    if (S.glow) {
        int lights = 0;
        for (auto& p : g_places) {
            if (lights >= S.glowMaxLights) break;
            if (!p.marker) continue;
            float dim = p.fade;
            if (dim < 0.02f) continue;
            lights++;
            V3 l = p.road + p.up * (S.height + S.glowOffset + 0.3f);
            GRAPHICS::DRAW_LIGHT_WITH_RANGE(toVec(l), S.glowR, S.glowG, S.glowB, S.glowRange, S.glowIntensity * dim);  // range, then intensity
        }
    }
    lap(4);
    char signs[80] = "";
    if (S.turnSigns) snprintf(signs, sizeof signs, ", %d turn signs", (int)g_signs.size());
    if (S.sweep) { char sw[32]; snprintf(sw, sizeof sw, ", %d sweep arrows", (int)g_sweeps.size()); strncat(signs, sw, sizeof signs - strlen(signs) - 1); }
    char marks[24] = "";
    if (!g_liveMarkers.empty()) snprintf(marks, sizeof marks, ", %d markers", (int)g_liveMarkers.size());
    strncat(signs, marks, sizeof signs - strlen(signs) - 1);
    char st[240];
    snprintf(st, sizeof(st), "minimap route (GPS slot %d): %.0f m, at %.0f m (%.1f m off), %d arrows every %.0f m%s", g_gpsSlot,
                 r.length, s0, off, (int)g_places.size(), g_spacing, signs);
    g_status = st;
}

// A key went down (VISE calls this on the game window's thread: only flags are set here).
void onKey(DWORD key) {
    if (S.toggleKey && (int)key == S.toggleKey) g_toggle = true;
    if (S.debugKey && (int)key == S.debugKey) g_debugToggle = true;
}

FILETIME iniTime() {
    WIN32_FILE_ATTRIBUTE_DATA a;
    if (!GetFileAttributesExA(iniPath().c_str(), GetFileExInfoStandard, &a)) return FILETIME{};
    return a.ftLastWriteTime;
}

// GpsArrows.ini was saved: remove every marker and read the settings again (the arrows come back next frame).
void reloadSettings() {
    hideAll();
    g_sweepCache.clear();
    g_route = Route();
    loadSettings();
    logf("GpsArrows.ini changed: settings read again");
}

// =========================================================================================== the VISE menu page

// Set one key in GpsArrows.ini, keeping the rest of the file as it is: the comment after the value stays (and lined up),
// a key that is missing goes at the end of its section, a missing section at the end of the file.
bool iniWrite(const char* sec, const char* key, const std::string& val) {
    std::string path = iniPath(), text;
    if (FILE* f = fopen(path.c_str(), "rb")) {
        char b[4096];
        size_t n;
        while ((n = fread(b, 1, sizeof b, f)) > 0) text.append(b, n);
        fclose(f);
    }
    const char* nl = text.find("\r\n") != std::string::npos || text.empty() ? "\r\n" : "\n";
    size_t pos = 0, insertAt = std::string::npos;
    bool inSec = false, done = false;
    while (pos < text.size() && !done) {
        size_t end = text.find('\n', pos);
        size_t next = end == std::string::npos ? text.size() : end + 1;
        size_t lineEnd = end == std::string::npos ? text.size() : end;
        if (lineEnd > pos && text[lineEnd - 1] == '\r') lineEnd--;
        std::string line = text.substr(pos, lineEnd - pos);
        size_t a = line.find_first_not_of(" \t");
        if (a != std::string::npos && line[a] == '[') {
            size_t b = line.find(']', a);
            std::string name = line.substr(a + 1, b == std::string::npos ? std::string::npos : b - a - 1);
            inSec = _stricmp(name.c_str(), sec) == 0;
            if (inSec) insertAt = next;
        } else if (inSec && a != std::string::npos) {
            size_t eq = line.find('=');
            if (line[a] != ';' && eq != std::string::npos) {
                std::string k = line.substr(a, eq - a);
                while (!k.empty() && (k.back() == ' ' || k.back() == '\t')) k.pop_back();
                if (_stricmp(k.c_str(), key) == 0) {
                    size_t c = line.find(';', eq);
                    std::string v = val;
                    if (c != std::string::npos) {
                        if (v.size() + 1 < c - eq - 1) v.append(c - eq - 1 - v.size(), ' ');
                        else v += ' ';
                        v += line.substr(c);
                    }
                    text.replace(pos, lineEnd - pos, line.substr(0, eq + 1) + v);
                    done = true;
                    break;
                }
            }
            insertAt = next;
        }
        pos = next;
    }
    if (!done) {
        std::string add = std::string(key) + "=" + val + nl;
        if (insertAt == std::string::npos) {
            if (!text.empty() && text.back() != '\n') text += nl;
            text += std::string(nl) + "[" + sec + "]" + nl + add;
        } else {
            if (insertAt == text.size() && !text.empty() && text.back() != '\n') add = nl + add;
            text.insert(insertAt, add);
        }
    }
    std::string tmp = path + ".tmp";
    FILE* f = fopen(tmp.c_str(), "wb");
    if (!f) return false;
    bool ok = fwrite(text.data(), 1, text.size(), f) == text.size();
    ok = fclose(f) == 0 && ok;
    if (!ok || !MoveFileExA(tmp.c_str(), path.c_str(), MOVEFILE_REPLACE_EXISTING)) {
        DeleteFileA(tmp.c_str());
        logf("could not save [%s] %s to %s", sec, key, path.c_str());
        return false;
    }
    return true;
}

// vise-menu (VISE's in-game menu) shows these rows under Extensions & Custom Menus > GPS Heads-Up Display. A change is saved to
// GpsArrows.ini (that key only) and the settings are read again, as when the file is saved by hand. vise-menu calls
// back on one of its own ticks: the callbacks only note the value, and the script loop saves it a moment after the
// last change (holding a slider's arrow key gives one save, not one per step).
enum class RowKind { Header, Toggle, Int, Float, List };
struct MenuOption { const char* label; const char* value; };

struct MenuRow {
    RowKind kind;
    const char* sec;
    const char* key;
    const char* label;
    const char* desc;
    float def, lo, hi, step;  // a list's def is an option index
    const MenuOption* opts;
    int nopts;
    bool live;  // applied at once, without reading the settings again (Enabled, Debug, CheckForUpdates)
    vise_menu_ext_handle_t h{0};
    std::atomic<float> value{0.f};
    std::atomic<bool> pending{false};
    std::string custom;  // a list value in the .ini that is none of opts: offered as one more option
};

const MenuOption kColors[] = {{"Waypoint colour", "COLOR_PERSONAL"}, {"Pink", "COLOR_PINK"}, {"Red", "COLOR_RED"},
                              {"Blue", "COLOR_BLUE"}, {"Orange", "COLOR_ORANGE"}};
constexpr int kNColors = sizeof kColors / sizeof kColors[0];

MenuRow g_rows[] = {
    {RowKind::Header, nullptr, nullptr, "General", nullptr, 0, 0, 0, 0, nullptr, 0, false},
    {RowKind::Toggle, "General", "Enabled", "Show the arrows", "The arrows on the road along your GPS route, and the turn signs. F7 switches them until the game restarts.", 1, 0, 1, 1, nullptr, 0, true},
    {RowKind::Toggle, "General", "RoadVehiclesOnly", "Only in road vehicles", "Hide the arrows outside cars, bikes and trucks.", 1, 0, 1, 1, nullptr, 0, false},
    {RowKind::Toggle, "General", "Debug", "Debug line", "Route info at the bottom of the screen and in vise.log.", 0, 0, 1, 1, nullptr, 0, true},
    {RowKind::Toggle, "General", "CheckForUpdates", "Check for updates", "Once a day, ask GitHub whether a newer version is out, and say so here and on screen. Nothing else is sent.", 1, 0, 1, 1, nullptr, 0, true},

    {RowKind::Header, nullptr, nullptr, "Arrows on the road", nullptr, 0, 0, 0, 0, nullptr, 0, false},
    {RowKind::Float, "Arrows", "MarkerScale", "Size", "Chevron size (1: the race chevron's own size).", 1.5f, 0.5f, 5.f, 0.1f, nullptr, 0, false},
    {RowKind::Float, "Arrows", "MarkerOpacity", "Opacity", "How opaque the chevrons are.", 1.f, 0.1f, 1.f, 0.05f, nullptr, 0, false},
    {RowKind::Float, "Arrows", "MarkerThickness", "Thickness", "A share of the chevron's own thickness. Lower: flatter on the road.", 0.2f, 0.05f, 1.f, 0.05f, nullptr, 0, false},
    {RowKind::Int, "Arrows", "MarkerTilt", "Tilt (degrees)", "The chevrons lean back toward you, tip up, by this much.", 0, 0, 80, 5, nullptr, 0, false},
    {RowKind::List, "Arrows", "WaypointColor", "Colour to waypoint", "Their colour on the way to your map waypoint.", 0, 0, 0, 0, kColors, kNColors, false},
    {RowKind::List, "Arrows", "MissionColor", "Colour on missions", "Their colour on the game's own routes, such as missions.", 1, 0, 0, 0, kColors, kNColors, false},
    {RowKind::Int, "Arrows", "Spacing", "Spacing (m)", "Metres between arrows when slow.", 18, 4, 60, 1, nullptr, 0, false},
    {RowKind::Float, "Arrows", "SpacingSeconds", "Spacing at speed (s)", "At speed, this many seconds of driving between arrows (0: always the spacing above).", 0.8f, 0.f, 3.f, 0.1f, nullptr, 0, false},
    {RowKind::Int, "Arrows", "MinDistance", "Nearest (m)", "No arrows closer to the car than this.", 15, 0, 60, 1, nullptr, 0, false},
    {RowKind::Int, "Arrows", "MaxDistance", "Farthest (m)", "No arrows further than this when slow (more at speed).", 65, 20, 200, 5, nullptr, 0, false},
    {RowKind::Int, "Arrows", "MaxCount", "Most arrows", "At most this many arrows at once.", 10, 1, 30, 1, nullptr, 0, false},
    {RowKind::Toggle, "Arrows", "Fade", "Fade in and out", "Arrows and signs fade instead of popping in and out.", 1, 0, 1, 1, nullptr, 0, false},
    {RowKind::Int, "Arrows", "FadeTimeMs", "Fade time (ms)", "How long a fade takes.", 400, 50, 2000, 50, nullptr, 0, false},

    {RowKind::Header, nullptr, nullptr, "Turn signs", nullptr, 0, 0, 0, 0, nullptr, 0, false},
    {RowKind::Toggle, "TurnSigns", "Enabled", "Turn signs", "An arrow floating high above each turn, pointing left or right.", 1, 0, 1, 1, nullptr, 0, false},
    {RowKind::Toggle, "TurnSigns", "Keep", "Keep left / right signs", "A sign where the directions say keep left or right, too.", 1, 0, 1, 1, nullptr, 0, false},
    {RowKind::Int, "TurnSigns", "KeepAngle", "Keep sign angle", "Keep left / right signs point this many degrees down from sideways, toward the lane.", 30, 0, 80, 5, nullptr, 0, false},
    {RowKind::Float, "TurnSigns", "MarkerScale", "Size", "Turn sign size.", 3.f, 0.5f, 10.f, 0.5f, nullptr, 0, false},
    {RowKind::Float, "TurnSigns", "Height", "Height (m)", "How high above the road the sign floats.", 5.f, 0.5f, 30.f, 0.5f, nullptr, 0, false},
    {RowKind::Int, "TurnSigns", "MaxDistance", "Shown from (m)", "A sign shows up when its turn is this close.", 130, 20, 400, 10, nullptr, 0, false},

    {RowKind::Header, nullptr, nullptr, "Turn sweep", nullptr, 0, 0, 0, 0, nullptr, 0, false},
    {RowKind::Toggle, "TurnSweep", "Enabled", "Turn sweep", "A row of upright arrows sweeping round each sharp turn, from the edge of the road you come in on across to the far edge. Where a turn gets a sweep, the floating turn sign is not shown. Off by default.", 0, 0, 1, 1, nullptr, 0, false},
    {RowKind::Float, "TurnSweep", "MarkerScale", "Size", "Sweep arrow size.", 2.2f, 0.5f, 5.f, 0.1f, nullptr, 0, false},
    {RowKind::Float, "TurnSweep", "MarkerOpacity", "Opacity", "How opaque the sweep arrows are.", 1.f, 0.1f, 1.f, 0.05f, nullptr, 0, false},
    {RowKind::Float, "TurnSweep", "Spacing", "Spacing (m)", "Metres between the sweep's arrows.", 2.8f, 1.5f, 6.f, 0.2f, nullptr, 0, false},
    {RowKind::Int, "TurnSweep", "MaxDistance", "Shown from (m)", "A sweep shows up when its turn is this close.", 160, 20, 400, 10, nullptr, 0, false},
};

const char kMenuPage[] = "gpsarrows";
const vise_menu_ext_v1* g_menu = nullptr;
vise_menu_ext_handle_t g_menuPage = 0;
std::atomic<ULONGLONG> g_menuChangedAt{0};
std::atomic<bool> g_menuReset{false};
vise_menu_ext_handle_t g_menuVersion = 0;  // the page's first row: this version, and a newer one if there is one
std::string g_updateNewer;                 // the newer release's tag, once the update check found one

bool menuHasInfoRows(const vise_menu_ext_v1* e) {
    return e->size >= offsetof(vise_menu_ext_v1, set_description) + sizeof(e->set_description);
}

void menuShowVersion() {
    if (!g_menu || !g_menuVersion) return;
    std::string text = GPSARROWS_VERSION;
    if (!g_updateNewer.empty()) {
        text += ", update available: " + g_updateNewer;
        g_menu->set_description(g_menuVersion, "Download it from github.com/garuspl/gta6-gps-hud/releases");
    }
    g_menu->set_info_text(g_menuVersion, text.c_str());
}

const vise_menu_ext_v1* menuExt() {
    HMODULE m = GetModuleHandleW(L"vise-menu.asi");
    if (!m) return nullptr;
    auto get = reinterpret_cast<vise_menu_get_ext_v1_fn>(GetProcAddress(m, "vise_menu_get_ext_v1"));
    const vise_menu_ext_v1* e = get ? get() : nullptr;
    // number, list and header rows came with menu extension ABI 1.2
    if (!e || e->abi_major != VISE_MENU_EXT_ABI_MAJOR ||
        e->size < offsetof(vise_menu_ext_v1, set_list_index) + sizeof(e->set_list_index))
        return nullptr;
    return e;
}

void menuNote(void* user, float v) {
    auto* r = static_cast<MenuRow*>(user);
    r->value = v;
    r->pending = true;
    g_menuChangedAt = GetTickCount64();
}
void VISE_CALL onMenuToggle(void* u, int32_t v) { menuNote(u, v ? 1.f : 0.f); }
void VISE_CALL onMenuInt(void* u, int32_t v) { menuNote(u, (float)v); }
void VISE_CALL onMenuFloat(void* u, float v) { menuNote(u, v); }
void VISE_CALL onMenuReset(void*) {
    g_menuReset = true;
    g_menuChangedAt = GetTickCount64();
}

// the row's value as GpsArrows.ini has it (Enabled and Debug: as they are now, F7 and the debug key included)
float menuValueNow(MenuRow& r) {
    if (r.sec && !strcmp(r.sec, "General") && !strcmp(r.key, "Enabled")) return S.enabled ? 1.f : 0.f;
    if (r.sec && !strcmp(r.sec, "General") && !strcmp(r.key, "Debug")) return S.debug ? 1.f : 0.f;
    switch (r.kind) {
    case RowKind::Toggle: return iniI(r.sec, r.key, (int)r.def) != 0 ? 1.f : 0.f;
    case RowKind::Int:
    case RowKind::Float: return clampf(iniF(r.sec, r.key, r.def), r.lo, r.hi);
    case RowKind::List: {
        std::string v = iniStr(r.sec, r.key, r.opts[(int)r.def].value);
        for (int i = 0; i < r.nopts; i++)
            if (_stricmp(v.c_str(), r.opts[i].value) == 0) return (float)i;
        if (!r.custom.empty() && _stricmp(v.c_str(), r.custom.c_str()) == 0) return (float)r.nopts;
        return -1.f;  // a name the menu does not list
    }
    default: return 0.f;
    }
}

std::string menuText(const MenuRow& r, float v) {
    char b[48];
    switch (r.kind) {
    case RowKind::Toggle: return v > 0.5f ? "1" : "0";
    case RowKind::Int: snprintf(b, sizeof b, "%d", (int)lroundf(v)); return b;
    case RowKind::Float: {
        int dec = 0;
        for (float s = r.step; dec < 4 && fabsf(s - roundf(s)) > 0.001f; s *= 10.f) dec++;
        snprintf(b, sizeof b, "%.*f", dec, v);
        std::string t = b;
        if (t.find('.') != std::string::npos) {
            while (t.back() == '0') t.pop_back();
            if (t.back() == '.') t.pop_back();
        }
        return t;
    }
    case RowKind::List: {
        int i = (int)lroundf(v);
        return i >= 0 && i < r.nopts ? r.opts[i].value : r.custom;
    }
    default: return "";
    }
}

// show what the settings are now (after GpsArrows.ini was saved by hand, say)
void menuShow(MenuRow& r) {
    if (!g_menu || !r.h) return;
    float v = menuValueNow(r);
    r.value = v;
    switch (r.kind) {
    case RowKind::Toggle: g_menu->set_toggle_state(r.h, v > 0.5f); break;
    case RowKind::Int: g_menu->set_int(r.h, (int)lroundf(v)); break;
    case RowKind::Float: g_menu->set_float(r.h, v); break;
    case RowKind::List: if (v >= 0) g_menu->set_list_index(r.h, (int)v); break;
    default: break;
    }
}
void menuShowAll() {
    if (g_menu) for (MenuRow& r : g_rows) menuShow(r);
}
void menuShowKey(const char* sec, const char* key) {
    for (MenuRow& r : g_rows)
        if (r.sec && !strcmp(r.sec, sec) && !strcmp(r.key, key)) menuShow(r);
}

// Put the page into vise-menu, once it is loaded (it may load after this plugin). Called by the script loop.
void menuAttach() {
    if (g_menu) return;
    const vise_menu_ext_v1* e = menuExt();
    if (!e) return;
    vise_menu_ext_handle_t page = 0;
    if (e->register_submenu(kMenuPage, "GPS Heads-Up Display", "Arrows on the road along your GPS route, turn signs above it, and a sweep round each turn. Saved to GpsArrows.ini.", &page) != VISE_OK)
        return;
    g_menu = e;
    g_menuPage = page;
    g_menuVersion = 0;
    if (menuHasInfoRows(e) && e->register_info(kMenuPage, "Version", GPSARROWS_VERSION, &g_menuVersion) != VISE_OK)
        g_menuVersion = 0;
    menuShowVersion();
    for (MenuRow& r : g_rows) {
        r.h = 0;
        r.pending = false;
        if (r.kind == RowKind::List) {  // a colour name of the user's own stays choosable
            r.custom.clear();
            std::string v = iniStr(r.sec, r.key, r.opts[(int)r.def].value);
            if (menuValueNow(r) < 0) r.custom = v;
        }
        float v = menuValueNow(r);
        r.value = v;
        vise_status_t st = VISE_OK;
        switch (r.kind) {
        case RowKind::Header: st = e->register_header(kMenuPage, r.label, &r.h); break;
        case RowKind::Toggle: st = e->register_toggle(kMenuPage, r.label, r.desc, v > 0.5f, onMenuToggle, &r, &r.h); break;
        case RowKind::Int:
            st = e->register_int(kMenuPage, r.label, r.desc, (int)lroundf(v), (int)r.lo, (int)r.hi, (int)r.step, onMenuInt, &r, &r.h);
            break;
        case RowKind::Float: st = e->register_float(kMenuPage, r.label, r.desc, v, r.lo, r.hi, r.step, onMenuFloat, &r, &r.h); break;
        case RowKind::List: {
            const char* names[kNColors + 1];
            std::string other = "Other: " + r.custom;
            for (int i = 0; i < r.nopts; i++) names[i] = r.opts[i].label;
            int n = r.nopts;
            if (!r.custom.empty()) names[n++] = other.c_str();
            st = e->register_list(kMenuPage, r.label, r.desc, names, n, v < 0 ? 0 : (int)v, onMenuInt, &r, &r.h);
            break;
        }
        }
        if (st != VISE_OK) {
            logf("vise-menu refused the row %s (%s)", r.label, vise_status_name(st));
            r.h = 0;
        }
    }
    vise_menu_ext_handle_t reset = 0;
    e->register_action(kMenuPage, "Restore defaults", "Puts every setting on this page back to its default.", onMenuReset, nullptr, &reset);
    logf("settings page added to vise-menu (Extensions & Custom Menus > GPS Heads-Up Display)");
}

// The plugin is unloading: take the page out, so vise-menu never calls into an unloaded plugin.
void menuDetach() {
    if (!g_menu) return;
    if (menuExt() == g_menu && g_menuPage) g_menu->unregister_submenu(g_menuPage);  // its rows go with it
    g_menu = nullptr;
    g_menuPage = 0;
    g_menuVersion = 0;
    for (MenuRow& r : g_rows) r.h = 0;
}

// Save what was changed in the menu, once it has been left alone for a moment. Returns true when the settings must
// be read again (Enabled and Debug alone are applied directly).
bool menuSave(bool* saved) {
    *saved = false;
    ULONGLONG at = g_menuChangedAt;
    if (!at || GetTickCount64() - at < 300) return false;
    g_menuChangedAt = 0;
    bool reload = false;
    if (g_menuReset.exchange(false)) {
        for (MenuRow& r : g_rows) {
            if (r.kind == RowKind::Header) continue;
            r.pending = false;
            iniWrite(r.sec, r.key, menuText(r, r.def));
        }
        logf("vise-menu: settings back to their defaults");
        *saved = true;
        return true;
    }
    for (MenuRow& r : g_rows) {
        if (!r.pending.exchange(false)) continue;
        float v = r.value;
        std::string t = menuText(r, v);
        if (t.empty()) continue;
        iniWrite(r.sec, r.key, t);
        *saved = true;
        logf("vise-menu: [%s] %s=%s", r.sec, r.key, t.c_str());
        if (!strcmp(r.key, "Enabled") && !strcmp(r.sec, "General")) S.enabled = v > 0.5f;
        else if (!strcmp(r.key, "Debug") && !strcmp(r.sec, "General")) S.debug = v > 0.5f;
        else if (!strcmp(r.key, "CheckForUpdates") && !strcmp(r.sec, "General")) S.checkUpdates = v > 0.5f;
        else reload = true;
    }
    return reload;
}

void scriptMain() {
    loadSettings();
    bool started = false;  // the markers a previous load left are removed once, when the player is there
    ULONGLONG lastLog = 0, lastIniCheck = 0, lastMenuTry = 0, startedAt = 0;
    bool updateNoticeDone = false;  // the update notice was considered this session (shown, or shown before)
    double frameMs = 0, peakMs = 0;
    FILETIME iniSeen = iniTime();
    for (;;) {
        Ped me = PLAYER::PLAYER_PED_ID();
        ULONGLONG tick = GetTickCount64();
        if (tick - lastIniCheck > 1000) {
            lastIniCheck = tick;
            FILETIME t = iniTime();
            if (CompareFileTime(&t, &iniSeen) != 0) {
                iniSeen = t;
                reloadSettings();
                menuShowAll();
            }
        }
        if (!g_menu && tick - lastMenuTry > 2000) {
            lastMenuTry = tick;
            menuAttach();
        }
        {
            bool saved = false;
            if (menuSave(&saved)) {
                reloadSettings();
                menuShowAll();
            }
            if (saved) iniSeen = iniTime();  // saved here: no need to read it again
        }
        if (!started && me.valid()) {
            removeLeftMarkers();
            started = true;
            startedAt = tick;
        }
        // the update check: started once it is on (it can be switched on later, in the menu), its answer logged and shown
        // in the menu, and a newer release announced on screen once, a while after the game has loaded
        if (S.checkUpdates) updateCheckStart(g_dir + "GpsArrows.update", GPSARROWS_VERSION);
        {
            std::string line, newer;
            if (updateCheckTake(&line, &newer)) {
                logf("%s", line.c_str());
                g_updateNewer = !newer.empty() && (newer[0] == 'v' || newer[0] == 'V') ? newer.substr(1) : newer;
                menuShowVersion();
            }
        }
        if (!g_updateNewer.empty() && !updateNoticeDone && S.checkUpdates && started && tick - startedAt > 20000 &&
            !CAM::IS_SCREEN_FADED_OUT()) {
            updateNoticeDone = true;
            if (!updateAnnounced(g_updateNewer)) {
                std::string msg = "GPS HUD " + g_updateNewer + " is out (you have " GPSARROWS_VERSION
                                  "). Get it from github.com/garuspl/gta6-gps-hud/releases";
                showNotification(msg.c_str(), 10.f);
                updateMarkAnnounced(g_updateNewer);
            }
        }
        if (g_toggle) {
            g_toggle = false;
            S.enabled = !S.enabled;
            menuShowKey("General", "Enabled");
            showNotification(S.enabled ? "GPS arrows on" : "GPS arrows off");
        }
        if (g_debugToggle) { g_debugToggle = false; S.debug = !S.debug; menuShowKey("General", "Debug"); }
        if (started) {  // timed: the plugin's share of each frame, on the debug line
            LARGE_INTEGER a, b, fq;
            QueryPerformanceCounter(&a);
            update();
            flushMarkers(false);
            QueryPerformanceCounter(&b);
            QueryPerformanceFrequency(&fq);
            double ms = (b.QuadPart - a.QuadPart) * 1000.0 / fq.QuadPart;
            frameMs += (ms - frameMs) * 0.05;
            if (ms > peakMs) peakMs = ms;
        }
        if (S.debug) {
            char cost[64];
            snprintf(cost, sizeof cost, " | %.2f ms a frame (peak %.1f)", frameMs, peakMs);
            std::string line = g_status + cost;
            setDebugText(line.c_str());
            ULONGLONG now = GetTickCount64();
            if (now - lastLog > 3000) {
                lastLog = now;
                logf("%s", line.c_str());
                logf("  time over 3 s: route %.1f ms, keeping arrows %.1f, new arrows %.1f, markers %.1f, rest %.1f; %s",
                     g_sectionMs[0], g_sectionMs[1], g_sectionMs[2], g_sectionMs[3], g_sectionMs[4], nativeStats(5).c_str());
                for (double& t : g_sectionMs) t = 0;
                peakMs = 0;
                Vehicle v = PED::GET_VEHICLE_PED_IS_USING(me, FALSE);
                V3 car = v.valid() ? fromVec(ENTITY::GET_ENTITY_COORDS(v, FALSE)) : V3();
                logf("  car (%.1f %.1f %.1f), route start (%.1f %.1f) end (%.1f %.1f)", car.x, car.y, car.z,
                     g_route.pts.empty() ? 0.f : g_route.pts.front().x, g_route.pts.empty() ? 0.f : g_route.pts.front().y,
                     g_route.pts.empty() ? 0.f : g_route.pts.back().x, g_route.pts.empty() ? 0.f : g_route.pts.back().y);
                {
                    std::string s = "  waypoint (" + std::to_string((int)g_route.dest.x) + " " + std::to_string((int)g_route.dest.y) + "), first 330 m every 30 m:";
                    float next = 0.f;
                    for (size_t i = 0; i < g_route.pts.size() && next <= 330.f; i++)
                        if (g_route.cum[i] >= next) {
                            char b[48];
                            snprintf(b, sizeof b, " (%d %d %d)", (int)g_route.pts[i].x, (int)g_route.pts[i].y, (int)g_route.pts[i].z);
                            s += b;
                            next += 30.f;
                        }
                    logf("%s", s.c_str());
                }
                for (size_t i = 0; i < g_places.size() && i < 4; i++) {
                    const Placement& p = g_places[i];
                    logf("  arrow %d s=%.1f at (%.1f %.1f %.1f) marker %d fade %d/8%s", (int)i, p.s, p.pos.x, p.pos.y, p.pos.z,
                         p.marker, p.alpha, p.leaving ? " leaving" : "");
                }
                for (size_t i = 0; i < g_signs.size(); i++) {
                    const Placement& p = g_signs[i];
                    logf("  turn sign %d: %s turn at s=%.1f (car at %.1f), pos (%.1f %.1f %.1f), marker %d, fade %d/8, leaving %d",
                         (int)i, p.dir > 0 ? "left" : "right", p.s, g_s0, p.pos.x, p.pos.y, p.pos.z, p.marker, p.alpha, (int)p.leaving);
                }
                for (size_t i = 0; i < g_sweeps.size() && i < 16; i++) {
                    const Placement& p = g_sweeps[i];
                    logf("  sweep arrow %d: %d of a %s turn at s=%.1f (car at %.1f), pos (%.1f %.1f %.1f), marker %d, seen %d, leaving %d",
                         (int)i, p.idx, p.dir > 0 ? "left" : "right", p.s, g_s0, p.pos.x, p.pos.y, p.pos.z, p.marker, (int)p.seen, (int)p.leaving);
                }
                if (g_route.pts.size() >= 2) logf("  %s", turnDebug(g_route, g_s0).c_str());
                if (g_route.fromGps && g_gpsInstrOk) {
                    std::string s = "  game directions:";
                    for (const GpsInstruction& in : g_gpsInstr) {
                        static const char* kinds[] = {"straight", "1?", "turn", "keep", "turn (4)", "turn (5)", "U-turn", "arrive"};
                        float at, d;
                        project(g_route, in.at, &at, &d);
                        char b[64];
                        snprintf(b, sizeof b, " %s%s at %.0f m;", in.code >= 0 && in.code < 8 ? kinds[in.code] : "?",
                                 in.side == 2 ? " left" : in.side == 1 ? " right" : "", at - g_s0);
                        s += b;
                    }
                    logf("%s", s.c_str());
                }
            }
        }
        WAIT(0);
    }
}

}  // namespace

// ---- called by vise_host.cpp
void gpsSetDir(const std::string& dir) { g_dir = dir; }
void gpsMain() { scriptMain(); }
void gpsKey(DWORD vk) { onKey(vk); }
bool gpsDebugOn() { return S.debug; }
void gpsShutdown() {  // VISE unloads the plugin: the menu page goes, the marker file is written as it is now
    menuDetach();
    flushMarkers(true);
    updateCheckStop();
}  // VISE unloads the plugin: the marker file as it is now
