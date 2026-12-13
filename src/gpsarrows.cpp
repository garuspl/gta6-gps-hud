// GpsArrows: route arrows for GTA VI (VISE plugin, plugins\GpsArrows.asi), after GPS HUD for GTA IV
// (https://github.com/garuspl/gta4-gps-hud). Written for ViceHook first; the VISE glue (plugin entry, fiber, natives,
// keys, prop spawning) is in vise_host.cpp, behind the ViceHook-style calls of sdk/main.h.
//
// Like GPS HUD it draws nothing itself: it places real props along the route and lets the game render them, so
// buildings and cars hide them and they never lag the camera. Three styles:
//   Style=Signs     the game's yellow road signs floating above the road, facing the driver: turn left / right,
//                   curve left / right, or straight on, picked from where the route goes next
//   Style=Floating  one arrow model floating above the road, rotated left or right with the bend ahead
//   Style=Road      flat arrows lying on the road, tilted to its slope, tip along the route (GPS HUD's look)
// The arrows can glow (the game's object highlight), and the nearest few can light the road around them with a
// light drawn by DRAW_LIGHT_WITH_RANGE ([Arrows] Glow, GPS HUD's orange glow).
//
// The route: the minimap's own GPS route, read from the game's GPS slots (Source=Gps). Without one, the game's
// planner (_SIMULATED_ROUTE_CREATE and an unnamed native that reads a point along it, see below); if that fails too,
// the plugin walks the road nodes toward the waypoint (Source=Game / Walk start lower down that list).
//
// Facts this relies on, checked in game on 2026-12-11 (build 1.0.2.1, ViceHook 0.6.0):
//   - SET_ENTITY_ROTATION takes radians; rotation (x, y, z) builds Rz(z)*Rx(x)*Ry(y) (checked at run time too)
//   - FAVOUR_DIRECTION cells: pos, desired pos, n, Vector3* out, float* heading (radians), flags, z tolerance
//   - GET_GROUND_Z_AND_NORMAL_FOR_3D_COORD(pos, float*, Vector3*) and GET_MODEL_DIMENSIONS(key, min*, max*) work
//   - DELETE_OBJECT / DELETE_ENTITY do not remove a spawned object, so objects are pooled, hidden when unused, and
//     their references are kept in %TEMP%\GpsArrows.pool so a reload (VISE hot reload, or an edit of
//     GpsArrows.ini) takes the same objects back.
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

// Euler angles for SET_ENTITY_ROTATION (order 2). Convention 0: R = Rz*Rx*Ry (what the game showed);
// convention 1: R = Rz*Ry*Rx, kept as the fallback the run-time check can switch to.
int g_euler = 0;
V3 toEuler(const M3& r) {
    if (g_euler == 0) {
        float sx = clampf(r.m[2][1], -1.f, 1.f);
        float x = asinf(sx);
        if (fabsf(sx) > 0.9999f) return V3(x, 0.f, atan2f(r.m[1][0], r.m[0][0]));  // gimbal: y folded into z
        return V3(x, atan2f(-r.m[2][0], r.m[2][2]), atan2f(-r.m[0][1], r.m[1][1]));
    }
    float sy = clampf(-r.m[2][0], -1.f, 1.f);
    float y = asinf(sy);
    if (fabsf(sy) > 0.9999f) return V3(0.f, y, atan2f(-r.m[0][1], r.m[1][1]));
    return V3(atan2f(r.m[2][1], r.m[2][2]), y, atan2f(r.m[1][0], r.m[0][0]));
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

// nth closest road node to pos, favouring the direction of `toward`
bool roadNode(const V3& pos, const V3& toward, int n, V3* out, float* heading) {
    Buf op, oh;
    uint64_t* r = raw(0x9F9D0EB5D053DCA5ull,
                      {xy(pos.x, pos.y), fc(pos.z), xy(toward.x, toward.y), fc(toward.z), (uint64_t)n, op.p(), oh.p(), 0, fc(3.f)});
    if ((r[0] & 0xFF) == 0) return false;
    *out = V3(op.f(0), op.f(1), op.f(2));
    *heading = oh.f(0);
    return out->x != 0.f || out->y != 0.f;
}

bool modelDims(uint64_t key, V3* mn, V3* mx) {
    Buf a, b;
    raw(0x2FAB58182347222Aull, {key, a.p(), b.p()});  // GET_MODEL_DIMENSIONS
    *mn = V3(a.f(0), a.f(1), a.f(2));
    *mx = V3(b.f(0), b.f(1), b.f(2));
    return len(*mx - *mn) > 0.01f;
}

uint64_t entityModel(const Entity& e) { return vh::invoke<uint64_t>(0x6DEF2C9A2589560Cull, e); }  // GET_ENTITY_MODEL, all 64 bits

// A model key: the low 64 bits of MurmurHash3 x64_128 (seed 0) of the lowercase name (as ViceHook's spawnlist.py).
uint64_t modelKeyOf(const std::string& name) {
    auto rotl = [](uint64_t x, int r) { return (x << r) | (x >> (64 - r)); };
    auto fmix = [](uint64_t k) {
        k ^= k >> 33; k *= 0xFF51AFD7ED558CCDull; k ^= k >> 33; k *= 0xC4CEB9FE1A85EC53ull; return k ^ (k >> 33);
    };
    std::string d;
    for (char c : name) d += (char)tolower((unsigned char)c);
    const uint64_t c1 = 0x87C37B91114253D5ull, c2 = 0x4CF5AD432745937Full;
    uint64_t h1 = 0, h2 = 0;
    size_t n = d.size() / 16;
    for (size_t i = 0; i < n; i++) {
        uint64_t k1, k2;
        memcpy(&k1, d.data() + i * 16, 8);
        memcpy(&k2, d.data() + i * 16 + 8, 8);
        h1 ^= rotl(k1 * c1, 31) * c2; h1 = rotl(h1, 27) + h2; h1 = h1 * 5 + 0x52DCE729;
        h2 ^= rotl(k2 * c2, 33) * c1; h2 = rotl(h2, 31) + h1; h2 = h2 * 5 + 0x38495AB5;
    }
    uint64_t k1 = 0, k2 = 0;
    size_t t = d.size() - n * 16;
    memcpy(&k1, d.data() + n * 16, std::min<size_t>(t, 8));
    if (t > 8) memcpy(&k2, d.data() + n * 16 + 8, t - 8);
    if (k2) h2 ^= rotl(k2 * c2, 33) * c1;
    if (k1) h1 ^= rotl(k1 * c1, 31) * c2;
    h1 ^= d.size(); h2 ^= d.size();
    h1 += h2; h2 += h1;
    h1 = fmix(h1); h2 = fmix(h2);
    return h1 + h2;
}

// A model the plugin places: an arrow, or one of the road signs.
struct ModelInfo {
    std::string name;
    uint64_t key = 0;          // 0: not used
    V3 tip = V3(0, 0, 1), face = V3(0, -1, 0);
    bool sign = false;         // a road sign on a post: its plate, not its middle, goes at the set height
    bool ready = false;
    V3 mn, mx;
    // the model's point that goes `Height` above the road
    V3 anchor() const {
        V3 c = (mn + mx) * 0.5f;
        if (sign) c.z = mx.z - (mx.x - mn.x) * 0.5f;  // a square or diamond plate at the top of the post
        return c;
    }
};
std::vector<ModelInfo> g_models;

// =========================================================================================== settings

std::string g_dir;  // the plugin's folder, with a trailing slash

struct Settings {
    bool enabled = true;
    int toggleKey = VK_F7;
    int debugKey = 0;
    bool debug = false;
    bool roadOnly = true;  // hide in boats, jet skis, helicopters, planes and trains
    // route
    bool gameRoute = true;  // the game's route planner; false: walk the road nodes
    int routeSource = 2;    // 2: the minimap's own route (planner, then walker, when it has none); 1: the planner; 0: walk
    int refreshMs = 250;
    float rebuildDistance = 5.f;
    float nodeStep = 12.f;
    float routeLength = 260.f;
    float arriveDistance = 20.f;
    float goalWeight = 1.0f, turnWeight = 0.5f;
    // objects
    int style = 2;  // 0 road, 1 floating, 2 signs (all real props in the world)
    // signs: the model for each direction ("NONE": no sign there; a missing curve sign falls back to the turn sign)
    std::string signStraight = "prop_am_sign_merge_right_01a", signLeft = "prop_am_sign_turn_left_01a",
                signRight = "prop_am_sign_turn_right_01b", signCurveLeft = "prop_am_sign_turn_leftcurve_01a",
                signCurveRight = "prop_am_sign_turn_rightcurve_01b";
    float turnDegrees = 50.f, curveDegrees = 18.f;  // the route's turn over SignLook that makes a turn / curve sign
    bool signCentre = false;   // over the route's line instead of at the roadside
    float signSide = 1.f;      // metres beyond the road's right edge
    float signMaxEdge = 14.f;  // how far right of the route to look for the edge
    float signNoEdge = 5.f;    // metres right of the route when no edge is found
    std::string modelName = "prop_am_ic_cr_arrow_1";
    uint64_t modelKey = 0xCD9410AF4AF8A0C9ull;
    V3 tipAxis = V3(0, 0, 1), faceAxis = V3(0, -1, 0);  // model axes: where the arrow points, where its face looks
    float height = 0.05f;      // road: bottom above the road; floating: centre above the road
    float sink = 0.f;          // road: fraction of the model's height pushed into the road
    float spacing = 9.f, minDistance = 15.f, maxDistance = 65.f;
    int maxCount = 10;
    float curveTurnDegrees = 15.f;
    float speedLookahead = 2.f, speedMaxDistance = 160.f;
    float signLook = 25.f;     // floating: the arrow points where the route goes over this many metres
    bool signSnap = false;     // floating: only left / straight / right
    float signMaxAngle = 90.f;
    int tint = -1;             // SET_OBJECT_TINT_INDEX (-1: leave it)
    int lightR = 255, lightG = 140, lightB = 0;
    float lightIntensity = 0.f;  // _SET_LIGHTS_INTENSITY_FOR_ENTITY (0: leave it)
    bool highlight = false;      // _SET_HIGHLIGHT_FOR_ENTITY: the game's glowing-object highlight on the arrows
    int hlR = 255, hlG = 40, hlB = 170;
    float hlBright = 1.f;        // the colour times this (the game keeps it as floats, may take more than 1)
    bool fade = true;
    int fadeTimeMs = 400;      // arrows fade in when placed and out when dropped, then stay fully opaque
    float keepDistance = 18.f; // an arrow is dropped this far ahead of the car (negative: once behind it)
    bool glow = true;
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

V3 axisFromName(const char* s, V3 def) {
    std::string k;
    for (const char* p = s; *p; p++) if (*p != ' ') k += (char)toupper((unsigned char)*p);
    if (k.size() != 2 || (k[0] != '+' && k[0] != '-')) return def;
    float sg = k[0] == '-' ? -1.f : 1.f;
    if (k[1] == 'X') return V3(sg, 0, 0);
    if (k[1] == 'Y') return V3(0, sg, 0);
    if (k[1] == 'Z') return V3(0, 0, sg);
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
    "\n"
    "[Route]\n"
    "Source=Gps              ; Gps: the minimap's own route (else Game). Game: the game's route planner. Walk: walk the road nodes\n"
    "RefreshMs=250           ; Walk only, from here to TurnWeight\n"
    "RebuildDistance=5       ; metres driven before the route is walked again\n"
    "NodeStep=12             ; metres between road nodes when walking the road toward the waypoint\n"
    "Length=260              ; how far ahead the route is walked\n"
    "ArriveDistance=20       ; hide the arrows this close to the waypoint\n"
    "GoalWeight=1.0          ; how strongly a junction turn toward the waypoint is preferred\n"
    "TurnWeight=0.5          ; how strongly staying on the road is preferred (per radian of turn)\n"
    "\n"
    "[Arrows]\n"
    "Style=Road              ; Road: flat arrows on the road. Floating: one arrow model above the road,\n"
    "                        ; turned toward the bend. Signs: road signs ([Signs] below). All are\n"
    "                        ; real props in the world\n"
    "Model=le_led_chevron    ; Road and Floating: the arrow model (Floating: prop_am_ic_cr_arrow_1, +Z, -Y)\n"
    "ModelKey=                ; its 64-bit key; empty: worked out from Model\n"
    "TipAxis=+Y              ; the model's axis the arrow points along\n"
    "FaceAxis=+Z             ; the model's axis its face looks out of\n"
    "Height=0.03             ; Road: the bottom above the road. Floating: the centre (2.2). Signs: the plate's centre (2.6)\n"
    "Sink=0                  ; Road only: share of the model's thickness pushed into the road (0..0.9)\n"
    "Spacing=12              ; metres between arrows (Floating, Signs: about 22)\n"
    "MinDistance=15          ; no arrows closer to the car than this\n"
    "MaxDistance=65          ; ... or further than this (more at speed, below)\n"
    "MaxCount=10             ; Floating, Signs: about 6\n"
    "CurveTurnDegrees=15     ; arrows bunch up in bends, at most this much heading change between two\n"
    "SpeedLookahead=2        ; seconds of driving added to MaxDistance\n"
    "SpeedMaxDistance=160\n"
    "SignLook=25             ; Floating: the arrow points where the route is this many metres on\n"
    "SignSnap=0              ; Floating: 1 = only left, straight or right\n"
    "SignMaxAngle=90\n"
    "Tint=-1                 ; the model's tint palette entry (SET_OBJECT_TINT_INDEX); -1 leaves it\n"
    "LightColor=255,140,0    ; recolours the model's own glowing parts, if it has any ...\n"
    "LightIntensity=0        ; ... this bright (0: leave them)\n"
    "Highlight=1             ; the game's glowing-object highlight on the arrows (an LED / neon look)\n"
    "HighlightColor=255,255,255 ; its colour (one colour for all highlighted objects in the game) ...\n"
    "HighlightBrightness=40  ; ... times this\n"
    "Fade=1                  ; fade in when placed and out when dropped (never left see-through: that shimmers)\n"
    "FadeTimeMs=400\n"
    "KeepDistance=           ; drop an arrow when it is this close ahead (negative: behind the car). Empty: Signs -3,\n"
    "                        ; the others MinDistance\n"
    "Glow=0                  ; 1: the nearest arrows light the road around them\n"
    "GlowColor=255,110,0\n"
    "GlowIntensity=5\n"
    "GlowRange=5\n"
    "GlowOffset=0.6          ; Road: light this high above the arrow. Floating: this far in front of the sign\n"
    "GlowMaxLights=3\n"
    "\n"
    "[Signs]\n"
    "; Style=Signs: which sign stands where, from the route's turn over SignLook. NONE leaves no sign there.\n"
    "Straight=prop_am_sign_merge_right_01a\n"
    "Left=prop_am_sign_turn_left_01a\n"
    "Right=prop_am_sign_turn_right_01b\n"
    "CurveLeft=prop_am_sign_turn_leftcurve_01a   ; NONE: the Left sign on curves too\n"
    "CurveRight=prop_am_sign_turn_rightcurve_01b\n"
    "TurnDegrees=50          ; a turn of at least this much shows Left / Right\n"
    "CurveDegrees=18         ; ... at least this much, CurveLeft / CurveRight; less: Straight\n"
    "Side=1                  ; metres beyond the road's right edge. Centre: over the route's line instead\n"
    "MaxEdge=14              ; how far right of the route to look for the road's edge\n"
    "NoEdge=5                ; metres right of the route where no edge is found\n";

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

    {
        std::string src = iniStr("Route", "Source", "Gps");
        S.routeSource = _stricmp(src.c_str(), "Walk") == 0 ? 0 : _stricmp(src.c_str(), "Game") == 0 ? 1 : 2;
        S.gameRoute = S.routeSource != 0;
    }
    S.refreshMs = std::max(50, iniI("Route", "RefreshMs", S.refreshMs));
    S.rebuildDistance = std::max(0.f, iniF("Route", "RebuildDistance", S.rebuildDistance));
    S.nodeStep = clampf(iniF("Route", "NodeStep", S.nodeStep), 5.f, 40.f);
    S.routeLength = clampf(iniF("Route", "Length", S.routeLength), 50.f, 600.f);
    S.arriveDistance = iniF("Route", "ArriveDistance", S.arriveDistance);
    S.goalWeight = iniF("Route", "GoalWeight", S.goalWeight);
    S.turnWeight = iniF("Route", "TurnWeight", S.turnWeight);

    if (modelKeyOf("prop_am_ic_cr_arrow_1") != 0xCD9410AF4AF8A0C9ull)
        logf("BUG: the model-name hash is wrong (give each model's key in the .ini)");
    std::string style = iniStr("Arrows", "Style", "Road");
    S.style = _stricmp(style.c_str(), "Road") == 0 ? 0 : _stricmp(style.c_str(), "Floating") == 0 ? 1 :
              _stricmp(style.c_str(), "Chevrons") == 0 ? 0 : 2;
    if (_stricmp(style.c_str(), "Chevrons") == 0) logf("Style=Chevrons (a 2D overlay) is gone: using Road (props on the road)");
    S.modelName = iniStr("Arrows", "Model", S.style == 0 ? "le_led_chevron" : "prop_am_ic_cr_arrow_1");
    std::string key = iniStr("Arrows", "ModelKey", "");
    S.modelKey = key.empty() ? modelKeyOf(S.modelName) : strtoull(key.c_str(), nullptr, 16);
    S.signStraight = iniStr("Signs", "Straight", S.signStraight.c_str());
    S.signLeft = iniStr("Signs", "Left", S.signLeft.c_str());
    S.signRight = iniStr("Signs", "Right", S.signRight.c_str());
    S.signCurveLeft = iniStr("Signs", "CurveLeft", S.signCurveLeft.c_str());
    S.signCurveRight = iniStr("Signs", "CurveRight", S.signCurveRight.c_str());
    S.turnDegrees = clampf(iniF("Signs", "TurnDegrees", 50.f), 5.f, 180.f);
    S.curveDegrees = clampf(iniF("Signs", "CurveDegrees", 18.f), 1.f, S.turnDegrees);
    std::string side = iniStr("Signs", "Side", "1");
    S.signCentre = _stricmp(side.c_str(), "Centre") == 0 || _stricmp(side.c_str(), "Center") == 0;
    S.signSide = S.signCentre ? 0.f : (float)atof(side.c_str());
    S.signMaxEdge = clampf(iniF("Signs", "MaxEdge", 14.f), 1.f, 40.f);
    S.signNoEdge = iniF("Signs", "NoEdge", 5.f);
    S.tipAxis = axisFromName(iniStr("Arrows", "TipAxis", S.style == 0 ? "+Y" : "+Z").c_str(), V3(0, 0, 1));
    S.faceAxis = axisFromName(iniStr("Arrows", "FaceAxis", S.style == 0 ? "+Z" : "-Y").c_str(), V3(0, -1, 0));
    if (fabsf(dot(S.tipAxis, S.faceAxis)) > 0.5f) { logf("TipAxis and FaceAxis are the same axis: using +Z and -Y"); S.tipAxis = V3(0, 0, 1); S.faceAxis = V3(0, -1, 0); }
    S.height = iniF("Arrows", "Height", S.style == 0 ? 0.03f : S.style == 1 ? 2.2f : 2.6f);
    S.sink = clampf(iniF("Arrows", "Sink", 0.f), 0.f, 0.9f);
    S.spacing = std::max(2.f, iniF("Arrows", "Spacing", S.style == 0 ? 12.f : 22.f));
    S.minDistance = iniF("Arrows", "MinDistance", S.style == 0 ? 15.f : 18.f);
    S.maxDistance = std::max(S.minDistance + 5.f, iniF("Arrows", "MaxDistance", S.style == 0 ? 65.f : 90.f));
    S.maxCount = std::max(1, std::min(30, iniI("Arrows", "MaxCount", S.style == 0 ? 10 : 6)));

    // the models: one arrow (Floating, Road) or five signs (Signs: straight, left, right, curve left, curve right)
    g_models.clear();
    auto addModel = [](const std::string& name, uint64_t key, V3 tip, V3 face, bool sign) {
        ModelInfo m;
        if (!name.empty() && _stricmp(name.c_str(), "NONE") != 0) { m.name = name; m.key = key ? key : modelKeyOf(name); }
        m.tip = tip; m.face = face; m.sign = sign;
        g_models.push_back(m);
    };
    if (S.style == 2) {
        for (const std::string* n : {&S.signStraight, &S.signLeft, &S.signRight, &S.signCurveLeft, &S.signCurveRight})
            addModel(*n, 0, V3(0, 0, 1), V3(0, -1, 0), true);  // the game's signs: up is +Z, the face looks out of -Y
    } else {
        addModel(S.modelName, S.modelKey, S.tipAxis, S.faceAxis, false);
    }
    S.curveTurnDegrees = clampf(iniF("Arrows", "CurveTurnDegrees", 15.f), 0.f, 90.f);
    S.speedLookahead = clampf(iniF("Arrows", "SpeedLookahead", 2.f), 0.f, 10.f);
    S.speedMaxDistance = iniF("Arrows", "SpeedMaxDistance", 160.f);
    S.signLook = clampf(iniF("Arrows", "SignLook", 25.f), 5.f, 100.f);
    S.signSnap = iniI("Arrows", "SignSnap", 0) != 0;
    S.signMaxAngle = clampf(iniF("Arrows", "SignMaxAngle", 90.f), 10.f, 180.f);
    S.fade = iniI("Arrows", "Fade", 1) != 0;
    S.tint = iniI("Arrows", "Tint", -1);
    {
        int lr, lg, lb;
        if (sscanf(iniStr("Arrows", "LightColor", "255,140,0").c_str(), "%d,%d,%d", &lr, &lg, &lb) == 3) { S.lightR = lr; S.lightG = lg; S.lightB = lb; }
    }
    S.lightIntensity = clampf(iniF("Arrows", "LightIntensity", 0.f), 0.f, 1000.f);
    S.highlight = iniI("Arrows", "Highlight", 1) != 0;
    {
        int hr, hg, hb;
        if (sscanf(iniStr("Arrows", "HighlightColor", "255,255,255").c_str(), "%d,%d,%d", &hr, &hg, &hb) == 3) { S.hlR = hr; S.hlG = hg; S.hlB = hb; }
    }
    S.hlBright = clampf(iniF("Arrows", "HighlightBrightness", 40.f), 0.f, 100.f);
    S.fadeTimeMs = std::max(1, iniI("Arrows", "FadeTimeMs", 400));
    S.keepDistance = std::min(S.minDistance, iniF("Arrows", "KeepDistance", S.style == 2 ? -3.f : S.minDistance));
    S.glow = iniI("Arrows", "Glow", 0) != 0;
    int r = 255, g = 110, b = 0;
    if (sscanf(iniStr("Arrows", "GlowColor", "255,110,0").c_str(), "%d,%d,%d", &r, &g, &b) == 3) { S.glowR = r; S.glowG = g; S.glowB = b; }
    S.glowIntensity = clampf(iniF("Arrows", "GlowIntensity", 5.f), 0.f, 2000.f);
    S.glowRange = clampf(iniF("Arrows", "GlowRange", 5.f), 0.5f, 40.f);
    S.glowOffset = iniF("Arrows", "GlowOffset", 0.6f);
    S.glowMaxLights = std::max(0, iniI("Arrows", "GlowMaxLights", 3));
    std::string models;
    for (auto& m : g_models) models += (models.empty() ? "" : ", ") + (m.key ? m.name : std::string("none"));
    logf("settings: %s style, %s, %d every %.0f m, toggle key 0x%X",
         S.style == 0 ? "Road" : S.style == 1 ? "Floating" : "Signs",
         models.c_str(), S.maxCount, S.spacing, S.toggleKey);
}

// =========================================================================================== route

struct Route {
    std::vector<V3> pts;
    std::vector<float> cum;
    float length = 0;
    bool endsAtDest = false;
    bool fromGame = false;
    bool fromGps = false;  // the minimap's own route (Source=Gps)
    V3 dest;
    int steps = 0;
    int id = 0;
    std::string why;  // when there is no route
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

// ------------------------------------------------------------------ the game's own route planner
// _SIMULATED_ROUTE_CREATE(from, to) plans a road route; 0xC192853F65E4A3DC(route, t, Vector3* pos, Vector3* dir)
// gives the point at t (0..1) along it (found 2026-12-11: t is a fraction, 0.001 is about a metre on a 1 km route).
const uint64_t kSimCreate = 0x547C02B702A44CA5ull, kSimDelete = 0x04D9119AB6F82F1Bull, kSimExists = 0x7280A1F49A57E694ull,
               kSimLoaded = 0xC3486628DBF6EAFBull, kSimAt = 0xC192853F65E4A3DCull;

int simCreate(const V3& from, const V3& to) {
    return (int)(uint32_t)raw(kSimCreate, {xy(from.x, from.y), fc(from.z), xy(to.x, to.y), fc(to.z)})[0];
}
void simDelete(int id) { if (id >= 0) raw(kSimDelete, {(uint64_t)(uint32_t)id}); }
bool simLoaded(int id) { return (raw(kSimLoaded, {(uint64_t)(uint32_t)id})[0] & 0xFF) != 0; }
V3 simAt(int id, float t) {
    Buf a, b;
    raw(kSimAt, {(uint64_t)(uint32_t)id, fc(t), a.p(), b.p()});
    return V3(a.f(0), a.f(1), a.f(2));
}

std::string routeFilePath() {
    char t[MAX_PATH];
    GetTempPathA(MAX_PATH, t);
    return std::string(t) + "GpsArrows.route";
}
// the route ids this plugin holds, so a reload can free the ones the previous load left
void saveRouteIds(int a, int b) {
    FILE* f = fopen(routeFilePath().c_str(), "w");
    if (f) { fprintf(f, "%d %d\n", a, b); fclose(f); }
}
void freeLeftRoutes() {
    FILE* f = fopen(routeFilePath().c_str(), "r");
    if (!f) return;
    int a = -1, b = -1;
    if (fscanf(f, "%d %d", &a, &b) >= 1) {
        for (int id : {a, b})
            if (id >= 0 && (raw(kSimExists, {(uint64_t)(uint32_t)id})[0] & 0xFF)) { simDelete(id); logf("freed route %d left by the last load", id); }
    }
    fclose(f);
    remove(routeFilePath().c_str());
}

// Reads a loaded game route into a Route: a rough pass for the length, then points about every 2.5 m.
Route sampleSimRoute(int id, const V3& wp, const V3* lead) {
    Route r;
    r.dest = wp;
    if (lead) r.pts.push_back(*lead);  // the car, when the route was planned from the road ahead of it
    const int rough = 200;
    float L = 0.f;
    V3 prev = simAt(id, 0.f);
    for (int i = 1; i <= rough; i++) { V3 q = simAt(id, i / (float)rough); L += dist2d(prev, q); prev = q; }
    if (L < 1.f) { r.why = "the game's route is empty"; return r; }
    int n = std::max(20, std::min(6000, (int)ceilf(L / 2.5f)));
    r.pts.reserve(n + 40);
    if (lead) {  // fill the piece from the car to the route's start
        V3 s = simAt(id, 0.f);
        int k = (int)(dist2d(*lead, s) / 2.5f);
        for (int i = 1; i < k; i++) r.pts.push_back(lerp(*lead, s, i / (float)k));
    }
    for (int i = 0; i <= n; i++) {
        V3 q = simAt(id, i / (float)n);
        if (!r.pts.empty() && dist2d(r.pts.back(), q) < 0.05f) continue;
        r.pts.push_back(q);
    }
    if (r.pts.size() < 2) { r.why = "the game's route is empty"; r.pts.clear(); return r; }
    r.cum.assign(r.pts.size(), 0.f);
    for (size_t i = 1; i < r.pts.size(); i++) r.cum[i] = r.cum[i - 1] + dist2d(r.pts[i - 1], r.pts[i]);
    r.length = r.cum.back();
    r.endsAtDest = true;
    r.fromGame = true;
    r.steps = (int)r.pts.size();
    r.id = ++g_routeId;
    return r;
}

// Walks the road nodes from the car toward the waypoint.
Route buildRoute(const V3& car, const V3& carFwd, const V3& wp) {
    Route r;
    r.dest = wp;
    std::vector<V3> pts;
    pts.push_back(car);
    V3 cur = car, dir = norm(flat(carFwd));
    if (len(dir) < 0.5f) dir = norm(flat(wp - car));
    float walked = 0.f;
    const float S0 = S.nodeStep;
    const float maxTurnCos = cosf(110.f * kDeg);
    for (int step = 0; step < 80 && walked < S.routeLength; step++) {
        r.steps++;
        V3 toWp = norm(flat(wp - cur));
        if (dist2d(cur, wp) < S0 * 1.5f) {
            pts.push_back(V3(wp.x, wp.y, cur.z));
            r.endsAtDest = true;
            break;
        }
        V3 probe = cur + dir * S0;
        V3 bestP; float bestScore = 1e30f; bool found = false;
        for (int n = 1; n <= 6; n++) {
            V3 node; float h;
            if (!roadNode(probe, probe + dir * 30.f, n, &node, &h)) break;
            V3 d = flat(node - cur);
            float L = len(d);
            if (L < S0 * 0.35f || L > S0 * 2.6f) continue;
            if (fabsf(node.z - cur.z) > 2.f + L * 0.25f) continue;  // a bridge over or a road under
            V3 nd = d * (1.f / L);
            float c = dot(nd, dir);
            if (c < maxTurnCos) continue;
            bool back = false;  // never walk back onto the route already walked
            for (size_t i = 0; i + 1 < pts.size(); i++) if (dist2d(pts[i], node) < S0 * 0.5f) { back = true; break; }
            if (back) continue;
            float turn = acosf(clampf(c, -1.f, 1.f));
            float score = turn * S.turnWeight - dot(nd, toWp) * S.goalWeight + fabsf(L - S0) / S0 * 0.2f;
            if (score < bestScore) { bestScore = score; bestP = node; found = true; }
        }
        if (!found) { if (pts.size() < 2) r.why = "no road found ahead"; break; }
        V3 nd = norm(flat(bestP - cur));
        walked += dist2d(cur, bestP);
        pts.push_back(bestP);
        cur = bestP;
        dir = nd;
    }
    if (pts.size() < 2) { if (r.why.empty()) r.why = "no road nodes"; return r; }

    // split long pieces, then round the corners a little (Chaikin), as GPS HUD does
    std::vector<V3> dense;
    for (size_t i = 0; i + 1 < pts.size(); i++) {
        int pieces = std::max(1, (int)ceilf(dist2d(pts[i], pts[i + 1]) / 4.f));
        for (int k = 0; k < pieces; k++) dense.push_back(lerp(pts[i], pts[i + 1], k / (float)pieces));
    }
    dense.push_back(pts.back());
    for (int pass = 0; pass < 2 && dense.size() >= 3; pass++) {
        std::vector<V3> o;
        o.push_back(dense.front());
        for (size_t i = 0; i + 1 < dense.size(); i++) { o.push_back(lerp(dense[i], dense[i + 1], 0.25f)); o.push_back(lerp(dense[i], dense[i + 1], 0.75f)); }
        o.push_back(dense.back());
        dense.swap(o);
    }
    r.pts = dense;
    r.cum.assign(r.pts.size(), 0.f);
    for (size_t i = 1; i < r.pts.size(); i++) r.cum[i] = r.cum[i - 1] + dist2d(r.pts[i - 1], r.pts[i]);
    r.length = r.cum.back();
    r.id = ++g_routeId;
    return r;
}

// =========================================================================================== objects

struct Slot { Object e; int model = 0; bool owned = false; bool shown = false; int alpha = -1; };
std::vector<Slot> g_pool;
const int kPoolMax = 40;   // arrows / signs
bool g_eulerChecked = false;

bool modelReady(int m) {
    if (m < 0 || m >= (int)g_models.size() || !g_models[m].key) return false;
    ModelInfo& mi = g_models[m];
    if (!mi.ready && modelDims(mi.key, &mi.mn, &mi.mx)) {
        mi.ready = true;
        logf("model %s: min (%.3f %.3f %.3f) max (%.3f %.3f %.3f)", mi.name.c_str(), mi.mn.x, mi.mn.y, mi.mn.z, mi.mx.x, mi.mx.y, mi.mx.z);
    }
    return mi.ready;
}
int modelIndexOf(uint64_t key) {
    for (size_t i = 0; i < g_models.size(); i++) if (g_models[i].key && g_models[i].key == key) return (int)i;
    return -1;
}
int countModel(int m) {
    int n = 0;
    for (auto& s : g_pool) n += s.model == m;
    return n;
}
// whether the pool takes one more object
bool roomFor(int) { return (int)g_pool.size() < kPoolMax; }

struct Spare { uint64_t key, a, b; };
std::vector<Spare> g_spare;  // hidden objects of models the settings don't use now (they can't be deleted)

std::string poolPath() {
    char t[MAX_PATH];
    GetTempPathA(MAX_PATH, t);
    return std::string(t) + "GpsArrows.pool";
}
void savePool() {
    FILE* f = fopen(poolPath().c_str(), "w");
    if (!f) return;
    for (auto& s : g_pool)
        fprintf(f, "%016llX %016llX %016llX\n", (unsigned long long)g_models[s.model].key, (unsigned long long)s.e.a, (unsigned long long)s.e.b);
    // objects of models no longer used stay listed, so a later load with those models can take them back
    for (auto& k : g_spare) fprintf(f, "%016llX %016llX %016llX\n", (unsigned long long)k.key, (unsigned long long)k.a, (unsigned long long)k.b);
    fclose(f);
}

void hideSlot(Slot& s, const V3& parkNear) {
    if (!s.shown) return;
    ENTITY::SET_ENTITY_VISIBLE(s.e, FALSE);
    ENTITY::SET_ENTITY_COORDS_NO_OFFSET(s.e, toVec(V3(parkNear.x, parkNear.y, parkNear.z - 40.f)), FALSE, FALSE, FALSE, 0.f);
    s.shown = false;
}

void prepareObject(Object o, const V3& park, int) {
    if (S.tint >= 0) OBJECT::SET_OBJECT_TINT_INDEX(o, S.tint);
    // GRAPHICS::_SET_HIGHLIGHT_FOR_ENTITY (0xD770CEF9B796C4AF: entity, on, colour): sets the entity's highlight
    // render flag and the game's single highlight colour (floats, kept as given)
    float k = S.hlBright / 255.f;
    vh::invoke<void>(0xD770CEF9B796C4AFull, o, S.highlight, toVec(V3(S.hlR * k, S.hlG * k, S.hlB * k)));
    if (S.lightIntensity > 0.f) {  // the model's own lights (if it has any), recoloured and brightened
        // 0xE2F865451423ED79 is ENTITY::SET_ENTITY_LIGHTS; its flag means "lights off" (FALSE: on)
        ENTITY::_SET_ENTITY_LIGHTS_ENABLED(o, FALSE);
        GRAPHICS::_SET_LIGHTS_COLOR_FOR_ENTITY(o, S.lightR, S.lightG, S.lightB);
        GRAPHICS::_SET_LIGHTS_INTENSITY_FOR_ENTITY(o, S.lightIntensity);
    }
    ENTITY::FREEZE_ENTITY_POSITION(o, TRUE);
    ENTITY::SET_ENTITY_COLLISION(o, FALSE, FALSE, FALSE);
    ENTITY::SET_ENTITY_LOD_DIST(o, 500);
    ENTITY::SET_ENTITY_VISIBLE(o, FALSE);
    ENTITY::SET_ENTITY_COORDS_NO_OFFSET(o, toVec(V3(park.x, park.y, park.z - 40.f)), FALSE, FALSE, FALSE, 0.f);
}

// Takes back the objects a previous load of this plugin left (hot reload), and anything else it can't use stays hidden.
void adoptPool(const V3& park) {
    FILE* f = fopen(poolPath().c_str(), "r");
    if (!f) return;
    unsigned long long k, a, b;
    int adopted = 0, gone = 0;
    while (fscanf(f, "%llx %llx %llx", &k, &a, &b) == 3) {
        Object o;
        o.a = a; o.b = b;
        if (!ENTITY::DOES_ENTITY_EXIST(o)) { gone++; continue; }
        int m = modelIndexOf(k);
        if (m < 0 || entityModel(o) != k || !roomFor(m)) {  // not used now: keep it hidden, and listed
            ENTITY::SET_ENTITY_VISIBLE(o, FALSE);
            ENTITY::SET_ENTITY_COORDS_NO_OFFSET(o, toVec(V3(park.x, park.y, park.z - 60.f)), FALSE, FALSE, FALSE, 0.f);
            if (entityModel(o) == k) g_spare.push_back({k, a, b});
            continue;
        }
        prepareObject(o, park, m);
        Slot s;
        s.e = o;
        s.model = m;
        g_pool.push_back(s);
        adopted++;
    }
    fclose(f);
    if (adopted || gone) logf("took back %d objects from the last load (%d no longer exist)", adopted, gone);
    savePool();
}

int freeSlot(int model) {
    for (size_t i = 0; i < g_pool.size(); i++) if (!g_pool[i].owned && g_pool[i].model == model) return (int)i;
    return -1;
}

// Spawns one more object of `model` (spawning waits a few frames, so at most one a frame). A spare object of that
// model, left by an earlier load, is taken first.
bool growPool(int model, const V3& park) {
    if (model < 0 || model >= (int)g_models.size() || !g_models[model].key || !roomFor(model)) return false;
    const ModelInfo& mi = g_models[model];
    Object o;
    bool got = false;
    for (size_t i = 0; i < g_spare.size() && !got; i++) {
        if (g_spare[i].key != mi.key) continue;
        o.a = g_spare[i].a; o.b = g_spare[i].b;
        g_spare.erase(g_spare.begin() + i);
        got = ENTITY::DOES_ENTITY_EXIST(o) != 0;
        i--;
    }
    if (!got && !spawnObject(mi.key, toVec(V3(park.x, park.y, park.z - 40.f)), &o)) {
        static int fails = 0;
        if (++fails <= 5) logf("spawnObject(%s) failed (the lines above say why)", mi.name.c_str());
        return false;
    }
    prepareObject(o, park, model);
    Slot s;
    s.e = o;
    s.model = model;
    g_pool.push_back(s);
    savePool();
    modelReady(model);
    return true;
}

// Orientation of a placed object of `model`: its tip axis along T, its face looking along F.
M3 orientation(const V3& T, const V3& F, int model) {
    const ModelInfo& mi = g_models[model];
    V3 t = norm(T), f = norm(F - t * dot(F, t));
    M3 world = M3::cols(t, f, cross(t, f));
    M3 local = M3::cols(mi.tip, mi.face, cross(mi.tip, mi.face));
    return world.mul(local.transpose());
}

void setPose(Object e, const V3& pos, const M3& R) {
    V3 eul = toEuler(R);
    ENTITY::SET_ENTITY_ROTATION(e, toVec(eul), 2, TRUE);
    ENTITY::SET_ENTITY_COORDS_NO_OFFSET(e, toVec(pos), FALSE, FALSE, FALSE, 0.f);
    if (!g_eulerChecked) {
        // read the axes back and compare; switch the Euler convention if the game builds rotations the other way
        V3 o = fromVec(ENTITY::GET_ENTITY_COORDS(e, FALSE));
        float err = 0.f;
        for (int a = 0; a < 3; a++) {
            V3 ax(a == 0, a == 1, a == 2);
            V3 w = fromVec(ENTITY::GET_OFFSET_FROM_ENTITY_IN_WORLD_COORDS(e, toVec(ax))) - o;
            err = std::max(err, len(w - R.col(a)));
        }
        logf("rotation check (convention %d): axis error %.3f", g_euler, err);
        if (err > 0.05f && g_euler == 0) {
            g_euler = 1;
            setPose(e, pos, R);
            return;
        }
        g_eulerChecked = true;
    }
}

// --------------------------------------------------------------------------------- placements

struct Placement {
    V3 road;      // route point on the road surface
    V3 pos;       // object position
    V3 up;
    M3 rot;
    V3 fwd;       // the route's heading there
    float s = 0;  // along the route, re-projected every frame
    int model = 0;
    bool posed = false;  // pos is worked out (needs the model's size, known once one is loaded)
    int slot = -1;
    int alpha = -1;      // last alpha given to the object
    float fade = 0.f;    // 0..1, toward 1 while kept, toward 0 once leaving
    bool leaving = false;
    V3 base;             // where it stands: the route point, or for a sign the roadside beside it
    float edge = -1.f;   // signs: the road's edge found this far right of the route (-1: none)
    V3 at;               // the model's anchor in the world (for the glow)
};
std::vector<Placement> g_places;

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

float signAngle(const Route& r, float s) {
    float a = signedTurn(headingAt(r, s), headingAt(r, std::min(s + S.signLook, r.length - 1.f)));
    float lim = S.signMaxAngle * kDeg;
    a = clampf(a, -lim, lim);
    if (S.signSnap) a = fabsf(a) < 30.f * kDeg ? 0.f : (a > 0 ? lim : -lim);
    return a;
}

// Signs: which sign the route's turn ahead calls for (-1: none there).
int signModelFor(const Route& r, float s) {
    float a = signedTurn(headingAt(r, s), headingAt(r, std::min(s + S.signLook, r.length - 1.f))) / kDeg;  // + left
    auto has = [](int m) { return m < (int)g_models.size() && g_models[m].key != 0; };
    int m;
    if (fabsf(a) >= S.turnDegrees) m = a > 0 ? 1 : 2;
    else if (fabsf(a) >= S.curveDegrees) m = a > 0 ? (has(3) ? 3 : 1) : (has(4) ? 4 : 2);
    else m = 0;
    return has(m) ? m : -1;
}

// The rotation of a placement (for its model), from its road point and heading.
void orient(const Route& r, Placement& p) {
    V3 up(0, 0, 1);
    if (S.style == 0) {
        V3 n = p.up;
        p.rot = orientation(norm(p.fwd - n * dot(p.fwd, n)), n, p.model);  // along the road, in its slope
    } else if (S.style == 1) {
        // the arrow faces back down the road, rotated toward where the route goes
        float a = signAngle(r, p.s);
        V3 left = norm(cross(up, p.fwd));
        p.rot = orientation(up * cosf(a) + left * sinf(a), -p.fwd, p.model);
    } else {
        p.rot = orientation(up, -p.fwd, p.model);  // a sign, upright, facing the driver
    }
}

// The position of a placement, once its model's size is known.
bool posePlacement(Placement& p) {
    if (!modelReady(p.model)) return false;
    const ModelInfo& mi = g_models[p.model];
    if (S.style == 0) {
        // bottom of the model `height` above the road, `sink` of its thickness under it
        V3 n = p.up;
        float lo = 1e9f, hi = -1e9f;
        for (int i = 0; i < 8; i++) {
            V3 c((i & 1) ? mi.mx.x : mi.mn.x, (i & 2) ? mi.mx.y : mi.mn.y, (i & 4) ? mi.mx.z : mi.mn.z);
            float h = dot(p.rot.apply(c), n);
            lo = std::min(lo, h); hi = std::max(hi, h);
        }
        V3 centre = p.rot.apply(mi.anchor());
        centre = centre - n * dot(centre, n);
        p.pos = p.road - centre + n * (-lo - (hi - lo) * S.sink + S.height);
    } else {
        p.at = p.base + V3(0, 0, S.height);
        p.pos = p.at - p.rot.apply(mi.anchor());
    }
    p.posed = true;
    return true;
}

// Signs: the roadside to the right of a route point. Steps right until the point is no longer road
// (IS_POINT_ON_ROAD), then `Side` further; the ground there gives the post's foot.
V3 roadside(const V3& road, const V3& fwd, float* edge) {
    *edge = -1.f;
    if (S.signCentre) return road;
    V3 right = norm(cross(fwd, V3(0, 0, 1)));
    auto onRoad = [&](float d) {
        V3 q = road + right * d + V3(0, 0, 0.3f);
        return PATHFIND::IS_POINT_ON_ROAD(toVec(q), Entity()) != 0;
    };
    if (onRoad(0.f))
        for (float d = 0.5f; d <= S.signMaxEdge; d += 0.5f)
            if (!onRoad(d)) { *edge = d - 0.25f; break; }
    V3 b = road + right * (*edge >= 0.f ? *edge + S.signSide : S.signNoEdge);
    float z; V3 n;
    if (roadSurface(b, &z, &n)) b.z = z;
    return b;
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
    p.up = S.style == 0 ? n : V3(0, 0, 1);
    p.model = S.style == 2 ? signModelFor(r, s) : 0;
    p.base = S.style == 2 && p.model >= 0 ? roadside(road, fwd, &p.edge) : road;
    if (p.model >= 0) {
        orient(r, p);
        posePlacement(p);
    }
    *out = p;
    return true;
}

float arrowStep(const Route& r, float s) {
    float maxTurn = S.curveTurnDegrees * kDeg;
    if (maxTurn <= 0.f) return S.spacing;
    float probe = std::min(S.spacing, r.length - s);
    if (probe < 0.5f) return S.spacing;
    auto change = [&](float a) {
        V3 h1 = headingAt(r, a), h2 = headingAt(r, a + probe);
        return fabsf(signedTurn(h1, h2));
    };
    float turn = std::max(change(s), change(s - probe));
    if (turn < 1e-3f) return S.spacing;
    float minStep = std::min(S.spacing, std::max(2.5f, S.spacing * 0.5f));
    return std::min(S.spacing, std::max(minStep, probe * maxTurn / turn));
}

void releasePlace(Placement& p, const V3& park) {
    if (p.slot >= 0 && p.slot < (int)g_pool.size()) {
        hideSlot(g_pool[p.slot], park);
        g_pool[p.slot].owned = false;
    }
    p.slot = -1;
}

void hideAll(const V3& park) {
    for (auto& p : g_places) releasePlace(p, park);
    g_places.clear();
    for (auto& s : g_pool) { hideSlot(s, park); s.owned = false; }
}

// =========================================================================================== frame

Route g_route;
ULONGLONG g_lastBuild = 0;
V3 g_lastBuildPos;
float g_speedExtra = 0.f;
std::atomic<bool> g_toggle{false}, g_debugToggle{false};  // set by onKey (another thread)
std::string g_status;
float g_s0 = 0.f;
double g_buildMs = 0;

// the game's route: the one shown (its points are in g_route) and the one asked for that has not loaded yet
int g_simShown = -1, g_simPending = -1;
ULONGLONG g_simAskedAt = 0;
V3 g_simAskWp;
bool g_simHasLead = false;  // the pending route starts at the road ahead of the car; g_simLeadCar is the car then
V3 g_simLeadCar;
bool g_simFailed = false;  // walk the roads instead, until the waypoint moves or 3 s pass
bool g_offRoute = false;

void dropGameRoutes() {
    if (g_simShown < 0 && g_simPending < 0) return;
    simDelete(g_simShown);
    simDelete(g_simPending);
    g_simShown = g_simPending = -1;
    saveRouteIds(-1, -1);
}

// Asks for a new game route when needed and takes it once it has loaded. False: use the road walker this frame.
bool updateGameRoute(const V3& car, const V3& carFwd, float speed, const V3& wp, ULONGLONG now) {
    // after a failure, ask again when the waypoint moves, or every 3 s (the game may not have the road nodes
    // around the car loaded yet: then the planner returns nothing, though the minimap's GPS has a route)
    if (g_simFailed && (dist2d(wp, g_simAskWp) > 5.f || now - g_simAskedAt > 3000)) g_simFailed = false;
    if (g_simFailed) return false;
    bool wpMoved = dist2d(wp, g_simAskWp) > 5.f;
    bool have = g_simShown >= 0 && g_route.fromGame && g_route.pts.size() >= 2;
    if (g_simPending < 0 && (!have || wpMoved || (g_offRoute && now - g_simAskedAt > 1500))) {
        V3 to = wp;
        float gz; V3 n;
        if (groundAt(wp.x, wp.y, 1000.f, &gz, &n)) to.z = gz;
        // the planner ignores which way the car faces: when moving, plan from the road ahead, so the route
        // doesn't start with a U-turn behind the car (the game's GPS doesn't either)
        V3 from = car;
        g_simHasLead = false;
        V3 f = norm(flat(carFwd));
        if (speed > 3.f && len(f) > 0.5f) {
            float lead = clampf(speed * 1.5f, 15.f, 50.f);
            V3 probe = car + f * lead, node;
            float h;
            if (roadNode(probe, probe + f * 30.f, 1, &node, &h)) {
                V3 d = flat(node - car);
                float L = len(d);
                if (L > 8.f && L < lead + 25.f && dot(d * (1.f / L), f) > 0.8f && fabsf(node.z - car.z) < 3.f + 0.2f * L) {
                    from = node;
                    g_simHasLead = true;
                    g_simLeadCar = car;
                }
            }
        }
        g_simPending = simCreate(from, to);
        g_simAskedAt = now;
        g_simAskWp = wp;
        g_offRoute = false;
        saveRouteIds(g_simShown, g_simPending);
        if (S.debug)
            logf("asked the game for a route (%d) from (%.0f %.0f)%s to (%.0f %.0f)", g_simPending, from.x, from.y,
                 g_simHasLead ? " on the road ahead" : "", to.x, to.y);
    }
    if (g_simPending >= 0) {
        if (simLoaded(g_simPending)) {
            LARGE_INTEGER a, b, fq;
            QueryPerformanceCounter(&a);
            Route nr = sampleSimRoute(g_simPending, g_simAskWp, g_simHasLead ? &g_simLeadCar : nullptr);
            QueryPerformanceCounter(&b);
            QueryPerformanceFrequency(&fq);
            g_buildMs = (b.QuadPart - a.QuadPart) * 1000.0 / fq.QuadPart;
            if (nr.pts.size() >= 2) {
                simDelete(g_simShown);
                g_simShown = g_simPending;
                g_route = nr;
                if (S.debug) logf("game route %d: %.0f m, %d points, read in %.2f ms", g_simShown, nr.length, (int)nr.pts.size(), g_buildMs);
            } else {
                simDelete(g_simPending);
                logf("the game's route came back empty: walking the roads to this waypoint");
                g_simFailed = true;
            }
            g_simPending = -1;
            saveRouteIds(g_simShown, -1);
        } else if (now - g_simAskedAt > 5000) {
            simDelete(g_simPending);
            g_simPending = -1;
            saveRouteIds(g_simShown, -1);
            if (!have) { logf("the game's route did not load in 5 s: walking the roads to this waypoint"); g_simFailed = true; }
        }
    }
    if (g_simFailed) return false;
    return true;
}

// ------------------------------------------------------------------ the minimap's own GPS route (Source=Gps)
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
    r.endsAtDest = true;
    r.fromGame = true;
    r.fromGps = true;
    r.steps = (int)r.pts.size();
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

// where update()'s time goes, for the debug log: route, keeping arrows, new arrows, objects, the rest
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
    Ped me = PLAYER::PLAYER_PED_ID();
    V3 park = fromVec(ENTITY::GET_ENTITY_COORDS(me, FALSE));
    if (!shouldShow(&veh, &why)) {
        hideAll(park);
        g_route = Route();
        dropGameRoutes();
        g_simAskWp = V3(1e9f, 1e9f, 0);
        g_simFailed = false;
        g_status = why;
        return;
    }
    lapStart();
    ULONGLONG now = GetTickCount64();
    V3 car = fromVec(ENTITY::GET_ENTITY_COORDS(veh, FALSE));
    V3 carFwd = fromVec(ENTITY::GET_ENTITY_FORWARD_VECTOR(veh));
    // the map waypoint; without one, the minimap's GPS route if there is one (a mission's destination, say)
    bool hasWp = HUD::IS_WAYPOINT_ACTIVE();
    V3 wp = hasWp ? fromVec(MAP::_GET_WAYPOINT_COORDS()) : V3();
    park = car;
    bool gps = S.routeSource == 2 && updateGpsRoute(car, wp, hasWp, now);
    if (!hasWp) {
        if (!gps) {
            hideAll(park);
            g_route = Route();
            dropGameRoutes();
            g_simAskWp = V3(1e9f, 1e9f, 0);
            g_simFailed = false;
            g_status = S.routeSource == 2 ? "no waypoint or GPS route" : "no waypoint";
            return;
        }
        wp = g_route.dest;
    }

    if (dist2d(car, wp) < S.arriveDistance) { hideAll(park); g_status = "arrived"; return; }

    // the pool: one object per frame at most (spawning waits a few frames). One arrow model is spawned ahead of
    // need; the signs as placements ask for them, below.
    bool spawned = false;
    if (S.style == 0 || S.style == 1) {
        int want = std::min(30, (int)ceilf(S.maxCount * 1.6f));
        if (countModel(0) < want && freeSlot(0) < 0) spawned = growPool(0, park);
        if (!modelReady(0)) { g_status = countModel(0) == 0 ? "spawning the arrow model" : "loading the model"; return; }
    }

    if (gps) dropGameRoutes();  // the planner's routes aren't needed while the minimap's is there
    else if (g_route.fromGps) g_route = Route();
    bool game = gps || (S.gameRoute && updateGameRoute(car, carFwd, ENTITY::GET_ENTITY_SPEED(veh), wp, now));
    if (!game && g_route.fromGame) g_route = Route();
    // walk the road again when the car has moved or the route ran short
    bool due = g_route.pts.size() < 2 ? now - g_lastBuild > 300 : now - g_lastBuild >= (ULONGLONG)S.refreshMs &&
              (dist2d(car, g_lastBuildPos) >= S.rebuildDistance || now - g_lastBuild > 1500);
    if (!game && due) {
        LARGE_INTEGER a, b, fq;
        QueryPerformanceCounter(&a);
        g_route = buildRoute(car, carFwd, wp);
        QueryPerformanceCounter(&b);
        QueryPerformanceFrequency(&fq);
        g_buildMs = (b.QuadPart - a.QuadPart) * 1000.0 / fq.QuadPart;
        g_lastBuild = now;
        g_lastBuildPos = car;
    }
    if (g_route.pts.size() < 2) {
        hideAll(park);
        g_status = game ? "waiting for the game's route" : "no route: " + g_route.why;
        return;
    }
    const Route& r = g_route;
    lap(0);

    // the car: near where it was along this route last frame (a full search on a new route, or when that misses)
    float s0 = 0.f, off = 1e30f;
    static int s0Route = -1;
    if (r.id == s0Route) project(r, car, &s0, &off, g_s0 - 150.f, g_s0 + 400.f);
    if (r.id != s0Route || off > 20.f) project(r, car, &s0, &off);
    s0Route = r.id;
    g_s0 = s0;
    if (off > 20.f) { g_lastBuild = 0; g_offRoute = true; g_status = "off the route"; hideAll(park); return; }

    float dt = clampf(MISC::GET_FRAME_TIME(), 0.f, 0.2f);
    float speed = ENTITY::GET_ENTITY_SPEED(veh);
    g_speedExtra += (std::max(0.f, speed) * S.speedLookahead - g_speedExtra) * (1.f - expf(-dt * 1.5f));
    float maxDist = std::max(S.maxDistance, std::min(S.maxDistance + g_speedExtra, S.speedMaxDistance));
    int nominal = S.maxCount + (int)ceilf((maxDist - S.maxDistance) / S.spacing);
    int maxCount = std::min(S.style == 2 ? kPoolMax : countModel(0) + 1, std::min(30, (int)ceilf(nominal * 1.6f)));
    float end = std::min(s0 + maxDist, r.endsAtDest ? r.length - 3.f : r.length - 1.f);

    // keep every arrow still on the route and in range (an arrow keeps its world position); one that is not
    // fades out, then goes
    for (int i = (int)g_places.size() - 1; i >= 0; i--) {
        Placement& p = g_places[i];
        float ps, pd;
        project(r, p.road, &ps, &pd, s0 - 100.f, end + S.spacing + 100.f);  // arrows are only kept in this stretch
        p.s = ps;
        if (p.leaving) continue;
        if (pd > 2.f || ps < s0 + S.keepDistance || ps > end + S.spacing) {
            if (p.slot < 0 || !S.fade || pd > 2.f) { releasePlace(p, park); g_places.erase(g_places.begin() + i); }
            else p.leaving = true;
            continue;
        }
        if (S.style == 1) {  // a floating arrow re-aims as the route ahead of it changes
            M3 old = p.rot;
            orient(r, p);
            if (len(p.rot.col(0) - old.col(0)) + len(p.rot.col(1) - old.col(1)) > 0.08f) {
                if (posePlacement(p) && p.slot >= 0) setPose(g_pool[p.slot].e, p.pos, p.rot);
            } else {
                p.rot = old;  // too small a change to move it
            }
        } else if (S.style == 2) {  // a sign changes when the route ahead of it does (a new route, say)
            int m = signModelFor(r, ps);
            if (m != p.model) {
                releasePlace(p, park);
                p.model = m;
                p.posed = false;
                p.alpha = -1;
                p.fade = 0.f;
                if (m >= 0) { p.base = roadside(p.road, p.fwd, &p.edge); orient(r, p); posePlacement(p); }
            }
        }
    }
    std::sort(g_places.begin(), g_places.end(), [](const Placement& a, const Placement& b) { return a.s < b.s; });
    int kept = 0;
    const Placement* last = nullptr;  // the furthest kept arrow
    for (auto& p : g_places) {
        if (p.leaving) continue;
        if (kept >= maxCount) { p.leaving = true; continue; }
        kept++;
        last = &p;
    }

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
    // objects for placements that have none (nearest first); a sign model with no free object spawns one
    for (auto& p : g_places) {
        if (p.slot >= 0 || p.model < 0 || p.leaving) continue;
        int i = freeSlot(p.model);
        if (i < 0) {
            if (S.style == 2 && !spawned) spawned = growPool(p.model, park);
            continue;
        }
        if (!p.posed && !posePlacement(p)) continue;
        Slot& sl = g_pool[i];
        sl.owned = true;
        p.slot = i;
        p.alpha = -1;
        setPose(sl.e, p.pos, p.rot);
        if (!sl.shown) { ENTITY::SET_ENTITY_VISIBLE(sl.e, TRUE); sl.shown = true; }
    }

    lap(3);
    // fade in when placed, out when leaving, over FadeTimeMs. Never left part see-through: the game draws a
    // see-through prop dithered, and with DLSS / TAA that shimmers, worst when standing still.
    float step = S.fade ? dt * 1000.f / S.fadeTimeMs : 1.f;
    for (int i = (int)g_places.size() - 1; i >= 0; i--) {
        Placement& p = g_places[i];
        if (p.slot < 0) {
            if (p.leaving) g_places.erase(g_places.begin() + i);
            continue;
        }
        p.fade = clampf(p.fade + (p.leaving ? -step : step), 0.f, 1.f);
        if (p.leaving && p.fade <= 0.f) { releasePlace(p, park); g_places.erase(g_places.begin() + i); continue; }
        int alpha = (int)roundf(p.fade * 255.f);
        if (alpha == p.alpha) continue;
        Object e = g_pool[p.slot].e;
        if (alpha >= 255) ENTITY::RESET_ENTITY_ALPHA(e);  // back to the ordinary opaque draw
        else ENTITY::SET_ENTITY_ALPHA(e, alpha, FALSE);
        p.alpha = alpha;
    }

    // glow on the nearest few
    if (S.glow) {
        int lights = 0;
        for (auto& p : g_places) {
            if (lights >= S.glowMaxLights) break;
            if (p.slot < 0) continue;
            float dim = p.fade;
            if (dim < 0.02f) continue;
            lights++;
            V3 l;
            if (S.style == 0) l = p.road + p.up * (S.height + S.glowOffset + 0.3f);
            else l = p.at - p.fwd * S.glowOffset;
            GRAPHICS::DRAW_LIGHT_WITH_RANGE(toVec(l), S.glowR, S.glowG, S.glowB, S.glowRange, S.glowIntensity * dim);  // range, then intensity
        }
    }
    lap(4);
    char st[200];
    if (r.fromGps)
        snprintf(st, sizeof(st), "minimap route (GPS slot %d): %.0f m, at %.0f m (%.1f m off), %d arrows, pool %d", g_gpsSlot,
                 r.length, s0, off, (int)g_places.size(), (int)g_pool.size());
    else if (r.fromGame)
        snprintf(st, sizeof(st), "game route %d: %.0f m, at %.0f m (%.1f m off), %d arrows, pool %d, read %.2f ms%s", g_simShown, r.length, s0,
                 off, (int)g_places.size(), (int)g_pool.size(), g_buildMs, g_simPending >= 0 ? ", new one asked for" : "");
    else
        snprintf(st, sizeof(st), "walked route %.0f m (%d nodes%s), at %.0f m, %d arrows, pool %d, walk %.2f ms",
                 r.length, r.steps, r.endsAtDest ? ", reaches the waypoint" : "", s0, (int)g_places.size(), (int)g_pool.size(), g_buildMs);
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

// GpsArrows.ini was saved: hide everything, forget the objects (their references stay in the pool file), read the
// settings again and take the objects back as a fresh load would.
void reloadSettings() {
    Ped me = PLAYER::PLAYER_PED_ID();
    V3 park = me.valid() ? fromVec(ENTITY::GET_ENTITY_COORDS(me, FALSE)) : V3();
    hideAll(park);
    dropGameRoutes();
    g_route = Route();
    g_simAskWp = V3(1e9f, 1e9f, 0);
    g_simFailed = false;
    if (!g_pool.empty() || !g_spare.empty()) savePool();
    g_pool.clear();
    g_spare.clear();
    loadSettings();
    logf("GpsArrows.ini changed: settings read again");
}

void scriptMain() {
    loadSettings();
    bool adopted = false;
    ULONGLONG lastLog = 0, lastIniCheck = 0;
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
                adopted = false;
            }
        }
        if (!adopted && me.valid()) {
            adoptPool(fromVec(ENTITY::GET_ENTITY_COORDS(me, FALSE)));
            freeLeftRoutes();
            adopted = true;
        }
        if (g_toggle) {
            g_toggle = false;
            S.enabled = !S.enabled;
            showNotification(S.enabled ? "GPS arrows on" : "GPS arrows off");
        }
        if (g_debugToggle) { g_debugToggle = false; S.debug = !S.debug; }
        if (adopted) {  // timed: the plugin's share of each frame, on the debug line
            LARGE_INTEGER a, b, fq;
            QueryPerformanceCounter(&a);
            update();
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
                logf("  time over 3 s: route %.1f ms, keeping arrows %.1f, new arrows %.1f, objects %.1f, rest %.1f; %s",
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
                    V3 at = p.slot >= 0 ? fromVec(ENTITY::GET_ENTITY_COORDS(g_pool[p.slot].e, FALSE)) : V3();
                    logf("  arrow %d s=%.1f want (%.1f %.1f %.1f) is (%.1f %.1f %.1f) slot %d alpha %d/%d exists %d", (int)i, p.s,
                         p.pos.x, p.pos.y, p.pos.z, at.x, at.y, at.z, p.slot, p.alpha,
                         p.slot >= 0 ? ENTITY::GET_ENTITY_ALPHA(g_pool[p.slot].e) : -1,
                         p.slot >= 0 ? (int)ENTITY::DOES_ENTITY_EXIST(g_pool[p.slot].e) : -1);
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
