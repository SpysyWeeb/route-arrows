// Route Arrows (RouteArrows.asi): a ViceHook plugin that keeps the game's own race chevrons lying on the road along the
// GPS route ahead as you drive, with dimmer ones where a later part of the route passes nearby, and logs what they do.
// For one game build only (GTA VI Xbox Series 1794606036). Its own script (solo.inc) ticks it every frame and draws its
// menu, whose tabs hold each kind of route's settings, kept in RouteArrows.ini. All game work happens in the tick, but
// for hiding arrows that are still out when the plugin is freed (DllMain) and taking them away when the guard stops it
// after faults: the rows' setters only store a value or mark what the tick has to do.
#define NOMINMAX
#define WIN32_LEAN_AND_MEAN
#ifndef ROUTE_PENGVIN
#define ROUTE_PENGVIN 0  // 1: the PengVIn mod (pengvin/route_arrows.cpp), 0: the ViceHook plugin
#endif
#if ROUTE_PENGVIN
#define ROUTE_HOST "PengVIn"
#else
#define ROUTE_HOST "ViceHook"
#endif
#include "nativecaller.h"  // ViceHook SDK: vh::invoke, nativeExists, getGameBase, getGameVersion
#include "probe_core.h"
#include "solo_core.h"
#include "line_read.h"
#include "line_hints.h"

#include <algorithm>
#include <cmath>
#include <cstdarg>
#include <cstddef>
#include <cstdio>
#include <cstring>
#include <initializer_list>
#include <iterator>
#include <utility>
#include <vector>

#if defined(__clang__)
#define PRINTF_LIKE(f, a) __attribute__((format(printf, f, a)))
#else
#define PRINTF_LIKE(f, a)
#endif

namespace {

// ---- this game build ------------------------------------------------------------------------------------------------
constexpr uint32_t kBuild = 1794606036u;
constexpr char kVersion[] = "0.10.1";  // the menu's and the log banner's
// The design this build carries out: it tells the builds of one version apart in the log (the banner's and the height
// log's line at a start only).
constexpr char kBuildStamp[] = "119";
constexpr uintptr_t kGpsPtrRva = 0x7BC7E88, kGpsManagerRva = 0x7457D40;
// Slot array pointer in the GPS manager; point count and points (x, y, z, w floats) in a slot; the byte that says how
// the game plans the slot's route: kGpsThroughPoints, through a list of points, is a race's (its checkpoints).
constexpr uintptr_t kGpsSlots = 0x30, kGpsCount = 0x10, kGpsPoints = 0xA0, kGpsKind = 0x2F990;
constexpr int32_t kGpsMaxCount = 2559;
// The slots lie one after another, kGpsSlotSize apart, and the game finds slot k by its place alone: the dword a slot
// begins with is not its number (0x43000001 in slot 1). Slot 0 holds the route to the player's waypoint, slot 1 the
// route to a mission's objective (the game's blip route); in a race slot 1 holds its whole course and slot 2 the way to
// its next checkpoint (line_read.h). The manager holds how many slots there are in the word after the array's
// pointer: 4, read from the running game on 2026-12-15.
constexpr uintptr_t kGpsSlotCount = 0x38, kGpsSlotSize = 0x2FB90;
constexpr int kGpsSlotsMost = 8;  // a count beyond this is not believed
// The game's radio object, which keeps the beat of the music that can be heard (the radio's songs), as the game works
// it out for the track from its audio update: its address is the 8-byte value at kRadioPtrRva (0 before the game has
// made it). In it, for this build: the number of radio stations (int, what GET_NUM_UNLOCKED_RADIO_STATIONS returns),
// the seconds to the next beat and the beats a minute (floats), the beat in the bar (int, 1 to 4), and a byte that is
// 1 while those three are current. With the radio off it can stay 1 while they stand still (probe::beatRuns). Read from
// the program and seen in the running game.
constexpr uintptr_t kRadioPtrRva = 0xAB5CDF8;
constexpr uintptr_t kRadioStations = 0x964, kRadioToNext = 0x968, kRadioBpm = 0x96C, kRadioInBar = 0x970,
                    kRadioCurrent = 0x974;
constexpr int kRadioStationsMost = 64;  // a count of stations beyond this is not believed

// One table, so the ids the guard checks with nativeExists are exactly the ids called.
enum Nat { N_PLAYER_PED, N_IN_VEHICLE, N_VEHICLE_USING, N_COORDS, N_FRAME_TIME, N_GROUND, N_IN_AIR, N_COUNT };
struct NativeId { uint64_t id; const char* name; };
const NativeId kNatives[N_COUNT] = {
    {0x6471F11FF69D8A77ull, "PLAYER_PED_ID"},
    {0xE2DA35F466854298ull, "IS_PED_IN_ANY_VEHICLE"},
    {0xE5D157829F6B52FEull, "GET_VEHICLE_PED_IS_USING"},
    {0x6C660BB25792A0F9ull, "GET_ENTITY_COORDS"},
    {0xEB31C3C7A18DFDD6ull, "GET_FRAME_TIME"},
    {0x9CE61954D5D63565ull, "GET_GROUND_Z_AND_NORMAL_FOR_3D_COORD"},
    {0xB68DFF497791C813ull, "IS_ENTITY_IN_AIR"},
};
uint64_t nid(Nat n) { return kNatives[n].id; }

// The two that give a car's size, for carNose. They stay out of the guard's table: without them the arrows still run,
// and take the car's front as kNoseDefault.
enum SizeNat { S_ENTITY_MODEL, S_MODEL_BOX, S_COUNT };
const NativeId kSizeNatives[S_COUNT] = {
    {0x6DEF2C9A2589560Cull, "GET_ENTITY_MODEL"},
    {0x2FAB58182347222Aull, "GET_MODEL_DIMENSIONS"},
};
// The number of radio stations, for readBeat's check of the radio object. Out of the guard's table too: without it
// there is no beat, and the wave runs as Follows Speed.
const NativeId kStationsNative = {0xAF1FE2180E9DF134ull, "GET_NUM_UNLOCKED_RADIO_STATIONS"};
// Which way the car points (forwardOf). Out of the guard's table too: without it the arrow engine goes by how the car
// moves.
const NativeId kForwardNative = {0xA44F6468DBED263Full, "GET_ENTITY_FORWARD_VECTOR"};
// The two that tell what a line hits, for feelWalls. Out of the guard's table too: without them the arrows lie on the
// route even where that runs along a wall.
enum RayNat { R_LINE, R_RESULT, R_COUNT };
const NativeId kRayNatives[R_COUNT] = {
    {0x5CE1AA79C886F927ull, "START_EXPENSIVE_SYNCHRONOUS_SHAPE_TEST_LOS_PROBE"},
    {0xAEF704E212175383ull, "GET_SHAPE_TEST_RESULT"},
};

// ---- state ------------------------------------------------------------------------------------------------------------
HMODULE g_module = nullptr;
FILE* g_log = nullptr;
double g_qpcToSec = 0;
uintptr_t g_base = 0;
double g_prevTick = 0, g_tickInterval = 0;  // when the last tick began, and the interval since the one before it

int g_guard = 0;  // 0 not run yet, 1 passed, -1 failed
char g_blockReason[48];
// The game holds our chevron kind in its table of kinds: seen once per run of the plugin, after the guards. Until then
// nothing of the route arrows starts. At a cold start of the game the plugin may tick before the game has loaded its
// icon kinds, and arrows started then would keep the race's pink for the whole run.
bool g_iconsSeen = false;
double g_guardAt = 0;  // when the guards passed

// The Lane Changes and Pulse rows' choices, the kinds of route and one kind's values (Settings) are in solo_core.h,
// where the menu's rows and tabs are built from them too.
using solo::LaneChoice, solo::kLaneSmooth, solo::kLaneChoices, solo::kLaneLabels;
using solo::PulseChoice, solo::kPulseOff, solo::kPulseSteady, solo::kPulseSpeed, solo::kPulseMusic;
using solo::kPulseChoices, solo::kPulseLabels;
using solo::kRouteWaypoint, solo::kRouteMission, solo::kRouteRace, solo::kRouteKinds;
using solo::Settings;
// Each kind of route's values, by RouteKind, written only through the rows' setters.
Settings g_sets[kRouteKinds];
// The kind of the route the arrows follow: its values are the ones in effect, which the colour and the State row go by.
// It is the waypoint's at each start of the arrows and changes only at a tick that follows a route, so a moment without
// one keeps the values. The minimap shows the waypoint's route in Route Blue's colour, and a mission's and a race's in
// Race Pink's: the Colour row's defaults.
int g_routeKind = kRouteWaypoint;
const Settings& inEffect() { return g_sets[g_routeKind]; }
bool g_colourDirty = false;             // the colour in effect changed while the arrows are on: for the tick
bool g_rowsTouched = false;             // a row's setter ran: the tick starts the watch for standing still anew
const char* g_arrowsRefused = nullptr;  // why they could not start: tried again when a Show Arrows row is switched

// Route arrows: the game's own chevrons (icons.inc) laid along the GPS route ahead and taken away as the car passes
// them, and dimmer ones, the hints, on a later part of the route that passes near the car. What to do is decided in
// line_core.h and line_hints.h; line.inc reads the game and carries it out.
bool g_arrowsOn = false;
const char* const kOnFoot = "on foot";  // why the arrows are not wanted, as the log and the State row say it
const char* const kStopped = "stopped";
// The beat the log last gave, its tempo in tenths of a beat a minute (0: none; -1: nothing said yet) and its beats a
// wave, and when
int g_beatTenths = -1, g_beatBeats = 0;
double g_beatSaidAt = 0;
constexpr double kBeatSayEvery = 2.0;  // seconds: a line about the beat at most this often
// The radio object readBeat last checked (0: none yet), and whether it passed; whether the game has the stations
// native (0: not asked yet, 1: it has, -1: it has not).
uint64_t g_radioAt = 0;
bool g_radioOk = false;
probe::BeatPace g_beatPace;  // whether the beat it gives runs
int g_stationsNative = 0;
bool g_hasForward = false;  // whether the game has the forward vector: asked once, as the arrows start
bool g_canFeel = false;     // ...and the two that tell what a line hits
// The preset the chevron kind holds for this run of the arrows (colours, no kick): an index into probe::kIconPresets, or
// -1 while it holds the game's own (the race's pink, with the kick).
int g_kindHolds = -1;
// The car's front, how far ahead of its origin it is, for the entity the arrows follow (g_noseOf): asked of the game
// once each time that entity changes. g_noseIn brackets the two calls; g_noseBroken: one died, and the game is not
// asked again in this run of the plugin.
float g_nose = probe::kNoseDefault;
Entity g_noseOf{};
bool g_noseIn = false, g_noseBroken = false;

// ---- log, clock -----------------------------------------------------------------------------------------------------
void isoUtc(const SYSTEMTIME& t, char* out, size_t cap) {
    snprintf(out, cap, "%04u-%02u-%02uT%02u:%02u:%02u.%03uZ", unsigned(t.wYear), unsigned(t.wMonth), unsigned(t.wDay),
             unsigned(t.wHour), unsigned(t.wMinute), unsigned(t.wSecond), unsigned(t.wMilliseconds));
}

double nowSec() {
    LARGE_INTEGER t;
    QueryPerformanceCounter(&t);
    return double(t.QuadPart) * g_qpcToSec;
}

// Lines that can come many times a second, held (plogHeld) in a fixed buffer, and when it was last written out.
struct HeldLines {
    char text[32 * 1024];
    size_t used;
    double writtenAt;
};
HeldLines g_held{};
constexpr double kHeldEvery = 1.0;  // seconds: held lines are written out a second after the last write (arrowsTick)

// The held lines, written to the log with one write and one flush.
void heldOut() {
    if (!g_held.used) return;
    if (g_log) {
        fwrite(g_held.text, 1, g_held.used, g_log);
        fflush(g_log);
    }
    g_held.used = 0;
    g_held.writtenAt = nowSec();
}

// A line as plog writes it, held in g_held instead: written out with the others a second after the last write
// (arrowsTick), once three quarters of the buffer are used, before each of plog's lines (so the file's lines stay in
// time order; the arrows' last line in endArrows among them) and at the unload. Allocates nothing.
PRINTF_LIKE(1, 2) void plogHeld(const char* fmt, ...) {
    if (!g_log) return;
    char text[1024], stamp[32], line[sizeof text + sizeof stamp + 2];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(text, sizeof text, fmt, ap);
    va_end(ap);
    SYSTEMTIME t;
    GetSystemTime(&t);
    isoUtc(t, stamp, sizeof stamp);
    const int n = snprintf(line, sizeof line, "%s %s\n", stamp, text);
    if (n <= 0) return;
    if (size_t(n) > sizeof g_held.text - g_held.used) heldOut();
    std::memcpy(g_held.text + g_held.used, line, size_t(n));
    g_held.used += size_t(n);
    if (g_held.used >= sizeof g_held.text / 4 * 3) heldOut();
}

PRINTF_LIKE(1, 2) void plog(const char* fmt, ...) {
    if (!g_log) return;
    heldOut();  // the held lines first, so that the file's lines stay in time order
    char text[1024], stamp[32];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(text, sizeof text, fmt, ap);
    va_end(ap);
    SYSTEMTIME t;
    GetSystemTime(&t);
    isoUtc(t, stamp, sizeof stamp);
    fprintf(g_log, "%s %s\n", stamp, text);
    fflush(g_log);
}

FILE* openLogIn(const wchar_t* dir) {
    wchar_t path[1024];
    if (swprintf(path, 1024, L"%lsRouteArrows.log", dir) < 0) return nullptr;
    return _wfopen(path, L"a");
}

// The folder of RouteArrows.asi, with its closing backslash, into dir (cap characters): false when it cannot be found.
// Under ViceHook's plugin reload the plugin runs from a copy, but GetModuleFileNameW still gives its path in the mods
// folder.
bool asiFolder(wchar_t* dir, DWORD cap) {
    const DWORD n = GetModuleFileNameW(g_module, dir, cap);
    if (n == 0 || n >= cap) return false;
    wchar_t* slash = wcsrchr(dir, ROUTE_PENGVIN ? L'/' : L'\\');
    if (!slash) return false;
    slash[1] = 0;
    return true;
}

// ---- game memory: every read goes through readMem; the only writes: the chevron kind and our chevrons ----------------
// The chevron kind is the route arrows': its colour names and kicks, written by icons.inc's writeGameDword. A chevron
// of ours is moved by writing its slot's transform, and hidden at an unload by writing its strength, in icons.inc's
// iconWrite. A read is a plain copy, so nothing leaves the process (under Wine, ReadProcessMemory is a round trip to
// the wineserver). Before it the system is asked about the pages (pageQuery) only where no region found readable is
// kept: each region is asked for once and kept across ticks (probe::Regions, up to probe::kRegionsKept of them), so a
// tick in the steady state asks nothing. On Windows the question is a system call that takes the address space's lock.
// A read across two readable regions asks for both and passes. The regions kept are dropped, all of them, after any
// fault the guard (solo.inc) catches, at the stop after faults, at the unload and at a fresh start. A game thread may
// free a page after its region was kept: a read of it then faults, and the guard catches the fault and counts it, as it
// would one between a question and the copy.
probe::Regions g_regions;
struct PageAsks { int n; double sum, worst; };   // page queries: how many, their seconds in all, the slowest
PageAsks g_asksWindow{}, g_asksTotal{};          // per summary line; since the plugin started
// Once per start the log says what the queries took so far: kAsksSayAfter seconds after a tick's reads first asked.
constexpr double kAsksSayAfter = 5.0;
double g_asksFrom = -1;                          // when a tick's reads first asked; negative: not yet
bool g_asksSaid = false;                         // the log said it

// Every page query of the plugin, timed and counted: VirtualQuery, true when it filled *mbi.
bool pageQuery(uintptr_t at, MEMORY_BASIC_INFORMATION* mbi) {
    const double t0 = nowSec();
    const bool filled = VirtualQuery(reinterpret_cast<LPCVOID>(at), mbi, sizeof *mbi) == sizeof *mbi;
    const double took = nowSec() - t0;
    for (PageAsks* a : {&g_asksWindow, &g_asksTotal}) {
        ++a->n;
        a->sum += took;
        a->worst = std::max(a->worst, took);
    }
    return filled;
}

// The region holding `at` can be read (committed, no guard page, one of the readable protections): its bounds into
// [*lo, *hi). readMem's question, for probe::regionCover.
bool readablePage(uintptr_t at, uintptr_t* lo, uintptr_t* hi) {
    MEMORY_BASIC_INFORMATION mbi = {};
    if (!pageQuery(at, &mbi)) return false;
    const DWORD readable = PAGE_READONLY | PAGE_READWRITE | PAGE_WRITECOPY | PAGE_EXECUTE_READ |
                           PAGE_EXECUTE_READWRITE | PAGE_EXECUTE_WRITECOPY;
    if (mbi.State != MEM_COMMIT || (mbi.Protect & PAGE_GUARD) || !(mbi.Protect & readable)) return false;
    *lo = reinterpret_cast<uintptr_t>(mbi.BaseAddress);
    *hi = *lo + mbi.RegionSize;
    return true;
}

bool readMem(uintptr_t addr, void* out, size_t n) {
    if (!addr || addr + n < addr) return false;
    if (!probe::regionHolds(g_regions, addr, n) && !probe::regionCover(g_regions, addr, n, readablePage)) return false;
    std::memcpy(out, reinterpret_cast<const void*>(addr), n);
    return true;
}
template <class T> bool readVal(uintptr_t addr, T* out) { return readMem(addr, out, sizeof(T)); }

// ---- natives ----------------------------------------------------------------------------------------------------------
float frameTime() { return vh::invoke<float>(nid(N_FRAME_TIME)); }
Entity playerPed() { return vh::invoke<Entity>(nid(N_PLAYER_PED)); }
Vector3 coords(const Entity& e) { return vh::invoke<Vector3>(nid(N_COORDS), e, BOOL(FALSE)); }

Entity mover(const Entity& ped) {
    if (vh::invoke<BOOL>(nid(N_IN_VEHICLE), ped, BOOL(FALSE), BOOL(FALSE), BOOL(FALSE))) {
        const Entity v = vh::invoke<Entity>(nid(N_VEHICLE_USING), ped, BOOL(FALSE));
        if (v.valid()) return v;
    }
    return ped;
}
bool inAir(const Entity& e) { return vh::invoke<BOOL>(nid(N_IN_AIR), e) != FALSE; }
bool forwardOf(const Entity& e, probe::V3* dir) {
    if (!g_hasForward) return false;
    const Vector3 v = vh::invoke<Vector3>(kForwardNative.id, e);
    *dir = {v.x, v.y, v.z};
    return true;
}

// As Kerosene's groundZ, but from the given height: the native finds the ground below the point it is handed, and the
// ground's normal there (n: as the game gave it, read as three floats side by side). The normal's buffer has room for
// a vector written with each float in eight bytes, should the game write it so.
bool groundAt(float x, float y, float fromZ, float* z, probe::V3* n) {
    alignas(16) float found[4] = {};
    alignas(16) float normal[8] = {};
    if (!vh::invoke<BOOL>(nid(N_GROUND), Vector3{x, y, fromZ, 0.f}, reinterpret_cast<Any>(found), reinterpret_cast<Any>(normal)))
        return false;
    *z = found[0];
    *n = {normal[0], normal[1], normal[2]};
    return std::isfinite(*z);
}

// How far it is from `from` to the first of the map's own things that the line to `to` hits: false when it hits nothing.
// 1: the map alone, no cars and nobody. The last number of the first call and the result (2: it is there) are as
// Kerosene uses them. Each buffer has room for a vector written with each float in eight bytes.
bool lineHits(const Vector3& from, const Vector3& to, const Entity& but, double* metres) {
    const int test = vh::invoke<int>(kRayNatives[R_LINE].id, from, to, 1, but, 7);
    alignas(16) uint64_t hit[2] = {}, end[4] = {}, normal[4] = {}, entity[2] = {};
    const uint32_t state = vh::invoke<uint32_t>(kRayNatives[R_RESULT].id, test, reinterpret_cast<Any>(hit), reinterpret_cast<Any>(end),
                                                reinterpret_cast<Any>(normal), reinterpret_cast<Any>(entity), FALSE);
    if (state != 2 || !(hit[0] & 0xFF)) return false;
    float at[3];
    memcpy(at, end, sizeof at);
    *metres = std::hypot(double(at[0]) - from.x, double(at[1]) - from.y);
    return std::isfinite(*metres);
}

// ---- the music's beat -----------------------------------------------------------------------------------------------
// The beat of the music that can be heard, from the game's radio object: true with a beat that is sound
// (probe::beatSound). Called only while the Pulse row in effect is Follows Music, so with any other choice nothing
// of the object is read and the stations native is not called. The object is trusted only once its count of stations
// is what GET_NUM_UNLOCKED_RADIO_STATIONS returns, and 1 to kRadioStationsMost: checked once for each new address, a
// failed check logged once and not tried again for that address. The native is asked for when first needed; a game
// without it gives no beat (logged once). The beat itself is one read of the 16 bytes from kRadioToNext. The game
// writes them from its audio update, so a read can catch them between two writes.
bool readBeat(probe::Beat* out) {
    uint64_t at = 0;
    if (!readVal(g_base + kRadioPtrRva, &at) || !at) return false;
    if (at != g_radioAt) {
        g_radioAt = at;
        g_radioOk = false;
        if (g_stationsNative == 0) {
            g_stationsNative = nativeExists(kStationsNative.id) ? 1 : -1;
            if (g_stationsNative < 0)
                plog("route arrows: the music's beat cannot be read: the game has no %s; the wave runs as "
                     "Follows Speed",
                     kStationsNative.name);
        }
        if (g_stationsNative < 0) return false;
        int32_t held = 0;
        const bool read = readVal(at + kRadioStations, &held);
        const int stations = vh::invoke<int>(kStationsNative.id);
        g_radioOk = read && held == stations && held >= 1 && held <= kRadioStationsMost;
        if (!read)
            plog("route arrows: the music's beat cannot be read: the radio object's count of stations cannot be read "
                 "(the game has %d); the wave runs as Follows Speed",
                 stations);
        else if (!g_radioOk)
            plog("route arrows: the music's beat cannot be read: the radio object holds %d station(s), the game has "
                 "%d; the wave runs as Follows Speed",
                 int(held), stations);
    }
    if (!g_radioOk) return false;
    unsigned char raw[16];
    static_assert(kRadioCurrent - kRadioToNext < sizeof raw, "the beat lies within the one read");
    if (!readMem(at + kRadioToNext, raw, sizeof raw)) return false;
    float toNext = 0, bpm = 0;
    int32_t inBar = 0;
    std::memcpy(&toNext, raw, sizeof toNext);
    std::memcpy(&bpm, raw + (kRadioBpm - kRadioToNext), sizeof bpm);
    std::memcpy(&inBar, raw + (kRadioInBar - kRadioToNext), sizeof inBar);
    out->valid = raw[kRadioCurrent - kRadioToNext] == 1;
    out->toNext = toNext;
    out->bpm = bpm;
    out->inBar = inBar;
    return probe::beatSound(*out) && probe::beatRuns(g_beatPace, *out, nowSec());
}

// The log's line about the music's beat while the Pulse row in effect is Follows Music: when the beat comes, goes,
// or its tempo (to a tenth) or beats a wave change, at most one every kBeatSayEvery; a change within that is said once
// it is over, as it then is. beat: null with none.
void logBeat(const probe::Beat* beat, double now) {
    const int tenths = beat ? int(std::lround(beat->bpm * 10.0)) : 0;
    const int beats = beat ? probe::beatsAWave(beat->bpm) : 0;
    if ((tenths == g_beatTenths && beats == g_beatBeats) || now - g_beatSaidAt < kBeatSayEvery) return;
    g_beatTenths = tenths;
    g_beatBeats = beats;
    g_beatSaidAt = now;
    if (beat) plog("route arrows: the music's beat: %.1f a minute, a wave every %d beat(s)", tenths / 10.0, beats);
    else plog("route arrows: the music's beat: none (the wave runs as Follows Speed)");
}

// ---- guards -------------------------------------------------------------------------------------------------------------
// The game build is ViceHook's.
void runGuards() {
    const uint32_t gameBuild = getGameVersion();
    g_base = reinterpret_cast<uintptr_t>(getGameBase());
    const char* why = nullptr;
    if (gameBuild != kBuild) why = "wrong game build";
    else if (!g_base) why = "game base not found";

    char missing[640] = "";
    for (size_t i = 0, at = 0; i < N_COUNT; ++i) {
        if (nativeExists(kNatives[i].id) || at >= sizeof missing) continue;
        const int w = snprintf(missing + at, sizeof missing - at, "%s%s", at ? ", " : "", kNatives[i].name);
        at += w > 0 ? size_t(w) : 0;
    }
    if (!why && missing[0]) why = "native missing";

    g_guard = why ? -1 : 1;
    snprintf(g_blockReason, sizeof g_blockReason, "%s", why ? why : "");
    char banner[128];
    snprintf(banner, sizeof banner, "Route Arrows %s: guards %s%s", kVersion, why ? "failed: " : "passed", why ? why : "");
    plog("%s", banner);
    logLine(banner);

    plog("game build %u from " ROUTE_HOST " (need %u); game base 0x%llX", gameBuild, kBuild, (unsigned long long)g_base);
    if (missing[0]) plog("natives: %s", missing);
    else plog("natives: all %d present", int(N_COUNT));
}

// ---- the GPS route ------------------------------------------------------------------------------------------------------
bool saneGps(const float* q) { return std::fabs(q[0]) < 1e5f && std::fabs(q[1]) < 1e5f && std::fabs(q[2]) < 1e4f; }  // false for NaN too

// The game's route slots: where the first lies and how many there are. False, and not logged (the route arrows look
// every tick, and there may be no route system yet), when the manager check fails or either can't be read or makes no
// sense.
bool gpsSlots(uint64_t* first, int* slots) {
    uint64_t manager = 0;
    uint16_t n = 0;
    if (!readVal(g_base + kGpsPtrRva, &manager) || manager != g_base + kGpsManagerRva) return false;
    if (!readVal(manager + kGpsSlots, first) || !*first || !readVal(manager + kGpsSlotCount, &n) || n < 1 || n > kGpsSlotsMost) return false;
    *slots = n;
    return true;
}

// A slot's route as the choice of route needs it: the slot, its point count (0 when it holds no route: fewer than two
// points, a count that makes no sense, or a first point that makes none or can't be read), its first point and how the
// game plans it. Count and first point come in one read.
struct SlotLook {
    uint64_t at = 0;
    int32_t count = 0;
    probe::V3 first{};
    uint8_t kind = 0;
};
SlotLook lookSlot(uint64_t first, int k) {
    SlotLook l;
    l.at = first + uint64_t(k) * kGpsSlotSize;
    uint8_t head[kGpsPoints + 16 - kGpsCount];
    int32_t count = 0;
    float p[4];
    if (!readMem(l.at + kGpsCount, head, sizeof head)) return l;
    std::memcpy(&count, head, sizeof count);
    std::memcpy(p, head + (kGpsPoints - kGpsCount), sizeof p);
    if (count < 2 || count > kGpsMaxCount || !saneGps(p) || !readVal(l.at + kGpsKind, &l.kind)) return l;
    l.count = count;
    l.first = {p[0], p[1], p[2]};
    return l;
}

#include "icons.inc"  // the game's own icons: the chevrons the route arrows are made of

// ---- route arrows -------------------------------------------------------------------------------------------------------

// The request for one of our chevrons lying as pose says. A chevron is made from it, and a move writes its
// transform, which is laid out the same, into the chevron's slot.
IconDesc chevronDesc(const probe::ChevronPose& pose) {
    IconDesc d{};
    d.kind = kIconChevronB;
    const probe::V3* axes[3] = {&pose.x, &pose.y, &pose.z};
    float* rows[3] = {d.x, d.y, d.z};
    for (int a = 0; a < 3; ++a) {
        rows[a][0] = axes[a]->x;
        rows[a][1] = axes[a]->y;
        rows[a][2] = axes[a]->z;
    }
    d.at[0] = d.at[3] = pose.at.x;  // the game's own requests repeat x in the fourth place
    d.at[1] = pose.at.y;
    d.at[2] = pose.at.z;
    return d;
}

// How far the front of the entity the arrows follow is ahead of its origin: its model box's maxY, asked of the game once
// each time that entity changes; kNoseDefault when the box is outside the range it is believed in, or the game cannot
// be asked. It runs in the tick and logs one line per answer. GET_MODEL_DIMENSIONS writes two vectors, read as three
// floats side by side. Each buffer sits on a 16-byte boundary and, as groundAt's normal does, has room for a vector
// written with each float in eight bytes, should the game write it so. A call that died leaves g_noseIn set, for the
// next tick to find.
float carNose(const Entity& car) {
    if (g_noseIn) {
        g_noseIn = false;
        g_noseBroken = true;
        g_nose = probe::kNoseDefault;
        plog("route arrows: asking the game for the car's size failed; its front is taken as %.2f m ahead of its origin from now on",
             g_nose);
    }
    if (car == g_noseOf) return g_nose;
    g_noseOf = car;
    g_nose = probe::kNoseDefault;
    if (g_noseBroken || !nativeExists(kSizeNatives[S_ENTITY_MODEL].id) || !nativeExists(kSizeNatives[S_MODEL_BOX].id)) {
        plog("route arrows: the car's front is %.2f m ahead of its origin (the game was not asked)", g_nose);
        return g_nose;
    }
    alignas(16) float lo[8] = {}, hi[8] = {};
    g_noseIn = true;
    const uint64_t key = vh::invoke<uint64_t>(kSizeNatives[S_ENTITY_MODEL].id, car);
    vh::invoke<void>(kSizeNatives[S_MODEL_BOX].id, key, reinterpret_cast<Any>(lo), reinterpret_cast<Any>(hi));
    g_noseIn = false;
    const float front = hi[1];
    if (front >= probe::kNoseLeast && front <= probe::kNoseMost) {
        g_nose = front;
        plog("route arrows: the car's front is %.2f m ahead of its origin", g_nose);
    } else {
        plog("route arrows: the car's front is %.2f m ahead of its origin (the game's box gives %.2f, which is not believed)", g_nose, front);
    }
    return g_nose;
}

// The start's line for one kind of route: what its arrows will be, in the rows' words, or that its Show Arrows is off.
// The thickness is what the game is handed; whether its picture shows it no memory tells.
// The colour is the kind's own while the chevron kind could be set at the start, else the race's pink with its kick.
void logKindAtStart(int kind) {
    const Settings& s = g_sets[kind];
    const char* const route = solo::kKindNames[kind].route;
    if (!s.arrows) return plog("route arrows: on: on a %s route, none (its Show Arrows is off)", route);
    char stopped[48] = "not faded when stopped", wider[16] = "Off";
    if (s.stoppedAfter > 0) snprintf(stopped, sizeof stopped, "faded when stopped for %d s", s.stoppedAfter);
    if (s.wider) snprintf(wider, sizeof wider, "%dx", s.wider);
    plog("route arrows: on: on a %s route, the game's chevrons (kind %08X, size %.1f, tilt %d, pulse: %s) every %d m "
         "along the GPS route, to %d m ahead, in %s with %s kick; lead me back: %s, lane changes: %s; %s, %s; thickness %.2fx, "
         "transparency %d%%, wider on straights: %s, only at turns: %s",
         route, unsigned(kIconChevronB), s.size, s.tilt, kPulseLabels[s.pulse], s.spacing,
         solo::reachOf(s), g_kindHolds >= 0 ? probe::kIconPresets[s.colour].label : "the race's pink",
         g_kindHolds >= 0 ? "no" : "the", solo::kSwitchLabels[s.lead], kLaneLabels[s.lane],
         s.vehicleOnly ? "only in a vehicle" : "on foot too", stopped, s.thickness, s.transparency, wider, solo::kSwitchLabels[s.turnsOnly]);
}

// The arrows follow a route of another kind from this tick on: its values take over. The engine has them already; what
// is left is the colour. The watch for standing still is not started anew for it. One line in the log.
void followKind(int kind) {
    const bool colour = inEffect().colour != g_sets[kind].colour;
    g_routeKind = kind;
    g_colourDirty = g_colourDirty || colour;
    plog("route arrows: now on a %s route, with its values: colour changed %s", solo::kKindNames[kind].route, colour ? "yes" : "no");
}

#include "line.inc"  // the arrow engine on the game, and what drives it

// As a fresh start of the plugin: every setting as its row starts, nothing out, no region of the game's memory
// kept and no page query counted. Its one caller is the start (solo.inc), before the rows are handed
// the ini's values.
void resetState() {
    g_guard = 0;
    g_blockReason[0] = 0;
    g_iconsSeen = false;
    g_base = 0;
    g_prevTick = g_tickInterval = 0;
    for (int k = 0; k < kRouteKinds; ++k) {
        g_sets[k] = Settings{};
        g_sets[k].colour = solo::kColourDefaults[k];
    }
    g_colourDirty = g_rowsTouched = false;
    g_arrowsRefused = nullptr;
    g_arrowsOn = false;
    g_kindHolds = -1;
    g_routeKind = kRouteWaypoint;
    lineReset();  // g_iconBroken stays: a call into the game that failed is not tried again
    g_nose = probe::kNoseDefault;
    g_noseOf = Entity{};
    g_noseIn = g_noseBroken = false;  // the car's size may be asked for again in the next run
    probe::regionsDrop(g_regions);
    g_asksWindow = g_asksTotal = PageAsks{};
    g_asksFrom = -1;
    g_asksSaid = false;
}

// ---- the tick, the rows' setters, the State text ----------------------------------------------------------------------
void onTick() {
    const double t = nowSec();
    g_tickInterval = g_prevTick > 0 ? t - g_prevTick : 0.0;
    g_prevTick = t;
    try {
        if (g_guard == 0) {
            runGuards();
            g_guardAt = t;
            return;  // all else begins with the next tick
        }
        // Once the game holds our chevron kind (at once after a plugin reload; a cold start may tick before that): an
        // earlier run that the guard stopped for faults may have left the kind set for the route arrows, and one that
        // a plugin reload ended left its chevrons, hidden, in the game's icons: the kind goes back first (memory
        // only), then those chevrons go, before anything of this run's exists.
        uintptr_t kind = 0;
        if (g_guard == 1 && !g_iconsSeen && !kindDefinition(kIconChevronB, &kind)) {
            g_iconsSeen = true;
            plog("route arrows: the game holds our chevron kind, %.1f s after the guards passed", t - g_guardAt);
            setChevronKind(nullptr);
            iconSweep();
        }
        followRows();
        arrowsTick(t);
    } catch (...) {  // nothing C++ may leave the tick
        plog("unexpected error in the tick");
    }
}

// The rows' setters only store a value and mark what the tick has to do: none of them calls the game. The menu calls
// them (solo.inc's applyRow) for one kind of route (kind: a RouteKind): at the start with the ini's values, before the
// first tick's guards, and then at each change. The value goes into that kind's values; only a change of the values in
// effect (g_routeKind's) marks anything for the tick, and another kind's take effect when the arrows follow a route of
// that kind (followKind). A value outside its row's range, which the menu never hands out, changes no setting. Every
// call, whichever kind it is for and the first with the ini's value included, starts the watch for standing still anew,
// so that the arrows show while the user changes how they look, even standing.
void onArrowsRow(int kind, bool on) {
    g_rowsTouched = true;
    g_sets[kind].arrows = on;
    g_arrowsRefused = nullptr;  // a kind switched off, or on again: a start that was refused is tried again
}
// A new colour while the arrows are on and follow a route of its kind: the tick sets the chevron kind to it.
void onColour(int kind, int picked) {
    int& colour = g_sets[kind].colour;
    g_rowsTouched = true;
    if (picked < 0 || picked >= probe::kIconPresetCount || picked == colour) return;
    colour = picked;
    if (kind == g_routeKind) g_colourDirty = g_arrowsOn;
}
// A new way to pulse takes effect at the next tick: the wave's clock runs on from where it is, at the new pace, or with
// Follows Music and a beat is brought to the beat from there.
void onPulse(int kind, int picked) {
    g_rowsTouched = true;
    if (picked >= 0 && picked < kPulseChoices) g_sets[kind].pulse = picked;
}
// A new way to move over takes effect with the next move of the route: what is under way goes on as it began.
void onLane(int kind, int picked) {
    g_rowsTouched = true;
    if (picked >= 0 && picked < kLaneChoices) g_sets[kind].lane = picked;
}
// The switches the tick reads as it goes (Only In A Vehicle, Only At Turns, Lead Me Back). setting: the row's, in its kind's values.
void onSetting(bool& setting, bool on) {
    g_rowsTouched = true;
    setting = on;
}
// The numbers the tick reads as it goes. setting: the row's, in its kind's values; a whole one is 0 (Off, or no tilt), or
// least to most.
void onSetting(int& setting, int value, int least, int most) {
    g_rowsTouched = true;
    if (value == 0 || (value >= least && value <= most)) setting = value;
}
void onSetting(float& setting, float value, float least, float most) {
    g_rowsTouched = true;
    if (value >= least && value <= most) setting = value;
}

#include "solo.inc"

}  // namespace

#if !ROUTE_PENGVIN
// Attached: the script and the key handler are registered with ViceHook; nothing else happens before the script's
// first frame (solo.inc). Detached, by a plugin reload (Insert), the only way the plugin is freed while the game runs:
// both are unregistered, then a change in the menu not yet saved is written (file calls only), the route arrows hide
// what they can, and the log closes. Each of those three has its own flag, unset until the script's first frame has
// run, and the arrows are not touched before the game was seen to hold our chevron kind (after the guards, so its base
// is known): none was made. Nothing at all when the process is ending (reserved set): the game goes with all of it.
extern "C" BOOL WINAPI DllMain(HINSTANCE module, DWORD reason, LPVOID reserved) {
    if (reason == DLL_PROCESS_ATTACH) {
        g_module = module;
        scriptRegister(module, soloMain);
        keyboardHandlerRegister(soloKey);
        return TRUE;
    }
    if (reason != DLL_PROCESS_DETACH || reserved) return TRUE;
    keyboardHandlerUnregister(soloKey);
    scriptUnregister(module);
    if (g_unsaved) saveNow(false);
    if (g_iconsSeen) arrowsUnloaded();
    heldOut();  // the held lines, before the log closes
    if (g_log) fclose(g_log);
    g_log = nullptr;
    return TRUE;
}
#endif
