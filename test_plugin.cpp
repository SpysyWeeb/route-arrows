// The whole plugin over a made-up Windows (host/windows) and a made-up game: a straight road, a waypoint's route on it that comes back beside it, a car
// at 20 m/s and the game's icons. It sees a start, the arrows and the hints out, their kind of route switched off and on again, in a pause too, every row of each kind on its way from the menu to
// the engine, and the plugin's unload. What lies between is in the tests of the pieces: this one is for the order in which route_probe.cpp calls them.
#include "route_probe.cpp"
#include "made_up_game.h"

namespace {

int g_frame = 0;
float g_x = 40;  // the car's
bool g_paused = false;
int g_wrong = 0;
void check(bool holds, const char* what, int is) {
    if (!holds && ++g_wrong) std::printf("%.1f s: %s: %d\n", g_frame / 60.0, what, is);
}

// ---- the drive -----------------------------------------------------------------------------------------------------------------------------
void (*g_script)();
KeyboardHandler g_keys;
void setRow(int kind, int row, int position) { applyRow(kind, row, g_menu.pos[kind][row] = position); }
double has(const line::Rows& r, int row) {  // the engine's value of a row, in the menu's order
    const double all[] = {double(r.arrows), double(r.colour), r.size, r.thickness, r.transparency, r.tilt, double(r.pulse), r.reach,
                          r.spacing, double(r.wider), double(r.turnsOnly), double(r.lead), double(r.lane), r.hintsWithin, double(r.vehicleOnly), r.stoppedAfter};
    static_assert(std::size(all) == solo::kRowCount);
    return all[row];
}
bool coloured() { return !std::equal(g_kind, g_kindEnd, g_kindFirst.begin()); }
void frame() {
    ++g_frame;
    g_x += 20 / 60.f;
    if (g_frame == 120 || g_frame == 300) {
        const int hints = g_live.hints.drawer.icons;
        check(hints >= 20 && hints <= 26, "hints out, on the way back", hints);
        check(icons(0) - hints >= 39 && icons(0) - hints <= 40, "arrows out, one each 5 m of 200", icons(0) - hints);
        check(icons(1) >= 30, "shown whole, all but those at the ends", icons(1));
        check(coloured(), "the icons' kind has our colour", 0);
    }
    if (g_frame == 120) {
        check(besideWall(false) >= 6, "arrows beside the wall", besideWall(false));
        check(besideWall(true) == 0, "too near to the wall", besideWall(true));
    }
    // Every row, from the menu to the engine, with values that tell each kind of route from the two others: a row with two of them takes two rounds.
    // Behind them the waypoint's rows have the values they come with
    const bool sets = g_frame == 200 || g_frame == 210, looks = g_frame == 202 || g_frame == 212;
    for (int kind = 0; (sets || looks) && kind < kRouteKinds; ++kind)
        for (int row = 0; row < solo::kRowCount; ++row) {
            const int position = (solo::kRows[row].def + (g_frame < 210 ? 1 + kind : kind / 2)) % solo::kRows[row].count;
            if (sets) setRow(kind, row, position);
            else check(has(g_live.in.rows[kind], row) == solo::rowNumber(row, position), "the engine has another value (kind and row)", 100 * kind + row);
        }
    if (g_frame == 120) setRow(kRouteWaypoint, solo::kRowArrows, 0);
    if (g_frame == 180) {
        check(icons(0) == 0, "switched off, icons left", icons(0));
        setRow(kRouteWaypoint, solo::kRowArrows, 1);
    }
    if (g_frame == 214) g_paused = true;
    if (g_frame == 216)
        for (int kind = 0; kind < kRouteKinds; ++kind) setRow(kind, solo::kRowArrows, 0);
    if (g_frame == 219) {
        check(icons(0) == 0, "switched off in a pause, icons left", icons(0));
        for (int kind = 0; kind < kRouteKinds; ++kind) setRow(kind, solo::kRowArrows, 1);
        g_paused = false;
    }
    if (g_frame < 300) return;
    DllMain(nullptr, DLL_PROCESS_DETACH, nullptr);
    check(icons(0) > 0 && icons(1e-6f) == 0, "unloaded, icons that show", icons(1e-6f));
    check(!coloured(), "unloaded, the icons' kind is the game's again", 0);
    check(!g_script && !g_keys, "unloaded, and the game calls it no more", 0);
    std::printf(g_wrong ? "%d things are wrong\n" : "ok, a start, a switch and an unload\n", g_wrong);
    std::exit(g_wrong != 0);
}

uint64_t g_native, g_given[8], g_answer[2];
int g_givenCount;
}  // namespace

// ---- Windows and ViceHook ------------------------------------------------------------------------------------------------------------------
size_t VirtualQuery(LPCVOID, MEMORY_BASIC_INFORMATION* to, size_t size) {
    *to = {g_block, g_block, PAGE_READWRITE, kBlock, MEM_COMMIT, PAGE_READWRITE, 0};
    return size;
}
extern "C" void __cpuid(int out[4], int) { std::memset(out, 0, 4 * sizeof(int)); }
BOOL QueryPerformanceCounter(LARGE_INTEGER* to) { return to->QuadPart = 1000000000 + int64_t(g_frame) * 1000000 / 60, TRUE; }

void nativeInit(uint64_t id) { g_native = id, g_givenCount = 0; }
void nativePush64(uint64_t value) { g_given[g_givenCount++] = value; }
BOOL nativeExists(uint64_t) { return TRUE; }
uint64_t* nativeCall() {
    answerNative(g_native, g_given, g_answer, g_x, g_paused);
    return g_answer;
}
void scriptRegister(HMODULE, void (*script)()) { g_script = script; }
void scriptUnregister(HMODULE) { g_script = nullptr; }
void scriptWait(DWORD) { frame(); }
void keyboardHandlerRegister(KeyboardHandler keys) { g_keys = keys; }
void keyboardHandlerUnregister(KeyboardHandler) { g_keys = nullptr; }
void blockGameInput(uint32_t) {}
void drawRect(float, float, float, float, uint32_t) {}
void drawText(const char*, float, float, float, uint32_t, int) {}
void showNotification(const char* text) { std::printf("%s\n", text); }
void logLine(const char* text) { std::printf("%s\n", text); }
uint32_t getGameVersion() { return kBuild; }
uint32_t getHookVersion() { return 0; }
void* getGameBase() { return g_block; }

int main() {
    world();
    DllMain(nullptr, DLL_PROCESS_ATTACH, nullptr);
    g_script();
}
