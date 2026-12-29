// Route Arrows as a PengVIn mod (RouteArrows.so): the plugin's own sources, with the calls it makes of Windows and of
// ViceHook answered here and in windows.h by PengVIn's mod host. PengVIn calls the tick on the game's script thread, the
// keys on its input thread and the overlay on the thread that draws; the plugin's own code runs in the tick alone.
#define ROUTE_PENGVIN 1
#include "../route_probe.cpp"

namespace {

// ---- keys: noted on the input thread, handed to the plugin at the next tick -------------------------------------------
struct KeyEdge { uint8_t key; bool down; };
std::mutex g_edgesLock;
std::vector<KeyEdge> g_edges, g_edgesNow;
constexpr size_t kEdgesMost = 256;  // more than that between two ticks, as while the game loads, are not kept

bool onKey(uintptr_t, uint8_t key, bool down, uint16_t, uint8_t) {
    const std::lock_guard<std::mutex> lock(g_edgesLock);
    if (g_edges.size() < kEdgesMost || !down) g_edges.push_back({key, down});
    return false;  // the game gets it too, unless the open menu keeps it (blockGameInput)
}

// ---- the tick -----------------------------------------------------------------------------------------------------------
std::atomic<double> g_tickedAt{0};  // on nowSec's clock
bool g_begun = false;

uint32_t tick() {
    {
        const std::lock_guard<std::mutex> lock(g_edgesLock);
        g_edgesNow.swap(g_edges);
    }
    for (const KeyEdge& e : g_edgesNow) soloKey(e.key, 1, 0, FALSE, FALSE, FALSE, !e.down);
    g_edgesNow.clear();
    if (!g_begun) soloBegin();
    g_begun = true;
    // Start opens the pause menu, in which no tick comes, and PengVIn holds back what the last tick asked for until the next
    // one: our menu goes first, so that the D-pad, A and B work there.
    pengvin_pad_t pad{};
    if (g_menu.open && padSlot(&pad) >= 0 && pad.buttons & PENGVIN_PAD_MENU) g_menu.open = false;
    soloFrame();
    g_tickedAt = nowSec();
    return 0;  // again in the next frame
}

// The menu, as the last tick drew it. When the ticks stop, as in a pause, it goes.
constexpr double kStaleAfter = 0.25;  // seconds
void onOverlay(uintptr_t, const pengvin_overlay_t* surface) {
    g_viewW = int(surface->width);
    g_viewH = int(surface->height);
    const double at = g_tickedAt;  // (0 before the first tick, which also sets nowSec's clock up)
    if (at > 0 && nowSec() - at < kStaleAfter) pengvin::draw(surface);
}

// The game ends, and no tick comes any more: a change not saved yet, and the log.
void onShutdown(uintptr_t) {
    if (g_unsaved) saveNow(false);
    heldOut();
    if (g_log) std::fclose(g_log);
    g_log = nullptr;
}

// ---- natives -------------------------------------------------------------------------------------------------------------
uint64_t g_native, g_cells[32], g_results[4];
size_t g_cellCount;
bool g_nativeSaid = false;

// ---- the pad and the window, under the names the plugin looks them up by --------------------------------------------------
BOOL padStateNow(VhPad* out) {
    constexpr struct { uint32_t here; WORD there; } kButtons[] = {
        {PENGVIN_PAD_DPAD_UP, 0x1}, {PENGVIN_PAD_DPAD_DOWN, 0x2}, {PENGVIN_PAD_DPAD_LEFT, 0x4}, {PENGVIN_PAD_DPAD_RIGHT, 0x8},
        {PENGVIN_PAD_LEFT_SHOULDER, 0x100}, {PENGVIN_PAD_RIGHT_SHOULDER, 0x200}, {PENGVIN_PAD_A, 0x1000}, {PENGVIN_PAD_B, 0x2000}};
    pengvin_pad_t pad{};
    if (padSlot(&pad) < 0) return FALSE;
    *out = VhPad{};
    for (const auto& b : kButtons)
        if (pad.buttons & b.here) out->buttons = WORD(out->buttons | b.there);
    return TRUE;
}
BOOL inViewNow() { return pengvin::host->input.window_focused(); }
int padKindNow() {
    pengvin_pad_t pad{};
    const int slot = padSlot(&pad);
    return slot < 0 ? 0 : pengvin::host->input.pad_vendor(uint32_t(slot)) == PENGVIN_PAD_VENDOR_PLAYSTATION ? 2 : 1;
}
int noHookKey(int) { return 0; }  // PengVIn keeps no key to itself
HWND WINAPI window() { return &g_viewW; }
DWORD WINAPI windowProcess(HWND, LPDWORD process) { return *process = GetCurrentProcessId(); }
BOOL WINAPI viewRect(HWND, LPRECT to) { return *to = {0, 0, g_viewW, g_viewH}, TRUE; }

}  // namespace

FARPROC GetProcAddress(HMODULE, const char* name) {
    const struct { const char* name; void* function; } kNames[] = {
        {"getPadState", reinterpret_cast<void*>(padStateNow)}, {"gameInView", reinterpret_cast<void*>(inViewNow)},
        {"getPadKind", reinterpret_cast<void*>(padKindNow)}, {"getHookKey", reinterpret_cast<void*>(noHookKey)},
        {"GetForegroundWindow", reinterpret_cast<void*>(window)}, {"GetWindowThreadProcessId", reinterpret_cast<void*>(windowProcess)},
        {"GetClientRect", reinterpret_cast<void*>(viewRect)}};
    for (const auto& n : kNames)
        if (!std::strcmp(n.name, name)) return reinterpret_cast<FARPROC>(n.function);
    return nullptr;
}

// ---- ViceHook's own calls ----------------------------------------------------------------------------------------------------
void nativeInit(uint64_t id) { g_native = id, g_cellCount = 0; }
void nativePush64(uint64_t cell) {
    if (g_cellCount < std::size(g_cells)) g_cells[g_cellCount++] = cell;
}
// A native that faults is caught by the host, not by the plugin's guard: it then answers zeros, and the log says so once.
uint64_t* nativeCall() {
    std::fill(std::begin(g_results), std::end(g_results), 0);
    if (!pengvin::host->natives.invoke(g_native, g_cells, g_cellCount, g_results, std::size(g_results)) && !g_nativeSaid) {
        g_nativeSaid = true;
        plog("a call of the game's function %016llX failed (said once)", (unsigned long long)g_native);
    }
    return g_results;
}
BOOL nativeExists(uint64_t id) { return pengvin::host->natives.exists(id); }
void blockGameInput(uint32_t what) {
    static_assert(VH_BLOCK_KEYBOARD == PENGVIN_BLOCK_KEYBOARD && VH_BLOCK_PAD_NAV == PENGVIN_BLOCK_PAD_NAV, "the same bits");
    if (inViewNow()) pengvin::host->input.block_title(pengvin::host->input.ctx, what);  // (the game may pause when its window is left)
}
void drawRect(float x, float y, float w, float h, uint32_t rgba) { pengvin::rect(x, y, w, h, rgba); }
void drawText(const char* text, float x, float y, float size, uint32_t rgba, int align) { pengvin::text(text, x, y, size, rgba, align); }
void showNotification(const char* text) { pengvin::notify(text); }
void logLine(const char* text) { pengvin::log(text); }
uint32_t getGameVersion() { return pengvin::host->title_timestamp; }
uint32_t getHookVersion() { return PENGVIN_MOD_ABI_VERSION << 16 | PENGVIN_MOD_ABI_MINOR << 8; }
void* getGameBase() { return reinterpret_cast<void*>(pengvin::host->title_base); }

extern "C" PENGVIN_MOD_EXPORT bool pengvin_mod_entry(const pengvin_host_api_t* host, pengvin_mod_callbacks_t* callbacks) {
    if (!host || !callbacks || callbacks->size < sizeof *callbacks) return false;
    callbacks->on_key = onKey;
    callbacks->overlay = onOverlay;
    callbacks->shutdown = onShutdown;
    g_module = &g_module;  // any but none: GetModuleFileNameW's sign for the mod itself
    return pengvin::start_tick(host, callbacks, tick);
}
