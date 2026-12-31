// The finished RouteArrows.so, loaded as PengVIn loads it, over a made-up mod host and a made-up game:
//     test_pengvin RouteArrows.so FOLDER      FOLDER: where the mod lies, its settings and log; there must be none yet
// The plugin's sources are included for their names alone: what runs is the library's.
#include "route_arrows.cpp"
#include "../made_up_game.h"

#include <csetjmp>
#include <csignal>
#include <dlfcn.h>
#include <fstream>
#include <sstream>
#include <thread>

namespace {

int g_frame = 0, g_wrong = 0;
float g_x = 40;  // the car's
bool g_paused = false;
void check(bool holds, const char* what, double is) {
    if (!holds && ++g_wrong) std::printf("frame %d: %s: %g\n", g_frame, what, is);
}
static_assert(!std::is_same_v<void (WINAPI*)(int, float), void (*)(int, float)>, "the game is called as a Windows program is");
std::string g_folder;
std::string file(const char* name) {
    std::ostringstream all;
    all << std::ifstream(g_folder + "/" + name).rdbuf();
    return all.str();
}
int countOf(const std::string& text, const char* what) {
    int n = 0;
    for (size_t at = 0; (at = text.find(what, at)) != std::string::npos; ++at) ++n;
    return n;
}

// ---- the game's icon functions, told apart from the shared ones by what they note ------------------------------------------
float g_number = 0;    // the last size asked for, a float among whole numbers
bool g_dies = false;  // the next size asked for is a fault
void WINAPI noteNumber(int slot, float n, int part) {
    if (g_dies) *reinterpret_cast<volatile int*>(uintptr_t(slot)) = 1;
    if (part == 0) g_number = n;
}

// ---- the host ------------------------------------------------------------------------------------------------------------------
std::vector<std::string> g_toasts;
uint32_t g_blocked = 0;
pengvin_pad_t g_pad{};
bool g_padThere = false, g_focused = true;
std::thread::id g_scriptThread;
sigjmp_buf* g_landing = nullptr;
int g_guardedFaults = 0;

void fault(int signal) {
    if (!g_landing) std::_Exit(3);
    siglongjmp(*g_landing, signal);
}
bool runGuarded(uintptr_t, pengvin_guarded_fn run, uintptr_t arg, uint32_t* signal, uintptr_t*) {
    sigjmp_buf here, *before = g_landing;
    const int came = sigsetjmp(here, 1);
    if (!came) {
        g_landing = &here;
        run(arg);
    }
    g_landing = before;
    *signal = uint32_t(came);
    g_guardedFaults += came != 0;
    return !came;
}
bool invoke(uint64_t id, const uint64_t* args, size_t count, uint64_t* results, size_t room) {
    check(std::this_thread::get_id() == g_scriptThread, "a native off the script thread", 0);
    uint64_t given[8] = {}, answers[2] = {};
    std::copy(args, args + std::min<size_t>(count, 8), given);
    answerNative(id, given, answers, g_x, g_paused);
    std::copy(answers, answers + std::min<size_t>(room, 2), results);
    return true;
}
bool query(uintptr_t, uintptr_t at, pengvin_memory_region_t* out) {
    const uintptr_t block = reinterpret_cast<uintptr_t>(g_block), page = at & ~uintptr_t(4095);
    const bool ours = at >= block && at < block + kBlock;
    *out = {sizeof *out, ours ? PENGVIN_REGION_OWNER_IMAGE : 0u, page, ours ? block : 0, ours ? block + kBlock - page : 4096,
            ours ? PENGVIN_MEM_COMMIT : 0x10000u, ours ? 4u : 0u, 0, 0};
    return true;
}
pengvin_utf8_t view(const std::string& s) { return {reinterpret_cast<const uint8_t*>(s.data()), s.size()}; }
pengvin_host_api_t made() {
    static const std::string id = "route-arrows";
    pengvin_host_api_t h{};
    h.abi_version = PENGVIN_MOD_ABI_VERSION;
    h.size = sizeof h;
    h.title_base = reinterpret_cast<uintptr_t>(g_block);
    h.title_timestamp = kBuild;
    h.mod_id = view(id);
    h.mod_dir = view(g_folder);
    h.log = [](uintptr_t, pengvin_log_level_t, pengvin_utf8_t) {};
    h.toast = [](uintptr_t, pengvin_utf8_t t, uint32_t) { g_toasts.emplace_back(reinterpret_cast<const char*>(t.data), t.len); };
    h.natives.exists = [](uint64_t) { return true; };
    h.natives.invoke = invoke;
    h.memory_ext.run_guarded = runGuarded;
    h.regions.query = query;
    h.input.block_title = [](uintptr_t, uint32_t mask) { g_blocked |= mask; };
    h.input.pad_state = [](uint32_t slot, pengvin_pad_t* out) { return slot == 1 && g_padThere && (*out = g_pad, true); };
    h.input.pad_vendor = [](uint32_t) { return PENGVIN_PAD_VENDOR_PLAYSTATION; };
    h.input.window_focused = [] { return g_focused; };
    return h;
}

// ---- what is drawn ------------------------------------------------------------------------------------------------------------
int g_rects = 0;
std::string g_texts;
pengvin_overlay_t surface() {
    pengvin_overlay_t s{};
    s.size = sizeof s;
    s.width = 2560;
    s.height = 1440;
    s.rect = [](uintptr_t, float x, float y, float w, float h, float, float, float, float, float) {
        ++g_rects;
        check(x >= 0 && y >= 0 && w > 0 && h > 0 && x + w <= 2560.5f && y + h <= 1440.5f, "a rectangle outside the picture", x);
    };
    s.text = [](uintptr_t, float, float, pengvin_utf8_t t, float, float, float, float, float, int32_t) {
        g_texts += std::string(reinterpret_cast<const char*>(t.data), t.len) + "\n";
    };
    s.measure = [](uintptr_t, pengvin_utf8_t t, float scale, float* w, float* h) {
        *w = float(t.len) * 8 * scale;
        if (h) *h = 16 * scale;
    };
    return s;
}

// ---- the drive -----------------------------------------------------------------------------------------------------------------
pengvin_mod_callbacks_t g_mod{};
void frames(int n) {
    for (; n > 0; --n) {
        ++g_frame;
        if (!g_paused) g_x += 20 / 60.f;
        g_blocked = 0;
        g_mod.tick(g_mod.user, uint32_t(g_frame), 1 / 60.0, true);
    }
}
void drawn() {  // on a thread of its own, as the host does it
    g_rects = 0;
    g_texts.clear();
    std::thread([] {
        const pengvin_overlay_t s = surface();
        g_mod.overlay(g_mod.user, &s);
    }).join();
}
void press(uint8_t key) {
    std::thread([key] { check(!g_mod.on_key(g_mod.user, key, true, 0, 0), "a key kept from the game", key); }).join();
    frames(2);
    std::thread([key] { g_mod.on_key(g_mod.user, key, false, 0, 0); }).join();
    frames(2);
}
void button(uint32_t which) {
    g_pad.buttons = which;
    frames(2);
    g_pad.buttons = 0;
    frames(2);
}

}  // namespace

// The clock of the test and of the library, which finds this one first: 1/60 s a frame.
extern "C" int clock_gettime(clockid_t, timespec* to) noexcept {
    const int64_t at = 1700000000ll * 1000000000 + int64_t(g_frame) * 1000000000 / 60;
    *to = {time_t(at / 1000000000), long(at % 1000000000)};
    return 0;
}

int main(int argc, char** argv) {
    if (argc != 3) return 2;
    g_folder = argv[2];
    g_scriptThread = std::this_thread::get_id();
    world();
    stands(kIconNumberRva, reinterpret_cast<const void*>(noteNumber));
    void* library = dlopen(argv[1], RTLD_NOW | RTLD_LOCAL);
    if (!library) return std::printf("%s\n", dlerror()), 1;
    const auto entry = reinterpret_cast<pengvin_mod_entry_fn>(dlsym(library, PENGVIN_MOD_ENTRY_SYMBOL));
    if (!entry) return std::printf("no entry\n"), 1;

    g_mod.size = sizeof g_mod;
    pengvin_host_api_t host = made(), other = host;
    other.abi_version = 2;
    check(!entry(&other, &g_mod), "it started on another interface", 2);
    g_mod = {};
    g_mod.size = sizeof g_mod;
    if (!entry(&host, &g_mod) || !g_mod.tick || !g_mod.overlay || !g_mod.on_key || !g_mod.shutdown) return std::printf("it did not start\n"), 1;
    std::signal(SIGSEGV, fault);

    // a start: the settings written, the arrows and the hints out
    frames(120);
    check(icons(0) >= 59 && icons(0) <= 66, "arrows and hints out", icons(0));
    check(besideWall(false) >= 6, "arrows beside the wall", besideWall(false));
    check(besideWall(true) == 0, "too near to the wall", besideWall(true));
    check(icons(1) >= 30, "shown whole", icons(1));
    check(g_number > 0 && g_number < 10, "the size reached the game", g_number);
    check(file("RouteArrows.ini").find("Menu Key = F9") != std::string::npos, "the settings, with their menu key", 0);
    check(g_toasts.size() == 1 && g_toasts[0].find("F9 opens its menu") != std::string::npos, "the corner message", double(g_toasts.size()));
    drawn();
    check(!g_rects && g_texts.empty() && !g_blocked, "drawn or kept with the menu closed", g_rects);

    // the menu, by keyboard: Show Arrows off and on
    press(0x78);
    drawn();
    check(g_rects > 5 && countOf(g_texts, "Route Arrows\n") == 1 && countOf(g_texts, "Show Arrows\n") == 1, "the menu", g_rects);
    check(g_blocked == (PENGVIN_BLOCK_KEYBOARD | PENGVIN_BLOCK_PAD_NAV), "the game does not get the menu's keys", g_blocked);
    press(solo::kKeyRight);
    frames(60);
    check(icons(0) == 0, "switched off, icons left", icons(0));
    press(solo::kKeyRight);
    frames(120);
    check(icons(0) >= 59, "switched on again", icons(0));

    // by pad, the second one: a tab further and back, down to Colour and one on; its buttons have a PlayStation pad's names
    g_padThere = true;
    frames(2);
    button(PENGVIN_PAD_RIGHT_SHOULDER);
    drawn();
    check(countOf(g_texts, "Cross") + countOf(g_texts, "Circle") > 0, "the pad's own names", 0);
    button(PENGVIN_PAD_LEFT_SHOULDER);
    button(PENGVIN_PAD_DPAD_DOWN);
    button(PENGVIN_PAD_DPAD_RIGHT);
    button(PENGVIN_PAD_B);
    frames(200);
    drawn();
    check(!g_rects && !g_blocked, "the menu closed by the pad", g_rects);
    check(file("RouteArrows.ini").find("Colour = White") != std::string::npos, "the change is in the settings", 0);

    // Start, for the pause menu, and a window that was left: nothing is kept from the game
    press(0x78);
    check(g_blocked != 0, "the open menu keeps nothing", 0);
    g_focused = false;
    frames(1);
    check(!g_blocked, "kept from a window that was left", g_blocked);
    g_focused = true;
    g_pad.buttons = PENGVIN_PAD_MENU;
    frames(1);
    drawn();
    check(!g_rects && !g_blocked, "the menu stays behind the pause menu", g_blocked);
    g_pad.buttons = 0;
    frames(2);

    // the ticks stop with the menu open, and it goes
    press(0x78);
    drawn();
    check(g_rects > 5, "the menu again", g_rects);
    g_frame += 30;
    drawn();
    check(!g_rects, "the menu stays though the game stands", g_rects);
    press(0x78);

    // a fault inside the game's icon code: caught, said, and nothing more is asked of it
    g_dies = true;
    frames(120);
    g_dies = false;
    check(g_guardedFaults == 1, "faults caught", g_guardedFaults);
    const int left = icons(0);
    frames(60);
    check(icons(0) == left, "icons made or taken after the fault", icons(0) - left);

    // the end, with a change not written yet
    press(0x78);
    press(solo::kKeyDown);
    press(solo::kKeyDown);
    press(solo::kKeyRight);
    const std::string before = file("RouteArrows.ini");
    g_mod.shutdown(g_mod.user);
    check(before != file("RouteArrows.ini"), "the last change is not in the settings", 0);

    const std::string log = file("RouteArrows.log");
    for (const char* said : {"on PengVIn", "guards passed", "natives: all 7 present", "the window is 2560 x 1440 pixels", "RouteArrows.ini written",
                             "the tick faulted (access violation)", "a call into the game's icons failed"})
        check(log.find(said) != std::string::npos, said, 0);
    check(log.find("ViceHook") == std::string::npos && log.find(".asi") == std::string::npos, "the log names ViceHook or an .asi", 0);
    check(file("RouteArrows.ini").find("ViceHook") == std::string::npos, "the settings name ViceHook", 0);
    std::printf(g_wrong ? "%d things are wrong\n" : "ok, a start, the menu by keys and pad, a fault and the end\n", g_wrong);
    return g_wrong != 0;
}
