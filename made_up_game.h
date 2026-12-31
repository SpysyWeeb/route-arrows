// A made-up game for the tests of the whole plugin: its memory with the icons, their kinds, the colours and one route in it, and what its natives
// answer. The road is straight; a waypoint's route lies on it and comes back beside it. Included behind the plugin's own sources, whose names it uses.
#pragma once
#include <sys/mman.h>

namespace {

// ---- the game's memory: one block, from the image's start on; behind what the plugin knows of it, room for the rest ---------------------
constexpr size_t kBlock = 0xAC00000;
uint8_t* g_block;
size_t g_used = 0x9200000;
uint8_t* room(size_t n) {
    uint8_t* p = g_block + g_used;
    g_used += (n + 15) & ~size_t(15);
    return p;
}
template <class T> T& at(uint8_t* p, uintptr_t offset) { return *reinterpret_cast<T*>(p + offset); }

// ---- the icons -----------------------------------------------------------------------------------------------------------------------------
uint8_t *g_kind, *g_kindEnd;        // our kind's data
std::vector<uint8_t> g_kindFirst;   // ...as the game had it
uint8_t* slotAt(int slot) { return g_block + kIconSlotsRva + kIconSlot * size_t(slot); }
int icons(float weakest) {          // that show so strongly, or more
    int n = 0;
    for (int i = 0; i < kIconSlots; ++i) n += at<uint8_t*>(slotAt(i), 0) && at<float>(slotAt(i), kIconStrength) >= weakest;
    return n;
}
void count() {
    uint32_t free = 0;
    while (free < uint32_t(kIconSlots) && at<uint8_t*>(slotAt(int(free)), 0)) ++free;
    at<uint32_t>(g_block, kIconFreeRva) = free;
    at<uint32_t>(g_block, kIconsInUseRva) = uint32_t(icons(0));
}
int WINAPI create(const IconDesc* d) {
    const int slot = int(at<uint32_t>(g_block, kIconFreeRva));
    at<uint8_t*>(slotAt(slot), 0) = g_kind;
    std::memcpy(slotAt(slot) + kIconTransform, d->x, kIconTransformSize);
    at<float>(slotAt(slot), kIconStrength) = 1;
    count();
    return slot;
}
void WINAPI number(int, float, int) {}
void WINAPI state(int, const IconStates*) {}
void WINAPI take(int slot, uint8_t, uint32_t, uint8_t) {
    std::memset(slotAt(slot), 0, kIconSlot);
    count();
}
void WINAPI fade(int slot, float strength) { at<float>(slotAt(slot), kIconStrength) = strength; }
void stands(uintptr_t rva, const void* function) {  // the game's function there: mov rax, function; jmp rax
    uint8_t* p = g_block + rva;
    std::memcpy(p, "\x48\xB8", 2);
    std::memcpy(p + 2, &function, 8);
    std::memcpy(p + 10, "\xFF\xE0", 2);
}
// a kind of one part and three states, two of them with a kick
uint8_t* kind(uint32_t kick) {
    uint8_t *def = room(0x20), *parts = room(8), *part = room(0x60), *states = room(3 * kIconStateEntry);
    at<uint32_t>(def, kIconDefPartCount) = 1;
    at<uint8_t*>(def, kIconDefParts) = parts;
    at<uint8_t*>(parts, 0) = part;
    at<uint8_t*>(part, kIconPartStates) = states;
    at<uint16_t>(part, kIconPartStateCount) = 3;
    int name = 0;
    for (int s = 0; s < 3; ++s) {
        uint8_t* tracks = at<uint8_t*>(states, size_t(s) * kIconStateEntry + kIconStateTracks) = room(9 * kIconTrack);
        const auto key = [&](uintptr_t track) {
            at<uint32_t>(tracks, track * kIconTrack + kIconTrackCount) = 1;
            return at<uint8_t*>(tracks, track * kIconTrack + kIconTrackKeys) = room(kIconKey);
        };
        if (s < 2) at<uint32_t>(key(kIconKickTrack), kIconKeyValue) = kick;
        for (const uintptr_t track : kIconColourTracks) {
            uint8_t* k = key(track);
            for (const uintptr_t place : {kIconKeyNameA, kIconKeyNameB})
                at<uint32_t>(k, place) = probe::kIconPresets[probe::kIconPresetGame].names[probe::kIconNamePlaces[name++]];
        }
    }
    return def;
}

void world() {
    g_block = static_cast<uint8_t*>(mmap(nullptr, kBlock, PROT_READ | PROT_WRITE | PROT_EXEC, MAP_PRIVATE | MAP_ANONYMOUS | MAP_NORESERVE, -1, 0));
    if (g_block == MAP_FAILED) std::exit(2);
    for (const Sig& s : kIconSigs) std::memcpy(g_block + s.rva, s.bytes, s.len);
    stands(kIconCreateRva, reinterpret_cast<const void*>(create));
    stands(kIconNumberRva, reinterpret_cast<const void*>(number));
    stands(kIconStateRva, reinterpret_cast<const void*>(state));
    stands(kIconRemoveRva, reinterpret_cast<const void*>(take));
    stands(kIconFadeRva, reinterpret_cast<const void*>(fade));
    count();

    uint8_t* kinds = at<uint8_t*>(g_block, kIconKindsRva) = room(2 * kIconKindEntry);
    at<uint16_t>(g_block, kIconKindCountRva) = 2;
    at<uint32_t>(kinds, 0) = kIconChevron;
    at<uint8_t*>(kinds, kIconKindDef) = kind(kIconKick.ours);
    at<uint32_t>(kinds, kIconKindEntry) = kIconChevronB;
    g_kind = at<uint8_t*>(kinds, kIconKindEntry + kIconKindDef) = kind(kIconKick.game);
    g_kindEnd = room(0);
    g_kindFirst.assign(g_kind, g_kindEnd);

    uint8_t* colours = at<uint8_t*>(g_block, kColourMgrRva) = room(0x60);
    uint8_t* record = at<uint8_t*>(colours, kColourRecords) = room(kColourRecord * 3 * probe::kIconPresetCount);
    at<uint16_t>(colours, kColourCount) = uint16_t(3 * probe::kIconPresetCount);
    for (const probe::IconPreset& preset : probe::kIconPresets)
        for (const uint32_t name : preset.names) at<uint32_t>(record, 0) = name, record += kColourRecord;

    uint8_t* gps = at<uint8_t*>(g_block, kGpsPtrRva) = g_block + kGpsManagerRva;
    uint8_t* slots = at<uint8_t*>(gps, kGpsSlots) = room(4 * kGpsSlotSize);
    at<uint16_t>(gps, kGpsSlotCount) = 4;
    at<int32_t>(slots, kGpsCount) = 200;
    for (int i = 0; i < 200; ++i) {  // out along y = 0, and back at y = 12
        at<float>(slots, kGpsPoints + 16 * size_t(i)) = 10.f * float(i < 100 ? i : 199 - i);
        at<float>(slots, kGpsPoints + 16 * size_t(i) + 4) = i < 100 ? 0.f : 12.f;
    }
}

// a wall 0.6 m to the left of the road: how many icons beside it are too near to it, or how many there are
constexpr float kWallFrom = 30, kWallTo = 140, kWallAt = 0.6f;
double g_hitAt[2];  // of the last line, y: 0 none
int besideWall(bool near) {
    int n = 0;
    for (int i = 0; i < kIconSlots; ++i) {
        const float *place = &at<float>(slotAt(i), kIconPlace), x = place[0], y = place[1];
        n += at<uint8_t*>(slotAt(i), 0) && 85 <= x && x <= 115 && y < 6 && (!near || y > kWallAt - 1.25f);  // (6: the way back)
    }
    return n;
}

// what the game's natives answer, for a car at x on the road that drives along it
void answerNative(uint64_t id, const uint64_t* given, uint64_t* answers, float x, bool paused) {
    const auto answer = [&](float a, float b) { const float v[4] = {a, b, 0, 0}; std::memcpy(answers, v, sizeof v); };
    answer(0, 0);
    if (id == nid(N_PLAYER_PED) || id == nid(N_IN_VEHICLE)) answers[0] = 1;
    if (id == nid(N_VEHICLE_USING)) answers[0] = 2;
    if (id == nid(N_COORDS)) answer(x, 0);
    if (id == nid(N_FRAME_TIME)) answer(paused ? 0.f : 1 / 60.f, 0);
    if (id == kForwardNative.id) answer(1, 0);
    if (id == nid(N_GROUND)) {
        const float up[3] = {0, 0, 1};
        std::memset(reinterpret_cast<void*>(given[2]), 0, sizeof(float));
        std::memcpy(reinterpret_cast<void*>(given[3]), up, sizeof up);
        answers[0] = 1;
    }
    if (id == kRayNatives[R_LINE].id && given[4] == 1 && given[7] == 7) {  // from, to, what counts, the one it passes through, 7
        float from[2], to[2];
        std::memcpy(from, &given[0], sizeof from);
        std::memcpy(to, &given[2], sizeof to);
        const bool hits = kWallFrom <= from[0] && from[0] <= kWallTo && (from[1] < kWallAt) != (to[1] < kWallAt);
        g_hitAt[0] = from[0];
        g_hitAt[1] = hits ? kWallAt : 0;
        answers[0] = 9;
    }
    if (id == kRayNatives[R_RESULT].id && given[0] == 9) {
        const float end[3] = {float(g_hitAt[0]), float(g_hitAt[1]), 0.5f};
        *reinterpret_cast<uint32_t*>(given[1]) = g_hitAt[1] != 0;
        std::memcpy(reinterpret_cast<void*>(given[2]), end, sizeof end);
        answers[0] = 2;
    }
}

}  // namespace
