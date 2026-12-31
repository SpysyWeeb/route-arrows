// Route Arrows: what the arrow engine (line_core.h), the menu (solo_core.h) and the plugin share and what needs neither
// Windows nor the game: the rows' ranges, a chevron's pose, its colours, the pulse and its beat, and the regions of
// memory found readable. Tested natively (test_core.cpp). Plain C++17.
#pragma once
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <iterator>

namespace probe {

struct V3 { float x, y, z; };

constexpr float kDegToRad = 0.017453292519943295f;

// ---- the arrows' measures ---------------------------------------------------------------------------------------------
// The Draw Distance and Spacing rows' ranges, whole metres along the route: how far ahead of the car the farthest arrow
// may lie (the reach), and how far apart two arrows lie.
constexpr int kArrowReachLeast = 50, kArrowReachDefault = 200, kArrowReachMost = 600;
constexpr int kArrowSpacingLeast = 3, kArrowSpacingMost = 10;
constexpr float kArrowSlopeMax = 25.f;            // degrees: no road is steeper, so a steeper slope found is not the road's
constexpr float kArrowRollMax = 12.f;             // degrees across it: a kerb's or a barrier's face is not its slope
constexpr float kNormalUpLeast = 0.5f;            // the ground's normal as the game gives it points up this much or more,
constexpr float kNormalSlack = 0.05f;             // ...and is this near unit length: else it is no road's (roadNormal)
constexpr float kArrowClear = 0.03f;              // the chevron's lowest edge above the road
constexpr int kArrowMost = 70;  // the most arrows there can be, three of them on their way in or out: the game's icons give no more
// The reach in effect, whole metres: the Draw Distance row's, or where the arrows lie too close together for that, as
// far as kArrowMost of them go at the Spacing row's (3 m apart 201 m, 5 m apart 335 m; the largest reach from 9 m apart
// on).
constexpr int arrowReach(int reach, int spacing) { return std::min(reach, (kArrowMost - 3) * spacing); }
static_assert(arrowReach(kArrowReachDefault, kArrowSpacingLeast) == kArrowReachDefault,
              "room for every arrow at the default reach and the closest spacing");
// The car's front, metres ahead of its origin: taken when the game gives no usable model box, and the range a box's
// front is believed in (a 12 m vehicle at most).
constexpr float kNoseDefault = 2.5f, kNoseLeast = 0.2f, kNoseMost = 6.f;

inline double flatDist(V3 a, V3 b) {
    const double dx = double(a.x) - b.x, dy = double(a.y) - b.y;
    return std::sqrt(dx * dx + dy * dy);
}

// The game's route slots: slot 0 holds the route to the player's waypoint, slot 1 the route to a mission's objective, and
// in a race slot 1 holds the race's whole course and slot 2 the way from the car to the next checkpoint.
constexpr int kRouteSlots = 4;

// ---- when the arrows are not wanted -------------------------------------------------------------------------------------
// The Fade When Stopped row's range: seconds of standing still after which the arrows are not wanted.
constexpr int kIdleAfterDefault = 10, kIdleAfterLeast = 2, kIdleAfterMost = 30;

// A stretch in which the plugin's step did not run: no tick came (the game held up, or not drawing), or the step
// returned early (no player). The engine is told of it, so that the stretch is neither standing still nor time the
// wave ran.
constexpr double kGapMost = 1.0;  // seconds: a longer time since the step last ran through, or was paused, is a gap
// The gap before a step at `now`, `last` being when the step last ran through or was paused (negative: never): the
// time since then when that is more than kGapMost, else 0.
inline double gapBefore(double last, double now) { return last >= 0 && now - last > kGapMost ? now - last : 0.0; }

// ---- hints: dimmer arrows where a later part of the route passes near the car -------------------------------------------
// The Route Preview row's range: how near that part passes, whole metres (line_hints.h).
constexpr int kNearWithinDefault = 60, kNearWithinLeast = 20, kNearWithinMost = 150;

// ---- the chevron -------------------------------------------------------------------------------------------------------
// The road under an arrow, as one ground probe finds it: its height under the arrow's middle, and how much it rises per
// metre the way the arrow points and to the arrow's right.
struct Ground {
    float z, along, across;
};

// Whether n is a road's normal as the game's ground probe gives it: finite, of unit length within kNormalSlack, and
// pointing up kNormalUpLeast or more.
inline bool roadNormal(V3 n) {
    const double len = std::sqrt(double(n.x) * n.x + double(n.y) * n.y + double(n.z) * n.z);
    return std::isfinite(len) && std::fabs(len - 1.0) <= kNormalSlack && n.z >= kNormalUpLeast;
}

// The game's race chevron, as the route arrows show it. Handed no rotation of its own, it points along the request's x
// and its thin side is the request's y. Its size is one number, the Size row's.
constexpr float kChevronSizeDefault = 2.f;                        // the row's default (the race gives its rows 3)
constexpr float kChevronSizeLeast = 1.f, kChevronSizeMost = 5.f;  // the row's range
constexpr float kChevronHalfThick = 0.043f;  // half the chevron's thin side at size 1
constexpr float kChevronHalfLong = 0.225f;   // half its length the way it points, at size 1
constexpr int kChevronTiltMost = 80;         // degrees: the Tilt row's most; 0, its least and its default, is flat on the road

// How far ahead of the car's origin, with its front that far ahead, an arrow of that size is gone:
// the front and half the chevron's length, so that it is gone as the front reaches its near end.
inline double goneAt(float front, float size) { return double(front) + double(kChevronHalfLong) * size; }

struct ChevronPose {
    V3 at;       // the model's middle
    V3 x, y, z;  // where its own x (the way it points), y (its thin side) and z point: unit length (y: times how
                 // thick it is), x cross y = z
};

// A chevron on the road at p, pointing along dir (flat, unit length), on that ground. The road is taken as the plane
// through the ground's height under p with its slopes, at most kArrowSlopeMax the way the chevron points and
// kArrowRollMax across it. Flat (tilt 0), the chevron's x follows the first, its z (its width, to the right) the second,
// and its y is square to the road. Tilted, it leans back about its width by that many degrees, its tip up. Its middle
// is over p, as high as puts its lowest edge (its underside when flat, its rear edge when tilted) kArrowClear over the
// road. thick: how many times as thick as the game makes it, which is the length of its y.
inline ChevronPose chevronPose(V3 p, V3 dir, Ground g, float size, float tiltDeg, float thick = 1.f) {
    auto within = [](float slope, float mostDeg) {
        const double most = std::tan(double(mostDeg) * double(kDegToRad));
        return std::min(std::max(double(slope), -most), most);
    };
    const double along = within(g.along, kArrowSlopeMax), across = within(g.across, kArrowRollMax);
    const double dx = dir.x, dy = dir.y, c = 1.0 / std::sqrt(1.0 + along * along);
    const double l = 1.0 / std::sqrt(1.0 + along * along + across * across);  // the road's normal's z: the cosine of its slope
    const double flat[3] = {dx * c, dy * c, along * c};  // along the road, the way the chevron points
    const double up[3] = {(-dx * along - dy * across) * l, (dx * across - dy * along) * l, l};  // the road's normal
    const double a = double(tiltDeg) * double(kDegToRad), ca = std::cos(a), sa = std::sin(a);
    double x[3], y[3];
    for (int k = 0; k < 3; ++k) {
        x[k] = flat[k] * ca + up[k] * sa;
        y[k] = up[k] * ca - flat[k] * sa;
    }
    // Its lowest edge lies this far below its middle, measured square to the road: straight down, 1 / l as far.
    const double below = (double(kChevronHalfLong) * sa + double(kChevronHalfThick) * thick * ca) * size;
    const double mid = g.z + kArrowClear + below / l;
    return {{p.x, p.y, float(mid)},
            {float(x[0]), float(x[1]), float(x[2])},
            {float(y[0] * thick), float(y[1] * thick), float(y[2] * thick)},
            {float(x[1] * y[2] - x[2] * y[1]), float(x[2] * y[0] - x[0] * y[2]), float(x[0] * y[1] - x[1] * y[0])}};
}

// ---- the arrows' colour -------------------------------------------------------------------------------------------------
// Our chevron kind's colours are 12 colour names of the game's colour table, each in one of three places: the base, the
// light, and the flash, what a new chevron shows as it is made. A preset is a name for each place; the game looks a name
// up each time it uses it, so the colours follow its colour-blind settings. Read from the game's table (the colours in
// its variant 0). But for the race's own, a preset's flash has its light's colour (Route Blue's under a second name of
// it), so that a new chevron lights up in its colour rather than flashing white. One preset may use a name in two
// places, so what a place held before is known by its place, not by its value.
enum IconPlace { kPlaceBase, kPlaceLight, kPlaceFlash, kIconPlaces };
struct IconPreset {
    const char* label;            // the Colour row's
    uint32_t names[kIconPlaces];  // by place
};
inline const IconPreset kIconPresets[] = {
    {"Route Blue", {0x2799C363, 0xEC43F4EE, 0x9F9CF4D7}},  // 34/232/205, the minimap route's; 38/247/219; the light's
    {"White", {0x067FA8F3, 0x067FA8F3, 0x067FA8F3}},       // 255/255/255
    {"Yellow", {0x95D04BEA, 0xD41CAB1D, 0xD41CAB1D}},      // 255/229/0; 255/236/61
    {"Orange", {0x598C0DF7, 0x18343FD7, 0x18343FD7}},      // 255/138/0; 254/179/93
    {"Red", {0x780B9EBB, 0xD85DC4C1, 0xD85DC4C1}},         // 228/42/32; 230/110/110
    {"Pink", {0xD19F3DF6, 0x06F77286, 0x06F77286}},        // 255/85/164; 253/138/180
    {"Purple", {0x50EEBE42, 0x0CDCE4D3, 0x0CDCE4D3}},      // 170/93/212; 198/160/247
    {"Blue", {0x2601BEE4, 0x618870FF, 0x618870FF}},        // 42/126/252; 94/193/255
    {"Green", {0xFD7C0139, 0x1D1F793F, 0x1D1F793F}},       // 52/199/89; 122/221/149
    {"Race Pink", {0x291B1928, 0x561646E4, 0x7B587834}},   // the game's own: 255/116/166; 253/138/180; 250/219/244
};
constexpr int kIconPresetCount = int(sizeof kIconPresets / sizeof kIconPresets[0]);
constexpr int kIconPresetGame = kIconPresetCount - 1;  // Race Pink: the names the kind holds as the game made it
// The place of each of the kind's 12 colour names, in the order the walk collects them (state by state: tracks 5 and 6,
// key by key, each key's two names): as read from the game, and the same in the race's kind.
constexpr IconPlace kIconNamePlaces[] = {kPlaceLight, kPlaceBase, kPlaceLight, kPlaceBase, kPlaceBase,  kPlaceFlash,
                                         kPlaceLight, kPlaceBase, kPlaceBase,  kPlaceBase, kPlaceLight, kPlaceBase};
// What 0.6.0 and 0.6.1 put at the flash's place, a near white of the route's tint (233/255/251). A run of theirs that
// ended in a fault may have left it in the kind's data.
constexpr uint32_t kIconFlashBefore = 0x5F4DF270;

// Whether a name found at a place of the kind is one that the game or the route arrows put there: some preset's name for
// that place (the game's own among them), or kIconFlashBefore at the flash's place.
inline bool nameKnown(uint32_t name, IconPlace place) {
    if (place == kPlaceFlash && name == kIconFlashBefore) return true;
    return std::any_of(std::begin(kIconPresets), std::end(kIconPresets), [&](const IconPreset& p) { return p.names[place] == name; });
}

// ---- the pulse of the game's own chevrons -------------------------------------------------------------------------------
// The race's wave along a row: icon i pulses once a period, `step` seconds after icon i - 1.
constexpr double kPulseStep = 0.1, kPulsePeriod = 1.0;  // read from a live row
constexpr int kPulseWave = 10;  // the race's arrows from one wave front to the next: kPulsePeriod / kPulseStep

// The route arrows' wave has the race's kPulseWave arrows from one front to the next with Steady and Follows Speed.
// With Follows Music, while its beat holds (beatHeld), it has its own: kMusicWaveLength from one front to the next
// whatever the spacing: the nearest whole number of spacings to it, and never fewer than the race's arrows.
constexpr int kMusicWaveLength = 100;  // metres

// The time from one arrow's pulse to the next's in a wave of `arrows` from one front to the next (kPulseStep in the race's).
inline double pulseStep(int arrows) { return kPulsePeriod / arrows; }

// The route arrows' wave has a clock of its own, and `step`, the time it takes from
// one arrow to the next (pulseStep of the wave's arrows). Steady, the clock is time: the race's wave, which takes
// kPulseStep from one arrow to the next whatever the car does. The faster the car drives, the slower that wave draws
// away from it; a car that passes an arrow every step keeps up with it, and a faster one overtakes it. Matching the
// car's speed, the clock also runs on by the time that wave takes to cover what the car moved, a step for each
// spacing, so the wave draws away from the car, arrow by arrow, as it does from one standing still; each arrow then
// pulses the more often the faster the car drives. The car's movement is counted flat and whichever way it goes, and as
// kWaveSpeedMost at most, so that a car the game sets down elsewhere does not send the wave through every arrow at
// once. In time with the music (waveToBeat), the clock is brought to the beat instead, and the wave draws away from the
// car as it does matching the car's speed.
constexpr double kWaveSpeedMost = 100.0;  // metres a second
struct Wave {
    double clock = 0;  // the wave's time
    double when = -1;  // the time of the last step (-1: none yet),
    V3 at{};           // ...and the car then
};
inline void waveStep(Wave& w, bool matching, V3 car, double now, double spacing, double step = kPulseStep) {
    if (w.when >= 0 && now > w.when) {
        const double dt = now - w.when;
        w.clock += dt;
        if (matching) w.clock += std::min(flatDist(car, w.at), kWaveSpeedMost * dt) * step / spacing;
    }
    w.when = now;
    w.at = car;
}

// ---- the wave in time with the music --------------------------------------------------------------------------------
// The beat of the music that can be heard, as the game gives it.
struct Beat {
    bool valid = false;
    double toNext = 0;  // seconds to the next beat
    double bpm = 0;     // beats a minute
    int inBar = 1;      // the beat in the bar, 1 to 4
};
constexpr double kBeatBpmLeast = 40, kBeatBpmMost = 220;  // the game gives none above 220
constexpr double kBeatPeriodLeast = 0.6;  // seconds: a wave's period in time with the music is this long or more

// A beat to go by: the game holds it current, its tempo is within the bounds, the time to the next beat lies from 0 to
// a beat's length and a tenth more, and its place in the bar is 1 to 4. A value that is not a number fails each test.
// Everything below takes only a beat that is sound.
inline bool beatSound(const Beat& b) {
    if (!b.valid || !(b.bpm >= kBeatBpmLeast && b.bpm <= kBeatBpmMost)) return false;
    return b.toNext >= 0 && b.toNext <= 1.1 * 60.0 / b.bpm && b.inBar >= 1 && b.inBar <= 4;
}

// Whether the beat runs. When the radio goes off the game can leave the last beat standing and still hold it current
// (read from the running game: 130 a minute and 0.3696 s to the next one, for six seconds). The wave would then move
// with the car and not by itself. A beat that is read unchanged for kBeatStands is none, until it changes again. Of
// the time between two reads kBeatReadMost counts, so that a pause does not make a beat stand.
constexpr double kBeatStands = 0.25, kBeatReadMost = 0.1;  // seconds
struct BeatPace { Beat last; double stood = 0, at = -1; };  // at: when it was read last (-1: never)
inline bool beatRuns(BeatPace& p, const Beat& b, double now) {
    const bool same = p.at >= 0 && b.toNext == p.last.toNext && b.bpm == p.last.bpm && b.inBar == p.last.inBar;
    p.stood = same ? p.stood + std::min(std::max(now - p.at, 0.0), kBeatReadMost) : 0;
    p.last = b;
    p.at = now;
    return p.stood < kBeatStands;
}

// The beats one period of the wave lasts: 1 where a beat lasts kBeatPeriodLeast or more, else 2 where two do, else 4.
// So the period is 0.6 to 1.5 s at every tempo within the bounds: a wave a beat up to 100 beats a minute, one every
// second beat up to 200, one a bar above.
inline int beatsAWave(double bpm) {
    const double beat = 60.0 / bpm;
    return beat >= kBeatPeriodLeast ? 1 : 2 * beat >= kBeatPeriodLeast ? 2 : 4;
}

// The share of the wave's period that has passed: 0 as a beat that starts a period falls, rising to 1. A period starts
// on every beatsAWave-th beat of the bar from its first: with 2 on beats 1 and 3, with 4 on beat 1. The share of the
// beat that has passed is held to [0, 1): a time to the next beat longer than a beat counts as the beat's start, and
// one of 0 as just before its end, so neither runs into the next beat. Its most is the largest share that still lies
// below a whole beat once the beats before it in the bar (3 at most) are added: a share any nearer 1 rounds up to the
// next beat in that sum.
inline double waveShare(const Beat& b) {
    const int n = beatsAWave(b.bpm);
    const double most = std::nextafter(4.0, 0.0) - 3.0;
    const double done = std::min(std::max(1.0 - b.toNext / (60.0 / b.bpm), 0.0), most);
    return std::fmod((b.inBar - 1) + done, double(n)) / n;
}

// The wave's clock brought to `target` (taken modulo kPulsePeriod) without ever running back: the first value at or
// after `clock` that equals the target modulo the period, when that is half a period ahead or less; else `clock` as it
// is (the target lies less than half a period behind: the clock waits for it). So at a jump of the target (another
// song, another first arrow) no arrow pulses twice in half a period, and the clock is in step again within one period.
inline double clockTo(double clock, double target) {
    double ahead = std::fmod(target - clock, kPulsePeriod);
    if (ahead < 0) ahead += kPulsePeriod;
    return ahead <= kPulsePeriod / 2 ? clock + ahead : clock;
}

// The wave in time with the music: the clock brought to the beat's share of the period, moved on by `lead` steps, lead
// being the place in the wave (not whole) that an arrow at the car's front would have. An arrow of place i pulses when
// the clock passes `step` * i (modulo the period; i taken modulo the wave's arrows), so the place at the
// car's front pulses as a period starts, and each arrow a step after the one before it, whatever the wave's length. As
// the car drives, lead grows by one for each spacing covered, which is what matching the car's speed adds to the clock:
// the wave draws away from the car the same way. The time and the car are kept as waveStep keeps them, so that a
// waveStep after this runs on from here.
inline void waveToBeat(Wave& w, const Beat& b, double lead, V3 car, double now, double step = kPulseStep) {
    w.clock = clockTo(w.clock, (waveShare(b) + lead * step / kPulsePeriod) * kPulsePeriod);
    w.when = now;
    w.at = car;
}

// The beat's short absence: it goes for a second or two whenever the station or the song changes, so Follows Music
// keeps its own wave until kBeatHold has passed without a sound beat, and only then takes the race's, so
// that the wave does not change its length and change it back at each. A pause does not run the hold out: `last` is
// moved on through one as the wave's last step is.
constexpr double kBeatHold = 8.0;  // seconds
struct BeatHold { double last = -1; };  // when a sound beat was last had (-1: none)
// Whether Follows Music's own wave holds at `now`: `music` (the Pulse row in effect is Follows Music) and a sound beat
// (onBeat) less than kBeatHold before. Any other choice ends the hold at once: Follows Music chosen again starts
// without one.
inline bool beatHeld(BeatHold& h, bool music, bool onBeat, double now) {
    if (!music) {
        h.last = -1;
        return false;
    }
    if (onBeat) h.last = now;
    return h.last >= 0 && now - h.last < kBeatHold;
}

// ---- game memory: the regions found readable ------------------------------------------------------------------------
// The plugin asks the system once whether a region of the game's memory can be read, and keeps the answer: a read that
// lies inside a kept region asks nothing. A kept region is trusted until the plugin has reason to doubt it (a fault,
// the stop after faults, the unload, a fresh start), when all are dropped. The question is handed in (regionCover's
// ask), so none of this needs Windows. Regions that touch or overlap are kept as one: both were found readable, and
// which protection each had does not matter to a read.
constexpr int kRegionsKept = 32;     // regions found readable that are kept; with none free, the oldest goes
constexpr int kRegionWalkMost = 4;   // regions asked for in one read at most, each at the end of the one before
// A region's used is the Regions' clock when it was last kept or held a read: the one used longest ago goes first.
struct Region { uintptr_t lo = 0, hi = 0; uint64_t used = 0; };   // [lo, hi); lo == hi: free
struct Regions { Region at[kRegionsKept]; uint64_t clock = 0; };

// None kept.
inline void regionsDrop(Regions& r) { r = Regions{}; }

// How many are kept.
inline int regionsHeld(const Regions& r) {
    return int(std::count_if(std::begin(r.at), std::end(r.at), [](const Region& e) { return e.lo < e.hi; }));
}

// [addr, addr + n) lies inside one kept region, which is marked used. The test has no sum that can wrap: a read of
// nothing at an address inside a region is held, and one at its end is not.
inline bool regionHolds(Regions& r, uintptr_t addr, size_t n) {
    for (Region& e : r.at)
        if (e.lo <= addr && addr < e.hi && n <= e.hi - addr) {
            e.used = ++r.clock;
            return true;
        }
    return false;
}

// Keeps [lo, hi) (nothing for lo >= hi). It takes in every kept region that overlaps or touches it, growing to their
// smallest and largest bound, until none more is taken in: a region grown so may reach one it did not reach before.
// It goes into a free entry, or with none free into the one used longest ago.
inline void regionKeep(Regions& r, uintptr_t lo, uintptr_t hi) {
    if (lo >= hi) return;
    for (bool grew = true; grew;) {
        grew = false;
        for (Region& e : r.at)
            if (e.lo < e.hi && e.lo <= hi && lo <= e.hi) {
                lo = std::min(lo, e.lo);
                hi = std::max(hi, e.hi);
                e = Region{};
                grew = true;
            }
    }
    Region* to = &r.at[0];
    for (Region& e : r.at) {
        if (e.lo == e.hi) {
            to = &e;
            break;
        }
        if (e.used < to->used) to = &e;
    }
    *to = Region{lo, hi, ++r.clock};
}

// A read of [addr, addr + n) that no kept region holds: the regions from addr on are asked for and kept, each at the
// end of the one before, kRegionWalkMost at most, until a kept region holds the read (true). ask(at, &lo, &hi) returns
// whether the region holding `at` is readable and gives its bounds. A region that cannot be read, an answer that does
// not hold `at` (which is not kept) or running out ends it with false; the regions kept on the way stay kept. So a read
// across two readable regions passes, and asks nothing the next time, as they are one kept region by then.
template <class Ask> bool regionCover(Regions& r, uintptr_t addr, size_t n, Ask&& ask) {
    uintptr_t at = addr;
    for (int k = 0; k < kRegionWalkMost; ++k) {
        uintptr_t lo = 0, hi = 0;
        if (!ask(at, &lo, &hi) || lo > at || hi <= at) return false;
        regionKeep(r, lo, hi);
        if (regionHolds(r, addr, n)) return true;
        at = hi;
    }
    return false;
}

}  // namespace probe
