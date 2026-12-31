// Native unit test for probe_core.h and solo_core.h. Prints "ok N checks" and exits 0, or lists the first 50 failures and exits 1.
#include "probe_core.h"
#include "solo_core.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <set>
#include <string>
#include <utility>
#include <vector>

static int g_checks = 0, g_fails = 0;
#define CHECK(c)                                                           \
    do {                                                                   \
        ++g_checks;                                                        \
        if (!(c)) {                                                        \
            if (++g_fails <= 50) std::fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); \
        }                                                                  \
    } while (0)

static bool near(double a, double b, double tol) { return std::fabs(a - b) <= tol; }
static double dist(const probe::V3& a, const probe::V3& b) {
    return std::sqrt(double(a.x - b.x) * (a.x - b.x) + double(a.y - b.y) * (a.y - b.y) + double(a.z - b.z) * (a.z - b.z));
}
static bool same(const probe::V3& a, const probe::V3& b) { return a.x == b.x && a.y == b.y && a.z == b.z; }

// ---- route arrows ---------------------------------------------------------------------------------------------------------
constexpr double kPi = 3.14159265358979323846;

static double dot(const probe::V3& a, const probe::V3& b) { return double(a.x) * b.x + double(a.y) * b.y + double(a.z) * b.z; }

// How far ahead of the car's origin an arrow is gone when the game gives no usable box, at the Size row's default: the
// default front, and half the chevron's length.
const double kNose = probe::goneAt(probe::kNoseDefault, probe::kChevronSizeDefault);

// A chevron on a road that rises `rise` per metre ahead and `roll` per metre to the right, tilted `tilt` degrees: its
// middle is over the arrow's point; its axes are of unit length, square to each other and right-handed; its z (its
// width) lies in the road, to the right; its x rises from the road by the tilt, so flat it lies along the road with its
// y square to it; the road's slopes as the chevron shows them are the road's, kArrowSlopeMax along it and kArrowRollMax
// across it at most; and of its corners (half its length along x and half its thickness along y, at that size) the
// lowest is 3 cm over the road, within a tenth of a millimetre, and none is lower.
static void checkChevronPose(float yaw, double rise, double roll, float size, float tilt) {
    using namespace probe;
    const double a = double(yaw) * double(kDegToRad), t = double(tilt) * kPi / 180;
    const V3 dir{float(-std::sin(a)), float(std::cos(a)), 0.f}, p{-4323.f, -2043.5f, 18.9f}, right{dir.y, -dir.x, 0.f};
    const Ground g{p.z + 0.11f, float(rise), float(roll)};
    const ChevronPose q = chevronPose(p, dir, g, size, tilt);
    CHECK(q.at.x == p.x && q.at.y == p.y);
    for (const V3* v : {&q.x, &q.y, &q.z}) CHECK(near(dot(*v, *v), 1.0, 1e-6));
    CHECK(near(dot(q.x, q.y), 0.0, 1e-6) && near(dot(q.x, q.z), 0.0, 1e-6) && near(dot(q.y, q.z), 0.0, 1e-6));
    const V3 cross{q.x.y * q.y.z - q.x.z * q.y.y, q.x.z * q.y.x - q.x.x * q.y.z, q.x.x * q.y.y - q.x.y * q.y.x};
    CHECK(near(dist(cross, q.z), 0.0, 1e-6));
    if (roll == 0) CHECK(near(dist(q.z, right), 0.0, 1e-6));  // no slope across: z level, to the right
    // The road's normal and the way along it, from the chevron's own axes turned back by the tilt.
    const double c = std::cos(t), s = std::sin(t);
    const V3 up{float(q.y.x * c + q.x.x * s), float(q.y.y * c + q.x.y * s), float(q.y.z * c + q.x.z * s)};
    const V3 flat{float(q.x.x * c - q.y.x * s), float(q.x.y * c - q.y.y * s), float(q.x.z * c - q.y.z * s)};
    const double level = std::hypot(double(flat.x), double(flat.y));
    CHECK(near(flat.x / level, dir.x, 1e-6) && near(flat.y / level, dir.y, 1e-6) && dot(q.z, right) > 0.9);
    auto clamp = [](double slope, float mostDeg) {
        const double most = std::tan(mostDeg * kPi / 180);
        return std::min(std::max(slope, -most), most);
    };
    const double along = -dot(up, dir) / up.z, across = -dot(up, right) / up.z;
    CHECK(near(along, clamp(rise, kArrowSlopeMax), 1e-5) && near(across, clamp(roll, kArrowRollMax), 1e-5));
    if (rise == 0 && roll == 0) {  // level
        if (tilt == 0) CHECK(same(q.x, dir) && same(q.y, V3{0.f, 0.f, 1.f}) && same(q.z, right));
        CHECK(near(q.at.z, g.z + 0.03 + (0.225 * s + 0.043 * c) * size, 1e-4));
    }
    // A corner u along x and v along y from the middle, over the road: straight down from it the road lies at g.z and
    // what its slopes make of the corner's place ahead of p and to its right.
    const double halfLong = double(kChevronHalfLong) * size, halfThick = double(kChevronHalfThick) * size;
    double least = 1e9, most = -1e9;
    for (double u : {-halfLong, halfLong})
        for (double v : {-halfThick, halfThick}) {
            // In doubles: the middle is over p, so the corner's place from p is its place from the middle.
            const double fx = u * q.x.x + v * q.y.x, fy = u * q.x.y + v * q.y.y, z = q.at.z + u * q.x.z + v * q.y.z;
            const double gap = z - (g.z + along * (fx * dir.x + fy * dir.y) + across * (fx * right.x + fy * right.y));
            least = std::min(least, gap);
            most = std::max(most, gap);
        }
    CHECK(near(least, kArrowClear, 1e-4));
    // The tip stands up from the road by the chevron's length at that tilt, and its thickness.
    CHECK(near(most - least, (2 * halfLong * s + 2 * halfThick * c) / up.z, 1e-4));
}

// A chevron so many times as thick as the game's, on a road that rises ahead and to the right: its y is that long, its x
// and its z are the plain one's, and of its corners the lowest is 3 cm over the road, as the plain one's. Once as thick,
// it is the plain one bit for bit.
static void checkChevronThick() {
    using namespace probe;
    const V3 p{-4323.f, -2043.5f, 18.9f}, dir{0.6f, 0.8f, 0.f}, right{0.8f, -0.6f, 0.f};
    const Ground g{p.z + 0.11f, 0.08f, 0.06f};
    for (float size : {kChevronSizeLeast, kChevronSizeDefault, kChevronSizeMost})
        for (float tilt : {0.f, 45.f, float(kChevronTiltMost)}) {
            const ChevronPose plain = chevronPose(p, dir, g, size, tilt);
            for (float thick : {0.5f, 1.f, 4.f}) {
                const ChevronPose q = chevronPose(p, dir, g, size, tilt, thick);
                CHECK(near(std::sqrt(dot(q.y, q.y)), thick, 1e-5) && near(dot(q.y, plain.y), thick, 1e-5));
                CHECK(same(q.x, plain.x) && same(q.z, plain.z) && q.at.x == p.x && q.at.y == p.y);
                double least = 1e9;
                for (double u : {-double(kChevronHalfLong) * size, double(kChevronHalfLong) * size})
                    for (double v : {-double(kChevronHalfThick) * size, double(kChevronHalfThick) * size}) {
                        const double fx = u * q.x.x + v * q.y.x, fy = u * q.x.y + v * q.y.y;
                        const double road = g.z + g.along * (fx * dir.x + fy * dir.y) + g.across * (fx * right.x + fy * right.y);
                        least = std::min(least, q.at.z + u * q.x.z + v * q.y.z - road);
                    }
                CHECK(near(least, kArrowClear, 1e-4));
                if (thick == 1) CHECK(!std::memcmp(&q, &plain, sizeof q));
            }
        }
}

// ---- the straight road of the route-change tests ----

// ---- the domino and the aim ----

// ---- the slide's course ----

// ---- fade in ----

// The gap before a step (gapBefore): none before the first step; none within kGapMost of the last, nor at exactly that;
// just over it, and a long one, all of it.
static void checkGap() {
    using namespace probe;
    CHECK(gapBefore(-1.0, 100.0) == 0 && gapBefore(-1.0, 1e6) == 0);
    CHECK(gapBefore(99.5, 100.0) == 0 && gapBefore(100.0, 100.0) == 0 && gapBefore(100.0 - kGapMost, 100.0) == 0);
    CHECK(near(gapBefore(100.0 - kGapMost - 0.01, 100.0), kGapMost + 0.01, 1e-9));
    CHECK(gapBefore(0.0, 300.0) == 300.0 && gapBefore(20.0, 320.0) == 300.0);
}

// ---- the smoothed line ----

// ---- Lead Me Back ----

// ---- backing up ----

// ---- hints ----

// The wave's clock at its edges: no step before the first, none for a time that did not move on, and a car set down
// elsewhere counts as one driving kWaveSpeedMost. A paused tick's interval added to the last step's time (as the plugin
// does) leaves the clock where it was.
static void checkWaveEdges() {
    using namespace probe;
    Wave w;
    waveStep(w, true, {0, 0, 0}, 5.0, 5.0);
    CHECK(w.clock == 0 && w.when == 5.0);
    waveStep(w, true, {30.f, 40.f, 7.f}, 5.0, 5.0);  // the same time: only the car's place is taken
    CHECK(w.clock == 0 && w.at.x == 30.f);
    waveStep(w, true, {30.f, 43.f, 9.f}, 5.5, 5.0);  // 3 m in half a second, counted flat, 5 m apart: 0.06 s more
    CHECK(near(w.clock, 0.5 + 3 * kPulseStep / 5.0, 1e-6));
    const double before = w.clock;
    waveStep(w, true, {2030.f, 43.f, 9.f}, 5.6, 5.0);  // 2 km in a tenth of a second
    CHECK(near(w.clock - before, 0.1 + kWaveSpeedMost * 0.1 * kPulseStep / 5.0, 1e-6));
    const double held = w.clock;
    w.when += 3.0;  // paused for 3 s, then a quarter of a second more: only that counts
    waveStep(w, true, w.at, 8.85, 5.0);
    CHECK(near(w.clock, held + 0.25, 1e-9));
    waveStep(w, false, {2130.f, 43.f, 9.f}, 9.85, 5.0);  // Steady: time alone
    CHECK(near(w.clock, held + 1.25, 1e-9));
}

// ---- the wave in time with the music ----
// A beat as the game gives it.
static probe::Beat beatOf(double toNext, double bpm, int inBar, bool valid = true) {
    probe::Beat b;
    b.valid = valid;
    b.toNext = toNext;
    b.bpm = bpm;
    b.inBar = inBar;
    return b;
}

// A simulated song: `bpm` beats a minute, with beat `barAt` + 1 of the bar falling at time `from`.
struct Song { double bpm, from; int barAt; };
// The song's beat at time t, as the game's audio update works it out: the seconds to the next beat (a beat's length as
// one falls), the tempo, and the beat in the bar.
static probe::Beat songBeat(const Song& s, double t) {
    const double beats = (t - s.from) * s.bpm / 60.0, index = std::floor(beats);
    const int inBar = int((static_cast<long long>(index) + s.barAt) % 4 + 4) % 4 + 1;
    return beatOf((index + 1 - beats) * 60.0 / s.bpm, s.bpm, inBar);
}
// The wave's period in seconds at a tempo: beatsAWave beats.
static double wavePeriod(double bpm) { return probe::beatsAWave(bpm) * 60.0 / bpm; }
// How far apart two of the wave's clocks are, modulo its period, either way.
static double waveApart(double a, double b) {
    const double d = std::fmod(std::fabs(a - b), probe::kPulsePeriod);
    return std::min(d, probe::kPulsePeriod - d);
}

// beatsAWave: one beat a wave up to 100 beats a minute, two above it up to 200, four above; the period (beats a wave
// times a beat's length) within kBeatPeriodLeast and 1.5 s at every tempo from 40 to 220 in steps of 0.5.
static void checkBeatsAWave() {
    using namespace probe;
    CHECK(beatsAWave(40) == 1 && beatsAWave(70) == 1 && beatsAWave(100) == 1);
    CHECK(beatsAWave(100.01) == 2 && beatsAWave(133) == 2 && beatsAWave(174) == 2 && beatsAWave(200) == 2);
    CHECK(beatsAWave(200.01) == 4 && beatsAWave(210) == 4 && beatsAWave(220) == 4);
    for (int k = 0; k <= 360; ++k) {
        const double bpm = 40.0 + 0.5 * k, period = wavePeriod(bpm);
        CHECK(beatsAWave(bpm) == (bpm <= 100 ? 1 : bpm <= 200 ? 2 : 4));
        CHECK(period >= kBeatPeriodLeast - 1e-12 && period <= 1.5 + 1e-12);
    }
}

// beatSound: none current, a tempo of 39.9 or 220.1, a tempo or a time to the next beat that is not a number or
// infinite, that time below 0 or above a beat's length and a tenth, and the beat in the bar 0 or 5: none is sound. The
// bounds themselves are, and what the game was seen to give.
static void checkBeatSound() {
    using namespace probe;
    const double nan = std::nan(""), inf = std::numeric_limits<double>::infinity();
    CHECK(beatSound(beatOf(0.2, 120, 1)) && beatSound(beatOf(0.45, 133, 2)));
    CHECK(!beatSound(beatOf(0.2, 120, 1, false)));
    CHECK(!beatSound(beatOf(0.2, 39.9, 1)) && !beatSound(beatOf(0.2, 220.1, 1)));
    CHECK(!beatSound(beatOf(0.2, nan, 1)) && !beatSound(beatOf(nan, 120, 1)) && !beatSound(beatOf(0.2, inf, 1)));
    CHECK(!beatSound(beatOf(inf, 120, 1)) && !beatSound(beatOf(-inf, 120, 1)) && !beatSound(beatOf(0.2, 0, 1)));
    CHECK(!beatSound(beatOf(0.2, 120, 0)) && !beatSound(beatOf(0.2, 120, 5)) && !beatSound(beatOf(0.2, 120, -1)));
    for (double bpm : {kBeatBpmLeast, 120.0, kBeatBpmMost}) {
        const double most = 1.1 * 60.0 / bpm;
        for (int bar = 1; bar <= 4; ++bar) CHECK(beatSound(beatOf(0, bpm, bar)) && beatSound(beatOf(most, bpm, bar)));
        CHECK(!beatSound(beatOf(-1e-9, bpm, 1)) && !beatSound(beatOf(most + 1e-9, bpm, 1)));
    }
}

// waveShare over a simulated song at each tempo, stepped at 1 ms for 12 s: 0 at the beats that start a period (with
// two beats a wave beats 1 and 3, with four beat 1), and from one such beat to the next rising evenly without a step
// back to just under 1; a period lasts beatsAWave beats, to the millisecond. Then the times to the next beat that the
// share of the beat is held at, which a read can give (between two of the game's writes, or a new song's tempo with
// the old song's seconds): at every tempo from 40 to 220 in steps of 0.5 and each beat in the bar, a beat's length or
// more, to a tenth more, gives that beat's start exactly, ((inBar - 1) mod n) / n; 0 gives just under the next beat's
// start, not that start; each share lies in [0, 1).
static void checkWaveShare() {
    using namespace probe;
    for (double bpm : {60.0, 90.0, 100.0, 133.0, 174.0, 210.0}) {
        const Song song{bpm, 0.0123, 2};
        const int n = beatsAWave(bpm);
        const double period = wavePeriod(bpm), rise = 0.001 / period;  // the share's rise in 1 ms
        double was = -1;
        std::vector<double> starts;  // when a period started
        for (int ms = 0; ms <= 12000; ++ms) {
            const double t = ms / 1000.0;
            const Beat b = songBeat(song, t);
            CHECK(beatSound(b));
            const double share = waveShare(b);
            CHECK(share >= 0 && share < 1);
            if (was >= 0 && share < was) {  // a period starts: from just under 1 to 0, at a beat that starts one
                CHECK(was > 1 - rise - 1e-9 && share < rise + 1e-9);
                CHECK(n == 1 || b.inBar == 1 || (n == 2 && b.inBar == 3));
                starts.push_back(t);
            } else if (was >= 0) {
                CHECK(near(share - was, rise, 1e-9));
            }
            was = share;
        }
        CHECK(starts.size() + 1 >= size_t(12.0 / period));
        for (size_t k = 1; k < starts.size(); ++k) CHECK(near(starts[k] - starts[k - 1], period, 0.0011));
        // At the beats themselves (the 41st to the 60th): 0 at those that start a period, the share of the period
        // that has passed at the others.
        for (int j = 40; j < 60; ++j) {
            const Beat b = songBeat(song, song.from + j * 60.0 / bpm);
            const int inPeriod = ((j + song.barAt) % 4) % n;  // beats of the period before this one
            CHECK(waveApart(waveShare(b), double(inPeriod) / n) < 1e-9);
        }
    }
    for (int k = 0; k <= 360; ++k) {
        const double bpm = 40.0 + 0.5 * k, beat = 60.0 / bpm;
        const int n = beatsAWave(bpm);
        for (int bar = 1; bar <= 4; ++bar) {
            const double start = double((bar - 1) % n) / n, next = double((bar - 1) % n + 1) / n;
            for (double toNext : {0.0, beat, 1.05 * beat, 1.1 * 60.0 / bpm}) {  // the last as beatSound's bound
                const Beat b = beatOf(toNext, bpm, bar);
                const double share = waveShare(b);
                CHECK(beatSound(b) && share >= 0 && share < 1);
                if (toNext == 0) CHECK(share < next && share > next - 1e-9);
                else CHECK(share == start);
            }
        }
    }
}

// clockTo: never below the clock; where it moved, equal to the target modulo the period and half a period or less on;
// a target up to half a period ahead reached at once, one behind leaving the clock as it is, whole periods either way
// changing nothing; and from any clock, a target running at a fixed rate is met within one of its periods and followed
// from then on. Then waveToBeat: the clock brought to the beat's share of the period and lead tenths of it on, the time
// and the car taken.
static void checkClockTo() {
    using namespace probe;
    const double clocks[] = {0.0, 0.37, 12.9, 4321.25, 98765.4321};
    for (double clock : clocks)
        for (int k = -300; k <= 300; ++k)
            for (double whole : {-7.0, 0.0, 3.0}) {
                const double target = clock + k * 0.01 + 0.003 + whole, to = clockTo(clock, target);
                CHECK(to >= clock);
                if (to != clock) CHECK(waveApart(to, target) < 1e-9 && to - clock <= kPulsePeriod / 2 + 1e-9);
            }
    for (double clock : clocks)
        for (double whole : {-7.0, 0.0, 3.0}) {
            for (double ahead : {0.0, 1e-6, 0.01, 0.25, 0.49, 0.5})
                CHECK(near(clockTo(clock, clock + ahead + whole), clock + ahead, 1e-9));
            for (double behind : {1e-6, 0.01, 0.25, 0.49}) CHECK(clockTo(clock, clock - behind + whole) == clock);
        }
    for (double rate : {0.4, 1.0, 1.7, 3.3})  // periods a second
        for (double hz : {30.0, 60.0, 144.0})
            for (double from : {0.0, 5.55})
                for (int k = 0; k < 20; ++k) {
                    double clock = from;
                    bool on = false;
                    for (int tick = 0; tick <= int(3 * hz); ++tick) {
                        const double t = tick / hz, target = from + 0.05 * k + rate * t, was = clock;
                        clock = clockTo(clock, target);
                        CHECK(clock >= was);
                        const bool now = waveApart(clock, target) < 1e-9;
                        if (on || t >= kPulsePeriod / rate) CHECK(now);
                        on = on || now;
                    }
                }
    Wave w;
    w.clock = 7.0;
    // Half a beat into beat 2 of a wave of two (0.75), and three places (0.3): 0.05 on from 7.
    waveToBeat(w, beatOf(0.25, 120, 2), 3.0, {4.f, 5.f, 6.f}, 12.5);
    CHECK(near(w.clock, 7.05, 1e-9) && w.when == 12.5 && same(w.at, {4.f, 5.f, 6.f}));
    waveToBeat(w, beatOf(0.25, 120, 2), 3.0, {4.f, 5.f, 6.f}, 12.6);  // the same beat again: the clock stays
    CHECK(near(w.clock, 7.05, 1e-9) && w.when == 12.6);
    waveToBeat(w, beatOf(0.25, 120, 2), 9.0, {4.f, 5.f, 6.f}, 12.7);  // 0.65: 0.6 ahead of the clock, waited for
    CHECK(near(w.clock, 7.05, 1e-9));
}

// The wave with Follows Music and at times no beat (none current, a tempo of 0, a time to the next beat that is
// not a number), ticks at 60 a second, a car driving at 20 m/s along arrows 5 m apart whose arrow k has place k (so
// lead is the car's front over the spacing): a tick without a sound beat goes through waveStep matching the car's
// speed, which runs on from the last tick's clock and time, whether that tick was on the beat or not; a tick with one
// through waveToBeat. The clock never runs back; the first tick on the beat again moves it half a period at most, and
// within one period of that it is on the beat.
static void checkMusicFallback() {
    using namespace probe;
    const double hz = 60, speed = 20, spacing = 5;
    const Song song{133.0, 0.05, 0};
    // From each time on, the beat is as the song gives it (0) or not sound in one of three ways.
    const std::pair<double, int> stretches[] = {{0.0, 0}, {2.0, 1}, {3.5, 0}, {5.0, 2}, {6.0, 0}, {7.0, 3}, {7.2, 0}};
    Wave w;
    bool onBeat = false;
    double since = 0;  // when the beat came back
    int fallbacks = 0, returns = 0;
    for (int tick = 0; tick <= int(10 * hz); ++tick) {
        const double t = tick / hz, x = speed * t, lead = (x + kNose) / spacing;
        const V3 car{float(x), 0.f, 0.f};
        int how = 0;
        for (const auto& s : stretches)
            if (t >= s.first) how = s.second;
        Beat b = songBeat(song, t);
        if (how == 1) b.valid = false;
        if (how == 2) b.bpm = 0;
        if (how == 3) b.toNext = std::nan("");
        const Wave before = w;
        if (beatSound(b)) {
            waveToBeat(w, b, lead, car, t);
            CHECK(how == 0 && w.clock >= before.clock);
            if (!onBeat) {
                since = t;
                CHECK(w.clock - before.clock <= kPulsePeriod / 2 + 1e-9);
                returns += tick > 0;
            }
            if (t >= since + wavePeriod(song.bpm) + 1.0 / hz)
                CHECK(waveApart(w.clock, (waveShare(b) + lead * kPulseStep / kPulsePeriod) * kPulsePeriod) < 1e-9);
            onBeat = true;
        } else {
            waveStep(w, true, car, t, spacing);
            const double moved = flatDist(car, before.at);
            CHECK(how != 0 && near(moved, speed / hz, 1e-4));
            CHECK(near(w.clock - before.clock, 1.0 / hz + moved * kPulseStep / spacing, 1e-9));
            fallbacks += onBeat;
            onBeat = false;
        }
        CHECK(w.when == t && same(w.at, car));
    }
    CHECK(fallbacks == 3 && returns == 3);
}

// ---- Follows Music's own wave ----

// waveStep with a step. Left out, it is kPulseStep: the clock is what it was, to the bit the same as with kPulseStep or
// pulseStep(kPulseWave) given, matching the car's speed and Steady. With pulseStep(20), a car driving a spacing every
// tick and the clock matching its speed, the clock gains the tick's time and a twentieth of a period each tick, over
// 10 s; Steady, the tick's time alone. At Spacings of 3, 5 and 10 m.
static void checkWaveStepLength() {
    using namespace probe;
    constexpr double dt = 0.125;  // a tick: a spacing every tick is 80 m/s at most, within kWaveSpeedMost
    constexpr int kTicks = 80;
    for (double spacing : {3.0, 5.0, 10.0})
        for (bool matching : {false, true}) {
            Wave a, b, c, d;  // the step left out; kPulseStep; pulseStep(kPulseWave); pulseStep(20)
            double was = 0;   // the clock as it was before there was a step to give
            for (int tick = 0; tick <= kTicks; ++tick) {
                const double t = 2.0 + tick * dt, before = d.clock;
                const V3 car{float(spacing * tick), 0.f, 0.f};
                waveStep(a, matching, car, t, spacing);
                waveStep(b, matching, car, t, spacing, kPulseStep);
                waveStep(c, matching, car, t, spacing, pulseStep(kPulseWave));
                waveStep(d, matching, car, t, spacing, pulseStep(20));
                CHECK(a.clock == b.clock && a.clock == c.clock);
                if (tick == 0) continue;
                was += dt + (matching ? spacing * kPulseStep / spacing : 0.0);
                CHECK(near(a.clock, was, 1e-9));
                CHECK(near(d.clock - before, dt + (matching ? 1.0 / 20 : 0.0), 1e-9));
            }
            CHECK(near(d.clock, kTicks * (dt + (matching ? 1.0 / 20 : 0.0)), 1e-9));
        }
}

// ---- when the arrows are not wanted ----

// ---- the arrows' colour ----
// The presets: Route Blue first, the game's own (as read from the race's kind) last; each has a label and a non-zero
// name for every place, known there. The kind's twelve places, in the order they were read from the game (7 base, 4
// light, 1 flash): light base light base base flash light base base base light base. 0.6.0's and 0.6.1's flash is known
// at the flash's place only; the race's light at a base place, its base at a light place, 0 and a name no preset has,
// nowhere.
static void checkPresets() {
    using namespace probe;
    CHECK(kIconPresetCount == 10 && !std::strcmp(kIconPresets[0].label, "Route Blue") &&
          !std::strcmp(kIconPresets[kIconPresetGame].label, "Race Pink"));
    const uint32_t game[kIconPlaces] = {0x291B1928, 0x561646E4, 0x7B587834};
    for (int p = 0; p < kIconPlaces; ++p) CHECK(kIconPresets[kIconPresetGame].names[p] == game[p]);
    for (const IconPreset& preset : kIconPresets) {
        CHECK(preset.label && *preset.label);
        for (int p = 0; p < kIconPlaces; ++p) CHECK(preset.names[p] != 0 && nameKnown(preset.names[p], IconPlace(p)));
    }
    const IconPlace base = kPlaceBase, light = kPlaceLight, flash = kPlaceFlash;
    const IconPlace read[] = {light, base, light, base, base, flash, light, base, base, base, light, base};
    CHECK(std::equal(std::begin(read), std::end(read), std::begin(kIconNamePlaces), std::end(kIconNamePlaces)));
    CHECK(nameKnown(kIconFlashBefore, kPlaceFlash) && !nameKnown(kIconFlashBefore, kPlaceBase) && !nameKnown(kIconFlashBefore, kPlaceLight));
    CHECK(!nameKnown(game[kPlaceLight], kPlaceBase) && !nameKnown(game[kPlaceBase], kPlaceLight));
    for (int p = 0; p < kIconPlaces; ++p) CHECK(!nameKnown(0, IconPlace(p)) && !nameKnown(0x12345678, IconPlace(p)));
}

// ---- the menu, the ini and the keys (solo_core.h) -------------------------------------------------------------------------
// A generator with a fixed seed for the random walks and the fuzz, so that every run tests the same cases.
struct Random {
    uint64_t s;
    uint32_t next() {
        s ^= s << 13;
        s ^= s >> 7;
        s ^= s << 17;
        return uint32_t(s >> 32);
    }
    int below(int n) { return int(next() % uint32_t(n)); }
};

static std::string valueOf(int row, int pos) {
    char b[32];
    solo::valueText(row, pos, b, sizeof b);
    return b;
}
static std::string shownOf(int row, int pos) {
    char b[32];
    solo::shownText(row, pos, b, sizeof b);
    return b;
}
static std::string inCase(std::string s, bool upper) {
    for (char& c : s) c = char(upper ? std::toupper(static_cast<unsigned char>(c)) : std::tolower(static_cast<unsigned char>(c)));
    return s;
}
static bool sameNoCase(const char* a, const char* b) { return inCase(a, false) == inCase(b, false); }
static bool samePositions(const int a[][solo::kRowCount], const int b[][solo::kRowCount]) {
    for (int k = 0; k < solo::kRouteKinds; ++k)
        if (!std::equal(a[k], a[k] + solo::kRowCount, b[k])) return false;
    return true;
}
static bool asciiText(const std::string& s) {
    return std::all_of(s.begin(), s.end(), [](char c) { return c >= ' ' && c <= '~'; });
}

// The kinds of route: three, in their order, with their tabs' (and sections') names and their routes' (the State
// text's), each section's header its name in brackets, the tabs' names different without regard to case; the four tabs'
// names, About last. The rows: the sixteen of every arrow tab in its order (written out here), with their sections and
// kinds; labels that differ from each other and from Menu Key and Kerosene Notice Shown without regard to case, with no
// '='; the labels of an earlier build's rows name no setting; each number's range, step and count from the constants of
// probe_core.h, and its default Settings'; the lists' choices and defaults; the switches'; the texts as the ini holds
// them and the menu shows them, all different within a row; and the ini's notes, held to the ranges and choices they
// name, the two that speak of a kind of route written out. The defaults per kind: every row's the same for the three
// kinds but Colour's, Route Blue on the waypoint's route and Race Pink on a mission's and a race's; and
// defaultPositions,
// which fills every kind so.
static void checkSoloRows() {
    using namespace solo;
    const char* const tabs[] = {"Waypoint", "Missions", "Races"};
    const char* const routes[] = {"Waypoint", "Mission", "Race"};
    CHECK(kRouteKinds == 3 && kRouteWaypoint == 0 && kRouteMission == 1 && kRouteRace == 2);
    for (int k = 0; k < kRouteKinds; ++k) {
        CHECK(kindValid(k) && !std::strcmp(kKindNames[k].tab, tabs[k]) && !std::strcmp(kKindNames[k].route, routes[k]));
        CHECK(kKindNames[k].header == "[" + std::string(tabs[k]) + "]" && !std::strcmp(tabName(k), tabs[k]));
        for (int o = 0; o < k; ++o) CHECK(!sameNoCase(kKindNames[k].tab, kKindNames[o].tab));
    }
    CHECK(!kindValid(-1) && !kindValid(kRouteKinds) && kTabAbout == kRouteKinds && kTabs == 4);
    CHECK(!std::strcmp(tabName(kTabAbout), "About") && !std::strcmp(tabName(-1), "") &&
          !std::strcmp(tabName(kTabs), ""));

    const char* const page[] = {"Show Arrows", "Colour", "Size", "Thickness", "Transparency", "Tilt", "Pulse",
                                "Draw Distance", "Spacing", "Wider On Straights", "Only At Turns", "Lead Me Back",
                                "Lane Changes", "Route Preview", "Only In A Vehicle", "Fade When Stopped"};
    const Section sections[] = {kSecTop,   kSecLook,  kSecLook,  kSecLook,  kSecLook,  kSecLook, kSecLook, kSecWhere,
                                kSecWhere, kSecWhere, kSecWhere, kSecWhere, kSecWhere, kSecWhere, kSecWhen, kSecWhen};
    const RowKind kinds[] = {kSwitch, kList,      kNumber, kNumber, kNumber, kNumber,    kList,   kNumber,
                             kNumber, kNumberOff, kSwitch, kSwitch, kList,   kNumberOff, kSwitch, kNumberOff};
    CHECK(kRowCount == 16 && sizeof page / sizeof page[0] == 16 && sizeof sections / sizeof sections[0] == 16 &&
          sizeof kinds / sizeof kinds[0] == 16);
    for (int r = 0; r < kRowCount; ++r) {
        const Row& row = kRows[r];
        CHECK(!std::strcmp(row.label, page[r]) && row.section == sections[r] && row.kind == kinds[r]);
        CHECK(!std::strchr(row.label, '=') && !sameNoCase(row.label, "Menu Key") && !sameNoCase(row.label, kNoticeLabel) &&
              asciiText(row.label));
        for (int o = 0; o < r; ++o) CHECK(!sameNoCase(row.label, kRows[o].label));
        CHECK(row.count >= 2 && row.def >= 0 && row.def < row.count);
        std::set<std::string> texts;
        for (int p = 0; p < row.count; ++p) texts.insert(valueOf(r, p));
        CHECK(int(texts.size()) == row.count);
    }
    for (const char* gone : {"In Missions", "In Races", "Mission Colour", "Race Colour"})
        CHECK(settingNamed(gone, std::strlen(gone)) == -1);

    const Settings d{};
    struct NumberRow { int row; double least, most, step; int count; double def; };
    const NumberRow numbers[] = {
        {kRowSize, probe::kChevronSizeLeast, probe::kChevronSizeMost, kSizeStep, 9, d.size},
        {kRowThickness, 0.25, 4, 0.25, 16, d.thickness},
        {kRowTransparency, 0, 80, 10, 9, double(d.transparency)},
        {kRowTilt, 0, probe::kChevronTiltMost, kTiltStep, 17, double(d.tilt)},
        {kRowDistance, probe::kArrowReachLeast, probe::kArrowReachMost, kReachStep, 56, double(d.reach)},
        {kRowSpacing, probe::kArrowSpacingLeast, 30, kSpacingStep, 28, double(d.spacing)},
    };
    for (const NumberRow& n : numbers) {
        const Row& row = kRows[n.row];
        CHECK(row.kind == kNumber && row.step == n.step && row.count == n.count);
        CHECK(rowNumber(n.row, 0) == n.least && rowNumber(n.row, row.count - 1) == n.most && rowNumber(n.row, row.def) == n.def);
        for (int p = 1; p < row.count; ++p) CHECK(rowNumber(n.row, p) - rowNumber(n.row, p - 1) == n.step);
        CHECK(!std::strcmp(optionLabel(n.row, 0), ""));
    }

    const char* presets[probe::kIconPresetCount];
    for (int i = 0; i < probe::kIconPresetCount; ++i) presets[i] = probe::kIconPresets[i].label;
    struct ListRow { int row; int def; const char* const* labels; int count; };
    const ListRow lists[] = {
        {kRowColour, d.colour, presets, probe::kIconPresetCount},
        {kRowPulse, d.pulse, kPulseLabels, kPulseChoices},
        {kRowLane, d.lane, kLaneLabels, kLaneChoices},
    };
    for (const ListRow& l : lists) {
        CHECK(kRows[l.row].kind == kList && kRows[l.row].count == l.count && kRows[l.row].def == l.def);
        for (int p = 0; p < l.count; ++p) CHECK(!std::strcmp(optionLabel(l.row, p), l.labels[p]) && valueOf(l.row, p) == l.labels[p]);
        CHECK(!std::strcmp(optionLabel(l.row, l.count), "") && !std::strcmp(optionLabel(l.row, -1), ""));
    }
    CHECK(valueOf(kRowColour, kRows[kRowColour].def) == "Route Blue");
    CHECK(valueOf(kRowPulse, kRows[kRowPulse].def) == "Follows Music" &&
          valueOf(kRowLane, kRows[kRowLane].def) == "Wave" && valueOf(kRowLead, kRows[kRowLead].def) == "On");
    // The Pulse row's four choices in their order, Follows Music the last.
    CHECK(kPulseChoices == 4 && kPulseOff == 0 && kPulseSteady == 1 && kPulseSpeed == 2 && kPulseMusic == 3);
    CHECK(valueOf(kRowPulse, kPulseSteady) == "Steady" && valueOf(kRowPulse, kPulseMusic) == "Follows Music");

    struct OffRow { int row; double least, most, step; int count; double def; };
    const OffRow offs[] = {
        {kRowWider, 2, 6, 1, 6, double(d.wider)},
        {kRowHints, probe::kNearWithinLeast, probe::kNearWithinMost, kHintsStep, 15, double(d.hintsWithin)},
        {kRowFadeStopped, probe::kIdleAfterLeast, probe::kIdleAfterMost, kStoppedStep, 16, double(d.stoppedAfter)},
    };
    for (const OffRow& n : offs) {  // Off, then the values from the least to the most
        const Row& row = kRows[n.row];
        CHECK(row.kind == kNumberOff && row.step == n.step && row.count == n.count && row.lo == n.least);
        CHECK(rowNumber(n.row, 0) == 0 && rowNumber(n.row, 1) == n.least && rowNumber(n.row, row.count - 1) == n.most &&
              rowNumber(n.row, row.def) == n.def && (row.def >= 1) == (n.row != kRowWider));
        for (int p = 2; p < row.count; ++p) CHECK(rowNumber(n.row, p) - rowNumber(n.row, p - 1) == n.step);
        CHECK(!std::strcmp(optionLabel(n.row, 0), "") && valueOf(n.row, 0) == "Off" && shownOf(n.row, 0) == "Off");
    }
    CHECK(d.hintsWithin == 60 && d.stoppedAfter == 10);
    CHECK(d.thickness == 1 && d.transparency == 0 && d.wider == 0 && !d.turnsOnly);  // as the arrows were without the rows

    struct SwitchRow { int row; bool def; };
    const SwitchRow switches[] = {{kRowArrows, d.arrows}, {kRowTurnsOnly, d.turnsOnly}, {kRowVehicleOnly, d.vehicleOnly}};
    for (const SwitchRow& s : switches) {
        CHECK(kRows[s.row].kind == kSwitch && kRows[s.row].count == 2 && kRows[s.row].def == int(s.def));
        CHECK(valueOf(s.row, 0) == "Off" && valueOf(s.row, 1) == "On" && shownOf(s.row, 1) == "On" && rowNumber(s.row, 1) == 1);
    }

    // Texts as the ini holds them and as the menu shows them, at the defaults and the ends; a position out of range is
    // brought into it, and a row that is none gives nothing.
    CHECK(valueOf(kRowSize, kRows[kRowSize].def) == "2.0" && shownOf(kRowSize, kRows[kRowSize].def) == "2.0");
    CHECK(valueOf(kRowTilt, kRows[kRowTilt].def) == "0" && shownOf(kRowTilt, kRows[kRowTilt].def) == "0\xC2\xB0");
    CHECK(valueOf(kRowDistance, kRows[kRowDistance].def) == "200" && shownOf(kRowDistance, kRows[kRowDistance].def) == "200 m");
    CHECK(valueOf(kRowSpacing, kRows[kRowSpacing].def) == "5" && shownOf(kRowSpacing, kRows[kRowSpacing].def) == "5 m");
    CHECK(valueOf(kRowArrows, 1) == "On" && valueOf(kRowArrows, 0) == "Off");
    CHECK(valueOf(kRowSize, 8) == "5.0" && valueOf(kRowSize, 1) == "1.5" && shownOf(kRowTilt, 16) == "80\xC2\xB0");
    CHECK(shownOf(kRowDistance, 55) == "600 m" && shownOf(kRowSpacing, 7) == "10 m" && shownOf(kRowSpacing, 27) == "30 m");
    CHECK(shownOf(kRowThickness, kRows[kRowThickness].def) == "1.00x" && valueOf(kRowThickness, 0) == "0.25" &&
          valueOf(kRowThickness, 15) == "4.00");
    CHECK(shownOf(kRowTransparency, kRows[kRowTransparency].def) == "0%" && shownOf(kRowTransparency, 5) == "50%" &&
          valueOf(kRowTransparency, 8) == "80");
    CHECK(shownOf(kRowWider, kRows[kRowWider].def) == "Off" && shownOf(kRowWider, 1) == "2x" && valueOf(kRowWider, 5) == "6");
    CHECK(valueOf(kRowSize, 99) == "5.0" && valueOf(kRowSize, -3) == "1.0" && valueOf(kRowColour, 10) == "Race Pink");
    CHECK(valueOf(-1, 0).empty() && valueOf(kRowCount, 0).empty() && shownOf(kRowCount, 0).empty());
    {
        char small[4];
        solo::shownText(kRowDistance, 55, small, sizeof small);
        CHECK(!std::strcmp(small, "600"));
    }

    // The notes: each the ini's comment over its row's line.
    for (int r = 0; r < kRowCount; ++r) {
        const Row& row = kRows[r];
        const std::string note = row.note;
        CHECK(!note.empty() && asciiText(note) && note.size() <= 116);
        if (row.kind == kSwitch) CHECK(note.size() >= 10 && note.compare(note.size() - 10, 10, "On or Off.") == 0);
        if (row.kind == kNumber) CHECK(note.find(valueOf(r, 0) + " to " + valueOf(r, row.count - 1)) != std::string::npos);
        if (row.kind == kNumberOff)
            CHECK(note.find("Off, or " + valueOf(r, 1) + " to " + valueOf(r, row.count - 1)) != std::string::npos);
        if (r == kRowColour || r == kRowPulse || r == kRowLane)
            for (int p = 0; p < row.count; ++p) CHECK(note.find(optionLabel(r, p)) != std::string::npos);
    }
    CHECK(std::string(kRows[kRowArrows].note) == "Lays arrows on the road along this kind of route. On or Off.");
    CHECK(std::string(kRows[kRowColour].note) ==
          "The arrows' colour: Route Blue, White, Yellow, Orange, Red, Pink, Purple, Blue, Green or Race Pink.");
    CHECK(std::string(kRows[kRowPulse].note) ==
          "The wave the arrows pulse in: Off, Steady, Follows Speed or Follows Music.");

    // The defaults per kind.
    int all[kRouteKinds][kRowCount];
    for (int(&kind)[kRowCount] : all) std::fill(std::begin(kind), std::end(kind), -7);
    defaultPositions(all);
    for (int k = 0; k < kRouteKinds; ++k)
        for (int r = 0; r < kRowCount; ++r) {
            const int want = r == kRowColour && k != kRouteWaypoint ? probe::kIconPresetGame : kRows[r].def;
            CHECK(rowDefault(k, r) == want && all[k][r] == want);
        }
    CHECK(valueOf(kRowColour, rowDefault(kRouteWaypoint, kRowColour)) == "Route Blue");
    CHECK(valueOf(kRowColour, rowDefault(kRouteMission, kRowColour)) == "Race Pink" &&
          valueOf(kRowColour, rowDefault(kRouteRace, kRowColour)) == "Race Pink");
    CHECK(rowDefault(-1, kRowSize) == 0 && rowDefault(kRouteKinds, kRowColour) == 0);
    CHECK(rowDefault(kRouteMission, -1) == 0 && rowDefault(kRouteMission, kRowCount) == 0);
}

// The values: every text the ini holds reads back as its position, exactly, in any case; a switch's words; what a list
// and a number refuse; and a sweep of each number from two steps under its range to two over it in quarter steps, which
// gives the nearest position in range, a half going up, exact only on a step.
static void checkSoloValues() {
    using namespace solo;
    auto reads = [](int row, const std::string& text, int want, bool wantExact) {
        int pos = -7;
        bool exact = !wantExact;
        return parseValue(row, text.c_str(), &pos, &exact) && pos == want && exact == wantExact;
    };
    auto refused = [](int row, const char* text) {
        int pos = -7;
        bool exact = true;
        return !parseValue(row, text, &pos, &exact) && pos == -7;
    };
    for (int r = 0; r < kRowCount; ++r)
        for (int p = 0; p < kRows[r].count; ++p) {
            const std::string t = valueOf(r, p);
            CHECK(reads(r, t, p, true) && reads(r, inCase(t, true), p, true) && reads(r, inCase(t, false), p, true));
        }
    for (int r : {kRowArrows, kRowTurnsOnly, kRowLead, kRowVehicleOnly}) {
        for (const char* w : {"on", "ON", "On", "1", "true", "True", "TRUE", "yes", "YES"}) CHECK(reads(r, w, 1, true));
        for (const char* w : {"off", "OFF", "0", "false", "FALSE", "no", "No"}) CHECK(reads(r, w, 0, true));
        for (const char* w : {"Onx", "", "2", "o", "of", "yess", "-1", "1.0"}) CHECK(refused(r, w));
    }
    for (int r : {kRowColour, kRowPulse, kRowLane})
        for (const char* w : {"0", "1", "3", "Teal", "", "Routes", "On"}) CHECK(refused(r, w));
    CHECK(reads(kRowColour, "race PINK", probe::kIconPresetGame, true) &&
          reads(kRowPulse, "follows SPEED", kPulseSpeed, true));
    CHECK(reads(kRowLane, "SMOOTH", kLaneSmooth, true) && reads(kRowLane, "quick", kLaneQuick, true) && reads(kRowPulse, "off", kPulseOff, true));
    CHECK(reads(kRowPulse, "FOLLOWS music", kPulseMusic, true) && reads(kRowPulse, "steady", kPulseSteady, true));
    for (const char* w : {"Follows", "Follows Musics", "Music"}) CHECK(refused(kRowPulse, w));

    for (int r : {kRowSize, kRowThickness, kRowTransparency, kRowTilt, kRowDistance, kRowSpacing}) {
        const Row& row = kRows[r];
        const int last = 4 * (row.count - 1);
        for (int k = -8; k <= last + 8; ++k) {
            char t[32];
            snprintf(t, sizeof t, "%.3f", row.lo + row.step * k / 4.0);
            const int nearest = int(std::floor((k + 2) / 4.0));
            CHECK(reads(r, t, std::min(std::max(nearest, 0), row.count - 1), k % 4 == 0 && k >= 0 && k <= last));
        }
        for (const char* w : {"", " ", "abc", "2e2", "200abc", "200 m", "1,5", "nan", "inf", ".5", "1234567890123", "2.", "+",
                              "-", "--5", "0x10", " 200", "200 "})
            CHECK(refused(r, w));
    }
    CHECK(reads(kRowDistance, "9999", 55, false) && reads(kRowDistance, "-5", 0, false) &&
          reads(kRowDistance, "204", 15, false));
    CHECK(reads(kRowDistance, "205", 16, false) && reads(kRowDistance, "200", 15, true) && reads(kRowDistance, "000000000200", 15, true));
    CHECK(reads(kRowSize, "2.25", 3, false) && reads(kRowSize, "2.2", 2, false) && reads(kRowSize, "+3", 4, true));
    CHECK(reads(kRowSpacing, "+3", 0, true) && reads(kRowTilt, "-0", 0, true) && reads(kRowTilt, "999999999999", 16, false));
    int pos = -7;
    CHECK(!parseValue(-1, "On", &pos, nullptr) && !parseValue(kRowCount, "On", &pos, nullptr) && !parseValue(kRowArrows, nullptr, &pos, nullptr));
    CHECK(pos == -7 && parseValue(kRowArrows, "On", &pos, nullptr) && pos == 1);
}

// How far the arrows reach: the Draw Distance row's, at most as far as kArrowMost arrows go at the Spacing row's; with
// gaps on purpose the row's own.
static void checkReach() {
    solo::Settings s;
    CHECK(solo::reachOf(s) == 200);
    s.reach = 600;
    CHECK(solo::reachOf(s) == 335);
    s.spacing = 9;
    CHECK(solo::reachOf(s) == 600);
    s.spacing = 3;
    CHECK(solo::reachOf(s) == 201);
    s.wider = 2;
    CHECK(solo::reachOf(s) == 600);
    s.wider = 0, s.turnsOnly = true;
    CHECK(solo::reachOf(s) == 600);
}

// The menu: a new one is closed, on the Waypoint tab and the first row, and asks for no key. The tab before and after:
// round the four tabs both ways from every tab, the selected row kept (one out of range too) and no position changed;
// four steps either way come back, having shown every tab once. In each arrow tab: Down goes round the fifteen rows
// once, Up from the first is the last, and neither changes a value; each of the five keys on every row from every
// position of that tab's kind: no other row's position changes, and but for Enter only that kind's position of that row
// can, within its range; the step names that kind and row exactly when it changed, and with no row synced never all or
// sync; Left, Right and Enter leave the selection; a switch flips on Left and Right; a list goes round both ends; a
// number stops at both ends; Enter leaves the tab's kind's position and syncs the row (checkSyncStep); none makes the
// menu ask. In About: Up, Down, Left and Right change nothing, the selected row included, and Enter alone makes the
// menu ask. While it asks no key does anything, a tab's neither. A tab or a selected row out of range is the first's.
// Then a random walk of 100,000 keys keeps all of it, a synced row's position changing in every kind.
static void checkSoloMenu() {
    using namespace solo;
    const Nav keys[] = {kNavUp, kNavDown, kNavLeft, kNavRight, kNavEnter, kNavTabBefore, kNavTabAfter};
    const Nav rowKeys[] = {kNavUp, kNavDown, kNavLeft, kNavRight, kNavEnter};
    int def[kRouteKinds][kRowCount];
    defaultPositions(def);
    // A menu at the defaults, on a tab, with a row selected.
    auto menuAt = [&def](int tab, int cursor) {
        Menu m;
        std::memcpy(m.pos, def, sizeof m.pos);
        m.tab = tab;
        m.cursor = cursor;
        return m;
    };
    auto none = [](const MenuChange& c) { return c.kind == -1 && c.row == -1; };
    {
        Menu m;
        CHECK(!m.open && m.tab == kRouteWaypoint && m.cursor == 0 && !m.asking);
    }

    for (int tab = 0; tab < kTabs; ++tab)
        for (int cursor : {0, 1, 5, kRowCount - 1, -3, kRowCount + 2}) {
            Menu after = menuAt(tab, cursor), before = menuAt(tab, cursor);
            CHECK(none(menuStep(after, kNavTabAfter)) && after.tab == (tab + 1) % kTabs && after.cursor == cursor);
            CHECK(none(menuStep(before, kNavTabBefore)) && before.tab == (tab + kTabs - 1) % kTabs &&
                  before.cursor == cursor);
            CHECK(samePositions(after.pos, def) && samePositions(before.pos, def) && !after.asking && !before.asking);
        }
    for (Nav key : {kNavTabAfter, kNavTabBefore}) {
        Menu m = menuAt(kRouteWaypoint, 4);
        bool seen[kTabs] = {};
        for (int i = 0; i < kTabs; ++i) {
            CHECK(m.tab >= 0 && m.tab < kTabs && !seen[m.tab]);
            if (m.tab >= 0 && m.tab < kTabs) seen[m.tab] = true;
            menuStep(m, key);
        }
        CHECK(m.tab == kRouteWaypoint && m.cursor == 4);
    }
    {
        Menu m = menuAt(kRouteWaypoint, 0);
        for (int want : {int(kRouteMission), int(kRouteRace), kTabAbout, int(kRouteWaypoint)})
            CHECK(none(menuStep(m, kNavTabAfter)) && m.tab == want);
        CHECK(none(menuStep(m, kNavTabBefore)) && m.tab == kTabAbout);
    }

    for (int kind = 0; kind < kRouteKinds; ++kind) {
        Menu m = menuAt(kind, 0);
        bool seen[kRowCount] = {};
        for (int i = 0; i < kRowCount; ++i) {
            CHECK(m.cursor >= 0 && m.cursor < kRowCount && !seen[m.cursor]);
            if (m.cursor >= 0 && m.cursor < kRowCount) seen[m.cursor] = true;
            CHECK(none(menuStep(m, kNavDown)) && !m.asking && m.tab == kind);
        }
        CHECK(m.cursor == 0 && samePositions(m.pos, def));
        CHECK(none(menuStep(m, kNavUp)) && m.cursor == kRowCount - 1 && none(menuStep(m, kNavDown)) && m.cursor == 0);
        CHECK(samePositions(m.pos, def) && !m.asking);

        for (int r = 0; r < kRowCount; ++r) {
            const int count = kRows[r].count;
            for (int p = 0; p < count; ++p)
                for (Nav key : rowKeys) {
                    Menu t = menuAt(kind, r);
                    t.pos[kind][r] = p;
                    int before[kRouteKinds][kRowCount];
                    std::memcpy(before, t.pos, sizeof before);
                    const MenuChange got = menuStep(t, key);
                    const int now = t.pos[kind][r];
                    for (int k = 0; k < kRouteKinds; ++k)
                        for (int o = 0; o < kRowCount; ++o)
                            if (o != r || (k != kind && key != kNavEnter)) CHECK(t.pos[k][o] == before[k][o]);
                    CHECK(now >= 0 && now < count && t.tab == kind && !t.asking);
                    if (key == kNavEnter) {  // the row is synced, its position kept
                        CHECK(now == p && t.cursor == r && got.kind == kind && got.row == r && got.sync && t.synced[r]);
                        continue;
                    }
                    CHECK(now != p ? got.kind == kind && got.row == r && !got.all && !got.sync : none(got));
                    if (key == kNavUp || key == kNavDown) {
                        CHECK(now == p && t.cursor == (r + (key == kNavUp ? kRowCount - 1 : 1)) % kRowCount);
                        continue;
                    }
                    CHECK(t.cursor == r);
                    int want = p;
                    if (kRows[r].kind == kSwitch) want = 1 - p;
                    else if (kRows[r].kind == kList) want = key == kNavLeft ? (p + count - 1) % count : (p + 1) % count;
                    else if (key == kNavLeft) want = std::max(p - 1, 0);
                    else if (key == kNavRight) want = std::min(p + 1, count - 1);
                    CHECK(now == want);
                }
        }
    }

    for (int cursor : {-1000, -1, 0, 3, kRowCount - 1, int(kRowCount), 1000})
        for (Nav key : rowKeys) {
            Menu t = menuAt(kTabAbout, cursor);
            CHECK(none(menuStep(t, key)) && t.tab == kTabAbout && t.cursor == cursor && samePositions(t.pos, def));
            CHECK(t.asking == (key == kNavEnter));
        }

    for (int tab : {-1, 0, 1, 2, 3, kTabs})
        for (int cursor : {0, 6, int(kRowCount)})
            for (Nav key : keys) {
                Menu t = menuAt(tab, cursor);
                t.asking = true;
                CHECK(none(menuStep(t, key)) && t.asking && t.tab == tab && t.cursor == cursor &&
                      samePositions(t.pos, def));
            }

    for (int bad : {-1000, -1, kTabs, kTabs + 1, 1000})  // a tab out of range is the first's, Waypoint
        for (int cursor : {0, 2})
            for (Nav key : keys) {
                Menu t = menuAt(bad, cursor), first = menuAt(kRouteWaypoint, cursor);
                const MenuChange got = menuStep(t, key), want = menuStep(first, key);
                CHECK(got.kind == want.kind && got.row == want.row && t.tab == first.tab && t.cursor == first.cursor);
                CHECK(got.all == want.all && got.sync == want.sync && t.synced[cursor] == first.synced[cursor]);
                CHECK(samePositions(t.pos, first.pos) && t.asking == first.asking);
            }
    for (int kind = 0; kind < kRouteKinds; ++kind)  // a selected row out of range is the first
        for (int bad : {-1000, -1, int(kRowCount), kRowCount + 1, 1000})
            for (Nav key : rowKeys) {
                Menu t = menuAt(kind, bad), first = menuAt(kind, 0);
                const MenuChange got = menuStep(t, key), want = menuStep(first, key);
                CHECK(got.kind == want.kind && got.row == want.row && t.tab == first.tab && t.cursor == first.cursor);
                CHECK(got.all == want.all && got.sync == want.sync && t.synced[0] == first.synced[0]);
                CHECK(samePositions(t.pos, first.pos) && !t.asking);
            }

    Random rnd{0x5EED0001};
    Menu w = menuAt(kRouteWaypoint, 0);
    for (int i = 0; i < 100000; ++i) {
        const Nav key = keys[rnd.below(int(sizeof keys / sizeof keys[0]))];
        int before[kRouteKinds][kRowCount];
        std::memcpy(before, w.pos, sizeof before);
        const int tab = w.tab, cursor = w.cursor;
        const MenuChange got = menuStep(w, key);
        // The menu asks exactly after Enter in About; the walk then answers, as the plugin does.
        CHECK(w.asking == (tab == kTabAbout && key == kNavEnter));
        w.asking = false;
        const bool tabKey = key == kNavTabBefore || key == kNavTabAfter;
        const int tabNow = key == kNavTabAfter    ? (tab + 1) % kTabs
                           : key == kNavTabBefore ? (tab + kTabs - 1) % kTabs
                                                  : tab;
        CHECK(w.tab == tabNow);
        if (tab == kTabAbout || (key != kNavUp && key != kNavDown)) CHECK(w.cursor == cursor);
        bool inRange = w.cursor >= 0 && w.cursor < kRowCount, others = true;
        for (int k = 0; k < kRouteKinds; ++k)
            for (int o = 0; o < kRowCount; ++o) {
                inRange = inRange && w.pos[k][o] >= 0 && w.pos[k][o] < kRows[o].count;
                if (o != got.row || (k != got.kind && !got.all)) others = others && w.pos[k][o] == before[k][o];
            }
        CHECK(inRange && others);
        CHECK(none(got) || (!tabKey && solo::kindValid(tab) && got.kind == tab && got.row == cursor &&
                            got.sync == (key == kNavEnter) &&
                            (got.sync || w.pos[tab][cursor] != before[tab][cursor])));
    }
}

// RouteArrows.ini at its defaults, as the designs give it (DESIGN-093 section 9, FEATURES-112 section 1), lines ending
// CR LF.
// It is the file a first start writes: Synced Settings names the rows a first install syncs.
static const char kIniDefaults[] =
    "; Route Arrows settings.\r\n"
    "; The menu in the game changes them and then writes this file anew: text you add here is not kept.\r\n"
    "; To change them here, close the game first, or press ViceHook's plugin reload key (Insert) after you save.\r\n"
    "; A setting that is missing or makes no sense takes its default.\r\n"
    "\r\n"
    "; The key that opens and closes the menu: F1 to F12, Insert, Delete, Home, End, PageUp, PageDown, Pause, "
    "ScrollLock,\r\n"
    "; or another key's code such as 0x4B (K). Only the keyboard opens the menu; a controller works inside it.\r\n"
    "Menu Key = F11\r\n"
    "\r\n"
    "; Only for players who also use Kerosene, whose Noclip key is F11 too. Route Arrows says so once, in a corner "
    "message,\r\n"
    "; and then writes Yes here. Write No to see that message again.\r\n"
    "Kerosene Notice Shown = No\r\n"
    "\r\n"
    "; The settings kept the same for all three kinds of route (in the menu: Enter, or A on a controller, "
    "on a row):\r\n"
    "; their names with commas between, or None.\r\n"
    "Synced Settings = Size, Thickness, Transparency, Tilt, Pulse, Draw Distance, Spacing, Wider On Straights, "
    "Only At Turns, Lead Me Back, Lane Changes, Route Preview, Only In A Vehicle, Fade When Stopped\r\n"
    "\r\n"
    "; Each kind of route has its own arrows: the route to your waypoint, a mission's route and a race's.\r\n"
    "; The three sections below hold the same settings, one set for each.\r\n"
    "\r\n"
    "[Waypoint]\r\n"
    "; Lays arrows on the road along this kind of route. On or Off.\r\n"
    "Show Arrows = On\r\n"
    "\r\n"
    "; The arrows' colour: Route Blue, White, Yellow, Orange, Red, Pink, Purple, Blue, Green or Race Pink.\r\n"
    "Colour = Route Blue\r\n"
    "; How big each arrow is: 1.0 to 5.0 in steps of 0.5.\r\n"
    "Size = 2.0\r\n"
    "; How thick each arrow is, apart from its size: 0.25 to 4.00 in steps of 0.25. 1.00 is how the game makes them.\r\n"
    "Thickness = 1.00\r\n"
    "; How see-through the arrows are, in percent: 0 to 80 in steps of 10. 0 is solid.\r\n"
    "Transparency = 0\r\n"
    "; How far the arrows lean back towards you, in degrees: 0 to 80 in steps of 5.\r\n"
    "Tilt = 0\r\n"
    "; The wave the arrows pulse in: Off, Steady, Follows Speed or Follows Music.\r\n"
    "Pulse = Follows Music\r\n"
    "\r\n"
    "; How far ahead the arrows reach, in metres: 50 to 600 in steps of 10.\r\n"
    "Draw Distance = 200\r\n"
    "; The gap between two arrows, in metres: 3 to 30.\r\n"
    "Spacing = 5\r\n"
    "; On straights the gap between two arrows is so many times wider than in curves: Off, or 2 to 6 times.\r\n"
    "Wider On Straights = Off\r\n"
    "; Shows the arrows only around turns of 45 degrees or more, and where a route starts. On or Off.\r\n"
    "Only At Turns = Off\r\n"
    "; The first arrows start in front of you and lead back to the route. On or Off.\r\n"
    "Lead Me Back = On\r\n"
    "; How the arrows move over when you change lanes: Wave, one after another; Smooth, together; Quick, almost at once.\r\n"
    "Lane Changes = Wave\r\n"
    "; Dimmer arrows where a later part of the route passes within this many metres: "
    "Off, or 20 to 150 in steps of 10.\r\n"
    "Route Preview = 60\r\n"
    "\r\n"
    "; Shows the arrows only while you are in a vehicle. On or Off.\r\n"
    "Only In A Vehicle = On\r\n"
    "; Fades the arrows out when you have stood still for this many seconds: Off, or 2 to 30 in steps of 2.\r\n"
    "Fade When Stopped = 10\r\n"
    "\r\n"
    "[Missions]\r\n"
    "; The same settings as under [Waypoint].\r\n"
    "Show Arrows = On\r\n"
    "Colour = Race Pink\r\n"
    "Size = 2.0\r\n"
    "Thickness = 1.00\r\n"
    "Transparency = 0\r\n"
    "Tilt = 0\r\n"
    "Pulse = Follows Music\r\n"
    "Draw Distance = 200\r\n"
    "Spacing = 5\r\n"
    "Wider On Straights = Off\r\n"
    "Only At Turns = Off\r\n"
    "Lead Me Back = On\r\n"
    "Lane Changes = Wave\r\n"
    "Route Preview = 60\r\n"
    "Only In A Vehicle = On\r\n"
    "Fade When Stopped = 10\r\n"
    "\r\n"
    "[Races]\r\n"
    "; The same settings as under [Waypoint].\r\n"
    "Show Arrows = On\r\n"
    "Colour = Race Pink\r\n"
    "Size = 2.0\r\n"
    "Thickness = 1.00\r\n"
    "Transparency = 0\r\n"
    "Tilt = 0\r\n"
    "Pulse = Follows Music\r\n"
    "Draw Distance = 200\r\n"
    "Spacing = 5\r\n"
    "Wider On Straights = Off\r\n"
    "Only At Turns = Off\r\n"
    "Lead Me Back = On\r\n"
    "Lane Changes = Wave\r\n"
    "Route Preview = 60\r\n"
    "Only In A Vehicle = On\r\n"
    "Fade When Stopped = 10\r\n";

// RouteArrows.ini at its defaults as an earlier build wrote it (DESIGN-091 section 9.1): Menu Key, fifteen rows under
// no section, and the notice.
static const char kIni090[] =
    "; Route Arrows settings.\r\n"
    "; The menu in the game changes them and then writes this file anew: text you add here is not kept.\r\n"
    "; To change them here, close the game first, or press ViceHook's plugin reload key (Insert) after you save.\r\n"
    "; A setting that is missing or makes no sense takes its default.\r\n"
    "\r\n"
    "; The key that opens and closes the menu: F1 to F12, Insert, Delete, Home, End, PageUp, PageDown, Pause, "
    "ScrollLock,\r\n"
    "; or another key's code such as 0x4B (K). Only the keyboard opens the menu; a controller works inside it.\r\n"
    "Menu Key = F11\r\n"
    "\r\n"
    "; Lays arrows on the road along your GPS route. On or Off.\r\n"
    "Show Arrows = On\r\n"
    "; Also along a mission's route, when you have set no waypoint. On or Off.\r\n"
    "In Missions = On\r\n"
    "; Also in a race, along its route to the next checkpoint. On or Off.\r\n"
    "In Races = On\r\n"
    "\r\n"
    "; The colour on the route to your waypoint: Route, White, Yellow, Orange, Red, Pink, Purple, Blue, Green or Race pink.\r\n"
    "Colour = Route\r\n"
    "; The colour on a mission's route: the same choices as Colour.\r\n"
    "Mission Colour = Race pink\r\n"
    "; The colour on a race's route: the same choices as Colour.\r\n"
    "Race Colour = Race pink\r\n"
    "; How big each arrow is: 1.0 to 5.0 in steps of 0.5.\r\n"
    "Size = 2.0\r\n"
    "; How far the arrows lean back towards you, in degrees: 0 to 80 in steps of 5.\r\n"
    "Tilt = 0\r\n"
    "; The wave the arrows pulse in: Off, Matches Your Speed or Constant.\r\n"
    "Pulse = Matches Your Speed\r\n"
    "\r\n"
    "; How far ahead the arrows reach, in metres: 50 to 600 in steps of 10.\r\n"
    "Distance = 200\r\n"
    "; The gap between two arrows, in metres: 3 to 10.\r\n"
    "Spacing = 5\r\n"
    "; What the arrows do when you change lanes: Nudge Me Over, Follow The Route or Calm.\r\n"
    "Lane Changes = Nudge Me Over\r\n"
    "; Dimmer arrows where a later part of the route passes nearby. On or Off.\r\n"
    "Nearby Route Hints = On\r\n"
    "\r\n"
    "; Shows the arrows only while you are in a vehicle. On or Off.\r\n"
    "Only In A Vehicle = On\r\n"
    "; Fades the arrows out when you have stood still for 10 seconds. On or Off.\r\n"
    "Fade When Stopped = On\r\n"
    "\r\n"
    "; Only for players who also use Kerosene, whose Noclip key is F11 too. Route Arrows says so once, in a corner "
    "message,\r\n"
    "; and then writes Yes here. Write No to see that message again.\r\n"
    "Kerosene Notice Shown = No\r\n";

// RouteArrows.ini at its defaults as the builds of 0.9.2 wrote it before rows and choices were renamed: the old names
// in a whole file, under the three sections (kIni090 holds its rows under no section).
static const char kIniOldNames[] =
    "; Route Arrows settings.\r\n"
    "; The menu in the game changes them and then writes this file anew: text you add here is not kept.\r\n"
    "; To change them here, close the game first, or press ViceHook's plugin reload key (Insert) after you save.\r\n"
    "; A setting that is missing or makes no sense takes its default.\r\n"
    "\r\n"
    "; The key that opens and closes the menu: F1 to F12, Insert, Delete, Home, End, PageUp, PageDown, Pause, "
    "ScrollLock,\r\n"
    "; or another key's code such as 0x4B (K). Only the keyboard opens the menu; a controller works inside it.\r\n"
    "Menu Key = F11\r\n"
    "\r\n"
    "; Only for players who also use Kerosene, whose Noclip key is F11 too. Route Arrows says so once, in a corner "
    "message,\r\n"
    "; and then writes Yes here. Write No to see that message again.\r\n"
    "Kerosene Notice Shown = No\r\n"
    "\r\n"
    "; The settings kept the same for all three kinds of route (in the menu: Enter, or A on a controller, "
    "on a row):\r\n"
    "; their names with commas between, or None.\r\n"
    "Synced Settings = None\r\n"
    "\r\n"
    "; Each kind of route has its own arrows: the route to your waypoint, a mission's route and a race's.\r\n"
    "; The three sections below hold the same settings, one set for each.\r\n"
    "\r\n"
    "[Waypoint]\r\n"
    "; Lays arrows on the road along this kind of route. On or Off.\r\n"
    "Show Arrows = On\r\n"
    "\r\n"
    "; The arrows' colour: Route, White, Yellow, Orange, Red, Pink, Purple, Blue, Green or Race pink.\r\n"
    "Colour = Route\r\n"
    "; How big each arrow is: 1.0 to 5.0 in steps of 0.5.\r\n"
    "Size = 2.0\r\n"
    "; How far the arrows lean back towards you, in degrees: 0 to 80 in steps of 5.\r\n"
    "Tilt = 0\r\n"
    "; The wave the arrows pulse in: Off, Matches Your Speed, Constant or Matches The Music.\r\n"
    "Pulse = Matches Your Speed\r\n"
    "\r\n"
    "; How far ahead the arrows reach, in metres: 50 to 600 in steps of 10.\r\n"
    "Distance = 200\r\n"
    "; The gap between two arrows, in metres: 3 to 10.\r\n"
    "Spacing = 5\r\n"
    "; What the arrows do when you change lanes: Nudge Me Over, Follow The Route or Calm.\r\n"
    "Lane Changes = Nudge Me Over\r\n"
    "; Dimmer arrows where a later part of the route passes within this many metres: "
    "Off, or 20 to 150 in steps of 10.\r\n"
    "Nearby Route Hints = 60\r\n"
    "\r\n"
    "; Shows the arrows only while you are in a vehicle. On or Off.\r\n"
    "Only In A Vehicle = On\r\n"
    "; Fades the arrows out when you have stood still for this many seconds: Off, or 2 to 30 in steps of 2.\r\n"
    "Fade When Stopped = 10\r\n"
    "\r\n"
    "[Missions]\r\n"
    "; The same settings as under [Waypoint].\r\n"
    "Show Arrows = On\r\n"
    "Colour = Race pink\r\n"
    "Size = 2.0\r\n"
    "Tilt = 0\r\n"
    "Pulse = Matches Your Speed\r\n"
    "Distance = 200\r\n"
    "Spacing = 5\r\n"
    "Lane Changes = Nudge Me Over\r\n"
    "Nearby Route Hints = 60\r\n"
    "Only In A Vehicle = On\r\n"
    "Fade When Stopped = 10\r\n"
    "\r\n"
    "[Races]\r\n"
    "; The same settings as under [Waypoint].\r\n"
    "Show Arrows = On\r\n"
    "Colour = Race pink\r\n"
    "Size = 2.0\r\n"
    "Tilt = 0\r\n"
    "Pulse = Matches Your Speed\r\n"
    "Distance = 200\r\n"
    "Spacing = 5\r\n"
    "Lane Changes = Nudge Me Over\r\n"
    "Nearby Route Hints = 60\r\n"
    "Only In A Vehicle = On\r\n"
    "Fade When Stopped = 10\r\n";

// Parses a file's text, as a string.
static solo::Ini parsed(const std::string& s) { return solo::parseIni(s.data(), s.size()); }

// No row synced, for formatIni.
static const bool kNoSync[solo::kRowCount] = {};

// A text with zero bytes in it, from a literal: all of it but the literal's own end.
template <size_t N> static std::string bytes(const char (&s)[N]) { return std::string(s, N - 1); }

// The ini: the defaults' text byte for byte, as a first start writes it (defaultIni), its lines ASCII and at most 120
// long but Synced Settings', whose length is the synced rows' names'; Menu Key's line and the notice's once each, in
// that order, before the sections; the three sections' headers once each and in order, each with every row's line
// once, in order, under its note in the first and under kIniSameAs's line alone in the others; each kind's values
// written under its own header. The round trip of the defaults, of every position of every row of every kind and
// of 2,000 random settings of all three kinds, each with three keys and the notice both ways, and of every key the file
// may name; a key that cannot be used written as F11. The empty text; what is tolerated; each kind of wrong line with
// its note and the default (the kind's own) or the nearest value; a comment after a value; the later of two lines, and
// of two sections; each of the 48 settings' lines broken alone; the notes' limit; Menu Key's names and what it refuses.
// The sections: the headers' forms and case; a line starting with '[' that is no section, with what follows it skipped;
// a row's line before any header; Menu Key and the notice inside a section and inside a skipped part; the file an
// earlier build wrote; found up to 48; hostile lines; and the fuzz: random bytes, the default text and the one with no
// row synced with bytes changed, and random lines of the file's own kinds.
static void checkSoloIni() {
    using namespace solo;
    int def[kRouteKinds][kRowCount];
    defaultPositions(def);
    const Ini start = defaultIni();
    const std::string text = formatIni(start.pos, start.synced, start.menuKey, start.noticeShown);
    CHECK(text == kIniDefaults);

    std::vector<std::string> lines;
    for (size_t at = 0; at < text.size();) {
        const size_t end = text.find("\r\n", at);
        CHECK(end != std::string::npos);
        if (end == std::string::npos) break;
        lines.push_back(text.substr(at, end - at));
        at = end + 2;
    }
    for (const std::string& line : lines)
        CHECK((line.size() <= 120 || line.compare(0, 18, "Synced Settings = ") == 0) && asciiText(line));
    // The lines in [from, to) that start with head: how many, and the first one's index in where.
    auto startingWith = [&lines](const std::string& head, size_t from, size_t to, size_t* where) {
        size_t found = 0;
        for (size_t i = from; i < to && i < lines.size(); ++i)
            if (lines[i].compare(0, head.size(), head) == 0 && !found++) *where = i;
        return found;
    };
    size_t keyAt = 0, noticeAt = 0, headerAt[kRouteKinds] = {};
    CHECK(startingWith("Menu Key = ", 0, lines.size(), &keyAt) == 1 && lines[keyAt] == "Menu Key = F11");
    CHECK(startingWith("Kerosene Notice Shown = ", 0, lines.size(), &noticeAt) == 1 &&
          lines[noticeAt] == "Kerosene Notice Shown = No" && noticeAt > keyAt);
    for (int k = 0; k < kRouteKinds; ++k) {
        CHECK(startingWith(kKindNames[k].header, 0, lines.size(), &headerAt[k]) == 1 &&
              lines[headerAt[k]] == kKindNames[k].header);
        CHECK(headerAt[k] > (k ? headerAt[k - 1] : noticeAt));
    }
    for (int k = 0; k < kRouteKinds; ++k) {
        const size_t end = k + 1 < kRouteKinds ? headerAt[k + 1] : lines.size();
        size_t last = headerAt[k];
        if (k) {  // the comment, the rows, and a blank line before the next section
            CHECK(lines[headerAt[k] + 1] == "; The same settings as under [Waypoint].");
            CHECK(end - headerAt[k] == size_t(kRowCount) + 2 + (k + 1 < kRouteKinds ? 1 : 0));
        }
        for (int r = 0; r < kRowCount; ++r) {
            const std::string head = std::string(kRows[r].label) + " = ";
            size_t where = 0;
            CHECK(startingWith(head, headerAt[k], end, &where) == 1 && where > last &&
                  lines[where] == head + valueOf(r, def[k][r]));
            if (k == 0) CHECK(where > 0 && lines[where - 1] == std::string("; ") + kRows[r].note);
            else CHECK(where == headerAt[k] + 2 + size_t(r));
            last = where;
        }
    }
    {  // each kind's values under its own header: Size 1.0 on the waypoint's route, 1.5 on a mission's, 2.0 on a race's
        int pos[kRouteKinds][kRowCount];
        std::memcpy(pos, def, sizeof pos);
        for (int k = 0; k < kRouteKinds; ++k) pos[k][kRowSize] = k;
        const std::string s = formatIni(pos, kNoSync, kMenuKeyDefault, false);
        const size_t w = s.find("\r\n[Waypoint]\r\n"), m = s.find("\r\n[Missions]\r\n"), r = s.find("\r\n[Races]\r\n");
        const size_t sw = s.find("\r\nSize = 1.0\r\n"), sm = s.find("\r\nSize = 1.5\r\n");
        const size_t sr = s.find("\r\nSize = 2.0\r\n");
        CHECK(w < sw && sw < m && m < sm && sm < r && r < sr && sr != std::string::npos);
    }

    CHECK(kIniSettings == 51);
    auto roundTrip = [](const int pos[][kRowCount], int key, bool notice) {
        const Ini ini = parsed(formatIni(pos, kNoSync, key, notice));
        return samePositions(ini.pos, pos) && ini.menuKey == key && ini.noticeShown == notice &&
               ini.found == kIniSettings && ini.notes.empty();
    };
    // Each set of positions with F11, Home and a key with no name, and the notice not shown and shown.
    auto roundTrips = [&roundTrip](const int pos[][kRowCount]) {
        for (int key : {kKeyF11, 0x24, 0x4B})
            for (bool notice : {false, true}) CHECK(roundTrip(pos, key, notice));
    };
    roundTrips(def);
    for (int k = 0; k < kRouteKinds; ++k)
        for (int r = 0; r < kRowCount; ++r)
            for (int p = 0; p < kRows[r].count; ++p) {
                int pos[kRouteKinds][kRowCount];
                std::memcpy(pos, def, sizeof pos);
                pos[k][r] = p;
                roundTrips(pos);
            }
    Random rnd{0x5EED0002};
    for (int i = 0; i < 2000; ++i) {
        int pos[kRouteKinds][kRowCount];
        for (int k = 0; k < kRouteKinds; ++k)
            for (int r = 0; r < kRowCount; ++r) pos[k][r] = rnd.below(kRows[r].count);
        roundTrips(pos);
    }
    for (int vk = 0; vk < kKeyCodes; ++vk)
        if (keyUsable(vk)) CHECK(roundTrip(def, vk, false) && roundTrip(def, vk, true));
    CHECK(formatIni(def, kNoSync, 0x4B, false).find("\r\nMenu Key = 0x4B\r\n") != std::string::npos);
    for (int refused : {0, kKeyEnter, 0xC3, 0xC8, 300, kKeyQ, kKeyE})  // written as F11
        CHECK(formatIni(def, start.synced, refused, false) == text);
    {
        std::string yes = text;
        const std::string no = "\r\nKerosene Notice Shown = No\r\n";
        yes.replace(yes.find(no), no.size(), "\r\nKerosene Notice Shown = Yes\r\n");
        CHECK(formatIni(def, start.synced, kMenuKeyDefault, true) == yes);
    }

    for (const Ini& e : {parseIni("", 0), parseIni(nullptr, 0)})
        CHECK(samePositions(e.pos, def) && e.menuKey == kMenuKeyDefault && !e.noticeShown && e.found == 0 && e.notes.empty());

    // Tolerated: LF alone, a byte order mark, spaces and tabs, any case and no spaces round '=', comment lines, blank
    // lines.
    auto readsAs = [](const std::string& s, int kind, int row, int pos, int found) {
        const Ini ini = parsed(s);
        return ini.pos[kind][row] == pos && ini.found == found && ini.notes.empty();
    };
    {
        std::string lf;
        for (char c : text)
            if (c != '\r') lf += c;
        const Ini ini = parsed(lf);
        CHECK(samePositions(ini.pos, def) && ini.menuKey == kMenuKeyDefault && ini.found == kIniSettings &&
              ini.notes.empty());
        const Ini bom = parsed("\xEF\xBB\xBF" + text);
        CHECK(samePositions(bom.pos, def) && bom.found == kIniSettings && bom.notes.empty());
    }
    CHECK(readsAs("\xEF\xBB\xBF[Waypoint]\r\nShow Arrows = Off\r\n", kRouteWaypoint, kRowArrows, 0, 1));
    CHECK(readsAs("[Missions]\n \t Show Arrows \t=\t Off \t \r\n", kRouteMission, kRowArrows, 0, 1));
    CHECK(readsAs("[Races]\nshow arrows=off", kRouteRace, kRowArrows, 0, 1) &&
          readsAs("[Races]\nSIZE=4.5\n", kRouteRace, kRowSize, 7, 1));
    CHECK(readsAs("# a note\n; another\n[Races]\n\n   \n\t\r\n\r\nTilt = 10\n\n", kRouteRace, kRowTilt, 2, 1));
    CHECK(readsAs("[Races]\nPulse = Follows Music\n", kRouteRace, kRowPulse, kPulseMusic, 1) &&
          readsAs("[Missions]\r\nPulse = Steady\r\n", kRouteMission, kRowPulse, kPulseSteady, 1));
    {  // a CR alone ends no line
        const Ini ini = parsed("[Waypoint]\nPulse = Steady\rDraw Distance = 300\n");
        CHECK(ini.pos[kRouteWaypoint][kRowPulse] == kRows[kRowPulse].def &&
              ini.pos[kRouteWaypoint][kRowDistance] == kRows[kRowDistance].def && ini.notes.size() == 1);
    }

    // Wrong lines, each on the file's seventh line, in Waypoint's section: its note, and the default or the nearest
    // value; the lines around it and the other kinds as they were.
    const std::string six = "; six lines before\r\n\r\n[Waypoint]\r\nSize = 2.0\r\n#\r\n\r\n";
    struct Wrong { const char* line; const char* note; int row, pos; };
    const Wrong wrong[] = {
        {"Show Arrows Off", "line 7: no '=' in \"Show Arrows Off\"", kRowArrows, 1},
        {"Colur = Yellow", "line 7: \"Colur\" is not a setting", kRowColour, 0},
        {"Colour = Teal", "line 7: Colour = \"Teal\" makes no sense: Route Blue is used", kRowColour, 0},
        {"Draw Distance = 9999", "line 7: Draw Distance = \"9999\" is not one of its values: 600 is used", kRowDistance,
         55},
        {"Draw Distance = 204", "line 7: Draw Distance = \"204\" is not one of its values: 200 is used", kRowDistance,
         15},
        {"Size = 3.0 ; bigger", "line 7: Size = \"3.0 ; bigger\" makes no sense: 2.0 is used", kRowSize, 2},
        {"Show Arrows = 200abc", "line 7: Show Arrows = \"200abc\" makes no sense: On is used", kRowArrows, 1},
        {"Menu Key = banana", "line 7: Menu Key = \"banana\" names no key that can be used: F11 is used", kRowArrows, 1},
    };
    for (const Wrong& w : wrong) {
        const Ini ini = parsed(six + w.line + "\r\nSpacing = 3\r\n");
        CHECK(ini.notes.size() == 1 && ini.notes[0] == w.note && ini.pos[kRouteWaypoint][w.row] == w.pos &&
              ini.menuKey == kMenuKeyDefault);
        CHECK(ini.pos[kRouteWaypoint][kRowSpacing] == 0 && ini.pos[kRouteWaypoint][kRowSize] == 2);
        for (int k = kRouteMission; k < kRouteKinds; ++k) CHECK(std::equal(ini.pos[k], ini.pos[k] + kRowCount, def[k]));
        const Ini bom = parsed("\xEF\xBB\xBF" + six + w.line);
        CHECK(bom.notes.size() == 1 && bom.notes[0] == w.note);
    }
    {  // a wrong value in a mission's or a race's section gives that kind's default
        const Ini ini = parsed("[Missions]\nColour = Teal\n[Races]\nColour = Yellow\nColour = Teal\n");
        CHECK(ini.pos[kRouteMission][kRowColour] == probe::kIconPresetGame &&
              ini.pos[kRouteRace][kRowColour] == probe::kIconPresetGame);
        CHECK(ini.notes == (std::vector<std::string>{"line 2: Colour = \"Teal\" makes no sense: Race Pink is used",
                                                     "line 5: Colour = \"Teal\" makes no sense: Race Pink is used"}));
        CHECK(ini.found == 0 && ini.pos[kRouteWaypoint][kRowColour] == 0);
    }
    {
        const Ini ini = parsed("[Races]\nDraw Distance = 9999\nTilt = abc\nMenu Key = Home\nColour = Yellow\n");
        CHECK(ini.pos[kRouteRace][kRowDistance] == 55 && ini.pos[kRouteRace][kRowTilt] == 0 &&
              ini.pos[kRouteRace][kRowColour] == 2 && ini.menuKey == 0x24);
        CHECK(ini.notes.size() == 2 && ini.found == 2);
        const Ini longLine = parsed("[Waypoint]\n" + std::string(300, 'x') + "\n" + std::string(300, 'y') +
                                    " = 1\nSize = " + std::string(300, '7'));
        CHECK(longLine.notes.size() == 3);
        for (const std::string& n : longLine.notes) CHECK(n.size() < 140 && asciiText(n) && n.find("...") != std::string::npos);
        const Ini odd = parsed("Col\x01our\xFF = \x7F\n");
        CHECK(odd.notes.size() == 1 && odd.notes[0] == "line 1: \"Col?our?\" is not a setting");
        const Ini zero = parsed(bytes("[Waypoint]\nShow Arrows = Off\0x\nSize = 3.0\0"));
        CHECK(zero.pos[kRouteWaypoint][kRowArrows] == 1 && zero.pos[kRouteWaypoint][kRowSize] == 2 &&
              zero.notes.size() == 2 && zero.found == 0);
    }

    // The later of two lines for one setting decides, a wrong one too; and so in a section that comes twice, whichever
    // sections lie between.
    CHECK(readsAs("[Waypoint]\nSize = 3.0\nSize = 4.0\n", kRouteWaypoint, kRowSize, 6, 1) &&
          readsAs("[waypoint]\r\nsize = 3.0\r\nSIZE = 4.0", kRouteWaypoint, kRowSize, 6, 1));
    {
        const Ini ini = parsed("[Waypoint]\nSize = 3.0\nSize = abc\nMenu Key = F5\nMenu Key = banana\n");
        CHECK(ini.pos[kRouteWaypoint][kRowSize] == 2 && ini.menuKey == kMenuKeyDefault && ini.found == 0 &&
              ini.notes.size() == 2);
        const Ini back = parsed("[Waypoint]\nSize = abc\nSize = 3.0\nMenu Key = banana\nMenu Key = Home\n");
        CHECK(back.pos[kRouteWaypoint][kRowSize] == 4 && back.menuKey == 0x24 && back.found == 2 &&
              back.notes.size() == 2);
        const Ini twice = parsed("[Missions]\nSize = 3.0\nTilt = 10\n[Races]\nSize = 1.0\n[missions]\nSize = 4.0\n");
        CHECK(twice.pos[kRouteMission][kRowSize] == 6 && twice.pos[kRouteMission][kRowTilt] == 2 &&
              twice.pos[kRouteRace][kRowSize] == 0);
        CHECK(twice.pos[kRouteWaypoint][kRowSize] == def[kRouteWaypoint][kRowSize]);
        CHECK(twice.found == 3 && twice.notes.empty());
        const Ini wrongLater = parsed("[Races]\nSize = 3.0\n[Races]\nSize = abc\n");
        CHECK(wrongLater.pos[kRouteRace][kRowSize] == def[kRouteRace][kRowSize] && wrongLater.found == 0 &&
              wrongLater.notes.size() == 1);
        const Ini doubled = parsed(text + text);
        CHECK(samePositions(doubled.pos, def) && doubled.found == kIniSettings && doubled.notes.empty());
    }

    // Each setting's line broken in turn, each kind's rows', Menu Key's, the notice's and Synced Settings', leaves
    // every other one as written.
    {
        int written[kRouteKinds][kRowCount];
        for (int k = 0; k < kRouteKinds; ++k)
            for (int r = 0; r < kRowCount; ++r) written[k][r] = (def[k][r] + 1) % kRows[r].count;
        const std::string file = formatIni(written, kNoSync, 0x24, true);
        for (int s = 0; s < kIniSettings; ++s) {  // the rows' kind by kind, Menu Key, the notice, Synced Settings
            const bool isRow = s < kRouteKinds * kRowCount, isKey = s == kRouteKinds * kRowCount;
            const bool isNotice = s == kRouteKinds * kRowCount + 1, isSynced = s == kRouteKinds * kRowCount + 2;
            const int kind = s / kRowCount, row = s % kRowCount;
            std::string label = isKey ? "Menu Key" : "Kerosene Notice Shown", value = isKey ? "Home" : "Yes";
            if (isSynced) {
                label = "Synced Settings";
                value = "None";
            }
            size_t from = 0;
            if (isRow) {
                label = kRows[row].label;
                value = valueOf(row, written[kind][row]);
                from = file.find(std::string("\r\n") + kKindNames[kind].header + "\r\n");
            }
            const std::string line = label + " = " + value + "\r\n";
            const size_t at = from == std::string::npos ? from : file.find("\r\n" + line, from);
            CHECK(at != std::string::npos);
            if (at == std::string::npos) continue;
            std::string broken = file;
            broken.replace(at + 2, line.size(), label + " = ???\r\n");
            const Ini ini = parsed(broken);
            for (int k = 0; k < kRouteKinds; ++k)
                for (int o = 0; o < kRowCount; ++o)
                    CHECK(ini.pos[k][o] == (isRow && k == kind && o == row ? def[k][o] : written[k][o]));
            CHECK(ini.menuKey == (isKey ? kMenuKeyDefault : 0x24) && ini.noticeShown == !isNotice);
            CHECK(std::none_of(std::begin(ini.synced), std::end(ini.synced), [](bool b) { return b; }));
            CHECK(ini.found == kIniSettings - 1 && ini.notes.size() == 1);
        }
    }

    // 40 wrong lines: 12 notes, and one that says there were more.
    {
        std::string many;
        for (int i = 0; i < 40; ++i) many += "nonsense\r\n";
        const Ini ini = parsed(many);
        CHECK(int(ini.notes.size()) == kNotesMost + 1 && ini.notes.back() == "more lines were wrong: not listed");
        CHECK(ini.notes[kNotesMost - 1] == "line 12: no '=' in \"nonsense\"");
    }

    // Menu Key: the names in any case, a code; a file without the line; and what names no key that can be used,
    // nothing, auto, and the tabs' Q and E among them.
    struct KeyLine { const char* value; int vk; };
    const KeyLine keys[] = {{"home", 0x24}, {"HOME", 0x24}, {"pageup", 0x21}, {"PAGEDOWN", 0x22}, {"f11", kKeyF11},
                            {"Scrolllock", 0x91}, {"insert", 0x2D}, {"0x4b", 0x4B}, {"0X4B", 0x4B}, {"0xA", 0x0A}};
    for (const KeyLine& k : keys) {
        const Ini ini = parsed(std::string("Menu Key = ") + k.value + "\r\n");
        CHECK(ini.menuKey == k.vk && ini.found == 1 && ini.notes.empty());
    }
    {
        const Ini ini = parsed("[Waypoint]\r\nShow Arrows = Off\r\n");
        CHECK(ini.menuKey == kMenuKeyDefault && ini.found == 1 && ini.notes.empty());
    }
    for (const char* value : {"", "auto", "AUTO", "Enter", "0x0D", "F13", "banana", "0x100", "0x04B", "0xFF", "0x",
                              "Esc", "0x51", "0x45", "Q", "e"}) {
        const Ini ini = parsed(std::string("Menu Key = F5\nmenu key =") + value + "\n");
        CHECK(ini.menuKey == kMenuKeyDefault && ini.found == 0 && ini.notes.size() == 1);
    }
    CHECK(parsed("Menu Key = auto\r\n").notes ==
          std::vector<std::string>{"line 1: Menu Key = \"auto\" names no key that can be used: F11 is used"});
    CHECK(parsed("Menu Key = 0x51\r\n").notes ==
          std::vector<std::string>{"line 1: Menu Key = \"0x51\" names no key that can be used: F11 is used"});

    // The section headers: a kind's section name in brackets, in any case, with spaces and tabs inside the brackets and
    // around them.
    for (const char* header : {"[Missions]", "[missions]", "[MISSIONS]", "[ Missions ]", "[\tmIsSiOnS\t]",
                               "  [Missions]  ", "\t[Missions]\r"})
        CHECK(readsAs(std::string(header) + "\nSize = 3.0\n", kRouteMission, kRowSize, 4, 1));
    for (int k = 0; k < kRouteKinds; ++k) {
        const std::string name = kKindNames[k].tab;
        for (bool upper : {false, true}) {
            CHECK(sectionNamed(kKindNames[k].header, std::strlen(kKindNames[k].header)) == k);
            const std::string header = "[" + inCase(name, upper) + "]";
            CHECK(sectionNamed(header.data(), header.size()) == k &&
                  readsAs(header + "\nTilt = 10\n", k, kRowTilt, 2, 1));
        }
    }
    // A line that starts with '[' and is no section: one note quoting it; the lines after it, up to the next line that
    // starts with '[', skipped without notes, Menu Key's and the notice's too; then the next section is read.
    for (const char* other : {"[Mission]", "[Waypoints]", "[Race]", "[Way point]", "[Missions", "[[Missions]]",
                              "[Missions] x", "[Missions];", "[Missions]]", "[]", "[ ]", "[", "[Route Arrows]",
                              "[Kerosene]"}) {
        const Ini ini = parsed(std::string("[Races]\nTilt = 5\n") + other +
                               "\nSize = 3.0\nnonsense\nColour = Teal\nMenu Key = Home\nKerosene Notice Shown = Yes\n"
                               "[Missions]\nSize = 4.0\n");
        CHECK(ini.notes == std::vector<std::string>{std::string("line 3: \"") + other + "\" is not a section"});
        CHECK(ini.pos[kRouteRace][kRowTilt] == 1 && ini.pos[kRouteRace][kRowSize] == def[kRouteRace][kRowSize] &&
              ini.pos[kRouteMission][kRowSize] == 6);
        CHECK(std::equal(ini.pos[kRouteWaypoint], ini.pos[kRouteWaypoint] + kRowCount, def[kRouteWaypoint]));
        CHECK(ini.menuKey == kMenuKeyDefault && !ini.noticeShown && ini.found == 2);
        CHECK(sectionNamed(other, std::strlen(other)) == -1);
    }
    {  // two such lines in a row: a note each
        const Ini ini = parsed("[a]\n[b]\nSize = 3.0\n[Waypoint]\nSize = 4.0\n");
        CHECK(ini.notes ==
              (std::vector<std::string>{"line 1: \"[a]\" is not a section", "line 2: \"[b]\" is not a section"}));
        CHECK(ini.pos[kRouteWaypoint][kRowSize] == 6 && ini.found == 1);
    }
    // A row's line before any header: a note, and no kind's row changed; Menu Key and the notice are read there.
    CHECK(parsed("Size = 3.0\n[Waypoint]\n").notes ==
          std::vector<std::string>{"line 1: \"Size\" belongs under [Waypoint], [Missions] or [Races]"});
    {
        const Ini ini = parsed("; top\nsize = 3.0\nColour = Teal\nMenu Key = Home\nKerosene Notice Shown = Yes\n"
                               "[Waypoint]\nTilt = 10\n");
        CHECK(ini.notes ==
              (std::vector<std::string>{"line 2: \"size\" belongs under [Waypoint], [Missions] or [Races]",
                                        "line 3: \"Colour\" belongs under [Waypoint], [Missions] or [Races]"}));
        int want[kRouteKinds][kRowCount];
        std::memcpy(want, def, sizeof want);
        want[kRouteWaypoint][kRowTilt] = 2;
        CHECK(samePositions(ini.pos, want) && ini.menuKey == 0x24 && ini.noticeShown && ini.found == 3);
    }
    {  // Menu Key and the notice inside a kind's section
        const Ini ini = parsed("[Races]\nSize = 3.0\nMenu Key = Home\nKerosene Notice Shown = Yes\nTilt = 10\n");
        CHECK(ini.menuKey == 0x24 && ini.noticeShown && ini.pos[kRouteRace][kRowSize] == 4 &&
              ini.pos[kRouteRace][kRowTilt] == 2);
        CHECK(ini.found == 4 && ini.notes.empty());
    }

    // The file an earlier build wrote: Menu Key and the notice kept, every row at its default, and a note for each
    // row's line up to the notes' limit; the same with Menu Key, the notice and a row changed in it.
    {
        const Ini old = parsed(kIni090);
        CHECK(samePositions(old.pos, def) && old.menuKey == kMenuKeyDefault && !old.noticeShown && old.found == 2);
        CHECK(int(old.notes.size()) == kNotesMost + 1 && old.notes.back() == "more lines were wrong: not listed");
        CHECK(old.notes[0] == "line 11: \"Show Arrows\" belongs under [Waypoint], [Missions] or [Races]");
        CHECK(old.notes[1] == "line 13: \"In Missions\" is not a setting");
        std::string changed = kIni090;
        for (const auto& swap : {std::make_pair("\nMenu Key = F11\r", "\nMenu Key = Home\r"),
                                 std::make_pair("\nKerosene Notice Shown = No\r", "\nKerosene Notice Shown = Yes\r"),
                                 std::make_pair("\nSize = 2.0\r", "\nSize = 4.0\r")}) {
            const size_t at = changed.find(swap.first);
            CHECK(at != std::string::npos);
            if (at != std::string::npos) changed.replace(at, std::strlen(swap.first), swap.second);
        }
        const Ini c = parsed(changed);
        CHECK(samePositions(c.pos, def) && c.menuKey == 0x24 && c.noticeShown && c.found == 2 &&
              int(c.notes.size()) == kNotesMost + 1);
    }

    // Hostile lines: a very long one between brackets, '[' alone, "[]", ']' first, zero bytes in and around a header
    // and a key, and a last line with no line end.
    {
        const Ini longHeader = parsed("[" + std::string(10000, 'M') + "]\nSize = 3.0\n");
        CHECK(longHeader.notes.size() == 1 && longHeader.notes[0].size() < 140 &&
              longHeader.notes[0].find("...") != std::string::npos);
        CHECK(longHeader.found == 0 && samePositions(longHeader.pos, def));
        const Ini open = parsed("[\nSize = 3.0\n[]\nTilt = 10\n");
        CHECK(open.notes ==
              (std::vector<std::string>{"line 1: \"[\" is not a section", "line 3: \"[]\" is not a section"}));
        CHECK(samePositions(open.pos, def) && open.found == 0);
        const Ini closeFirst = parsed("[Waypoint]\n]Size = 3.0\n]\nWaypoint]\n");
        CHECK(closeFirst.notes == (std::vector<std::string>{"line 2: \"]Size\" is not a setting",
                                                            "line 3: no '=' in \"]\"",
                                                            "line 4: no '=' in \"Waypoint]\""}));
        CHECK(samePositions(closeFirst.pos, def));
        const Ini inName = parsed(bytes("[Way\0point]\nSize = 3.0\n"));
        CHECK(inName.notes == std::vector<std::string>{"line 1: \"[Way?point]\" is not a section"} &&
              samePositions(inName.pos, def));
        const Ini after = parsed(bytes("[Missions]\0\nSize = 3.0\n"));
        CHECK(after.notes == std::vector<std::string>{"line 1: \"[Missions]?\" is not a section"} &&
              samePositions(after.pos, def));
        const Ini before = parsed(bytes("[Missions]\n\0Size = 3.0\n"));
        CHECK(before.notes == std::vector<std::string>{"line 2: \"?Size\" is not a setting"} &&
              samePositions(before.pos, def));
        CHECK(readsAs("[Races]\nSize = 3.0", kRouteRace, kRowSize, 4, 1) &&
              readsAs("[Races]", kRouteRace, kRowSize, 2, 0));
        CHECK(parsed("Tilt = 10\n[Races]").notes.size() == 1 && parsed("[Races]\nTilt = 10\n[x]").notes.size() == 1);
    }

    // Fuzz: random bytes, zeros and line ends and '=' and brackets among them; the default text with bytes changed; and
    // random lines of the file's own kinds.
    auto sane = [](const Ini& ini) {
        bool ok = ini.notes.size() <= size_t(kNotesMost + 1) && ini.found >= 0 && ini.found <= kIniSettings;
        for (int k = 0; k < kRouteKinds; ++k)
            for (int r = 0; r < kRowCount; ++r) ok = ok && ini.pos[k][r] >= 0 && ini.pos[k][r] < kRows[r].count;
        return ok && keyUsable(ini.menuKey);
    };
    const char special[] = {'\0', '\n', '\r', '=', ' ', '\t', ';', '[', ']', '.', '-', '+', '0', '5', 'x'};
    Random fuzz{0x5EED0003};
    for (int i = 0; i < 2000; ++i) {
        std::string s(size_t(fuzz.below(600)), '\0');
        for (char& c : s) c = fuzz.below(3) ? char(fuzz.below(256)) : special[fuzz.below(int(sizeof special))];
        CHECK(sane(parsed(s)));
    }
    const std::string noSync = formatIni(def, kNoSync, kMenuKeyDefault, false);
    for (int i = 0; i < 2000; ++i) {
        std::string s = i % 2 ? noSync : text;
        for (int k = 1 + fuzz.below(40); k > 0; --k) {
            const size_t at = size_t(fuzz.below(int(s.size())));
            s[at] = fuzz.below(2) ? char(fuzz.below(256)) : special[fuzz.below(int(sizeof special))];
        }
        CHECK(sane(parsed(s)));
    }
    const char* const pieces[] = {"[Waypoint]", "[missions]", " [ RACES ] ", "[x]", "[", "[]", "]", "Size = 3.0",
                                  "Colour = Teal", "Colour = Blue", "Menu Key = Home", "Menu Key = Q",
                                  "Kerosene Notice Shown = Yes", "nonsense", "", "; c", "Tilt = 10", "Spacing = 99"};
    for (int i = 0; i < 2000; ++i) {
        std::string s;
        for (int k = fuzz.below(60); k > 0; --k)
            s.append(pieces[fuzz.below(int(sizeof pieces / sizeof pieces[0]))]).append(fuzz.below(2) ? "\r\n" : "\n");
        CHECK(sane(parsed(s)));
    }
}

// The key the asking menu takes: none when nothing was pressed; every single key against the rule written out, with
// ViceHook's own two drawn from nothing, its usual two and the key itself; the lowest of several; never a key that
// cannot be the menu key, the tabs' Q and E among them; none while Shift, Ctrl, Alt or a Windows key is held, whichever
// of their codes says so, and any other held key changes nothing. And a key as the menu shows it: a letter or a digit
// by its character, any other as keyName.
static void checkSoloAsk() {
    using namespace solo;
    bool hit[kKeyCodes] = {};
    const bool none[kKeyCodes] = {};
    auto askedKey = [&](const bool pressed[kKeyCodes], int console, int reload) {
        return solo::askedKey(pressed, none, console, reload);
    };
    CHECK(askedKey(hit, 0, 0) == 0 && askedKey(hit, 0xC0, 0x2D) == 0);
    {
        bool f11[kKeyCodes] = {};
        f11[kKeyF11] = true;
        int modifiers = 0;
        for (int vk = 0; vk < kKeyCodes; ++vk) {
            bool down[kKeyCodes] = {};
            down[vk] = true;
            const bool modifier = (vk >= 0x10 && vk <= 0x12) || (vk >= 0xA0 && vk <= 0xA5) || vk == 0x5B || vk == 0x5C;
            modifiers += modifier;
            CHECK(solo::askedKey(f11, down, 0xC0, 0x2D) == (modifier ? 0 : kKeyF11));
            if (modifier) CHECK(!keyUsable(vk));
        }
        CHECK(modifiers == 11);
    }
    for (int vk = 0; vk < kKeyCodes; ++vk) {
        hit[vk] = true;
        const int hooks[] = {0, 0xC0, 0x2D, vk};
        for (int console : hooks)
            for (int reload : hooks) {
                const bool can = keyUsable(vk) && vk != console && vk != reload;
                CHECK(askedKey(hit, console, reload) == (can ? vk : 0));
            }
        hit[vk] = false;
    }
    hit[kKeyF11] = hit[0x24] = true;  // F11 and Home: Home's code is the lower
    CHECK(askedKey(hit, 0xC0, 0x2D) == 0x24 && askedKey(hit, 0x24, 0x2D) == kKeyF11);
    CHECK(askedKey(hit, 0x24, kKeyF11) == 0);
    hit[kKeyEnter] = hit[kKeyEsc] = hit[kKeyUp] = hit[0x01] = hit[0x10] = hit[kKeyPadB] = true;  // none of them usable
    hit[kKeyQ] = hit[kKeyE] = hit[0xC8] = hit[0xC7] = true;
    CHECK(askedKey(hit, 0xC0, 0x2D) == 0x24);
    hit[kKeyF11] = hit[0x24] = false;
    CHECK(askedKey(hit, 0xC0, 0x2D) == 0);
    {  // Q and E alone: none; with F11, whose code is above both: F11
        bool tabs[kKeyCodes] = {};
        tabs[kKeyQ] = true;
        CHECK(askedKey(tabs, 0xC0, 0x2D) == 0);
        tabs[kKeyE] = true;
        CHECK(askedKey(tabs, 0xC0, 0x2D) == 0);
        tabs[kKeyF11] = true;
        CHECK(askedKey(tabs, 0xC0, 0x2D) == kKeyF11 && kKeyF11 > kKeyQ && kKeyF11 > kKeyE);
    }
    std::fill(std::begin(hit), std::end(hit), true);
    const int first = askedKey(hit, 0xC0, 0x2D);
    CHECK(first == 0x07 && keyUsable(first));  // below it: no key, and the mouse's buttons

    for (int vk = -1; vk <= kKeyCodes; ++vk) {
        char shown[16] = "?", named[16] = "?";
        keyShown(vk, shown, sizeof shown);
        keyName(vk, named, sizeof named);
        const bool letter = (vk >= 0x30 && vk <= 0x39) || (vk >= 0x41 && vk <= 0x5A);
        if (letter) CHECK(shown[0] == char(vk) && shown[1] == 0);
        else CHECK(std::strcmp(shown, named) == 0);
    }
    char shown[16];
    keyShown(kKeyF11, shown, sizeof shown);
    CHECK(std::strcmp(shown, "F11") == 0);
    keyShown(0x4B, shown, sizeof shown);
    CHECK(std::strcmp(shown, "K") == 0);
    keyShown(0x60, shown, sizeof shown);
    CHECK(std::strcmp(shown, "0x60") == 0);
    keyShown(0, shown, sizeof shown);
    CHECK(std::strcmp(shown, "none") == 0);
    char tiny[1] = {'x'};
    keyShown(0x4B, tiny, 0);
    CHECK(tiny[0] == 'x');
}

// The two rows with an Off, Route Preview and Fade When Stopped: every position's value read back gives it, exact;
// Off and its words give Off, On and its words the row's default, in any case, exact; a number between two values gives
// the nearest, one below the least gives the least and one above the most the most, none exact, and so does a number
// that means 0 but is not the word "0" (0.0, -0, 00): it gives the least, not Off; text that is none of these is read
// as nothing. shownText adds the unit but at Off; rowNumber is 0 at Off and the least at position 1. In the menu, Left
// from the least value goes to Off and stops there, Right stops at the most, and Enter, which syncs the row and then
// ends that, leaves its position. The ini this build writes reads back to the same positions, every one of each row in
// every kind; one that holds On and Off for the two rows, as the build before wrote them, reads as the default and
// Off, with no note.
static void checkNumberOff() {
    using namespace solo;
    for (int row : {kRowWider, kRowHints, kRowFadeStopped}) {
        const Row& r = kRows[row];
        CHECK(r.kind == kNumberOff && r.count >= 3 && (r.def >= 1) == (row != kRowWider) && r.def < r.count);
        auto reads = [row](const char* text, int want, bool wantExact) {
            int pos = -1;
            bool exact = !wantExact;
            return parseValue(row, text, &pos, &exact) && pos == want && exact == wantExact;
        };
        for (int p = 0; p < r.count; ++p) {
            const std::string v = valueOf(row, p);
            CHECK(reads(v.c_str(), p, true));
            CHECK(rowNumber(row, p) == (p == 0 ? 0.0 : r.lo + r.step * (p - 1)));
            CHECK(shownOf(row, p) == (p == 0 ? v : v + r.unit) && std::strlen(r.unit) > 0);
        }
        CHECK(valueOf(row, 0) == "Off" && rowNumber(row, 1) == r.lo);
        for (const char* w : {"Off", "off", "OFF", "0", "no", "False"}) CHECK(reads(w, 0, true));
        for (const char* w : {"On", "on", "ON", "1", "yes", "TRUE"}) {
            int pos = -7;
            if (r.def) CHECK(reads(w, r.def, true));
            else CHECK(!parseValue(row, w, &pos, nullptr) && pos == -7);  // Off is its default: On says no number
        }
        const double most = rowNumber(row, r.count - 1);
        char text[32];
        snprintf(text, sizeof text, "%.2f", r.lo + 0.3 * r.step);  // nearer the least than the next
        CHECK(reads(text, 1, false));
        snprintf(text, sizeof text, "%.2f", r.lo + 2.7 * r.step);
        CHECK(reads(text, 4, false));
        snprintf(text, sizeof text, "%.2f", r.lo - 0.4 * r.step);
        CHECK(reads(text, 1, false));
        snprintf(text, sizeof text, "%.0f", r.lo - 3 * r.step);
        CHECK(reads(text, 1, false));
        snprintf(text, sizeof text, "%.0f", most + 5 * r.step);
        CHECK(reads(text, r.count - 1, false));
        for (const char* zero : {"0.0", "-0", "00", "0.5", "-5"}) CHECK(reads(zero, 1, false));
        for (const char* none : {"", "o", "maybe", "60 m", "On Off", "-", "1e2", "Off!"}) {
            int pos = -7;
            CHECK(!parseValue(row, none, &pos, nullptr) && pos == -7);
        }
        Menu m;
        defaultPositions(m.pos);
        m.open = true;
        m.tab = kRouteMission;
        m.cursor = row;
        int& pos = m.pos[kRouteMission][row];
        pos = 1;
        MenuChange c = menuStep(m, kNavLeft);
        CHECK(c.kind == kRouteMission && c.row == row && pos == 0);
        c = menuStep(m, kNavLeft);
        CHECK(c.row == -1 && pos == 0);
        c = menuStep(m, kNavRight);
        CHECK(c.row == row && pos == 1);
        pos = r.count - 2;
        c = menuStep(m, kNavRight);
        CHECK(c.row == row && pos == r.count - 1);
        c = menuStep(m, kNavRight);
        CHECK(c.row == -1 && pos == r.count - 1);
        for (int p : {0, 1, r.def, r.count - 1}) {
            pos = p;
            c = menuStep(m, kNavEnter);
            CHECK(c.row == row && c.sync && m.synced[row] && pos == p);
            c = menuStep(m, kNavEnter);
            CHECK(c.row == row && c.sync && !c.all && !m.synced[row] && pos == p);
        }
    }
    int def[kRouteKinds][kRowCount];
    defaultPositions(def);
    const int hints = kRows[kRowHints].count, stopped = kRows[kRowFadeStopped].count;
    for (int p = 0; p < std::max(hints, stopped); ++p) {
        int pos[kRouteKinds][kRowCount];
        std::memcpy(pos, def, sizeof pos);
        for (int k = 0; k < kRouteKinds; ++k) {
            pos[k][kRowHints] = (p + k) % hints;
            pos[k][kRowFadeStopped] = (p + 2 * k) % stopped;
        }
        const std::string text = formatIni(pos, kNoSync, kMenuKeyDefault, false);
        const Ini ini = parsed(text);
        CHECK(samePositions(ini.pos, pos) && ini.notes.empty() && ini.found == kIniSettings);
    }
    CHECK(parsed("[Races]\nWider On Straights = On\n").notes ==
          std::vector<std::string>{"line 2: Wider On Straights = \"On\" makes no sense: Off is used"});
    for (int hintsOn = 0; hintsOn < 2; ++hintsOn) {
        std::string text = formatIni(def, kNoSync, kMenuKeyDefault, false);
        const std::pair<std::string, std::string> swaps[] = {
            {"\nRoute Preview = 60\r", hintsOn ? "\nRoute Preview = On\r" : "\nRoute Preview = Off\r"},
            {"\nFade When Stopped = 10\r", hintsOn ? "\nFade When Stopped = Off\r" : "\nFade When Stopped = On\r"}};
        for (const auto& swap : swaps) {
            int swapped = 0;
            for (size_t at = text.find(swap.first); at != std::string::npos; at = text.find(swap.first, at + 1)) {
                text.replace(at, swap.first.size(), swap.second);
                ++swapped;
            }
            CHECK(swapped == kRouteKinds);
        }
        int want[kRouteKinds][kRowCount];
        std::memcpy(want, def, sizeof want);
        for (int k = 0; k < kRouteKinds; ++k) (hintsOn ? want[k][kRowFadeStopped] : want[k][kRowHints]) = 0;
        const Ini ini = parsed(text);
        CHECK(samePositions(ini.pos, want) && ini.notes.empty() && ini.found == kIniSettings);
    }
}

// The keys: every name reads as its key in any case, and keyName gives the name back; every code written as 0x and two
// hex digits (one, too, under 0x10) reads exactly when keyUsable allows it, and keyName of a key with no name reads back
// as it; keyUsable refuses every key the design lists and nothing else; what parseKey refuses, auto, nothing and the
// tabs' Q and E among it, which leaves F11; menuKeyFor: the table of DESIGN-091 section 6, Q and E taken for F11, and
// every key against ViceHook's two keys drawn from a few, by the rule written out here.
static void checkSoloKeys() {
    using namespace solo;
    struct Named { const char* name; int vk; };
    const Named names[] = {{"F1", 0x70},       {"F2", 0x71},     {"F3", 0x72},       {"F4", 0x73},   {"F5", 0x74},
                           {"F6", 0x75},       {"F7", 0x76},     {"F8", 0x77},       {"F9", 0x78},   {"F10", 0x79},
                           {"F11", 0x7A},      {"F12", 0x7B},    {"Insert", 0x2D},   {"Delete", 0x2E}, {"Home", 0x24},
                           {"End", 0x23},      {"PageUp", 0x21}, {"PageDown", 0x22}, {"Pause", 0x13}, {"ScrollLock", 0x91}};
    CHECK(sizeof names / sizeof names[0] == sizeof kKeyNames / sizeof kKeyNames[0]);
    char name[16];
    for (const Named& n : names) {
        for (const std::string& t : {std::string(n.name), inCase(n.name, true), inCase(n.name, false)}) {
            int k = 1;
            CHECK(parseKey(t.c_str(), &k) && k == n.vk);
        }
        keyName(n.vk, name, sizeof name);
        CHECK(!std::strcmp(name, n.name) && keyUsable(n.vk));
    }
    int usable = 0;
    for (int vk = 0; vk < kKeyCodes; ++vk) {
        usable += keyUsable(vk);
        char forms[4][16], t[16];
        int count = 0;
        snprintf(forms[count++], sizeof forms[0], "0x%02X", unsigned(vk));
        snprintf(forms[count++], sizeof forms[0], "0x%02x", unsigned(vk));
        snprintf(forms[count++], sizeof forms[0], "0X%02X", unsigned(vk));
        if (vk < 0x10) snprintf(forms[count++], sizeof forms[0], "0x%X", unsigned(vk));
        for (int i = 0; i < count; ++i) {
            int k = 1;
            const bool read = parseKey(forms[i], &k);
            CHECK(read == keyUsable(vk) && k == (read ? vk : kMenuKeyDefault));
        }
        keyName(vk, name, sizeof name);
        if (keyUsable(vk)) {
            int k = 0;
            CHECK(parseKey(name, &k) && k == vk);
        }
        if (std::none_of(std::begin(names), std::end(names), [vk](const Named& n) { return n.vk == vk; })) {
            snprintf(t, sizeof t, "0x%02X", unsigned(vk));
            CHECK(vk == 0 ? !std::strcmp(name, "none") : !std::strcmp(name, t));
        }
    }
    keyName(kKeyCodes, name, sizeof name);
    CHECK(!std::strcmp(name, "none"));
    // The keys that are never usable (DESIGN-090 6.4): the menu's own, its tabs' Q and E (DESIGN-093 section 6) too,
    // the mouse's buttons, Shift, Ctrl and Alt and each side's, the Windows keys, a pad's buttons, 0 and 0xFF; 52 codes
    // in all.
    std::vector<int> never = {0x26, 0x28, 0x25, 0x27, 0x0D, 0x1B, 0x08, 0x51, 0x45,
                              0x10, 0x11, 0x12, 0x5B, 0x5C, 0x00, 0xFF};
    for (int vk = 1; vk <= 6; ++vk) never.push_back(vk);
    for (int vk = 0xA0; vk <= 0xA5; ++vk) never.push_back(vk);
    for (int vk = 0xC3; vk <= 0xDA; ++vk) never.push_back(vk);
    for (int vk : never) CHECK(!keyUsable(vk));
    CHECK(never.size() == 52 && usable == kKeyCodes - 52 && !keyUsable(-1) && !keyUsable(kKeyCodes) && keyUsable(0x4B));
    CHECK(kKeyQ == 0x51 && kKeyE == 0x45 && !keyUsable(kKeyQ) && !keyUsable(kKeyE));
    CHECK(keyUsable(0x50) && keyUsable(0x52) && keyUsable(0x44) && keyUsable(0x46));  // their neighbours
    for (int vk = 0x70; vk <= 0x7B; ++vk) CHECK(keyUsable(vk));

    for (const char* t : {"auto", "AUTO", "Auto", "", "Enter", "0x0D", "F13", "F0", "banana", "0x100", "0x04B", "0x07A", "0x",
                          "0xG1", "4B", "x4B", "0x4B ", " F7", "Esc", "Up", "0x51", "0x45", "0X51", "Q", "E", "q"}) {
        int k = 5;
        CHECK(!parseKey(t, &k) && k == kMenuKeyDefault);
    }
    int none = 5, f7 = 0;
    CHECK(!parseKey(nullptr, &none) && none == kMenuKeyDefault && !parseKey("F7", nullptr));
    CHECK(kMenuKeyDefault == kKeyF11 && kKeyF11 == 0x7A && parseKey("F7", &f7) && f7 == 0x76);

    // menuKeyFor, the table of DESIGN-091 section 6 row by row: ViceHook's console on ` and its reload on Insert, then
    // F11 one of them. A Menu Key that is not there, auto, banana or nothing reads as F11.
    const int console = 0xC0, reload = 0x2D, f11 = 0x7A, home = 0x24;
    bool refused = true;
    for (const char* file : {"", "Menu Key = F11", "Menu Key = auto", "Menu Key = banana", "Menu Key ="}) {
        refused = true;
        CHECK(menuKeyFor(parsed(file).menuKey, console, reload, &refused) == f11 && !refused);
        CHECK(menuKeyFor(parsed(file).menuKey, f11, reload, &refused) == 0 && refused);
    }
    CHECK(menuKeyFor(home, console, reload, &refused) == home && !refused);
    CHECK(menuKeyFor(reload, console, reload, &refused) == f11 && refused);
    CHECK(menuKeyFor(reload, reload, f11, &refused) == 0 && refused);
    CHECK(menuKeyFor(home, console, reload, nullptr) == home && menuKeyFor(f11, console, f11, nullptr) == 0);
    for (int tab : {kKeyQ, kKeyE}) {  // the tabs' keys name no menu key: F11, and not refused as ViceHook's
        refused = true;
        CHECK(menuKeyFor(tab, console, reload, &refused) == f11 && !refused);
        CHECK(menuKeyFor(tab, tab, reload, &refused) == f11 && !refused);
    }

    // Every code, usable or not, against ViceHook's two keys drawn from none, `, Insert, F11 and the code itself, by the
    // rule written out: a usable key that is not ViceHook's stands; else F11 unless F11 is ViceHook's, then none.
    // refused: a usable key that is ViceHook's.
    for (int want = -1; want <= kKeyCodes; ++want)
        for (int c : {0, console, reload, f11, want})
            for (int r : {0, console, reload, f11, want}) {
                const bool usable = keyUsable(want), taken = want == c || want == r, f11Taken = c == f11 || r == f11;
                const int rule = usable && !taken ? want : f11Taken ? 0 : f11;
                refused = !(usable && taken);
                CHECK(menuKeyFor(want, c, r, &refused) == rule && refused == (usable && taken));
            }
}

// The controller's buttons: getPadState's word and the key handler's codes, each read as the eight buttons (their bits
// and codes written out here as ViceHook's header and winuser.h give them, in PadButton's order); no button can be the
// menu key; the stories of a watch over the open menu's frames, the bumpers' among them; and a random walk of 100,000
// frames against a reference kept as eight plain bools.
static void checkSoloPad() {
    using namespace solo;
    // D-pad up, down, left, right, A, B, the left bumper and the right bumper.
    const unsigned bits[] = {0x0001, 0x0002, 0x0004, 0x0008, 0x1000, 0x2000, 0x0100, 0x0200};
    const int codes[] = {0xCB, 0xCC, 0xCD, 0xCE, 0xC3, 0xC4, 0xC8, 0xC7};
    const int buttons = int(sizeof bits / sizeof bits[0]);
    CHECK(kPadButtons == buttons && kPadAll == 0xFFu && sizeof codes / sizeof codes[0] == size_t(buttons));
    CHECK(kPadLB == 6 && kPadRB == 7 && kPadCodes[kPadLB].key == 0xC8 && kPadCodes[kPadLB].bit == 0x0100 &&
          kPadCodes[kPadRB].key == 0xC7 && kPadCodes[kPadRB].bit == 0x0200);
    for (unsigned word = 0; word < 0x10000; ++word) {
        unsigned want = 0;
        for (int b = 0; b < buttons; ++b)
            if (word & bits[b]) want |= 1u << b;
        CHECK(padFromButtons(word) == want);
    }
    unsigned others = 0xFFFF;
    for (unsigned bit : bits) others &= ~bit;
    for (unsigned bit = 1; bit < 0x10000; bit <<= 1)
        if (bit & others) CHECK(padFromButtons(bit) == 0);
    CHECK(padFromButtons(others) == 0 && padFromButtons(0xFFFF0000u) == 0 && padFromButtons(0xFFFFFFFFu) == kPadAll);
    CHECK(padFromButtons(0x0100) == 1u << kPadLB && padFromButtons(0x0200) == 1u << kPadRB);

    bool down[kKeyCodes] = {};
    for (int code = 0; code < kKeyCodes; ++code) {
        down[code] = true;
        unsigned want = 0;
        for (int b = 0; b < buttons; ++b)
            if (code == codes[b]) want = 1u << b;
        CHECK(padFromKeys(down) == want);
        down[code] = false;
    }
    for (int code : codes) down[code] = true;
    CHECK(padFromKeys(down) == kPadAll);

    for (int b = 0; b < kPadButtons; ++b) CHECK(!keyUsable(kPadCodes[b].key));
    CHECK(kKeyPadB == 0xC4 && int(kPadUp) == int(kNavUp) && int(kPadDown) == int(kNavDown) &&
          int(kPadLeft) == int(kNavLeft) && int(kPadRight) == int(kNavRight));

    const unsigned up = 1u << kPadUp, dDown = 1u << kPadDown, right = 1u << kPadRight, a = 1u << kPadA, b = 1u << kPadB;
    const unsigned lb = 1u << kPadLB, rb = 1u << kPadRB;
    {  // (1) A held from a new watch's first frame for 500 frames: no press; up for a frame; down: A once, and no more
       // while it is held
        PadWatch w;
        unsigned got = 0;
        for (int f = 0; f < 500; ++f) got |= padPresses(w, true, a);
        CHECK(got == 0 && padPresses(w, true, 0) == 0 && padPresses(w, true, a) == a);
        for (int f = 0; f < 100; ++f) got |= padPresses(w, true, a);
        CHECK(got == 0);
    }
    {  // (2) Right held for five frames from an idle watch: one press, in the first
        PadWatch w;
        padPresses(w, true, 0);
        std::vector<unsigned> got;
        for (int f = 0; f < 5; ++f) got.push_back(padPresses(w, true, right));
        CHECK(got == (std::vector<unsigned>{right, 0, 0, 0, 0}));
    }
    {  // (3) Up and A down in one frame: both; A let go with Up held: nothing; A again: A alone
        PadWatch w;
        padPresses(w, true, 0);
        CHECK(padPresses(w, true, up | a) == (up | a) && padPresses(w, true, up) == 0 && padPresses(w, true, up | a) == a);
    }
    {  // (4) from an idle watch, Down held over ten unseen frames and a hundred seen ones: nothing; let go and pressed:
       // once
        PadWatch w;
        padPresses(w, true, 0);
        unsigned got = 0;
        for (int f = 0; f < 10; ++f) got |= padPresses(w, false, dDown);
        for (int f = 0; f < 100; ++f) got |= padPresses(w, true, dDown);
        CHECK(got == 0 && padPresses(w, true, 0) == 0 && padPresses(w, true, dDown) == dDown && padPresses(w, true, dDown) == 0);
    }
    {  // (5) B, seen up, goes down while unseen: nothing then, nothing when seen again; let go and pressed: once
        PadWatch w;
        CHECK(padPresses(w, true, 0) == 0 && padPresses(w, false, b) == 0 && padPresses(w, true, b) == 0);
        CHECK(padPresses(w, true, 0) == 0 && padPresses(w, true, b) == b);
    }
    {  // (6) bits above kPadAll in held: the same answers as without them, and the watch never keeps one
        Random rnd{0x5EED0005};
        PadWatch w, plain;
        for (int f = 0; f < 1000; ++f) {
            const bool seen = rnd.below(4) != 0;
            const unsigned held = rnd.next() & kPadAll, above = rnd.next() & ~kPadAll;
            CHECK(padPresses(w, seen, held | above) == padPresses(plain, seen, held) && w.was == plain.was &&
                  (w.was & ~kPadAll) == 0);
        }
    }
    {  // (7) a new watch is one after an unseen frame: every button down
        PadWatch fresh, after;
        padPresses(after, true, a);
        padPresses(after, false, 0);
        CHECK(fresh.was == after.was && fresh.was == kPadAll);
    }
    {  // (8) the bumpers: each a press once, held no more; held as the menu opens, nothing until let go; both at once
        PadWatch w;
        padPresses(w, true, 0);
        CHECK(padPresses(w, true, lb) == lb && padPresses(w, true, lb) == 0 && padPresses(w, true, 0) == 0);
        CHECK(padPresses(w, true, rb) == rb && padPresses(w, true, rb) == 0 && padPresses(w, true, lb | rb) == lb);
        PadWatch opened;
        CHECK(padPresses(opened, true, rb) == 0 && padPresses(opened, true, 0) == 0 &&
              padPresses(opened, true, rb) == rb);
        CHECK(padPresses(opened, false, lb) == 0 && padPresses(opened, true, lb) == 0);
    }

    // A random walk: each frame seen or not and a random word held, against eight plain bools, each "down at the last
    // frame the pad counted in", all down at the start and after a frame it did not count in.
    Random rnd{0x5EED0006};
    PadWatch w;
    bool wasDown[8] = {true, true, true, true, true, true, true, true};
    for (int f = 0; f < 100000; ++f) {
        const bool seen = rnd.below(3) != 0;
        const unsigned held = rnd.next();
        unsigned want = 0;
        for (int k = 0; k < 8; ++k) {
            const bool isDown = (held >> k & 1) != 0;
            if (seen && isDown && !wasDown[k]) want |= 1u << k;
            wasDown[k] = !seen || isDown;
        }
        CHECK(padPresses(w, seen, held) == want);
    }
}

// What the menu names: the input used last from (pad last, pad kind) for every kind from -1 to 4, the keyboard whatever
// the kind until a pad's press, then a PlayStation pad's names for kind 2 alone and an Xbox pad's for any other; every
// text of DESIGN-093 section 7's table (an arrow tab's lines now naming what Enter does to the selected row), written
// out here, for each input on an arrow tab with its selected row not synced and synced, on About and while asking (on
// either, synced or not); the %s in each, one in the keyboard's arrow tab's two and About's lines and none in any
// other, and no other '%'; none says "switch"; and the keyboard's lines with a key's name put in.
static void checkSoloNames() {
    using namespace solo;
    for (int kind = -1; kind <= 4; ++kind) {
        CHECK(inputUsed(false, kind) == kInputKeyboard);
        CHECK(inputUsed(true, kind) == (kind == 2 ? kInputPlayStation : kInputXbox));
    }
    CHECK(kPadKindPlayStation == 2 && kInputs == 3);
    struct Want { Input input; const char *before, *after, *arrows, *synced, *about, *asking; };
    const Want table[] = {
        {kInputKeyboard, "Q", "E", "Arrows: move, change   Enter: sync   %s/Esc: close",
         "Arrows: move, change   Enter: unsync   %s/Esc: close", "Enter: set a new key   %s/Esc: close",
         "Press the new key   Esc: cancel"},
        {kInputXbox, "LB", "RB", "D-pad: move, change   A: sync   B: close",
         "D-pad: move, change   A: unsync   B: close", "A: set a new key   B: close",
         "Press the new key on the keyboard   B: cancel"},
        {kInputPlayStation, "L1", "R1", "D-pad: move, change   Cross: sync   Circle: close",
         "D-pad: move, change   Cross: unsync   Circle: close", "Cross: set a new key   Circle: close",
         "Press the new key on the keyboard   Circle: cancel"},
    };
    auto count = [](const std::string& s, const std::string& what) {
        int n = 0;
        for (size_t at = s.find(what); at != std::string::npos; at = s.find(what, at + 1)) ++n;
        return n;
    };
    for (const Want& w : table) {
        for (bool about : {false, true})
            for (bool synced : {false, true}) {
                const MenuNames n = menuNames(w.input, about, false, synced),
                                asking = menuNames(w.input, about, true, synced);
                CHECK(!std::strcmp(n.before, w.before) && !std::strcmp(n.after, w.after) &&
                      !std::strcmp(n.bottom, about ? w.about : synced ? w.synced : w.arrows));
                CHECK(!std::strcmp(asking.before, w.before) && !std::strcmp(asking.after, w.after) &&
                      !std::strcmp(asking.bottom, w.asking));
            }
        const InputTexts& t = kInputTexts[w.input];
        for (const char* s : {t.before, t.after, t.arrows, t.synced, t.about, t.asking}) {
            const bool named = w.input == kInputKeyboard && (s == t.arrows || s == t.synced || s == t.about);
            CHECK(count(s, "%s") == (named ? 1 : 0) && count(s, "%") == count(s, "%s") && count(s, "switch") == 0);
            CHECK(asciiText(s) && *s);
        }
    }
    const MenuNames none = menuNames(kInputs, true, false, false);
    CHECK(!std::strcmp(none.before, "Q") && !std::strcmp(none.bottom, "Enter: set a new key   %s/Esc: close"));
    char line[96];
    snprintf(line, sizeof line, menuNames(kInputKeyboard, false, false, false).bottom, "F11");
    CHECK(!std::strcmp(line, "Arrows: move, change   Enter: sync   F11/Esc: close"));
    snprintf(line, sizeof line, menuNames(kInputKeyboard, false, false, true).bottom, "Home");
    CHECK(!std::strcmp(line, "Arrows: move, change   Enter: unsync   Home/Esc: close"));
    snprintf(line, sizeof line, menuNames(kInputKeyboard, true, false, false).bottom, "End");
    CHECK(!std::strcmp(line, "Enter: set a new key   End/Esc: close"));
}

// ---- a row kept the same for all three kinds of route -------------------------------------------------------------
// The position Left or Right gives a row from was when the row is not synced, by the menu's rule written out: a switch
// flips, a list goes round both ends, a number stops at both ends.
static int stepped(int row, int was, solo::Nav key) {
    const solo::Row& r = solo::kRows[row];
    if (r.kind == solo::kSwitch) return 1 - was;
    if (r.kind == solo::kList) return key == solo::kNavLeft ? (was + r.count - 1) % r.count : (was + 1) % r.count;
    return key == solo::kNavLeft ? std::max(was - 1, 0) : std::min(was + 1, r.count - 1);
}

// Whether the menu's positions are b's but for the row's, every kind's, and its synced rows b's but for the row's.
static bool othersKept(const solo::Menu& m, const solo::Menu& b, int row) {
    for (int o = 0; o < solo::kRowCount; ++o) {
        if (o == row) continue;
        if (m.synced[o] != b.synced[o]) return false;
        for (int k = 0; k < solo::kRouteKinds; ++k)
            if (m.pos[k][o] != b.pos[k][o]) return false;
    }
    return true;
}

// Syncing a row, on every row from every arrow tab, the tab's kind's position at each of the row's positions and the
// other two kinds' at others, and with all three equal already: Enter syncs (the other two kinds take the tab's
// position; all and sync set, also where nothing moved); synced, Left and Right in each of the three tabs move all
// three kinds alike and report all, and a number at its end reports nothing; Enter again, from another tab, unsyncs
// (no position changes, all false, sync true); unsynced again, Left and Right change the tab's kind alone. No other
// row's position or sync is touched, and Enter never changes the tab's own position. Then a random walk of 200,000 keys
// over all seven, from random positions, the menu's question answered at once as the plugin does: after every step
// each synced row has one position in all three kinds, and a row never synced never has another kind's position
// changed by a step in one tab.
static void checkSyncStep() {
    using namespace solo;
    auto none = [](const MenuChange& c) { return c.kind == -1 && c.row == -1 && !c.all && !c.sync; };
    auto oneEverywhere = [](const Menu& m, int row, int pos) {
        for (int k = 0; k < kRouteKinds; ++k)
            if (m.pos[k][row] != pos) return false;
        return true;
    };
    for (int row = 0; row < kRowCount; ++row) {
        const int count = kRows[row].count;
        for (int tab = 0; tab < kRouteKinds; ++tab)
            for (int p = 0; p < count; ++p)
                for (bool equal : {false, true}) {
                    Menu m;
                    defaultPositions(m.pos);
                    for (int k = 0; k < kRouteKinds; ++k)  // the other kinds' differ from the tab's where they can
                        m.pos[k][row] = equal ? p : (p + (k + kRouteKinds - tab) % kRouteKinds) % count;
                    m.pos[(tab + 1) % kRouteKinds][(row + 1) % kRowCount] = 0;  // another row with kinds apart
                    m.tab = tab;
                    m.cursor = row;
                    const Menu before = m;
                    MenuChange c = menuStep(m, kNavEnter);
                    CHECK(c.kind == tab && c.row == row && c.all && c.sync && m.synced[row]);
                    CHECK(oneEverywhere(m, row, p) && othersKept(m, before, row) && m.tab == tab && m.cursor == row);
                    // Synced: Left and Right in each tab, from each kind's same position.
                    for (int t = 0; t < kRouteKinds; ++t)
                        for (Nav key : {kNavLeft, kNavRight})
                            for (int from = 0; from < count; ++from) {
                                Menu s = m;
                                for (int k = 0; k < kRouteKinds; ++k) s.pos[k][row] = from;
                                s.tab = t;
                                const Menu was = s;
                                c = menuStep(s, key);
                                const int want = stepped(row, from, key);
                                CHECK(oneEverywhere(s, row, want) && othersKept(s, was, row) && s.synced[row]);
                                CHECK(want == from ? none(c) : c.kind == t && c.row == row && c.all && !c.sync);
                            }
                    // Enter again, from the next tab: unsynced, nothing moved.
                    m.tab = (tab + 1) % kRouteKinds;
                    const Menu synced = m;
                    c = menuStep(m, kNavEnter);
                    CHECK(c.kind == m.tab && c.row == row && !c.all && c.sync && !m.synced[row]);
                    CHECK(samePositions(m.pos, synced.pos) && othersKept(m, synced, row));
                    // Unsynced again: a step changes the tab's kind alone.
                    for (int t = 0; t < kRouteKinds; ++t)
                        for (Nav key : {kNavLeft, kNavRight}) {
                            Menu u = m;
                            for (int k = 0; k < kRouteKinds; ++k) u.pos[k][row] = (p + k) % count;
                            u.tab = t;
                            const Menu was = u;
                            c = menuStep(u, key);
                            const int want = stepped(row, was.pos[t][row], key);
                            for (int k = 0; k < kRouteKinds; ++k)
                                CHECK(u.pos[k][row] == (k == t ? want : was.pos[k][row]));
                            CHECK(othersKept(u, was, row) && !u.synced[row]);
                            CHECK(want == was.pos[t][row] ? none(c)
                                                          : c.kind == t && c.row == row && !c.all && !c.sync);
                        }
                }
    }

    const Nav keys[] = {kNavUp, kNavDown, kNavLeft, kNavRight, kNavEnter, kNavTabBefore, kNavTabAfter};
    Random rnd{0x5EED0103};
    Menu w;
    for (int k = 0; k < kRouteKinds; ++k)
        for (int r = 0; r < kRowCount; ++r) w.pos[k][r] = rnd.below(kRows[r].count);
    bool everSynced[kRowCount] = {};
    int syncs = 0, allSteps = 0;
    for (int i = 0; i < 200000; ++i) {
        const Menu before = w;
        const Nav key = keys[rnd.below(int(sizeof keys / sizeof keys[0]))];
        const MenuChange c = menuStep(w, key);
        w.asking = false;
        syncs += c.sync;
        allSteps += c.all && !c.sync;
        CHECK(!c.all || c.row >= 0);
        if (key == kNavEnter && kindValid(before.tab))
            CHECK(c.sync && w.pos[before.tab][before.cursor] == before.pos[before.tab][before.cursor]);
        for (int r = 0; r < kRowCount; ++r) {
            everSynced[r] = everSynced[r] || w.synced[r];
            if (w.synced[r]) CHECK(oneEverywhere(w, r, w.pos[kRouteWaypoint][r]));
            if (everSynced[r]) continue;
            for (int k = 0; k < kRouteKinds; ++k)
                if (k != before.tab) CHECK(w.pos[k][r] == before.pos[k][r]);
        }
    }
    CHECK(syncs > 10000 && allSteps > 10000);
}

// Enter on About asks for the key as before and switches no sync, whichever rows are synced and whichever row the arrow
// tabs have selected; while the menu asks, in About or in an arrow tab, no key switches a sync or moves a position.
static void checkSyncAbout() {
    using namespace solo;
    const Nav keys[] = {kNavUp, kNavDown, kNavLeft, kNavRight, kNavEnter, kNavTabBefore, kNavTabAfter};
    for (int cursor : {0, 4, kRowCount - 1})
        for (int which = 0; which < 3; ++which) {  // no row synced, the selected one, all of them
            Menu m;
            defaultPositions(m.pos);
            for (int r = 0; r < kRowCount; ++r) m.synced[r] = which == 2 || (which == 1 && r == cursor);
            m.tab = kTabAbout;
            m.cursor = cursor;
            const Menu before = m;
            const MenuChange c = menuStep(m, kNavEnter);
            CHECK(c.kind == -1 && c.row == -1 && !c.all && !c.sync && m.asking && m.tab == kTabAbout);
            CHECK(std::equal(m.synced, m.synced + kRowCount, before.synced) && samePositions(m.pos, before.pos));
            for (int tab : {int(kTabAbout), int(kRouteWaypoint), int(kRouteRace)})
                for (Nav key : keys) {
                    Menu a = m;
                    a.tab = tab;
                    const MenuChange got = menuStep(a, key);
                    CHECK(got.row == -1 && !got.all && !got.sync && a.asking && a.tab == tab);
                    CHECK(std::equal(a.synced, a.synced + kRowCount, before.synced) &&
                          samePositions(a.pos, before.pos));
                }
        }
}

// The bottom line for each input, on an arrow tab with its selected row not synced and synced, exactly; About's and
// the asking menu's whatever the selected row. The bound: the line the panel was first laid out for, "Arrows: move,
// change   Enter: switch   %s/Esc: close", with the longest name keyShown gives a key that can be the menu key
// (ScrollLock): 60 characters. No bottom line, with any such key's name put in, is longer.
static void checkSyncNames() {
    using namespace solo;
    struct Want { Input input; const char *sync, *unsync; };
    const Want table[] = {
        {kInputKeyboard, "Arrows: move, change   Enter: sync   %s/Esc: close",
         "Arrows: move, change   Enter: unsync   %s/Esc: close"},
        {kInputXbox, "D-pad: move, change   A: sync   B: close", "D-pad: move, change   A: unsync   B: close"},
        {kInputPlayStation, "D-pad: move, change   Cross: sync   Circle: close",
         "D-pad: move, change   Cross: unsync   Circle: close"},
    };
    for (const Want& w : table) {
        CHECK(!std::strcmp(menuNames(w.input, false, false, false).bottom, w.sync));
        CHECK(!std::strcmp(menuNames(w.input, false, false, true).bottom, w.unsync));
        for (bool asking : {false, true})
            CHECK(!std::strcmp(menuNames(w.input, true, asking, true).bottom,
                               menuNames(w.input, true, asking, false).bottom) &&
                  !std::strcmp(menuNames(w.input, false, true, true).bottom,
                               menuNames(w.input, false, true, false).bottom));
    }
    size_t longest = 0;
    char name[16], line[128];
    for (int vk = 0; vk < kKeyCodes; ++vk)
        if (keyUsable(vk)) {
            keyShown(vk, name, sizeof name);
            longest = std::max(longest, std::strlen(name));
        }
    snprintf(line, sizeof line, "Arrows: move, change   Enter: switch   %s/Esc: close", "ScrollLock");
    const size_t bound = std::strlen(line);
    CHECK(longest == std::strlen("ScrollLock") && bound == 60);
    size_t most = 0;
    for (int vk = 0; vk < kKeyCodes; ++vk) {
        if (!keyUsable(vk)) continue;
        keyShown(vk, name, sizeof name);
        for (int input = 0; input < kInputs; ++input)
            for (bool about : {false, true})
                for (bool asking : {false, true})
                    for (bool synced : {false, true}) {
                        snprintf(line, sizeof line, menuNames(Input(input), about, asking, synced).bottom, name);
                        most = std::max(most, std::strlen(line));
                        CHECK(std::strlen(line) <= bound);
                    }
    }
    snprintf(line, sizeof line, menuNames(kInputKeyboard, false, false, true).bottom, "ScrollLock");
    CHECK(most == bound && std::strlen(line) == bound);
}

// Synced Settings in RouteArrows.ini. formatIni then parseIni gives back every set of synced rows tried (none, each row
// alone, all, and 200 random halves, each with random positions, one for all three kinds on a synced row), with no
// note and every setting found; the line stands once, under its fixed text, after the notice's line and before the
// first section. Its exact text for none and for two rows. Names in another case and with spaces and tabs around them,
// None and nothing in any case, and empty pieces between commas; a name that is no row's: one note, and the names
// before and after it read; no line: none synced and no note, an earlier build's file too. A line inside a part
// skipped after a line that is no section: not read, and no note for it; one under a kind's header and a later one
// after the skipped part: read. A synced row with three different positions in the file: the waypoint's for all, one
// note that names it; a row not synced with three different positions: as the file has them; and so for each row
// synced alone, every row's three positions different (a switch's: the waypoint's against the other two). Random
// lines of the file's kinds, every row's and Synced Settings' among them: each synced row has one position in all
// three kinds.
static void checkSyncIni() {
    using namespace solo;
    int def[kRouteKinds][kRowCount];
    defaultPositions(def);
    auto syncedAre = [](const Ini& ini, const bool want[kRowCount]) {
        return std::equal(ini.synced, ini.synced + kRowCount, want);
    };
    auto roundTrip = [&](const bool synced[kRowCount], Random& rnd) {
        int pos[kRouteKinds][kRowCount];
        for (int r = 0; r < kRowCount; ++r)
            for (int k = 0; k < kRouteKinds; ++k)
                pos[k][r] = synced[r] && k ? pos[0][r] : rnd.below(kRows[r].count);
        const std::string text = formatIni(pos, synced, kMenuKeyDefault, false);
        Ini ini = parsed(text);
        CHECK(syncedAre(ini, synced) && samePositions(ini.pos, pos) && ini.notes.empty() &&
              ini.found == kIniSettings);
        syncNewRows(ini);  // the file names every row: none is new
        CHECK(syncedAre(ini, synced));
        const std::string line = "\r\nSynced Settings = " + syncedText(synced) + "\r\n";
        const size_t at = text.find(line), notice = text.find("\r\nKerosene Notice Shown = No\r\n");
        const std::string head = "\r\n\r\n; The settings kept the same for all three kinds of route (in the menu: "
                                 "Enter, or A on a controller, on a row):\r\n; their names with commas between, or "
                                 "None.";
        CHECK(at != std::string::npos && text.find("Synced Settings", at + line.size()) == std::string::npos);
        CHECK(notice != std::string::npos && notice < at && at < text.find("\r\n[Waypoint]\r\n"));
        CHECK(text.compare(at - head.size(), head.size(), head) == 0 &&
              at == notice + std::strlen("\r\nKerosene Notice Shown = No") + head.size());
    };
    Random rnd{0x5EED0104};
    bool synced[kRowCount] = {};
    roundTrip(synced, rnd);
    for (int r = 0; r < kRowCount; ++r) {
        bool one[kRowCount] = {};
        one[r] = true;
        roundTrip(one, rnd);
    }
    std::fill(std::begin(synced), std::end(synced), true);
    roundTrip(synced, rnd);
    for (int i = 0; i < 200; ++i) {
        std::fill(std::begin(synced), std::end(synced), false);
        for (int n = 0; n < kRowCount / 2;) {
            const int r = rnd.below(kRowCount);
            if (synced[r]) continue;
            synced[r] = true;
            ++n;
        }
        roundTrip(synced, rnd);
    }

    std::fill(std::begin(synced), std::end(synced), false);
    CHECK(formatIni(def, synced, kMenuKeyDefault, false).find("\r\nSynced Settings = None\r\n") != std::string::npos);
    synced[kRowDistance] = synced[kRowSize] = true;
    CHECK(syncedText(synced) == "Size, Draw Distance");
    CHECK(formatIni(def, synced, kMenuKeyDefault, false).find("\r\nSynced Settings = Size, Draw Distance\r\n") !=
          std::string::npos);

    // Names in any case, spaces and tabs around them, None and nothing; an empty piece names nothing.
    struct Read { const char* value; std::vector<int> rows; };
    const Read reads[] = {
        {"None", {}}, {"none", {}}, {"NONE", {}}, {"", {}}, {" , ,", {}},
        {"draw distance", {kRowDistance}}, {"  DRAW DISTANCE\t", {kRowDistance}},
        {"\tlane changes ,  Size,fade when stopped", {kRowSize, kRowLane, kRowFadeStopped}},
        {"Show Arrows,,Pulse,", {kRowArrows, kRowPulse}}, {"Tilt, Tilt", {kRowTilt}},
    };
    for (const Read& r : reads) {
        bool want[kRowCount] = {};
        for (int row : r.rows) want[row] = true;
        const Ini ini = parsed(std::string("Synced Settings = ") + r.value + "\r\n");
        CHECK(syncedAre(ini, want) && ini.notes.empty() && ini.found == 1 && samePositions(ini.pos, def));
    }
    // Rows that no section of a file names start synced, but for those a first install does not sync and in a file that
    // syncs none (0.9.2's own files: test_old_ini.cpp).
    for (const char* line : {"Synced Settings = Size\n", "Synced Settings = Distanse, Size\n", "Synced Settings = None\n",
                             "Synced Settings = Distanse\n", ""}) {
        Ini ini = parsed(std::string(line) + "[Races]\nTilt = 5\n");
        const bool any = std::strstr(line, "Size");
        syncNewRows(ini);
        for (int r = 0; r < kRowCount; ++r) CHECK(ini.synced[r] == (any && r != kRowTilt && syncedByDefault(r)));
    }
    {  // a name that is no row's: one note, the others read
        const Ini ini = parsed("; top\nSynced Settings = Draw Distance, Distanse , Size\n");
        bool want[kRowCount] = {};
        want[kRowDistance] = want[kRowSize] = true;
        CHECK(syncedAre(ini, want) && ini.found == 0);
        CHECK(ini.notes == std::vector<std::string>{
                               "line 2: Synced Settings names \"Distanse\", which is none of the sections' settings"});
        const Ini first = parsed("Synced Settings = Menu Key, Spacing\n");
        bool spacing[kRowCount] = {};
        spacing[kRowSpacing] = true;
        CHECK(syncedAre(first, spacing) && first.notes.size() == 1 && first.found == 0);
        const Ini twice = parsed("Synced Settings = x, Spacing, y\n");
        CHECK(syncedAre(twice, spacing) && twice.notes.size() == 2);
    }
    {  // no line: none synced, no note; and the later of two lines decides
        const bool noneSynced[kRowCount] = {};
        const Ini ini = parsed("[Waypoint]\nSize = 3.0\n[Races]\nSize = 4.0\n");
        CHECK(syncedAre(ini, noneSynced) && ini.notes.empty() && ini.pos[kRouteWaypoint][kRowSize] == 4 &&
              ini.pos[kRouteRace][kRowSize] == 6 && ini.pos[kRouteMission][kRowSize] == def[kRouteMission][kRowSize]);
        CHECK(syncedAre(parsed(kIni090), noneSynced));
        std::string before = kIniDefaults;  // as the build before this one wrote it: no Synced Settings
        const std::string lines = "; The settings kept the same for all three kinds of route (in the menu: Enter, or "
                                  "A on a controller, on a row):\r\n; their names with commas between, or None.\r\n"
                                  "Synced Settings = Size, Thickness, Transparency, Tilt, Pulse, Draw Distance, "
                                  "Spacing, Wider On Straights, Only At Turns, Lead Me Back, Lane Changes, Route "
                                  "Preview, Only In A Vehicle, Fade When Stopped\r\n\r\n";
        const size_t at = before.find(lines);
        CHECK(at != std::string::npos);
        if (at != std::string::npos) before.erase(at, lines.size());
        const Ini old = parsed(before);
        CHECK(syncedAre(old, noneSynced) && old.notes.empty() && old.found == kIniSettings - 1 &&
              samePositions(old.pos, def));
        const Ini later = parsed("Synced Settings = Size\nSynced Settings = Tilt\n");
        bool tilt[kRowCount] = {};
        tilt[kRowTilt] = true;
        CHECK(syncedAre(later, tilt) && later.notes.empty() && later.found == 1);
    }
    {  // inside a part skipped after a line that is no section: not read, no note for it; under a header and after the
       // skipped part: read
        const bool noneSynced[kRowCount] = {};
        bool tilt[kRowCount] = {}, size[kRowCount] = {};
        tilt[kRowTilt] = true;
        size[kRowSize] = true;
        const Ini inside = parsed("[x]\nSynced Settings = Size, Distanse\n");
        CHECK(syncedAre(inside, noneSynced) && inside.found == 0 &&
              inside.notes == std::vector<std::string>{"line 1: \"[x]\" is not a section"});
        const Ini kept = parsed("Synced Settings = Tilt\n[x]\nSynced Settings = None\n");
        CHECK(syncedAre(kept, tilt) && kept.found == 1 &&
              kept.notes == std::vector<std::string>{"line 2: \"[x]\" is not a section"});
        const Ini under = parsed("[Races]\nSynced Settings = Size\n");
        CHECK(syncedAre(under, size) && under.found == 1 && under.notes.empty());
        const Ini after = parsed("[Waypoint]\nSynced Settings = Tilt\n[x]\nSynced Settings = None\n[Missions]\n"
                                 "Synced Settings = Size\n");
        CHECK(syncedAre(after, size) && after.found == 1 &&
              after.notes == std::vector<std::string>{"line 3: \"[x]\" is not a section"});
    }
    {  // a synced row whose three differ in the file: the waypoint's for all, one note; a row not synced: untouched
        const Ini ini = parsed("Synced Settings = Draw Distance, Colour\n[Missions]\nDraw Distance = 100\nSpacing = 4\n"
                               "[Waypoint]\nDraw Distance = 300\nSpacing = 3\n[Races]\nSpacing = 10\n");
        CHECK(ini.synced[kRowDistance] && ini.synced[kRowColour] && ini.found == 6);
        for (int k = 0; k < kRouteKinds; ++k) CHECK(ini.pos[k][kRowDistance] == 25 && ini.pos[k][kRowColour] == 0);
        CHECK(ini.pos[kRouteWaypoint][kRowSpacing] == 0 && ini.pos[kRouteMission][kRowSpacing] == 1 &&
              ini.pos[kRouteRace][kRowSpacing] == 7);
        CHECK(ini.notes == (std::vector<std::string>{
                               "Colour is synced but differs between the sections: Route Blue, the value under "
                               "[Waypoint], is used for all three",
                               "Draw Distance is synced but differs between the sections: 300, the value under "
                               "[Waypoint], is used for all three"}));
        const Ini same = parsed("Synced Settings = Spacing\n[Waypoint]\nSpacing = 4\n[Missions]\nSpacing = 4\n"
                                "[Races]\nSpacing = 4\n");
        CHECK(same.notes.empty() && same.synced[kRowSpacing]);
        for (int k = 0; k < kRouteKinds; ++k) CHECK(same.pos[k][kRowSpacing] == 1);
    }
    // Each row synced alone, every row's three positions different in the file (a switch's: the waypoint's against the
    // other two, both the same): the synced row takes the waypoint's in all three kinds, with one note that names it;
    // every other row is as the file has it.
    for (int s = 0; s < kRowCount; ++s) {
        int pos[kRouteKinds][kRowCount], want[kRouteKinds][kRowCount];
        for (int r = 0; r < kRowCount; ++r) {
            const int n = kRows[r].count, first = (def[kRouteWaypoint][r] + 1) % n;
            for (int k = 0; k < kRouteKinds; ++k) pos[k][r] = want[k][r] = (first + std::min(k, n - 1)) % n;
        }
        for (int k = 0; k < kRouteKinds; ++k) want[k][s] = pos[kRouteWaypoint][s];
        bool one[kRowCount] = {};
        one[s] = true;
        const Ini ini = parsed(formatIni(pos, one, kMenuKeyDefault, false));
        char shown[32];
        valueText(s, pos[kRouteWaypoint][s], shown, sizeof shown);
        CHECK(syncedAre(ini, one) && samePositions(ini.pos, want) && ini.found == kIniSettings);
        CHECK(ini.notes == std::vector<std::string>{std::string(kRows[s].label) + " is synced but differs between the "
                                                    "sections: " + shown + ", the value under [Waypoint], is used "
                                                    "for all three"});
    }

    const char* const pieces[] = {"[Waypoint]", "[missions]", " [ RACES ] ", "[x]", "Size = 3.0", "Colour = Teal",
                                  "Colour = Blue", "Tilt = 10", "Spacing = 99", "Draw Distance = 400", "nonsense", "",
                                  "Show Arrows = Off", "Pulse = Steady", "Lane Changes = Slow Shift",
                                  "Lane Changes = Quick", "Lead Me Back = Off",
                                  "Route Preview = 40", "Only In A Vehicle = Off", "Fade When Stopped = 20",
                                  "Synced Settings = Size", "Synced Settings = colour, Draw Distance, x",
                                  "Synced Settings = None", "synced settings = TILT ,spacing", "Synced Settings =",
                                  "Synced Settings = show arrows, Pulse, lane changes",
                                  "Synced Settings = Route Preview,ONLY IN A VEHICLE , fade when stopped"};
    Random fuzz{0x5EED0105};
    int synced2 = 0;
    for (int i = 0; i < 4000; ++i) {
        std::string s;
        for (int k = fuzz.below(40); k > 0; --k)
            s.append(pieces[fuzz.below(int(sizeof pieces / sizeof pieces[0]))]).append("\n");
        const Ini ini = parsed(s);
        bool ok = ini.found >= 0 && ini.found <= kIniSettings;
        for (int r = 0; r < kRowCount; ++r) {
            for (int k = 0; k < kRouteKinds; ++k) ok = ok && ini.pos[k][r] >= 0 && ini.pos[k][r] < kRows[r].count;
            if (ini.synced[r])
                for (int k = 1; k < kRouteKinds; ++k) ok = ok && ini.pos[k][r] == ini.pos[0][r];
        }
        synced2 += std::count(std::begin(ini.synced), std::end(ini.synced), true) >= 2;
        CHECK(ok);
    }
    CHECK(synced2 > 500);
}

// ---- the rows' and the choices' names ----
// The rows' labels and the Pulse, Lane Changes and Colour rows' choices, exactly and in their order, written out here;
// the notes of those three rows exactly; no label and no value as the menu shows it longer than the longest before the
// names changed, 18 characters, so that the panel's room holds them; within a row no two values the same without regard
// to case. In the menu Right steps the Pulse row through its choices in their order, round to Off, and Left back.
static void checkNames() {
    using namespace solo;
    const char* const rows[] = {"Show Arrows", "Colour", "Size", "Thickness", "Transparency", "Tilt", "Pulse",
                                "Draw Distance", "Spacing", "Wider On Straights", "Only At Turns", "Lead Me Back",
                                "Lane Changes", "Route Preview", "Only In A Vehicle", "Fade When Stopped"};
    const char* const pulse[] = {"Off", "Steady", "Follows Speed", "Follows Music"};
    const char* const lane[] = {"Wave", "Smooth", "Quick"};
    const char* const colour[] = {"Route Blue", "White", "Yellow", "Orange", "Red",
                                  "Pink",       "Purple", "Blue",  "Green",  "Race Pink"};
    CHECK(kRowCount == 16 && kPulseChoices == 4 && kLaneChoices == 3 && probe::kIconPresetCount == 10);
    for (int r = 0; r < kRowCount; ++r) CHECK(!std::strcmp(kRows[r].label, rows[r]));
    struct List { int row; const char* const* labels; int count; };
    for (const List& l : {List{kRowPulse, pulse, 4}, List{kRowLane, lane, 3}, List{kRowColour, colour, 10}}) {
        CHECK(kRows[l.row].kind == kList && kRows[l.row].count == l.count);
        for (int p = 0; p < l.count; ++p) CHECK(!std::strcmp(optionLabel(l.row, p), l.labels[p]));
    }
    CHECK(kPulseOff == 0 && !std::strcmp(kPulseLabels[kPulseSteady], "Steady") &&
          !std::strcmp(kPulseLabels[kPulseSpeed], "Follows Speed") &&
          !std::strcmp(kPulseLabels[kPulseMusic], "Follows Music"));
    CHECK(kLaneWave == 0 && kLaneSmooth == 1 && kLaneQuick == 2 && kRowLane == kRowLead + 1);  // (the engine counts them so)
    CHECK(std::string(kRows[kRowColour].note) ==
          "The arrows' colour: Route Blue, White, Yellow, Orange, Red, Pink, Purple, Blue, Green or Race Pink.");
    CHECK(std::string(kRows[kRowPulse].note) ==
          "The wave the arrows pulse in: Off, Steady, Follows Speed or Follows Music.");
    CHECK(std::string(kRows[kRowLane].note) ==
          "How the arrows move over when you change lanes: Wave, one after another; Smooth, together; Quick, almost at once.");
    CHECK(std::string(kRows[kRowLead].note) ==
          "The first arrows start in front of you and lead back to the route. On or Off.");

    constexpr size_t kLongestBefore = 18;  // a row's label and a Pulse choice had that many before the names changed
    for (int r = 0; r < kRowCount; ++r) {
        CHECK(std::strlen(kRows[r].label) <= kLongestBefore);
        std::set<std::string> values;
        for (int p = 0; p < kRows[r].count; ++p) {
            CHECK(shownOf(r, p).size() <= kLongestBefore);
            values.insert(inCase(valueOf(r, p), false));
        }
        CHECK(int(values.size()) == kRows[r].count);
    }

    Menu m;
    defaultPositions(m.pos);
    m.open = true;
    m.tab = kRouteMission;
    m.cursor = kRowPulse;
    m.pos[kRouteMission][kRowPulse] = kPulseOff;
    for (int i = 1; i <= kPulseChoices; ++i) {
        const MenuChange c = menuStep(m, kNavRight);
        CHECK(c.kind == kRouteMission && c.row == kRowPulse && valueOf(kRowPulse, m.pos[kRouteMission][kRowPulse]) ==
              pulse[i % kPulseChoices]);
    }
    for (int i = kPulseChoices - 1; i >= 0; --i) {
        menuStep(m, kNavLeft);
        CHECK(valueOf(kRowPulse, m.pos[kRouteMission][kRowPulse]) == pulse[i]);
    }
}

// The Pulse row's default, Follows Music: Settings{}'s, the row's, every kind's (rowDefault, defaultPositions), and the
// file at the defaults says so once in each of its three sections, with no other Pulse line.
static void checkPulseDefault() {
    using namespace solo;
    CHECK(Settings{}.pulse == kPulseMusic && kRows[kRowPulse].def == kPulseMusic);
    int def[kRouteKinds][kRowCount];
    defaultPositions(def);
    for (int k = 0; k < kRouteKinds; ++k)
        CHECK(rowDefault(k, kRowPulse) == kPulseMusic && def[k][kRowPulse] == kPulseMusic);
    const std::string text = formatIni(def, kNoSync, kMenuKeyDefault, false);
    size_t pulses = 0;
    for (size_t at = text.find("\r\nPulse = "); at != std::string::npos; at = text.find("\r\nPulse = ", at + 1))
        ++pulses;
    CHECK(pulses == size_t(kRouteKinds));
    for (int k = 0; k < kRouteKinds; ++k) {
        const size_t from = text.find(std::string("\r\n") + kKindNames[k].header + "\r\n");
        const size_t to = k + 1 < kRouteKinds ? text.find(std::string("\r\n") + kKindNames[k + 1].header + "\r\n")
                                              : text.size();
        const size_t at = text.find("\r\nPulse = Follows Music\r\n", from);
        CHECK(from != std::string::npos && to != std::string::npos && at > from && at < to);
    }
}

// The names RouteArrows.ini held before the rows and choices were renamed (kOldKeys, kOldValues), written out here with
// what each reads as now; no present label equal to an old name of its row that reads as another, and no present key an
// old key of another row. Each old name, in every section, as written and in upper case: a line with a row's old name
// reads as that row, with each of a few values; a line with a list's old choice under its row reads as the choice
// written out here; either counts in found, sets renamed and gives no note, but the Pulse row's default before, which
// gives the note that it is now Follows Music, with its line, once for each such line, and within the cap on notes as
// any note is, after a few wrong lines more or fewer than the cap holds. An old choice under any other row's key is
// refused as any wrong value is. A file with present names only, at the defaults with no row synced and as a first
// start writes it, at each position of each row of each kind and at random ones with random rows synced, leaves renamed
// unset and gives no note, and holds no line whose key is an old one nor any value that is an old choice. The old
// names' file at the defaults reads whole: every setting it has found (five rows came later), renamed, each kind's Pulse Follows Music and every
// other position the default, as before, and three notes, the Pulse ones. The file an earlier build wrote (kIni090),
// whose rows lie under no section, reads as before, renamed set. Each old file, read, written and read again, gives the
// same positions and synced rows, renamed unset and no note. A row's old name in Synced Settings reads as that row.
static void checkOldNames() {
    using namespace solo;
    struct Key { const char* was; int row; };
    const Key keys[] = {{"Distance", kRowDistance}, {"Nearby Route Hints", kRowHints}};
    struct Value { int row; const char* was; int pos; bool note; int lead; };  // lead: what it says of Lead Me Back, or -1
    const Value values[] = {{kRowPulse, "Matches Your Speed", kPulseMusic, true, -1},
                            {kRowPulse, "Constant", kPulseSteady, false, -1},
                            {kRowPulse, "Matches The Music", kPulseMusic, false, -1},
                            {kRowLane, "Lead Me Back", kLaneWave, false, 1},
                            {kRowLane, "Nudge Me Over", kLaneWave, false, 1},
                            {kRowLane, "Quick Shift", kLaneQuick, false, 0},
                            {kRowLane, "Follow The Route", kLaneQuick, false, 0},
                            {kRowLane, "Slow Shift", kLaneSmooth, false, 0},
                            {kRowLane, "Calm", kLaneSmooth, false, 0},
                            {kRowColour, "Route", 0, false, -1}};
    CHECK(std::size(kOldKeys) == std::size(keys) && std::size(kOldValues) == std::size(values));
    for (size_t i = 0; i < std::min(std::size(keys), std::size(kOldKeys)); ++i)
        CHECK(!std::strcmp(kOldKeys[i].was, keys[i].was) && kOldKeys[i].row == keys[i].row);
    for (size_t i = 0; i < std::min(std::size(values), std::size(kOldValues)); ++i)
        CHECK(kOldValues[i].row == values[i].row && !std::strcmp(kOldValues[i].was, values[i].was) &&
              kOldValues[i].pos == values[i].pos && kOldValues[i].lead == values[i].lead &&
              (&kOldValues[i] == &kOldPulseDefault) == values[i].note);
    for (const OldValue& v : kOldValues) {
        CHECK(kRows[v.row].kind == kList && v.pos >= 0 && v.pos < kRows[v.row].count);
        for (int p = 0; p < kRows[v.row].count; ++p)
            if (sameNoCase(optionLabel(v.row, p), v.was)) CHECK(p == v.pos);
    }
    for (const OldKey& k : kOldKeys) {
        CHECK(rowValid(k.row) && !sameNoCase(k.was, kMenuKeyLabel) && !sameNoCase(k.was, kNoticeLabel) &&
              !sameNoCase(k.was, kSyncedLabel));
        for (int r = 0; r < kRowCount; ++r)
            if (sameNoCase(kRows[r].label, k.was)) CHECK(r == k.row);
    }

    int def[kRouteKinds][kRowCount];
    defaultPositions(def);
    auto cased = [](const char* s, bool upper) { return upper ? inCase(s, true) : std::string(s); };
    // The note a line with the Pulse row's default before gets, on that line, the value as the file has it.
    auto pulseNote = [](int line, const std::string& was) {
        return "line " + std::to_string(line) + ": Pulse = \"" + was +
               "\" is now Follows Music, the new default (Follows Speed is what it was)";
    };
    // A file read, written and read again: the same positions and synced rows, every setting found, no old name.
    auto again = [](const Ini& was) {
        const Ini ini = parsed(formatIni(was.pos, was.synced, was.menuKey, was.noticeShown));
        return samePositions(ini.pos, was.pos) && std::equal(ini.synced, ini.synced + kRowCount, was.synced) &&
               ini.menuKey == was.menuKey && ini.noticeShown == was.noticeShown && ini.found == kIniSettings &&
               !ini.renamed && ini.notes.empty();
    };
    for (int k = 0; k < kRouteKinds; ++k)
        for (bool upper : {false, true}) {
            const std::string header = std::string(kKindNames[k].header) + "\r\n";
            for (const Key& key : keys) {
                const Row& row = kRows[key.row];
                for (int p : {0, 1, row.def, row.count - 1}) {
                    const Ini ini = parsed(header + cased(key.was, upper) + " = " + valueOf(key.row, p) + "\r\n");
                    int want[kRouteKinds][kRowCount];
                    std::memcpy(want, def, sizeof want);
                    want[k][key.row] = p;
                    CHECK(samePositions(ini.pos, want) && ini.found == 1 && ini.renamed && ini.notes.empty());
                    CHECK(again(ini));
                }
            }
            for (const Value& v : values) {
                const std::string was = cased(v.was, upper);
                const Ini ini = parsed(header + kRows[v.row].label + " = " + was + "\r\n");
                int want[kRouteKinds][kRowCount];
                std::memcpy(want, def, sizeof want);
                want[k][v.row] = v.pos;
                if (v.lead >= 0) want[k][kRowLead] = v.lead;
                CHECK(samePositions(ini.pos, want) && ini.found == 1 && ini.renamed);
                CHECK(ini.notes == (v.note ? std::vector<std::string>{pulseNote(2, was)} : std::vector<std::string>{}));
                CHECK(again(ini));
                int pos = -7;
                bool exact = false;
                CHECK(parseValue(v.row, was.c_str(), &pos, &exact) && pos == v.pos && exact);
                for (int r = 0; r < kRowCount; ++r) {  // under another row's key: a wrong value
                    if (r == v.row) continue;
                    pos = -7;
                    CHECK(!parseValue(r, was.c_str(), &pos, &exact) && pos == -7);
                    const Ini other = parsed(header + kRows[r].label + " = " + was + "\r\n");
                    const std::string note = "line 2: " + std::string(kRows[r].label) + " = \"" + was +
                                             "\" makes no sense: " + valueOf(r, def[k][r]) + " is used";
                    CHECK(samePositions(other.pos, def) && other.found == 0 && !other.renamed &&
                          other.notes == std::vector<std::string>{note});
                }
            }
        }
    {  // a note for each line that says the Pulse row's default before, the later line deciding
        const Ini ini = parsed("; x\n[Races]\nPulse = Matches Your Speed\nPulse = MATCHES YOUR SPEED\nSize = 3.0\n"
                               "[Waypoint]\nPulse = Steady\npulse = matches your speed\n");
        CHECK(ini.notes == (std::vector<std::string>{pulseNote(3, "Matches Your Speed"),
                                                     pulseNote(4, "MATCHES YOUR SPEED"),
                                                     pulseNote(8, "matches your speed")}));
        CHECK(ini.pos[kRouteRace][kRowPulse] == kPulseMusic && ini.pos[kRouteWaypoint][kRowPulse] == kPulseMusic &&
              ini.pos[kRouteRace][kRowSize] == 4 && ini.found == 3 && ini.renamed);
    }
    // The Pulse note keeps to the cap as any note does: wrong lines, then that default before in each section.
    for (int faults = kNotesMost - kRouteKinds; faults <= kNotesMost + 1; ++faults) {
        std::string text = std::string(kKindNames[0].header) + "\r\n";
        std::vector<std::string> notes;
        int line = 1;
        for (int i = 0; i < faults; ++i) {
            text += "Tilt = abc\r\n";
            notes.push_back("line " + std::to_string(++line) + ": Tilt = \"abc\" makes no sense: " +
                            valueOf(kRowTilt, def[kRouteWaypoint][kRowTilt]) + " is used");
        }
        for (int k = 0; k < kRouteKinds; ++k) {
            if (k > 0) {
                text += std::string(kKindNames[k].header) + "\r\n";
                ++line;
            }
            text += "Pulse = Matches Your Speed\r\n";
            notes.push_back(pulseNote(++line, "Matches Your Speed"));
        }
        if (int(notes.size()) > kNotesMost) {
            notes.resize(kNotesMost);
            notes.push_back("more lines were wrong: not listed");
        }
        const Ini ini = parsed(text);
        CHECK(ini.notes == notes && int(ini.notes.size()) == std::min(faults + kRouteKinds, kNotesMost + 1));
        CHECK((faults + kRouteKinds > kNotesMost) == (ini.notes.back() == "more lines were wrong: not listed"));
        CHECK(ini.found == kRouteKinds && ini.renamed);
        for (int k = 0; k < kRouteKinds; ++k) CHECK(ini.pos[k][kRowPulse] == kPulseMusic);
    }

    // Present names only: no old name read, none written.
    auto presentOnly = [&keys, &values](const std::string& text) {
        bool none = true;
        for (size_t at = 0; at < text.size();) {
            size_t end = text.find("\r\n", at);
            if (end == std::string::npos) end = text.size();
            const std::string line = text.substr(at, end - at);
            at = end + 2;
            const size_t eq = line.find(" = ");
            if (line.empty() || line[0] == ';' || eq == std::string::npos) continue;
            const std::string key = line.substr(0, eq), value = line.substr(eq + 3);
            if (key != kSyncedLabel)  // (it names rows, and one has the name that a choice had)
                for (const Value& v : values) none = none && !sameNoCase(value.c_str(), v.was);
            for (size_t from = 0; from <= value.size();) {  // the key, and each name of Synced Settings' value
                size_t to = value.find(", ", from);
                if (to == std::string::npos) to = value.size();
                const std::string name = value.substr(from, to - from);
                from = to + 2;
                for (const Key& k : keys)
                    none = none && !sameNoCase(key.c_str(), k.was) && !sameNoCase(name.c_str(), k.was);
            }
        }
        return none;
    };
    auto readsPresent = [&presentOnly](const int pos[][kRowCount], const bool synced[kRowCount]) {
        const std::string text = formatIni(pos, synced, kMenuKeyDefault, false);
        const Ini ini = parsed(text);
        return presentOnly(text) && !ini.renamed && ini.notes.empty() && samePositions(ini.pos, pos);
    };
    const Ini start = defaultIni();
    CHECK(readsPresent(def, kNoSync) && readsPresent(start.pos, start.synced) && !parsed(kIniDefaults).renamed);
    for (int k = 0; k < kRouteKinds; ++k)
        for (int r = 0; r < kRowCount; ++r)
            for (int p = 0; p < kRows[r].count; ++p) {
                int pos[kRouteKinds][kRowCount];
                std::memcpy(pos, def, sizeof pos);
                pos[k][r] = p;
                CHECK(readsPresent(pos, kNoSync));
            }
    Random rnd{0x5EED0104};
    for (int i = 0; i < 500; ++i) {
        int pos[kRouteKinds][kRowCount];
        bool synced[kRowCount];
        for (int r = 0; r < kRowCount; ++r) {
            synced[r] = rnd.below(3) == 0;
            for (int k = 0; k < kRouteKinds; ++k) pos[k][r] = rnd.below(kRows[r].count);
            for (int k = 1; k < kRouteKinds && synced[r]; ++k) pos[k][r] = pos[0][r];
        }
        CHECK(readsPresent(pos, synced));
    }

    // The old names' file at the defaults, and the one an earlier build wrote.
    {
        const Ini old = parsed(kIniOldNames);
        std::vector<std::string> notes;
        const std::string text = kIniOldNames;
        int line = 1;
        for (size_t at = 0; at < text.size(); ++line) {
            const size_t end = std::min(text.find("\r\n", at), text.size());
            if (text.compare(at, end - at, "Pulse = Matches Your Speed") == 0)
                notes.push_back(pulseNote(line, "Matches Your Speed"));
            at = end + 2;
        }
        CHECK(notes.size() == size_t(kRouteKinds) && old.notes == notes);
        CHECK(samePositions(old.pos, def) && old.found == kIniSettings - 5 * kRouteKinds && old.renamed &&
              old.menuKey == kMenuKeyDefault && !old.noticeShown &&
              std::none_of(std::begin(old.synced), std::end(old.synced), [](bool b) { return b; }));
        for (int k = 0; k < kRouteKinds; ++k) CHECK(old.pos[k][kRowPulse] == kPulseMusic);
        CHECK(again(old));
        const Ini earlier = parsed(kIni090);
        CHECK(samePositions(earlier.pos, def) && earlier.found == 2 && earlier.renamed &&
              int(earlier.notes.size()) == kNotesMost + 1);
        for (const std::string& n : earlier.notes) CHECK(n.find(" is now ") == std::string::npos);
        CHECK(again(earlier));
    }

    // A row's old name in Synced Settings.
    for (bool upper : {false, true}) {
        const Ini ini =
            parsed("Synced Settings = " + cased(keys[0].was, upper) + ", Size , " + cased(keys[1].was, upper));
        bool want[kRowCount] = {};
        want[keys[0].row] = want[keys[1].row] = want[kRowSize] = true;
        CHECK(std::equal(ini.synced, ini.synced + kRowCount, want) && ini.found == 1 && ini.renamed &&
              ini.notes.empty() && samePositions(ini.pos, def));
        CHECK(again(ini));
    }
}

// The row Lane Changes of builds up to 112 said Lead Me Back too. A line of that row in the file stands over what the old
// value says, before or behind it, a wrong one with its default; so does a later line of Lane Changes with a present value.
// Whole files as 0.9.2 wrote them, and what the plugin's start makes of them: each kind's lead and movement from its old
// value, the lead synced when Lane Changes was and apart when it was not, everything else as it stood, and the file that is
// written then reads the same.
static void checkLeadRow() {
    using namespace solo;
    const auto start = [](const std::string& text) {
        Ini ini = parsed(text);
        syncNewRows(ini);
        return ini;
    };
    const std::string old = "Lane Changes = Slow Shift\n", on = "Lead Me Back = On\n", off = "Lead Me Back = Off\n";
    const struct { std::string text; int lead, lane, found; size_t notes; } sections[] = {
        {old, 0, kLaneSmooth, 1, 0},
        {old + on, 1, kLaneSmooth, 2, 0},
        {on + old, 1, kLaneSmooth, 2, 0},
        {off + "Lane Changes = Lead Me Back\n", 0, kLaneWave, 2, 0},
        {off + "Lane Changes = Quick\n", 0, kLaneQuick, 2, 0},
        {"Lane Changes = Quick\n", 1, kLaneQuick, 1, 0},
        {old + "Lead Me Back = perhaps\n", 1, kLaneSmooth, 1, 1},
        {old + "Lane Changes = Wave\n", 1, kLaneWave, 1, 0},
        {"Lane Changes = Wave\n" + old, 0, kLaneSmooth, 1, 0},
    };
    for (const auto& s : sections)
        for (int k = 0; k < kRouteKinds; ++k) {
            const Ini ini = parsed(std::string(kKindNames[k].header) + "\n" + s.text);
            for (int other = 0; other < kRouteKinds; ++other)
                CHECK(ini.pos[other][kRowLead] == (other == k ? s.lead : 1) && ini.pos[other][kRowLane] == (other == k ? s.lane : kLaneWave));
            CHECK(ini.found == s.found && ini.notes.size() == s.notes && !ini.synced[kRowLead]);
        }

    const struct { const char* was; int lead, lane; } choices[] = {{"Lead Me Back", 1, kLaneWave}, {"Quick Shift", 0, kLaneQuick}, {"Slow Shift", 0, kLaneSmooth}};
    const auto without = [](std::string text, const std::string& what, const std::string& now) {
        for (size_t at = 0; (at = text.find(what, at)) != std::string::npos; at += now.size()) text.replace(at, what.size(), now);
        return text;
    };
    // A file of this build turned into the one that 0.9.2 wrote, each kind with one of the three choices it had. Synced: all rows but Colour and
    // Show Arrows; all but Lane Changes too; none
    for (int n = 0; n < 27 * 3; ++n) {
        const int of[kRouteKinds] = {n % 3, n / 3 % 3, n / 9 % 3}, syncs = n / 27;
        if (syncs == 0 && (of[1] != of[0] || of[2] != of[0])) continue;
        Ini was = defaultIni();
        was.synced[kRowLead] = false;
        if (syncs == 1) was.synced[kRowLane] = false;
        if (syncs == 2) std::fill(was.synced, was.synced + kRowCount, false);
        for (int k = 0; k < kRouteKinds; ++k) was.pos[k][kRowSize] = 3;
        std::string text = without(formatIni(was.pos, was.synced, was.menuKey, true), "Lead Me Back = On\r\n", "");
        size_t at = 0;
        for (int k = 0; k < kRouteKinds; ++k) {
            at = text.find("Lane Changes = Wave", at);
            CHECK(at != std::string::npos);
            text.replace(at, 19, std::string("Lane Changes = ") + choices[of[k]].was);
        }
        const Ini ini = start(text);
        CHECK(ini.renamed && ini.notes.empty() && ini.noticeShown && ini.found == kIniSettings - kRouteKinds);
        CHECK(ini.synced[kRowLead] == (syncs == 0));
        for (int r = 0; r < kRowCount; ++r) {
            CHECK(r == kRowLead || ini.synced[r] == was.synced[r]);
            for (int k = 0; k < kRouteKinds; ++k)
                CHECK(ini.pos[k][r] == (r == kRowLead ? choices[of[k]].lead : r == kRowLane ? choices[of[k]].lane : was.pos[k][r]));
        }
        const Ini next = start(formatIni(ini.pos, ini.synced, ini.menuKey, ini.noticeShown));
        CHECK(samePositions(next.pos, ini.pos) && std::equal(next.synced, next.synced + kRowCount, ini.synced) && !next.renamed && next.notes.empty() &&
              next.found == kIniSettings);
    }
    // A line of the row in one kind's section is one of this build's: the file says itself what is synced
    CHECK(!start("Synced Settings = Lane Changes\n[Waypoint]\n" + old + "[Races]\n" + old + on).synced[kRowLead]);
    CHECK(start("Synced Settings = Lane Changes\n[Waypoint]\n" + old + "[Missions]\n" + old + "[Races]\n" + old).synced[kRowLead]);
}

// The rows a first install syncs, written out here: every row but Show Arrows and Colour (defaultSynced and
// syncedByDefault, which is false for a row out of range). Each of them has one default for all three kinds of route;
// Colour's differs by kind. What the plugin starts from when no settings file is read (defaultIni): every kind's rows
// at their defaults, those rows synced, the default menu key, the notice not shown, nothing found, nothing renamed, no
// note. The file written from it holds Synced Settings' line naming them; read, it gives the same positions and synced
// rows, every setting found, no note and nothing renamed, and written again the same bytes. A file that is there never
// syncs them by itself: the old names' file, the one an earlier build wrote, the default file without Synced Settings'
// line or with None in it, and an empty file each sync no row. The menu on those defaults: the bottom line on a
// selected row is the unsync one for each of those rows and the sync one for the other two, for each input; Right on
// Size in one arrow tab changes all three kinds' Size, Right on Colour the tab's kind's alone; Enter on Size ends its
// sync, and the next Right changes one kind's alone.
static void checkSyncDefault() {
    using namespace solo;
    const int rows[] = {kRowSize, kRowThickness, kRowTransparency, kRowTilt, kRowPulse, kRowDistance, kRowSpacing,
                        kRowWider, kRowTurnsOnly, kRowLead, kRowLane, kRowHints, kRowVehicleOnly, kRowFadeStopped};
    bool want[kRowCount] = {};
    for (int r : rows) want[r] = true;
    CHECK(std::size(rows) == 14 && kRowCount == 16 && !want[kRowArrows] && !want[kRowColour]);
    bool synced[kRowCount];
    for (int r = 0; r < kRowCount; ++r) synced[r] = !want[r];
    defaultSynced(synced);
    CHECK(std::equal(synced, synced + kRowCount, want));
    for (int r = 0; r < kRowCount; ++r) CHECK(syncedByDefault(r) == want[r]);
    CHECK(!syncedByDefault(-1) && !syncedByDefault(kRowCount));

    for (int r : rows)
        for (int k = 0; k < kRouteKinds; ++k) CHECK(rowDefault(k, r) == rowDefault(kRouteWaypoint, r));
    CHECK(rowDefault(kRouteMission, kRowColour) != rowDefault(kRouteWaypoint, kRowColour) &&
          rowDefault(kRouteRace, kRowColour) != rowDefault(kRouteWaypoint, kRowColour));

    int def[kRouteKinds][kRowCount];
    defaultPositions(def);
    const Ini start = defaultIni();
    CHECK(samePositions(start.pos, def) && std::equal(start.synced, start.synced + kRowCount, want));
    CHECK(start.menuKey == kMenuKeyDefault && !start.noticeShown && start.found == 0 && !start.renamed &&
          start.notes.empty());

    const std::string line = "\r\nSynced Settings = Size, Thickness, Transparency, Tilt, Pulse, Draw Distance, Spacing, "
                             "Wider On Straights, Only At Turns, Lead Me Back, Lane Changes, Route Preview, Only In A "
                             "Vehicle, Fade When Stopped\r\n";
    const std::string text = formatIni(start.pos, start.synced, start.menuKey, start.noticeShown);
    const size_t at = text.find(line);
    CHECK(at != std::string::npos && text.find("Synced Settings = ", at + line.size()) == std::string::npos);
    const Ini read = parsed(text);
    CHECK(samePositions(read.pos, start.pos) && std::equal(read.synced, read.synced + kRowCount, want));
    CHECK(read.found == kIniSettings && read.notes.empty() && !read.renamed && read.menuKey == kMenuKeyDefault &&
          !read.noticeShown);
    CHECK(formatIni(read.pos, read.synced, read.menuKey, read.noticeShown) == text);

    std::string without = kIniDefaults, none = kIniDefaults;
    const size_t in = without.find(line);
    CHECK(in != std::string::npos);
    if (in != std::string::npos) {
        without.replace(in, line.size(), "\r\n");
        none.replace(in, line.size(), "\r\nSynced Settings = None\r\n");
    }
    for (const std::string& file : {std::string(kIniOldNames), std::string(kIni090), without, none, std::string()}) {
        const Ini there = parsed(file);
        CHECK(std::none_of(std::begin(there.synced), std::end(there.synced), [](bool b) { return b; }));
    }

    Menu m;
    std::memcpy(m.pos, start.pos, sizeof m.pos);
    std::memcpy(m.synced, start.synced, sizeof m.synced);
    m.open = true;
    m.tab = kRouteMission;
    for (int input = 0; input < kInputs; ++input) {  // the bottom line on each row selected: unsync on a synced one
        const char* const unsync = menuNames(Input(input), false, false, true).bottom;
        const char* const sync = menuNames(Input(input), false, false, false).bottom;
        for (int r = 0; r < kRowCount; ++r)
            CHECK(!std::strcmp(menuNames(Input(input), false, false, m.synced[r]).bottom, want[r] ? unsync : sync));
    }
    m.cursor = kRowSize;
    MenuChange c = menuStep(m, kNavRight);
    CHECK(c.kind == kRouteMission && c.row == kRowSize && c.all && !c.sync);
    for (int k = 0; k < kRouteKinds; ++k) CHECK(m.pos[k][kRowSize] == def[k][kRowSize] + 1);
    m.cursor = kRowColour;
    c = menuStep(m, kNavRight);
    CHECK(c.kind == kRouteMission && c.row == kRowColour && !c.all && !c.sync && !m.synced[kRowColour]);
    for (int k = 0; k < kRouteKinds; ++k)
        CHECK(m.pos[k][kRowColour] == (k == kRouteMission ? (def[k][kRowColour] + 1) % kRows[kRowColour].count
                                                          : def[k][kRowColour]));
    m.cursor = kRowSize;
    c = menuStep(m, kNavEnter);
    CHECK(c.kind == kRouteMission && c.row == kRowSize && !c.all && c.sync && !m.synced[kRowSize]);
    c = menuStep(m, kNavRight);
    CHECK(c.kind == kRouteMission && c.row == kRowSize && !c.all && !c.sync);
    for (int k = 0; k < kRouteKinds; ++k)
        CHECK(m.pos[k][kRowSize] == def[k][kRowSize] + (k == kRouteMission ? 2 : 1));
}

// The sync mark painted from its rectangles, a line of text a pixel row, '#' painted and '.' not. inside: every
// rectangle is of positive size and inside the mark (one that is not is left out); once: no pixel is painted twice.
struct MarkPainted {
    std::vector<std::string> rows;
    bool inside = true, once = true;
};
static MarkPainted markPainted(const solo::SyncMark& m) {
    MarkPainted p;
    p.rows.assign(size_t(std::max(m.h, 0)), std::string(size_t(std::max(m.w, 0)), '.'));
    const int count = std::min(std::max(m.count, 0), int(std::size(m.rects)));
    for (int i = 0; i < count; ++i) {
        const solo::MarkRect& r = m.rects[i];
        if (r.w <= 0 || r.h <= 0 || r.x < 0 || r.y < 0 || r.x + r.w > m.w || r.y + r.h > m.h) {
            p.inside = false;
            continue;
        }
        for (int y = r.y; y < r.y + r.h; ++y)
            for (int x = r.x; x < r.x + r.w; ++x) {
                char& c = p.rows[size_t(y)][size_t(x)];
                p.once = p.once && c == '.';
                c = '#';
            }
    }
    return p;
}

// The design's two tests for a mark h pixels high, written out here: its stroke leaves an even height over, and its
// width fits room.
static bool markPasses(int h, int room) {
    const int stroke = std::max(2, (4 * h + 13) / 26);
    return (h - stroke) % 2 == 0 && 2 * ((92 * h + 50) / 100) + (46 * h + 50) / 100 <= room;
}

static bool sameMark(const solo::SyncMark& a, const solo::SyncMark& b) {
    if (a.w != b.w || a.h != b.h || a.stroke != b.stroke || a.count != b.count) return false;
    for (int i = 0; i < a.count && i < int(std::size(a.rects)); ++i)
        if (a.rects[i].x != b.rects[i].x || a.rects[i].y != b.rects[i].y || a.rects[i].w != b.rects[i].w ||
            a.rects[i].h != b.rects[i].h)
            return false;
    return true;
}

// The sync mark (syncMark). The three pictures of the design, for a 1280x720, a 1920x1080 and a 2560x1440 window, each
// with its size, stroke and count, painted from the rectangles. Then for every cap from 0 to kMarkCapMost + 8 and every
// room from 0 to 260: no mark, and then no height from kMarkLeast to cap (at most kMarkCapMost) passes the design's two
// tests; or a mark between kMarkLeast and that cap high whose stroke is the design's, leaving an even height over, as
// wide as the design's two links and gap and no wider than room, with 4 strokes and 3 rectangles, within the array,
// each of positive size and inside the mark, no pixel painted twice, the same mirrored left to right and top to bottom,
// the outer corners stepped (row i of the bars starts stroke - i in, and the walls' rows start at the edge), only the
// bar's rows painted between the two links, and the bar reaching into both links with a pixel at least between it and
// each outer wall; no taller height passes both tests. More room never gives a lower mark, nor a larger cap. A cap
// above kMarkCapMost gives kMarkCapMost's mark, at any room; a cap under kMarkLeast, a negative cap or a negative room,
// none. The two bounds as numbers: kMarkCapMost 104 and kMarkLeast 6; a cap of 105 gives the mark 104 high, 240 across
// with a stroke of 16; a cap of 6 with a room of 15 the least mark, 6 high and 15 across; a cap of 5 none.
static void checkSyncMark() {
    using namespace solo;
    struct Picture {
        int cap, room, w, h, stroke;
        std::vector<std::string> rows;
    };
    const Picture pictures[] = {
        {9, 24, 18, 8, 2,
         {"..#####....#####..",
          ".######....######.",
          "##..............##",
          "##..##########..##",
          "##..##########..##",
          "##..............##",
          ".######....######.",
          "..#####....#####.."}},
        {14, 36, 32, 14, 2,
         {"..###########......###########..",
          ".############......############.",
          "##............................##",
          "##............................##",
          "##............................##",
          "##............................##",
          "##.....##################.....##",
          "##.....##################.....##",
          "##............................##",
          "##............................##",
          "##............................##",
          "##............................##",
          ".############......############.",
          "..###########......###########.."}},
        {19, 48, 43, 19, 3,
         {"...##############.........##############...",
          "..###############.........###############..",
          ".################.........################.",
          "###.....................................###",
          "###.....................................###",
          "###.....................................###",
          "###.....................................###",
          "###.....................................###",
          "###......#########################......###",
          "###......#########################......###",
          "###......#########################......###",
          "###.....................................###",
          "###.....................................###",
          "###.....................................###",
          "###.....................................###",
          "###.....................................###",
          ".################.........################.",
          "..###############.........###############..",
          "...##############.........##############..."}},
    };
    for (const Picture& want : pictures) {
        const SyncMark m = syncMark(want.cap, want.room);
        CHECK(m.w == want.w && m.h == want.h && m.stroke == want.stroke && m.count == 4 * want.stroke + 3);
        const MarkPainted p = markPainted(m);
        CHECK(p.inside && p.once && p.rows == want.rows);
    }
    CHECK(std::size(SyncMark{}.rects) == 67 && syncMark(kMarkCapMost, 1000).count == 67);
    CHECK(kMarkCapMost == 104 && kMarkLeast == 6);
    const SyncMark tallest = syncMark(105, 1000), least = syncMark(6, 15);
    CHECK(tallest.w == 240 && tallest.h == 104 && tallest.stroke == 16 && tallest.count == 67);
    CHECK(least.w == 15 && least.h == 6 && least.stroke == 2 && least.count == 11);
    CHECK(syncMark(5, 1000).h == 0 && syncMark(5, 1000).count == 0);

    constexpr int caps = kMarkCapMost + 9, rooms = 261;
    std::vector<int> high(size_t(caps * rooms));
    for (int cap = 0; cap < caps; ++cap)
        for (int room = 0; room < rooms; ++room) {
            const SyncMark m = syncMark(cap, room);
            const int top = std::min(cap, kMarkCapMost);
            high[size_t(cap * rooms + room)] = m.h;
            bool taller = false;  // a height above the mark's, up to top, that passes both tests
            for (int t = std::max(m.h + 1, kMarkLeast); t <= top; ++t) taller = taller || markPasses(t, room);
            CHECK(!taller);
            if (m.h == 0) {
                CHECK(m.count == 0);
                continue;
            }
            const int h = m.h, s = m.stroke, link = (92 * h + 50) / 100, gap = (46 * h + 50) / 100, w = m.w;
            CHECK(kMarkLeast <= h && h <= top);
            CHECK(s == std::max(2, (4 * h + 13) / 26) && (h - s) % 2 == 0);
            CHECK(w == 2 * link + gap && w <= room);
            CHECK(m.count == 4 * s + 3 && m.count <= int(std::size(m.rects)));
            const MarkPainted p = markPainted(m);
            CHECK(p.inside);
            CHECK(p.once);
            const auto at = [&p](int x, int y) { return p.rows[size_t(y)][size_t(x)] == '#'; };
            bool mirrored = true;
            for (int y = 0; y < h; ++y)
                for (int x = 0; x < w; ++x)
                    mirrored = mirrored && at(x, y) == at(w - 1 - x, y) && at(x, y) == at(x, h - 1 - y);
            CHECK(mirrored);
            bool stepped = true;  // each pixel row's first and last painted pixel
            for (int y = 0; y < h; ++y) {
                const int in = y < s ? s - y : y >= h - s ? s - (h - 1 - y) : 0;
                const std::string& row = p.rows[size_t(y)];
                stepped = stepped && row.find('#') == size_t(in) && row.rfind('#') == size_t(w - 1 - in);
            }
            CHECK(stepped);
            const int barTop = (h - s) / 2;
            bool between = true;  // between the links only the bar's rows are painted, wholly
            for (int y = 0; y < h; ++y)
                for (int x = link; x < w - link; ++x) between = between && at(x, y) == (y >= barTop && y < barTop + s);
            CHECK(between);
            const std::string& bar = p.rows[size_t(barTop)];
            const size_t from = bar.find('#', size_t(s)), to = bar.rfind('#', size_t(w - 1 - s));
            CHECK(from != std::string::npos && to != std::string::npos);
            if (from == std::string::npos || to == std::string::npos) continue;
            CHECK(from > size_t(s) && from < size_t(link));          // into the left link, clear of its wall
            CHECK(to < size_t(w - 1 - s) && to >= size_t(w - link));  // and the right's
        }
    bool roomer = true, capper = true;  // more room, a larger cap: never a lower mark
    for (int cap = 0; cap < caps; ++cap)
        for (int room = 0; room < rooms; ++room) {
            const int h = high[size_t(cap * rooms + room)];
            if (room + 1 < rooms) roomer = roomer && high[size_t(cap * rooms + room + 1)] >= h;
            if (cap + 1 < caps) capper = capper && high[size_t((cap + 1) * rooms + room)] >= h;
        }
    CHECK(roomer);
    CHECK(capper);

    std::vector<int> anyRoom;
    for (int room = 0; room < rooms; ++room) anyRoom.push_back(room);
    for (int room : {-1, -260, INT32_MIN, 1000, 100000, INT32_MAX}) anyRoom.push_back(room);
    for (int room : anyRoom) {
        const SyncMark most = syncMark(kMarkCapMost, room);
        bool same = true;
        for (int cap : {kMarkCapMost + 1, kMarkCapMost + 8, 1000, INT32_MAX})
            same = same && sameMark(syncMark(cap, room), most);
        CHECK(same);
        bool none = true;
        for (int cap : {INT32_MIN, -104, -1, 0, 1, kMarkLeast - 1}) {
            const SyncMark m = syncMark(cap, room);
            none = none && m.h == 0 && m.count == 0;
        }
        CHECK(none);
    }
    for (int cap = -1; cap <= kMarkCapMost + 8; ++cap)
        for (int room : {-1, -36, INT32_MIN}) CHECK(syncMark(cap, room).h == 0 && syncMark(cap, room).count == 0);
}

// The notice: noclipNotice in every case against the rule written out here, and the cases by name; the ini's line, read
// as shown or not, what it refuses with its note, and the later of two lines.
static void checkSoloNotice() {
    using namespace solo;
    for (bool beside : {false, true})
        for (bool before : {false, true})
            for (bool remember : {false, true})
                for (int key = -1; key <= 256; ++key) {
                    const Notice want = !beside || key != 0x7A ? Notice::None : before || !remember ? Notice::Log : Notice::Show;
                    CHECK(noclipNotice(beside, key, before, remember) == want);
                }
    CHECK(noclipNotice(true, kKeyF11, false, true) == Notice::Show);   // Kerosene.asi beside it, F11, the first time
    CHECK(noclipNotice(true, kKeyF11, true, true) == Notice::Log);     // shown before
    CHECK(noclipNotice(true, kKeyF11, false, false) == Notice::Log);   // RouteArrows.ini could not be read
    CHECK(noclipNotice(false, kKeyF11, false, true) == Notice::None);  // no Kerosene.asi
    CHECK(noclipNotice(true, 0x24, false, true) == Notice::None && noclipNotice(true, 0, false, true) == Notice::None);

    CHECK(!std::strcmp(kNoticeLabel, "Kerosene Notice Shown"));
    for (const char* yes : {"Yes", "yes", "YES", "true", "1"}) {
        const Ini ini = parsed(std::string("Kerosene Notice Shown = ") + yes + "\r\n");
        CHECK(ini.noticeShown && ini.found == 1 && ini.notes.empty());
    }
    for (const char* no : {"No", "no", "false", "0"}) {
        const Ini ini = parsed(std::string("Kerosene Notice Shown = Yes\nkerosene notice shown = ") + no + "\r\n");
        CHECK(!ini.noticeShown && ini.found == 1 && ini.notes.empty());
    }
    for (const char* wrong : {"maybe", "", "On"}) {
        const Ini ini = parsed(std::string("Kerosene Notice Shown = Yes\nKerosene Notice Shown = ") + wrong + "\n");
        CHECK(!ini.noticeShown && ini.found == 0 && ini.notes.size() == 1);
    }
    CHECK(parsed("Kerosene Notice Shown = maybe").notes ==
          std::vector<std::string>{"line 1: Kerosene Notice Shown = \"maybe\" is neither Yes nor No: No is used"});
    CHECK(parsed("Kerosene Notice Shown = No\nKerosene Notice Shown = Yes").noticeShown);
}

// One wrap: no more than maxLines lines, each within maxChars (and its buffer), none empty or with a space at either end;
// the text's characters but its spaces kept in order, all of them when it fitted, else a start of them and "..." at the
// end of the last line. joined: the lines joined by spaces. Returns whether it all fitted.
static bool checkWrap(const char* s, size_t maxChars, int maxLines, std::string* joined = nullptr) {
    char out[8][solo::kWrapChars];
    const int n = solo::wrapText(s, maxChars, maxLines, out);
    CHECK(n >= 0 && n <= maxLines && n <= 8);
    std::string all, bare, kept;
    for (int i = 0; i < n && i < 8; ++i) {
        const size_t len = std::strlen(out[i]);
        CHECK(len > 0 && len <= maxChars && len < solo::kWrapChars && out[i][0] != ' ' && out[i][len - 1] != ' ');
        if (i) all += ' ';
        all += out[i];
    }
    if (joined) *joined = all;
    for (const char* c = s; *c; ++c)
        if (*c != ' ') bare += *c;
    for (char c : all)
        if (c != ' ') kept += c;
    if (kept == bare) return true;
    CHECK(n == maxLines && kept.size() >= 3 && kept.compare(kept.size() - 3, 3, "...") == 0);
    if (kept.size() >= 3) kept.resize(kept.size() - 3);
    CHECK(bare.compare(0, kept.size(), kept) == 0);
    return false;
}

// The timers: a held key's steps, the linger after the menu closes, the guard's faults, when the ini is saved; and the
// State line's wrap, for every State text there is today and for longer ones.
static void checkSoloTimers() {
    using namespace solo;
    const double frame = 1.0 / 60;
    {  // a press let go within one frame is one step
        Hold h;
        int steps = holdStep(h, true, false, 0.0);
        for (int f = 1; f < 60; ++f) steps += holdStep(h, false, false, f * frame);
        CHECK(steps == 1);
    }
    {  // held for a second at 60 frames a second: 9 or 10 steps, the second at least kRepeatAfter after the first
        Hold h;
        std::vector<double> at;
        for (int f = 0; f < 60; ++f)
            if (holdStep(h, f == 0, true, f * frame)) at.push_back(f * frame);
        CHECK((at.size() == 9 || at.size() == 10) && at[0] == 0.0 && at.size() >= 2 && at[1] >= kRepeatAfter - 1e-9);
        for (size_t i = 2; i < at.size(); ++i) CHECK(at[i] - at[i - 1] >= kRepeatEvery - 1e-9);
    }
    {  // at 10 frames a second, one step a frame at most; after a long frame, one step and the next kRepeatEvery on
        Hold h;
        int steps = 0;
        for (int f = 0; f < 50; ++f) steps += holdStep(h, f == 0, true, f * 0.1);
        CHECK(steps <= 50 && steps >= 40);
        Hold g;
        CHECK(holdStep(g, true, true, 0.0) && holdStep(g, false, true, 1.0) && !holdStep(g, false, true, 1.0 + kRepeatEvery / 2));
        CHECK(holdStep(g, false, true, 1.0 + kRepeatEvery));
    }
    {  // down with no press: no step in 5 s
        Hold h;
        int steps = 0;
        for (int f = 0; f < 300; ++f) steps += holdStep(h, false, true, f * frame);
        CHECK(steps == 0);
    }
    {  // let go and pressed again: a step at once
        Hold h;
        CHECK(holdStep(h, true, true, 0.0) && !holdStep(h, false, true, 0.2) && !holdStep(h, false, false, 0.3));
        CHECK(holdStep(h, true, true, 0.35) && !holdStep(h, false, true, 0.36) && !holdStep(h, false, false, 0.5));
        CHECK(!holdStep(h, false, true, 0.9));  // down again with no press since it was let go
    }

    {  // none started
        Linger l;
        CHECK(!lingerStep(l, false, 0.0) && !lingerStep(l, true, 1.0));
    }
    {  // the key let go at the close: kLingerAfter more
        Linger l;
        lingerStart(l, kKeyEsc, 10.0);
        CHECK(lingerStep(l, false, 10.0) && lingerStep(l, false, 10.24) && !lingerStep(l, false, 10.26));
        CHECK(!lingerStep(l, true, 10.3));  // forgotten
    }
    {  // held 0.5 s: to 0.75 s and not after (its last frame held at 0.5 s)
        Linger l;
        lingerStart(l, kKeyEsc, 10.0);
        bool before = true, after = false;
        for (int f = 0; f < 120; ++f) {
            const double t = 10.0 + f * frame;
            const bool kept = lingerStep(l, t <= 10.5 + frame / 2, t);
            if (t < 10.74) before = before && kept;
            if (t > 10.76) after = after || kept;
        }
        CHECK(before && !after);
    }
    {  // held for good: up to kLingerMost, and not from kLingerMost + kLingerAfter
        Linger l;
        lingerStart(l, kKeyBack, 10.0);
        bool before = true, after = false;
        for (int f = 0; f < 300; ++f) {
            const double t = 10.0 + f * frame;
            const bool kept = lingerStep(l, true, t);
            if (t < 12.0) before = before && kept;
            if (t >= 12.25) after = after || kept;
        }
        CHECK(before && !after);
    }
    {  // the clock running back
        Linger l;
        lingerStart(l, kKeyEsc, 10.0);
        CHECK(!lingerStep(l, true, 9.9) && !lingerStep(l, true, 10.0));
    }

    {
        Faults f;
        CHECK(!faultStep(f, 0) && !faultStep(f, 10) && faultStep(f, 20));
        Faults g;
        CHECK(!faultStep(g, 0) && !faultStep(g, 20) && !faultStep(g, 40) && faultStep(g, 45));
        Faults h;
        CHECK(!faultStep(h, 0) && !faultStep(h, 15) && faultStep(h, kFaultWindow));
        Faults k;
        CHECK(!faultStep(k, 0) && !faultStep(k, 100) && !faultStep(k, 200) && !faultStep(k, 300) && !faultStep(k, 400));
    }

    CHECK(!saveDue(false, false, 5.0) && !saveDue(false, true, 5.0) && saveDue(true, false, 0.0) && saveDue(true, true, 5.0));
    CHECK(!saveDue(true, true, 0.0) && !saveDue(true, true, kSaveAfter - 0.001) && saveDue(true, true, kSaveAfter));

    // Every State text there is (stateText; the longest numbers: kArrowMost arrows, kNearMost hints), the arrows' with
    // each kind's route named first (DESIGN-093 section 8).
    std::vector<std::string> states = {"Starting", "Blocked: wrong game build", "Blocked: game base not found",
                                       "Blocked: native missing", "Waiting for the game",
                                       "Not started: a call into the game's icons failed earlier: not tried again until the game restarts",
                                       "Not started: the game's icon code is not the one this was written for", "Off"};
    for (const char* colour : {"", " (in the race's pink: see the log)", " (colour not changed: see the log)"}) {
        for (const char* why : {"on foot", "stopped"}) states.push_back(std::string("Hidden: ") + why + colour);
        states.push_back(std::string("Waiting for a route") + colour);
        for (const solo::KindNames& kind : solo::kKindNames)
            for (const char* count : {"70 arrows", "70 arrows, 26 hints"}) {
                const std::string shown = std::string(kind.route) + " route: " + count;
                states.push_back(shown + ", the game has no chevron to spare" + colour);
                states.push_back(shown + colour);
            }
        for (const solo::KindNames& kind : solo::kKindNames)
            states.push_back(std::string(kind.route) + " route: no turn in the next 600 m" + colour);
    }
    std::string longText, oneWord(70, 'w');
    while (longText.size() < 300) longText += "the arrows lie along the route ahead and fade as you pass them ";
    longText.resize(300);
    longText.back() = 'x';
    for (const std::string& s : states) {
        std::string joined;
        CHECK(checkWrap(s.c_str(), 52, 2, &joined) && joined == s);
    }
    CHECK(!checkWrap(longText.c_str(), 52, 2));
    std::vector<std::string> all = states;
    all.push_back(longText);
    all.push_back(oneWord);
    all.push_back("  spaces  around   and   between  ");
    all.push_back(oneWord + " " + oneWord + " end");
    for (const std::string& s : all)
        for (size_t width = 4; width < kWrapChars + 4; ++width)
            for (int most = 1; most <= 4; ++most) checkWrap(s.c_str(), width, most);
    char out[2][kWrapChars];
    CHECK(wrapText("", 52, 2, out) == 0 && wrapText(nullptr, 52, 2, out) == 0 && wrapText("text", 52, 0, out) == 0);
    CHECK(wrapText("   ", 52, 2, out) == 0 && wrapText("text", 0, 2, out) == 0);
}

// ---- the borrowed ground --------------------------------------------------------------------------------------------

// ---- the arrows' heights --------------------------------------------------------------------------------------------

// ---- the arrows laid beside the line --------------------------------------------------------------------------------

// ---- the route's levels ---------------------------------------------------------------------------------------------

// ---- the car in the air ---------------------------------------------------------------------------------------------

// ---- lane steps -----------------------------------------------------------------------------------------------------

// ---- game memory: the regions found readable ------------------------------------------------------------------------
// A fake address space: runs [lo, hi) one after another, sorted, each readable or not, and an ask that answers as
// Windows does: the region holding `at` starts at at's page (rounded down to 0x1000) and runs to the end of its run;
// an unreadable run, or an address in no run, is not readable. It counts its calls.
struct FakeRun {
    uintptr_t lo, hi;
    bool readable;
};
struct FakeMemory {
    std::vector<FakeRun> runs;
    int asks = 0;
    bool operator()(uintptr_t at, uintptr_t* lo, uintptr_t* hi) {
        ++asks;
        for (const FakeRun& r : runs)
            if (r.lo <= at && at < r.hi) {
                if (!r.readable) return false;
                *lo = std::max(r.lo, at & ~uintptr_t(0xFFF));
                *hi = r.hi;
                return true;
            }
        return false;
    }
};

// readMem's own two steps: a kept region holds the read, or the regions it needs are asked for and kept.
static bool readStep(probe::Regions& r, uintptr_t addr, size_t n, FakeMemory& m) {
    return probe::regionHolds(r, addr, n) || probe::regionCover(r, addr, n, m);
}

// Nothing kept holds nothing. One region holds a read inside it, at its start, to its end and all of it; not a byte
// too long at either end, nor one starting a byte before it, nor one at its end (of nothing either); a read of nothing
// inside it, at its start and at its last byte. A region of nothing, or one whose end lies before its start, keeps
// nothing. regionsDrop keeps none.
static void checkRegions() {
    using namespace probe;
    Regions r;
    CHECK(regionsHeld(r) == 0 && !regionHolds(r, 0, 0) && !regionHolds(r, 0x10000, 1) && !regionHolds(r, 0x10000, 0));
    regionKeep(r, 0x10000, 0x12000);
    CHECK(regionsHeld(r) == 1);
    CHECK(regionHolds(r, 0x11000, 8) && regionHolds(r, 0x10000, 8) && regionHolds(r, 0x11FF8, 8));
    CHECK(regionHolds(r, 0x10000, 0x2000) && regionHolds(r, 0x11FFF, 1));
    CHECK(!regionHolds(r, 0x10000, 0x2001) && !regionHolds(r, 0x11FF9, 8) && !regionHolds(r, 0x11FFF, 2));
    CHECK(!regionHolds(r, 0xFFFF, 1) && !regionHolds(r, 0xFFFF, 8) && !regionHolds(r, 0xFFFF, 0));
    CHECK(!regionHolds(r, 0x12000, 1) && !regionHolds(r, 0x12000, 0));
    CHECK(regionHolds(r, 0x11000, 0) && regionHolds(r, 0x10000, 0) && regionHolds(r, 0x11FFF, 0));
    CHECK(!regionHolds(r, 0x11000, SIZE_MAX) && !regionHolds(r, 0x10000, 0x2000 + uintptr_t(SIZE_MAX / 2)));
    regionKeep(r, 0x20000, 0x20000);
    regionKeep(r, 0x23000, 0x20000);
    regionKeep(r, 0x12000, 0x12000);
    regionKeep(r, 0x13000, 0x11000);
    CHECK(regionsHeld(r) == 1 && !regionHolds(r, 0x20000, 0) && !regionHolds(r, 0x21000, 1));
    CHECK(!regionHolds(r, 0x12000, 0));
    CHECK(regionHolds(r, 0x10000, 0x2000) && !regionHolds(r, 0x10000, 0x2001));
    regionsDrop(r);
    CHECK(regionsHeld(r) == 0 && !regionHolds(r, 0x11000, 8) && !regionHolds(r, 0x11000, 0));
}

// Regions that touch, overlap, hold or are held by one kept are kept as one, which holds a read across the former
// seam; regions with a gap between them, of a byte too, stay two. A region bridging three kept ones leaves one, for
// each order in which the three were kept (each goes into its own entry, in that order). The join repeats until none
// more is taken in: three set into the array by hand, in each order, the first two touching each other (which
// regionKeep never leaves), and a region reaching only the second and the third leaves one.
static void checkRegionsJoin() {
    using namespace probe;
    struct Case { uintptr_t lo1, hi1, lo2, hi2; int held; uintptr_t readLo, readHi; };
    const Case cases[] = {
        {0x10000, 0x11000, 0x11000, 0x12000, 1, 0x10000, 0x12000},  // touching, the second after
        {0x11000, 0x12000, 0x10000, 0x11000, 1, 0x10000, 0x12000},  // touching, the second before
        {0x10000, 0x12000, 0x11000, 0x13000, 1, 0x10000, 0x13000},  // overlapping
        {0x11000, 0x13000, 0x10000, 0x12000, 1, 0x10000, 0x13000},  // overlapping, the second before
        {0x11000, 0x12000, 0x10000, 0x13000, 1, 0x10000, 0x13000},  // the second holds the first
        {0x10000, 0x13000, 0x11000, 0x12000, 1, 0x10000, 0x13000},  // the second is held
        {0x10000, 0x13000, 0x10000, 0x13000, 1, 0x10000, 0x13000},  // the same twice
        {0x10000, 0x11000, 0x12000, 0x13000, 2, 0x10000, 0x11000},  // a gap
        {0x10000, 0x11000, 0x11001, 0x12000, 2, 0x10000, 0x11000},  // a gap of a byte
    };
    for (const Case& c : cases) {
        Regions r;
        regionKeep(r, c.lo1, c.hi1);
        regionKeep(r, c.lo2, c.hi2);
        CHECK(regionsHeld(r) == c.held);
        CHECK(regionHolds(r, c.readLo, c.readHi - c.readLo) && !regionHolds(r, c.readLo, c.readHi - c.readLo + 1));
        CHECK(!regionHolds(r, c.readLo - 1, 1));
        if (c.held == 1) CHECK(regionHolds(r, 0x10FF8, 16) && regionHolds(r, 0x11000 - 1, 2));
        if (c.held == 2) CHECK(!regionHolds(r, 0x10FF8, 16) && regionHolds(r, c.lo2, c.hi2 - c.lo2));
    }
    const uintptr_t three[3][2] = {{0x10000, 0x11000}, {0x12000, 0x13000}, {0x14000, 0x15000}};
    int order[3] = {0, 1, 2};
    int orders = 0;
    do {
        Regions r;
        regionKeep(r, 0x40000, 0x41000);  // one more, apart from them
        for (int k : order) regionKeep(r, three[k][0], three[k][1]);
        CHECK(regionsHeld(r) == 4);
        regionKeep(r, 0x10800, 0x14800);
        CHECK(regionsHeld(r) == 2 && regionHolds(r, 0x10000, 0x5000) && !regionHolds(r, 0x10000, 0x5001));
        CHECK(regionHolds(r, 0x40000, 0x1000));
        ++orders;
    } while (std::next_permutation(order, order + 3));
    const uintptr_t chain[3][2] = {{0x10000, 0x11000}, {0x11000, 0x12000}, {0x13000, 0x14000}};
    do {
        Regions r;
        for (int k = 0; k < 3; ++k) r.at[k] = Region{chain[order[k]][0], chain[order[k]][1], uint64_t(k + 1)};
        r.clock = 3;
        regionKeep(r, 0x11800, 0x13000);
        CHECK(regionsHeld(r) == 1 && regionHolds(r, 0x10000, 0x4000) && !regionHolds(r, 0x10000, 0x4001));
        ++orders;
    } while (std::next_permutation(order, order + 3));
    CHECK(orders == 12);
}

// kRegionsKept regions apart from each other, the first read again, then two more kept: the second and the third, used
// longest ago, are gone; the first, the two new ones and all the others are held, and kRegionsKept are kept. With the
// array full, a region of nothing, or one whose end lies before its start, keeps nothing and throws out nothing. A
// region just kept is the newest: kRegionsKept + 2 kept with nothing read between leave the last two held.
static void checkRegionsOldest() {
    using namespace probe;
    auto at = [](int i) { return uintptr_t(0x100000) + uintptr_t(i) * 0x10000; };
    Regions r;
    for (int i = 0; i < kRegionsKept; ++i) regionKeep(r, at(i), at(i) + 0x1000);
    CHECK(regionsHeld(r) == kRegionsKept);
    CHECK(regionHolds(r, at(0), 8));
    regionKeep(r, at(kRegionsKept), at(kRegionsKept) + 0x1000);
    regionKeep(r, at(kRegionsKept + 1), at(kRegionsKept + 1) + 0x1000);
    CHECK(regionsHeld(r) == kRegionsKept);
    CHECK(!regionHolds(r, at(1), 8) && !regionHolds(r, at(2), 8));
    CHECK(regionHolds(r, at(0), 8) && regionHolds(r, at(kRegionsKept), 0x1000));
    CHECK(regionHolds(r, at(kRegionsKept + 1), 0x1000));
    bool others = true;
    for (int i = 3; i < kRegionsKept; ++i) others = others && regionHolds(r, at(i), 0x1000);
    CHECK(others);
    regionKeep(r, at(1) + 0x8000, at(1) + 0x8000);
    regionKeep(r, at(1) + 0x9000, at(1) + 0x8000);
    CHECK(regionsHeld(r) == kRegionsKept && regionHolds(r, at(0), 8));
    Regions s;
    for (int i = 0; i < kRegionsKept + 2; ++i) regionKeep(s, at(i), at(i) + 0x1000);
    CHECK(regionsHeld(s) == kRegionsKept && !regionHolds(s, at(0), 8) && !regionHolds(s, at(1), 8));
    CHECK(regionHolds(s, at(kRegionsKept), 0x1000) && regionHolds(s, at(kRegionsKept + 1), 0x1000));
}

// regionCover over the fake address space. A read inside one run asks once and is held after. A read across two
// readable runs asks twice, passes, and asks nothing the next time. Across a readable and an unreadable run it fails,
// and the readable part alone is held after. A read that needs kRegionWalkMost regions passes, and one that needs one
// more fails. An answer that does not hold the address asked fails and keeps nothing; one starting below it is fine. A
// read of nothing asks for the region at its address. Reads in the last page below the top of the address space whose
// end would wrap fail, and ask kRegionWalkMost times at most.
static void checkRegionCover() {
    using namespace probe;
    FakeMemory m;
    m.runs = {{0x10000, 0x20000, true}, {0x20000, 0x30000, true}, {0x30000, 0x40000, false}};
    for (int k = 0; k <= kRegionWalkMost + 1; ++k)
        m.runs.push_back({0x100000 + uintptr_t(k) * 0x1000, 0x101000 + uintptr_t(k) * 0x1000, true});
    {
        Regions r;
        CHECK(readStep(r, 0x15008, 8, m) && m.asks == 1 && regionHolds(r, 0x15008, 8));
        CHECK(readStep(r, 0x1F000, 0x1000, m) && m.asks == 1 && regionsHeld(r) == 1);
    }
    {
        Regions r;
        m.asks = 0;
        CHECK(readStep(r, 0x1FFF8, 16, m) && m.asks == 2 && regionsHeld(r) == 1);
        CHECK(readStep(r, 0x1FFF8, 16, m) && readStep(r, 0x1F000, 0x11000, m) && m.asks == 2);
        // Its last byte cannot be read.
        CHECK(!readStep(r, 0x1F000, 0x11001, m) && m.asks > 2 && m.asks <= 2 + kRegionWalkMost);
    }
    {
        Regions r;
        m.asks = 0;
        CHECK(!readStep(r, 0x2FFF8, 16, m) && m.asks == 2);
        CHECK(regionsHeld(r) == 1 && regionHolds(r, 0x2FFF8, 8) && !regionHolds(r, 0x2FFF8, 9));
        CHECK(!regionHolds(r, 0x30000, 1) && !regionHolds(r, 0x30000, 0));
        CHECK(!readStep(r, 0x30000, 0, m) && !readStep(r, 0x35000, 4, m) && regionsHeld(r) == 1);
    }
    {
        // From the last 8 bytes of the first run of the walk into the first 8 bytes of the kRegionWalkMost-th; then
        // into the next, which fails again the next time: the walk starts at the read's address each time.
        const uintptr_t from = 0x100FF8, most = 0x100000 + uintptr_t(kRegionWalkMost - 1) * 0x1000 + 8;
        const uintptr_t walked = 0x100000 + uintptr_t(kRegionWalkMost) * 0x1000;  // the end of the runs asked for
        Regions r;
        m.asks = 0;
        CHECK(readStep(r, from, most - from, m) && m.asks == kRegionWalkMost && regionsHeld(r) == 1);
        Regions s;
        m.asks = 0;
        CHECK(!readStep(s, from, most + 0x1000 - from, m) && m.asks == kRegionWalkMost);
        CHECK(regionsHeld(s) == 1 && regionHolds(s, 0x100000, walked - 0x100000));
        CHECK(!regionHolds(s, 0x100000, walked - 0x100000 + 1) && !regionHolds(s, 0x100000 - 1, 1));
        CHECK(!readStep(s, from, most + 0x1000 - from, m) && readStep(s, from, most - from, m));
    }
    {
        Regions r;
        int asks = 0;
        auto after = [&](uintptr_t at, uintptr_t* lo, uintptr_t* hi) {
            ++asks;
            *lo = at + 0x1000;
            *hi = at + 0x2000;
            return true;
        };
        auto before = [&](uintptr_t at, uintptr_t* lo, uintptr_t* hi) {
            ++asks;
            *lo = at - 0x1000;
            *hi = at;
            return true;
        };
        auto nothing = [&](uintptr_t at, uintptr_t* lo, uintptr_t* hi) {
            ++asks;
            *lo = *hi = at;
            return true;
        };
        CHECK(!regionCover(r, 0x50000, 8, after) && asks == 1 && regionsHeld(r) == 0);
        CHECK(!regionCover(r, 0x50000, 8, before) && asks == 2 && regionsHeld(r) == 0);
        CHECK(!regionCover(r, 0x50000, 8, nothing) && asks == 3 && regionsHeld(r) == 0);
        auto below = [&](uintptr_t at, uintptr_t* lo, uintptr_t* hi) {
            ++asks;
            *lo = (at & ~uintptr_t(0xFFF)) - 0x5000;
            *hi = (at & ~uintptr_t(0xFFF)) + 0x1000;
            return true;
        };
        asks = 0;
        CHECK(regionCover(r, 0x50FF8, 8, below) && asks == 1 && regionHolds(r, 0x4B000, 0x6000) && regionsHeld(r) == 1);
    }
    {
        Regions r;
        m.asks = 0;
        CHECK(regionCover(r, 0x15000, 0, m) && m.asks == 1 && regionHolds(r, 0x15000, 0));
        CHECK(!regionCover(r, 0x35000, 0, m) && m.asks == 2 && regionsHeld(r) == 1);
    }
    {
        // The last page below the top, readable to the last byte but one (a run cannot end above the top).
        const uintptr_t top = UINTPTR_MAX, page = top & ~uintptr_t(0xFFF);
        FakeMemory high;
        high.runs = {{page - 0x1000, page, true}, {page, top, true}};
        auto all = [&](uintptr_t, uintptr_t* lo, uintptr_t* hi) {
            ++high.asks;
            *lo = 0;
            *hi = top;
            return true;
        };
        for (uintptr_t addr : {page, page + 0x800, top - 8, top - 1, top}) {
            for (size_t n : {size_t(top - addr) + 1, size_t(0x1000), size_t(SIZE_MAX)}) {
                if (addr + n >= addr) continue;  // only reads whose end wraps
                Regions r;
                high.asks = 0;
                CHECK(!readStep(r, addr, n, high) && high.asks >= 1 && high.asks <= kRegionWalkMost);
                high.asks = 0;
                CHECK(!regionCover(r, addr, n, all) && high.asks >= 1 && high.asks <= kRegionWalkMost);
            }
        }
        Regions r;
        high.asks = 0;
        CHECK(readStep(r, page - 8, 16, high) && high.asks == 2 && regionHolds(r, page - 0x1000, top - page + 0x1000));
    }
}

// The tick's pattern: 12 reads over 5 regions, back and forth between them, a tick after a tick, 1,000 of them, with
// readStep: all the asks are the first tick's, 5 at most. After regionsDrop the next tick asks again and the one
// after it does not. Then kRegionsKept + 4 regions far apart read in turn: every tick asks again, and every read passes
// (the limit of what is kept).
static void checkRegionsSteady() {
    using namespace probe;
    FakeMemory m;
    // The game image's code and its data, the GPS manager, the route slots, a colour table, the icons' parts, with
    // memory that cannot be read between them. The first read in each region is its lowest, as a later read below it
    // would ask for the pages from there once more.
    m.runs = {{0x140000000, 0x147000000, true},     {0x147000000, 0x14A000000, true},
              {0x14A000000, 0x14B000000, false},    {0x20000000000, 0x20000400000, true},
              {0x20000400000, 0x20000401000, false}, {0x30000000000, 0x30000010000, true},
              {0x40000000000, 0x40000002000, true}, {0x50000000000, 0x50000100000, true}};
    const std::pair<uintptr_t, size_t> reads[12] = {
        {0x147457D40, 8},   {0x30000000030, 8},       {0x147BC7E88, 8},    {0x20000000010, 4},
        {0x200000000A0, 0x2000}, {0x14914B7E0, 0x150}, {0x50000000010, 16}, {0x30000000038, 8},
        {0x2000002FBA0, 4}, {0x40000000028, 8},       {0x14914B3D0, 4},    {0x500000001E0, 12},
    };
    Regions r;
    int first = 0;
    bool fine = true;
    for (int tick = 0; tick < 1000; ++tick) {
        for (const auto& read : reads) fine = fine && readStep(r, read.first, read.second, m);
        if (tick == 0) first = m.asks;
    }
    CHECK(fine && first > 0 && first <= 5 && m.asks == first);
    regionsDrop(r);
    const int before = m.asks;
    for (const auto& read : reads) readStep(r, read.first, read.second, m);
    const int again = m.asks;
    for (const auto& read : reads) readStep(r, read.first, read.second, m);
    CHECK(again > before && m.asks == again);

    FakeMemory far;
    const int many = kRegionsKept + 4;
    for (int k = 0; k < many; ++k)
        far.runs.push_back({0x10000000 + uintptr_t(k) * 0x1000000, 0x10010000 + uintptr_t(k) * 0x1000000, true});
    Regions s;
    bool asked = true, passed = true;
    for (int tick = 0; tick < 100; ++tick) {
        const int was = far.asks;
        for (int k = 0; k < many; ++k) passed = passed && readStep(s, far.runs[size_t(k)].lo + 0x800, 64, far);
        asked = asked && far.asks > was;
    }
    CHECK(asked && passed && regionsHeld(s) == kRegionsKept);
}

// Random maps of 40 runs of 1 to 16 pages each, one run in three not readable on half of them and one in twelve on the
// others, and 2,000 random reads on each (of nothing, of a few bytes, of up to 8 pages and of up to 64 pages), the kept
// regions carried over from read to read: readStep never passes a read with a byte that is not readable, and when it
// fails a read whose bytes are all readable, that read spans more than kRegionWalkMost runs. A read of nothing counts
// as its first byte, as regionCover asks for the region at its address. Every region kept holds readable bytes only.
// Each outcome comes often.
static void checkRegionsRandom() {
    using namespace probe;
    Random rnd{0x5EED0097};
    int passed = 0, failed = 0, tooLong = 0;
    for (int map = 0; map < 60; ++map) {
        FakeMemory m;
        uintptr_t at = 0x7FF000000000 + uintptr_t(rnd.below(1 << 20)) * 0x1000;
        for (int k = 0; k < 40; ++k) {
            const uintptr_t size = uintptr_t(1 + rnd.below(16)) * 0x1000;
            m.runs.push_back({at, at + size, rnd.below(map % 2 ? 3 : 12) != 0});
            at += size;
        }
        const uintptr_t lo = m.runs.front().lo, hi = m.runs.back().hi;
        // The runs [a, a + n) touches, a read of nothing its first byte's, and whether every one is readable; an
        // address in no run is not readable.
        auto look = [&](uintptr_t a, size_t n, int* spans) {
            const uintptr_t end = a + std::max(n, size_t(1));
            bool readable = a >= lo && end <= hi;
            *spans = 0;
            for (const FakeRun& run : m.runs)
                if (run.lo < end && a < run.hi) {
                    ++*spans;
                    readable = readable && run.readable;
                }
            return readable;
        };
        Regions r;
        bool fine = true;
        for (int k = 0; k < 2000; ++k) {
            const uintptr_t a = lo - 0x2000 + uintptr_t(rnd.below(int(hi - lo + 0x4000)));
            const int kind = rnd.below(4);
            const size_t n = kind == 0 ? 0
                             : kind == 1 ? size_t(1 + rnd.below(64))
                                         : size_t(rnd.below(kind == 2 ? 0x8000 : 0x40000));
            int spans = 0;
            const bool readable = look(a, n, &spans);
            const bool step = readStep(r, a, n, m);
            fine = fine && (!step || readable) && (step || !readable || spans > kRegionWalkMost);
            if (step) ++passed;
            else if (readable) ++tooLong;
            else ++failed;
            for (const Region& e : r.at)
                if (e.lo < e.hi) {
                    int over = 0;
                    fine = fine && look(e.lo, e.hi - e.lo, &over);
                }
        }
        CHECK(fine);
    }
    CHECK(passed > 40000 && failed > 20000 && tooLong > 50);
}

// The wave's clock (waveStep), the car driving `speed` with arrows `spacing` apart, for 10 s. Steady: the clock is time,
// however the car moves. Matching the car's speed: it also runs on by a step for each spacing covered.
static void checkWaveClock(double speed, double spacing) {
    using namespace probe;
    for (bool matching : {false, true}) {
        Wave w;
        for (int tick = 0; tick <= 600; ++tick) {
            const double t = tick / 60.0;
            waveStep(w, matching, {float(speed * t), 0.f, 0.f}, 100.0 + t, spacing);
            if (tick == 0) CHECK(w.clock == 0);  // the first step only starts the clock
        }
        const double pace = matching ? 1.0 + speed * kPulseStep / spacing : 1.0;  // the clock's seconds a second
        CHECK(near(w.clock, 10.0 * pace, 1e-3 * pace));
    }
}

// beatHeld: the hold is eight seconds. Not held before any beat; held on a beat; held up to but not at kBeatHold after
// the last; a beat within the hold starts it anew; another choice than Follows Music ends it at once, and Follows Music
// chosen again without a beat is not held.
static void checkBeatHeld() {
    using namespace probe;
    CHECK(kBeatHold == 8.0);
    BeatHold h;
    CHECK(h.last == -1);
    CHECK(!beatHeld(h, true, false, 10.0) && h.last == -1);
    CHECK(beatHeld(h, true, true, 11.0) && h.last == 11.0);
    for (int k = 1; k < 800; ++k) CHECK(beatHeld(h, true, false, 11.0 + k * 0.01));
    CHECK(beatHeld(h, true, false, std::nextafter(11.0 + kBeatHold, 0.0)));
    CHECK(!beatHeld(h, true, false, 11.0 + kBeatHold) && !beatHeld(h, true, false, 30.0));
    CHECK(beatHeld(h, true, true, 40.0) && beatHeld(h, true, false, 45.0));
    CHECK(beatHeld(h, true, true, 46.0) && h.last == 46.0);
    CHECK(beatHeld(h, true, false, 40.0 + kBeatHold) && beatHeld(h, true, false, 46.0 + kBeatHold - 0.01));
    CHECK(!beatHeld(h, true, false, 46.0 + kBeatHold));
    CHECK(beatHeld(h, true, true, 60.0));
    CHECK(!beatHeld(h, false, false, 60.5) && h.last == -1);
    CHECK(!beatHeld(h, true, false, 61.0) && !beatHeld(h, true, false, 62.0));
    CHECK(beatHeld(h, true, true, 63.0) && !beatHeld(h, false, false, 63.0));
}

// beatRuns: a beat that comes down runs, at 20 and at 240 reads a second; one that stands is none after kBeatStands and not
// before, however it began, and runs again with the first change; the time of a pause does not count, that of reads does.
static void checkBeatRuns() {
    using namespace probe;
    CHECK(kBeatStands == 0.25 && kBeatReadMost == 0.1);
    for (double rate : {20.0, 60.0, 240.0}) {
        BeatPace p;
        double t = 5;
        Beat b{true, 0.46, 130, 1};
        for (int k = 0; k < 5 * int(rate); ++k, t += 1 / rate) {
            b.toNext -= 1 / rate;
            if (b.toNext < 0) b.toNext += 60.0 / 130, b.inBar = b.inBar % 4 + 1;
            CHECK(beatRuns(p, b, t));
        }
        const double since = t - 1 / rate;  // read last while it ran
        for (int k = 0; k < 6 * int(rate); ++k, t += 1 / rate) {
            const double stood = t - since;
            const bool runs = beatRuns(p, b, t);
            if (std::fabs(stood - kBeatStands) > 1e-6) CHECK(runs == (stood < kBeatStands));
        }
        b.toNext += 0.001;
        CHECK(beatRuns(p, b, t));
    }
    BeatPace p;
    const Beat b{true, 0.2, 100, 3};
    CHECK(beatRuns(p, b, 1.0) && beatRuns(p, b, 61.0) && p.stood == kBeatReadMost);  // a minute of pause between two reads
    CHECK(beatRuns(p, b, 61.1) && !beatRuns(p, b, 61.2));
    Beat other = b;
    other.inBar = 4;
    CHECK(beatRuns(p, other, 61.3) && p.stood == 0);
    other.bpm = 101;
    CHECK(beatRuns(p, other, 61.4) && p.stood == 0 && beatRuns(p, other, 61.0) && p.stood == 0);
}

// A road's normal: of unit length, a little off it, and pointing up; and where an arrow is gone.
static void checkRoadNormal() {
    using namespace probe;
    CHECK(roadNormal({0, 0, 1}) && roadNormal({0.6f, 0, 0.8f}) && roadNormal({0, 0, 1.04f}) && roadNormal({0, 0, 0.96f}));
    CHECK(!roadNormal({0, 0, 1.06f}) && !roadNormal({0, 0, 0.94f}) && !roadNormal({0, 0, 0}) && !roadNormal({0, 0, -1}));
    CHECK(roadNormal({0.86f, 0, 0.51f}) && !roadNormal({0.8718f, 0, 0.49f}) && !roadNormal({0, 0, NAN}));
    CHECK(near(goneAt(2.f, 2.f), 2.45, 1e-6) && kNose > kNoseDefault);
}

int main() {
    using namespace probe;

    // The chevron's pose (rise along, rise to the right) at each tilt: level; sloping along; across; both; each clamped,
    // alone and together.
    const double poses[][2] = {{0, 0},      {0.08, 0},  {-0.12, 0}, {0, 0.05},  {0, -0.1},   {0.08, 0.06}, {-0.12, -0.04},
                               {1.0, 0},    {-0.7, 0},  {0, 0.5},   {0.1, -0.3}, {-0.7, -0.9}, {1.0, 0.4}};
    for (float size : {kChevronSizeLeast, kChevronSizeDefault, kChevronSizeMost})
        for (float yaw : {0.f, 27.8f, -140.f, 90.f})
            for (float tilt : {0.f, 5.f, 30.f, float(kChevronTiltMost)})
                for (const auto& pose : poses) checkChevronPose(yaw, pose[0], pose[1], size, tilt);
    checkChevronThick();
    checkRoadNormal();
    // Tilted 30 degrees at size 2, a chevron's tip stands 0.45 m higher than its rear edge on a level road.
    {
        const ChevronPose q = chevronPose({0, 0, 0}, {0, 1, 0}, Ground{0, 0, 0}, 2.f, 30.f);
        CHECK(near(2 * kChevronHalfLong * 2.f * q.x.z, 0.45, 1e-4) && near(q.at.z, 0.03 + 0.2995, 1e-3));
    }

    // The wave's clock at each speed and spacing, its two ends, and with a step of its own.
    for (double speed : {0.0, 13.0, 30.0, 60.0})
        for (double spacing : {3.0, 5.0, 8.0, 10.0}) checkWaveClock(speed, spacing);
    checkWaveEdges();
    checkWaveStepLength();
    // The wave in time with the music: beatsAWave, beatSound, waveShare over simulated songs, clockTo and waveToBeat;
    // ticks with no beat; and the beat's hold.
    checkBeatsAWave();
    checkBeatSound();
    checkWaveShare();
    checkClockTo();
    checkMusicFallback();
    checkBeatHeld();
    checkBeatRuns();

    // The gap before a step, and the colour presets.
    checkGap();
    checkPresets();

    // The menu and its settings: the kinds of route, the rows and their values, the menu and its tabs, RouteArrows.ini,
    // the menu key, the controller's buttons, what the menu names for the input used last, the rows' and choices'
    // names, the Pulse row's default and the names of an earlier version read from RouteArrows.ini, the rows a first
    // install syncs, the notice to players who also run Kerosene,
    // and the timers with the State line's wrap.
    checkSoloRows();
    checkSoloValues();
    checkReach();
    checkSoloMenu();
    checkSoloIni();
    checkNumberOff();
    checkSoloKeys();
    checkSoloAsk();
    checkSoloPad();
    checkSoloNames();
    checkSyncStep();
    checkSyncAbout();
    checkSyncNames();
    checkSyncIni();
    checkNames();
    checkPulseDefault();
    checkOldNames();
    checkLeadRow();
    checkSyncDefault();
    checkSyncMark();
    checkSoloNotice();
    checkSoloTimers();

    // The game's memory: the regions found readable that the plugin keeps, how they join and which goes when all are
    // taken, the walk over regions for a read that no kept one holds, the tick's reads asking nothing once all are
    // kept, and random maps.
    checkRegions();
    checkRegionsJoin();
    checkRegionsOldest();
    checkRegionCover();
    checkRegionsSteady();
    checkRegionsRandom();

    if (g_fails) {
        std::printf("FAILED %d of %d checks%s\n", g_fails, g_checks, g_fails > 50 ? " (the first 50 listed)" : "");
        return 1;
    }
    std::printf("ok %d checks\n", g_checks);
    return 0;
}
