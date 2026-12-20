// Native unit test for probe_core.h and solo_core.h. Prints "ok N checks" and exits 0, or lists the first 50 failures and exits 1.
#include "probe_core.h"
#include "solo_core.h"

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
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
// 0 up to u = 0, 1 from u = 1, and between them u²(3 - 2u).
static double smoothStep(double u) {
    u = std::min(std::max(u, 0.0), 1.0);
    return u * u * (3.0 - 2.0 * u);
}

// ---- route arrows ---------------------------------------------------------------------------------------------------------
constexpr double kPi = 3.14159265358979323846;

static double dot(const probe::V3& a, const probe::V3& b) { return double(a.x) * b.x + double(a.y) * b.y + double(a.z) * b.z; }

// The arrows that can be out at one reach and spacing: those within reach, and three being passed or placed.
static int mostAt(float reach, float spacing) { return int(std::ceil(reach / spacing)) + 3; }

// The spacings the tests drive at: the Spacing row's least, its default, one more and its most.
const float kSpacings[] = {float(probe::kArrowSpacingLeast), 5.f, 8.f, float(probe::kArrowSpacingMost)};

// The nose the plugin hands stepArrows when the game gives no usable box, at the Size row's default: the default front,
// and half the chevron's length.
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

// The line's own pieces: lineAdd, project with its end cases, offRoute at the line's ends with their exemptions,
// pointAlong.
static void checkLine() {
    using namespace probe;
    const V3 o{-4323.f, -2043.5f, 18.9f};
    auto at = [&](float x, float y) { return V3{o.x + x, o.y + y, o.z}; };
    RouteLine l{};
    CHECK(lineAdd(l, o) && lineAdd(l, {o.x + 0.03f, o.y, o.z}) && lineAdd(l, {o.x + 10, o.y, o.z + 1}) && lineAdd(l, {o.x + 10, o.y + 10, o.z + 2}));
    CHECK(l.pts.size() == 3 && l.at.size() == 3 && near(lineLength(l), 20.0, 1e-3));  // the repeat 3 cm on is skipped
    RouteLine m{};
    const float readTo = kArrowReachDefault + kArrowReadBeyond;
    int n = 0;
    for (bool more = true; more; ++n) more = lineAdd(m, at(0, 20.f * float(n)), readTo);
    CHECK(n == int(readTo / 20.f) + 1 && near(lineLength(m), readTo, 1e-3));  // read until it is that long
    lineClear(m);
    for (n = 0; n < 50; ++n) CHECK(lineAdd(m, at(0, 20.f * float(n))));  // with no length to stop at, never long enough
    lineClear(m);
    CHECK(m.pts.empty() && m.at.empty() && !m.whole && lineLength(m) == 0);

    LineSpot s = project(l, at(5, 1));
    CHECK(near(s.along, 5, 2e-3) && near(s.off, 1, 2e-3) && !s.first && !s.last);
    s = project(l, at(-3, 0.5f));  // before the line: along is negative
    CHECK(s.first && !s.last && near(s.along, -3, 2e-3) && near(s.off, std::hypot(3.0, 0.5), 2e-3));
    s = project(l, at(10.5f, 13));  // beyond it
    CHECK(s.last && !s.first && near(s.along, 23, 2e-3) && near(s.off, std::hypot(0.5, 3.0), 2e-3));
    s = project(l, at(12, 5));
    CHECK(!s.first && !s.last && near(s.along, 15, 2e-3) && near(s.off, 2, 2e-3));
    // Beyond the last point, of a line that is the whole route: off once more than kArrowOffRoute from it.
    CHECK(!offRoute(project(l, at(10, 11.9f)), true, 0) && offRoute(project(l, at(10, 12.1f)), true, 0));
    // Nearest is the first point: exempt while no further from it than the car is (lead), by kArrowOffRoute or less.
    s = project(l, at(-5, -20));
    CHECK(s.first && near(s.off, std::hypot(5.0, 20.0), 2e-3));
    CHECK(!offRoute(s, true, 20) && !offRoute(s, false, s.off - 1.9) && offRoute(s, true, s.off - 2.1) && offRoute(s, false, 4));
    CHECK(!offRoute(project(l, at(-30, 0)), true, 30) && offRoute(project(l, at(-30, 0)), true, 6));
    CHECK(offRoute(project(l, at(10, 13)), true, 99) && offRoute(project(l, at(10, 13)), true, 0));  // not the first: lead is no matter
    CHECK(offRoute(project(l, at(10, 13)), true, 0) && !offRoute(project(l, at(10, 13)), false, 0));  // beyond the end, 3 m
    CHECK(!offRoute(project(l, at(10, 11.5f)), true, 0));                                             // and 1.5 m

    LinePoint p = pointAlong(l, 0);
    CHECK(same(p.pos, o) && p.dir.x == 1.f && p.dir.y == 0.f && p.dir.z == 0.f);
    p = pointAlong(l, 4);
    CHECK(near(p.pos.x, o.x + 4.0, 1e-3) && near(p.pos.y, o.y, 1e-3) && near(p.pos.z, o.z + 0.4, 1e-4));
    p = pointAlong(l, 10);  // between two segments: the one that starts there
    CHECK(near(p.pos.x, o.x + 10.0, 1e-3) && near(p.pos.y, o.y, 1e-3) && p.dir.x == 0.f && p.dir.y == 1.f);
    p = pointAlong(l, 15);
    CHECK(near(p.pos.x, o.x + 10.0, 1e-3) && near(p.pos.y, o.y + 5.0, 1e-3) && near(p.pos.z, o.z + 1.5, 1e-4));
    CHECK(same(pointAlong(l, -1).pos, o));
    p = pointAlong(l, 99);
    CHECK(near(p.pos.x, o.x + 10.0, 1e-3) && near(p.pos.y, o.y + 10.0, 1e-3) && p.dir.y == 1.f);
    for (double d = 0; d <= 20; d += 0.7) CHECK(near(project(l, pointAlong(l, d).pos).along, d, 2e-3));

    // (j) the fade: fully shown from kArrowFade (8 m) before the car's front reaches the arrow, falling with the
    // distance, gone there; the strength shown follows the distance to within one step, 5 cm apart over the whole fade.
    CHECK(kArrowFade == 8.f);
    CHECK(fadeStep(kArrowFade) == kFadeSteps && fadeStep(40.0) == kFadeSteps && fadeShare(kFadeSteps) == 1.f);
    CHECK(fadeStep(0.0) == 0 && fadeStep(-3.0) == 0 && fadeShare(0) == 0.f && fadeStep(kArrowFade / 2.0) == 8);
    constexpr int kFadeSamples = 160;
    int last = kFadeSteps;
    for (int k = kFadeSamples; k > 0; --k) {
        const double ahead = double(kArrowFade) * k / kFadeSamples;
        const int step = fadeStep(ahead);
        CHECK(step <= last && step > 0 && fadeShare(step) <= fadeShare(last));
        CHECK(fadeShare(step) >= ahead / kArrowFade - 1e-6 && fadeShare(step) <= ahead / kArrowFade + 1.0 / kFadeSteps + 1e-6);
        last = step;
    }
    CHECK(last == 1);
    // The most arrows there can be on the route: every one within the default reach at the closest spacing; no more at
    // any reach and spacing the rows allow, with the reach in effect (arrowReach): the Draw Distance row's, or as far
    // as that many arrows go where they lie too close together for it. The largest reach takes arrows 9 m apart or
    // more.
    CHECK(kArrowMost == mostAt(kArrowReachDefault, kArrowSpacingLeast) && kArrowMost == 70);
    for (int reach = kArrowReachLeast; reach <= kArrowReachMost; ++reach)
        for (int spacing = kArrowSpacingLeast; spacing <= kArrowSpacingMost; ++spacing) {
            const int now = arrowReach(reach, spacing);
            CHECK(mostAt(float(now), float(spacing)) <= kArrowMost && (now == reach || (now < reach && now == (kArrowMost - 3) * spacing)));
        }
    CHECK(arrowReach(600, 3) == 201 && arrowReach(600, 5) == 335 && arrowReach(600, 7) == 469);
    CHECK(arrowReach(600, 8) == 536 && arrowReach(600, 9) == 600 && arrowReach(600, 10) == 600);
    CHECK(arrowReach(200, 3) == 200 && arrowReach(50, 10) == 50 && kArrowReachMost == 600);
    // The size: an arrow goes as the car's front reaches its near end, half its length at that size before its middle;
    // the first arrow of a fresh line is laid beyond that for the longest car and the largest size.
    CHECK(near(goneAt(2.f, 1.f), 2.225, 1e-6) && near(goneAt(kNoseDefault, kChevronSizeDefault), 2.95, 1e-6));
    CHECK(near(goneAt(kNoseMost, kChevronSizeMost), 7.125, 1e-6) && kArrowFirst - goneAt(kNoseMost, kChevronSizeMost) >= 0.5);

    // roadNormal: finite, of unit length within kNormalSlack, pointing up kNormalUpLeast or more.
    CHECK(roadNormal({0, 0, 1}) && roadNormal({0.6f, 0, 0.8f}) && roadNormal({0, -0.5f, 0.8660254f}) && roadNormal({0, 0, 1.04f}));
    CHECK(!roadNormal({0, 0, 0}) && !roadNormal({0, 0, -1}) && !roadNormal({0.9f, 0, 0.43589f}) && !roadNormal({0, 0, 1.2f}));
    CHECK(!roadNormal({0, 0, 0.9f}) && !roadNormal({std::nanf(""), 0, 1}) && !roadNormal({0, HUGE_VALF, 1}));
    // groundFrom: a road that climbs to the north (its normal leans south) rises ahead of an arrow pointing north and
    // falls ahead of one pointing south; it falls to the right of one pointing east and rises to the right of one
    // pointing west. A normal that is no road's: level.
    const V3 north{0, 1, 0}, south{0, -1, 0}, east{1, 0, 0}, west{-1, 0, 0}, climbs{0, -0.6f, 0.8f};
    auto slopes = [](Ground g, double along, double across) { return g.z == 7.f && near(g.along, along, 1e-6) && near(g.across, across, 1e-6); };
    CHECK(slopes(groundFrom(7, climbs, north), 0.75, 0) && slopes(groundFrom(7, climbs, south), -0.75, 0));
    CHECK(slopes(groundFrom(7, climbs, east), 0, -0.75) && slopes(groundFrom(7, climbs, west), 0, 0.75));
    CHECK(slopes(groundFrom(7, {0, 0, 1}, east), 0, 0) && slopes(groundFrom(7, {0, 0, 0}, north), 0, 0));
    CHECK(slopes(groundFrom(7, {0.9f, 0, 0.43589f}, east), 0, 0) && slopes(groundFrom(7, {std::nanf(""), 0, 1}, east), 0, 0));
    // A chevron laid flat on the ground made from a normal has that normal as its y, whichever way it points (while the
    // road is no steeper than a chevron follows).
    for (float yaw : {0.f, 27.8f, -140.f, 90.f})
        for (const V3& n : {V3{0, 0, 1}, V3{0.08f, -0.12f, 0.98955f}, V3{-0.15f, 0.05f, 0.98742f}}) {
            const double a = double(yaw) * double(kDegToRad);
            const V3 dir{float(-std::sin(a)), float(std::cos(a)), 0.f};
            const ChevronPose q = chevronPose(o, dir, groundFrom(o.z, n, dir), kChevronSizeDefault, 0.f);
            CHECK(dist(q.y, n) < 1e-4);
        }
    // groundLifted: level, kNoGroundLift over the route. groundToward: from the one to the other, the other itself from 1 on.
    const Ground lifted = groundLifted(7.f), from{1.f, 0.1f, -0.2f}, to{3.f, -0.3f, 0.2f};
    CHECK(lifted.z == 7.f + kNoGroundLift && lifted.along == 0 && lifted.across == 0);
    auto is = [](Ground g, Ground want) { return g.z == want.z && g.along == want.along && g.across == want.across; };
    CHECK(is(groundToward(from, to, 0), from) && is(groundToward(from, to, 1), to) && is(groundToward(from, to, 1.5), to));
    const Ground part = groundToward(from, to, 0.25);
    CHECK(near(part.z, 1.5, 1e-6) && near(part.along, 0.0, 1e-6) && near(part.across, -0.1, 1e-6));
}

// The props object the tests hand to stepArrows: a handle is a number. A new one comes at once or, with spawnEvery set,
// no sooner than that many steps after the last, as when the game has no chevron to spare for a while. A prop in stuck
// (every one, with allStuck) cannot be moved, as when its slot is no longer ours or the slots cannot be written. With
// aimBudget 0 or more, that many aims a step are granted at most and the rest refused, as the plugin's kAimMax does.
// now counts the steps. Every move must come after the prop's first aim since it was laid, with a share in (0, 1]; a
// slide begins with an aim, or without one with its first move (a closely held arrow's, whose place lies within
// kAimAgain of where it was last aimed), and ends with the move of share 1, within kAimAgain of where the prop was last
// aimed; `done` follows the share of the way each prop's slide has closed: v += share * (1 - v).
struct SimProps {
    std::vector<char> used;
    std::vector<probe::V3> laid;  // where each prop's arrow lies: where it was placed, or moved since
    std::vector<int> hid, placed, refused;  // this step's; refused: moves asked of a stuck prop
    std::vector<std::pair<int, int>> faded;
    std::vector<std::pair<int, probe::LinePoint>> moved;
    std::vector<std::pair<int, probe::LinePoint>> aims;  // this step's granted aims
    std::vector<int> aimsRefused;                        // ...and the props whose aim was refused
    std::vector<char> inSlide;   // per prop: in a slide, and the move of share 1 has not come yet
    std::vector<double> done;    // per prop: the share of its slide's way closed
    std::vector<int> firstMove;  // per prop: the step of its first move since it was laid (-1: none yet)
    std::vector<char> aimedOnce;           // per prop: aimed since it was laid,
    std::vector<probe::LinePoint> lastAim;  // ...and where it was last aimed
    std::set<int> stuck;
    bool allStuck = false;
    int spawnEvery = 0, now = 0, lastSpawn = -1000000, aimBudget = -1, aimsLeft = 0;
    bool inUse(int p) const { return p >= 0 && size_t(p) < used.size() && used[size_t(p)]; }
    void hide(int p) {
        CHECK(inUse(p));
        if (inUse(p)) used[size_t(p)] = 0;
        hid.push_back(p);
    }
    void fade(int p, int step) {
        CHECK(inUse(p) && step >= 0 && step <= probe::kFadeSteps);
        faded.push_back({p, step});
    }
    bool aim(int p, const probe::LinePoint& at) {
        CHECK(inUse(p));
        if (aimBudget >= 0 && aimsLeft <= 0) {
            aimsRefused.push_back(p);
            return false;
        }
        --aimsLeft;
        aims.push_back({p, at});
        if (inUse(p)) {
            aimedOnce[size_t(p)] = 1;
            lastAim[size_t(p)] = at;
        }
        if (inUse(p) && !inSlide[size_t(p)]) {
            inSlide[size_t(p)] = 1;
            done[size_t(p)] = 0;
        }
        return true;
    }
    bool move(int p, const probe::LinePoint& at, double share) {
        CHECK(inUse(p) && aimedOnce[size_t(p)]);  // never before its first aim
        CHECK(share > 0 && share <= 1);
        if (inUse(p) && !inSlide[size_t(p)]) {  // a slide begun without an aim
            inSlide[size_t(p)] = 1;
            done[size_t(p)] = 0;
        }
        if (inUse(p) && share == 1) CHECK(probe::flatDist(at.pos, lastAim[size_t(p)].pos) <= probe::kAimAgain + 1e-4);
        CHECK(near(std::hypot(double(at.dir.x), double(at.dir.y)), 1.0, 1e-4));  // chevronPose takes a flat unit direction
        if (allStuck || stuck.count(p)) {
            refused.push_back(p);
            return false;
        }
        if (inUse(p)) {
            const size_t i = size_t(p);
            laid[i] = at.pos;
            const double v = share == 1 ? 1.0 : done[i] + share * (1 - done[i]);
            CHECK(v >= done[i]);  // never backwards
            done[i] = v;
            if (share == 1) inSlide[i] = 0;
            if (firstMove[i] < 0) firstMove[i] = now;
        }
        moved.push_back({p, at});
        return true;
    }
    bool place(const probe::LinePoint& at, int* out) {
        size_t p = 0;
        while (p < used.size() && used[p]) ++p;
        if (p == used.size()) {
            if (now - lastSpawn < spawnEvery) return false;
            lastSpawn = now;
            used.push_back(0);
            laid.push_back({});
            inSlide.push_back(0);
            done.push_back(0);
            firstMove.push_back(-1);
            aimedOnce.push_back(0);
            lastAim.push_back({});
        }
        used[p] = 1;
        laid[p] = at.pos;
        inSlide[p] = 0;
        done[p] = 0;
        firstMove[p] = -1;
        aimedOnce[p] = 0;
        placed.push_back(int(p));
        *out = int(p);
        return true;
    }
    void nextStep() {
        ++now;
        hid.clear();
        placed.clear();
        refused.clear();
        faded.clear();
        moved.clear();
        aims.clear();
        aimsRefused.clear();
        aimsLeft = aimBudget;
    }
    // The calls that change a chevron (an aim only looks at the ground).
    size_t calls() const { return hid.size() + placed.size() + refused.size() + faded.size() + moved.size(); }
    bool wasHidden(int p) const { return std::find(hid.begin(), hid.end(), p) != hid.end(); }
    bool wasFaded(int p) const {
        return std::any_of(faded.begin(), faded.end(), [&](const std::pair<int, int>& f) { return f.first == p; });
    }
    bool wasMoved(int p) const {
        return std::any_of(moved.begin(), moved.end(), [&](const std::pair<int, probe::LinePoint>& m) { return m.first == p; });
    }
};

constexpr double kTick = 1.0 / 60.0;  // seconds from one step of the tests to the next: a frame at 60 fps

// What a chevron shows at the time t, `rule` being the step its own rule gives it: no more than its fade in allows
// (inStep), from the tick it is laid in.
static int fadedIn(int rule, const probe::PlacedArrow& a, double t) {
    return std::min(rule, probe::inStep(t - a.laid));
}

// The state of every arrow's slide after a step (holdArrows, slideArrow), checked after every step of the rigs: one the
// domino reached but whose aim was refused waits, off since some time, and does not slide; one that slides is not off;
// one that does not slide has no speed.
static void checkSlideState(const probe::ArrowRun& run) {
    for (const probe::PlacedArrow& a : run.arrows)
        CHECK(!(a.reached && a.sliding) && !(a.reached && a.offSince < 0) && !(a.sliding && a.offSince >= 0) &&
              (a.sliding || a.speed == 0));
}

// Why arrows were given up, as stepArrows' tick says it (the log prints it from there), checked after every step of the
// rigs: the far tail's arrows and those given up alone, by why, are every arrow given up, and a far tail has its why;
// but with no route, where every arrow goes once that has lasted kRouteSettle (lineGone), no why is said.
static void checkGivenUp(const probe::ArrowTick& r) {
    const probe::GivenUp& g = r.given;
    if (r.noRoute)
        CHECK(g.reason == probe::Far::None && g.tail == 0 && g.landed == 0 && g.unmoved == 0);
    else
        CHECK(g.tail + g.landed + g.unmoved == r.gaveUp && (g.tail == 0 || g.reason != probe::Far::None));
}

// One step of the plugin's tick, kTick after the one before, at the Draw Distance row's default reach and with the
// Lane Changes row's default domino and no arrow held closely unless they are given.
static probe::ArrowTick step(probe::ArrowRun& run, const probe::RouteLine& line, probe::V3 car, float spacing, double nose,
                             SimProps& props, float reach = probe::kArrowReachDefault,
                             const probe::SlideRule& rule = probe::kSlideDomino, double tight = 0.0) {
    props.nextStep();
    const probe::ArrowTick r =
        probe::stepArrows(run, line, rule, tight, car, spacing, reach, nose, false, props.now * kTick, props);
    checkSlideState(run);
    checkGivenUp(r);
    return r;
}

// The same with every arrow starting its slide at once (kSlideAtOnce, 0.7.1's way and the hints'): for the checks of a
// slide's own law, which say when every arrow moves.
static probe::ArrowTick stepAtOnce(probe::ArrowRun& run, const probe::RouteLine& line, probe::V3 car, float spacing,
                                   double nose, SimProps& props) {
    return step(run, line, car, spacing, nose, props, probe::kArrowReachDefault, probe::kSlideAtOnce);
}

// The line as the plugin reads it for that reach: from the first point the game has kept, until it is kArrowReadBeyond
// longer than the reach or the route ends.
static void readLine(const std::vector<probe::V3>& pts, size_t first, probe::RouteLine& line, float reach = probe::kArrowReachDefault) {
    probe::lineClear(line);
    size_t used = first;
    for (bool more = true; more && used < pts.size();) more = probe::lineAdd(line, pts[used++], reach + probe::kArrowReadBeyond);
    line.whole = used == pts.size();
}

static const probe::PlacedArrow* byProp(const std::vector<probe::PlacedArrow>& v, int prop) {
    for (const probe::PlacedArrow& a : v)
        if (a.prop == prop) return &a;
    return nullptr;
}

// Every handle in use is held by exactly one arrow of the two lists, and each arrow lies where its prop does.
static void checkHandles(const probe::ArrowRun& run, const SimProps& props) {
    std::set<int> seen;
    for (const std::vector<probe::PlacedArrow>* list : {&run.arrows, &run.leaving})
        for (const probe::PlacedArrow& a : *list)
            CHECK(seen.insert(a.prop).second && props.inUse(a.prop) && same(a.pos, props.laid[size_t(a.prop)]));
    CHECK(seen.size() == size_t(std::count(props.used.begin(), props.used.end(), 1)));
}

// The arrows that were leaving before a step at the time t, after it: each still leaves, showing the step it showed or
// one less, sent only when it changed; or it went in this step, from step 1, its fade's time (kCrossFade, unless the
// test gives another) after it was given up (a step later at most, for the clock's rounding). Returns how many went.
static int checkLeaving(const std::vector<probe::PlacedArrow>& before, const probe::ArrowRun& run, const SimProps& props, double t,
                        double fadeFor = probe::kCrossFade) {
    int gone = 0;
    for (const probe::PlacedArrow& b : before) {
        const probe::PlacedArrow* a = byProp(run.leaving, b.prop);
        const bool hid = props.wasHidden(b.prop);
        CHECK(hid != (a != nullptr) && b.fadeFor == fadeFor);
        if (hid) {
            ++gone;
            CHECK(b.step == 1 && t - b.left > fadeFor - 1e-9 && t - b.left < fadeFor + kTick + 1e-9);
            continue;
        }
        if (!a) continue;
        CHECK(a->left == b.left && a->fadeFor == b.fadeFor && a->step > 0 && a->step <= b.step && a->step >= b.step - 1);
        CHECK(props.wasFaded(b.prop) == (a->step != b.step));
    }
    return gone;
}

// (i) No route, the car standing, none of its arrows leaving: for kRouteSettle nothing at all happens, as when the game
// recalculates the route for a moment; then every arrow is given up at once and fades out (checkLeaving). Nothing is
// placed or moved, and all are gone kRouteSettle + kCrossFade after the route went (each wait a step later at most).
static void checkNoRoute(probe::ArrowRun& run, probe::V3 car, float spacing, double nose, SimProps& props) {
    using namespace probe;
    const size_t had = run.arrows.size();
    CHECK(run.leaving.empty() && run.farSince < 0);
    const double from = (props.now + 1) * kTick;  // the first step with no route
    bool given = false;
    int gone = 0;
    for (int k = 0; k < 60; ++k) {
        const std::vector<PlacedArrow> leaving = run.leaving;
        const ArrowTick r = step(run, RouteLine{}, car, spacing, nose, props);
        const double t = props.now * kTick;
        gone += checkLeaving(leaving, run, props, t);
        checkHandles(run, props);
        CHECK(r.noRoute && r.placed == 0 && props.moved.empty() && r.sliding == 0 && r.hidden == int(props.hid.size()));
        if (t - from < kRouteSettle) {
            CHECK(props.calls() == 0 && r.gaveUp == 0 && run.arrows.size() == had);
            continue;
        }
        CHECK(r.gaveUp == (given ? 0 : int(had)) && run.arrows.empty());
        given = true;
        if (t - from >= kRouteSettle + kCrossFade + 2 * kTick + 1e-9) CHECK(run.leaving.empty());
    }
    CHECK(given && gone == int(had) && run.leaving.empty());
}

// The test road: 150 m straight north, a 25 m bend to the left, 80 m straight, a 12 m hairpin to the right, 200 m
// straight, rising 3 cm a metre. heading: the direction's angle from +x, counter-clockwise.
struct Piece { double len, curve; };
const Piece kRoad[] = {{150, 0}, {25 * kPi / 2, 1.0 / 25}, {80, 0}, {12 * kPi, -1.0 / 12}, {200, 0}};

static probe::V3 roadAt(double s, double* heading) {
    double x = -4323.0, y = -2043.5, h = kPi / 2, at = 0;
    for (const Piece& p : kRoad) {
        const double u = std::min(std::max(s - at, 0.0), p.len);
        if (p.curve == 0) {
            x += u * std::cos(h);
            y += u * std::sin(h);
        } else {
            x += (std::sin(h + p.curve * u) - std::sin(h)) / p.curve;
            y += (std::cos(h) - std::cos(h + p.curve * u)) / p.curve;
        }
        h += p.curve * u;
        at += p.len;
    }
    *heading = h;
    return {float(x), float(y), float(18.9 + 0.03 * s)};
}

// The car at s, 3 m to the right of the route: outside the bend, inside the hairpin.
static probe::V3 carAt(double s) {
    double h = 0;
    const probe::V3 r = roadAt(s, &h);
    return {float(r.x + 3.0 * std::sin(h)), float(r.y - 3.0 * std::cos(h)), r.z + 0.7f};
}

// The route's points: uneven, closer in the bends, every piece's end included.
static std::vector<probe::V3> roadPoints() {
    const double straight[5] = {7, 15, 11, 9, 13}, bend[3] = {5, 4, 6};
    std::vector<probe::V3> v;
    double h = 0, at = 0;
    int k = 0;
    v.push_back(roadAt(0, &h));
    for (const Piece& p : kRoad) {
        for (double s = 0;;) {
            s += p.curve == 0 ? straight[k % 5] : bend[k % 3];
            ++k;
            if (s >= p.len - 1) break;
            v.push_back(roadAt(at + s, &h));
        }
        at += p.len;
        v.push_back(roadAt(at, &h));
    }
    return v;
}

// (a) to (g), and (i) at the road's end: a drive along the test road 0.5 m a step, to 1 m short of its end less the nose,
// so that the last arrows are still out there. Every third step the game's trimming is played: the first point kept is
// now the last one at least 1 m behind the car, now the first one 2 m or more ahead of it. The car stands still for 20
// steps on the straight after the bend and at the hairpin's apex. (e) and the fade's range hold for the arrows the car is
// coming up to: those less than nose + kArrowFade + spacing along the route ahead of it. Arrows round the hairpin
// further on (22 m or more along the route with the car at its entry, 130 m or more with the car on the first straight
// or in the bend) can have their planes crossed by the car and fade, even to nothing and back; the front-only rule keeps
// them, and they go when the car comes up to them. The route never moves, so no arrow ever moves or is given up, nor is
// one laid beside the line (r.beside). The line is read as the plugin reads it for the reach, and no arrow is ever laid
// beyond the reach.
static void checkDrive(float spacing, int spawnEvery, double nose, float reach) {
    using namespace probe;
    const std::vector<V3> pts = roadPoints();
    RouteLine full{}, line{};
    for (const V3& p : pts) lineAdd(full, p);
    double total = 0;
    for (const Piece& p : kRoad) total += p.len;
    ArrowRun run;
    std::vector<PlacedArrow>& arrows = run.arrows;
    SimProps props;
    props.spawnEvery = spawnEvery;
    size_t first = 0;
    V3 car{}, prev{};  // the car this step, and one step ago
    bool filled = false, atEnd = false;
    int passed = 0, placed = 0, standing = 0, comingFades = 0;
    for (int k = 0; 10.0 + 0.5 * k + nose < total - 1.0; ++k) {
        const double s = 10.0 + 0.5 * k;
        prev = car;
        car = carAt(s);
        if (k % 3 == 2) {
            const double me = project(full, car).along;
            const bool ahead = (k / 3) % 2 == 1;
            while (first + 2 < pts.size() && (ahead ? full.at[first] < me + 2.0 : full.at[first + 1] <= me - 1.0)) ++first;
        }
        readLine(pts, first, line, reach);
        const int still = s == 200.0 || s == 288.0 ? 20 : 0;
        for (int t = 0; t <= still; ++t) {
            const std::vector<PlacedArrow> before = arrows;
            const ArrowTick r = step(run, line, car, spacing, nose, props, reach);
            placed += r.placed;
            CHECK(r.gaveUp == 0 && r.sliding == 0 && props.moved.empty() && run.leaving.empty() && run.farSince < 0);
            CHECK(r.beside == 0 && r.besideLeft == 0);
            if (t > 0) {  // (g) standing still changes nothing but the fade in of the arrows laid last, which rises
                CHECK(props.calls() == props.faded.size() && !r.starved);
                for (const auto& f : props.faded) {
                    const PlacedArrow* b = byProp(before, f.first);
                    CHECK(b != nullptr && f.second > b->step && props.now * kTick - b->laid < kFadeIn + kTick / 2);
                }
                if (t * kTick > kFadeIn + kTick) CHECK(props.calls() == 0);
                ++standing;
                continue;
            }
            CHECK(r.distant == 0 && !r.noRoute && r.passed == int(props.hid.size()) && r.hidden == r.passed);  // (c)
            // (e) passed in the step the car's origin came within nose of its plane, not before, faded by then
            for (int p : props.hid) {
                const PlacedArrow* a = byProp(before, p);
                CHECK(a != nullptr);
                if (!a) continue;
                ++passed;
                CHECK(k >= 1 && aheadOf(*a, prev) - nose > 0 && aheadOf(*a, car) - nose <= 0);
                CHECK(a->step <= 2);
            }
            const double meFull = project(full, car).along;
            auto coming = [&](const PlacedArrow& a) { return project(full, a.pos).along - meFull < nose + kArrowFade + spacing; };
            // An arrow laid in this step is faded in it (it fades in); one the car comes up to is faded below full
            // only, but as its fade in ends. Of these, the fades of the arrows done fading in are counted.
            for (const auto& f : props.faded) {
                const PlacedArrow* a = byProp(arrows, f.first);
                CHECK(a != nullptr && a->step == f.second);
                if (!a || !coming(*a)) continue;
                const bool in = props.now * kTick - a->laid < kFadeIn + kTick / 2;  // fading in, or done in this step
                CHECK(f.second > 0 && (f.second < kFadeSteps || in));
                comingFades += !in;
            }
            std::set<int> seen;
            for (size_t j = 0; j < arrows.size(); ++j) {
                const PlacedArrow& a = arrows[j];
                CHECK(seen.insert(a.prop).second && props.inUse(a.prop) && same(a.pos, props.laid[size_t(a.prop)]));  // (a)
                if (j > 0) CHECK(near(project(full, a.pos).along - project(full, arrows[j - 1].pos).along, spacing, 0.01));  // (b)
                // (e) none still out once the car's origin has come within nose of its plane going its way
                if (coming(a)) CHECK(k < 1 || !(aheadOf(a, prev) - nose > 0 && aheadOf(a, car) - nose <= 0));
            }
            CHECK(seen.size() == size_t(std::count(props.used.begin(), props.used.end(), 1)));
            CHECK(props.used.size() <= size_t(mostAt(reach, spacing)));  // (f)
            if (arrows.empty()) continue;
            // (d) on the line the plugin had this tick
            const double me = project(line, car).along, far = project(line, arrows.back().pos).along;
            atEnd = line.whole && far > lineLength(line) - spacing && far <= lineLength(line) + 1e-3;
            filled = filled || far - me > reach - spacing || atEnd;
            // Chevrons that come slowly may be short when a place comes due: not filled for that step.
            if (filled && !r.starved) CHECK(atEnd || (far - me > reach - spacing - 1e-3 && far - me <= reach + 1e-3));
        }
    }
    CHECK(filled && atEnd && standing == 40);  // (i) at the road's end the arrows stop at it
    CHECK(passed > int((total - 40.0) / spacing) && placed == passed + int(arrows.size()));
    CHECK(comingFades > passed);  // every arrow passed was faded on its way, most of them more than once
    checkNoRoute(run, car, spacing, nose, props);  // (i) no route: every arrow goes
}

// ---- the straight road of the route-change tests ----
const probe::V3 kO{-4323.f, -2043.5f, 18.9f};  // its start

// A route straight north from kO for `metres` (400 unless given), a point every 10 m, `side` metres to the right of the
// one through kO.
static std::vector<probe::V3> straightRoute(float side, int metres = 400) {
    std::vector<probe::V3> v;
    for (int i = 0; i <= metres / 10; ++i) v.push_back({kO.x + side, kO.y + 10.f * float(i), kO.z});
    return v;
}

// The car y metres north of kO, 3 m to the right of the route through kO.
static probe::V3 carNorth(double y) { return {kO.x + 3.f, float(kO.y + y), kO.z + 0.7f}; }

// A route's points from the last one 5 m or more behind the car on, as the game keeps them.
static void readBehind(const std::vector<probe::V3>& pts, double y, probe::RouteLine& line) {
    readLine(pts, size_t(std::floor((y - 5.0) / 10.0)), line);
}

// The steps that lay the arrows out to kArrowReachDefault with the car standing, and see the last of them faded in: 16
// lay them at the closest spacing, and kFadeIn is 18 more.
constexpr int kFillSteps = 40;

// The arrows laid out to kArrowReachDefault along a straight route, the car standing y metres north of kO: kFillSteps,
// time enough at the closest spacing.
static void fillStraight(probe::ArrowRun& run, const std::vector<probe::V3>& pts, double y, float spacing, double nose, SimProps& props) {
    probe::RouteLine line{};
    readBehind(pts, y, line);
    for (int k = 0; k < kFillSteps; ++k) step(run, line, carNorth(y), spacing, nose, props);
    CHECK(run.arrows.size() >= size_t((probe::kArrowReachDefault - probe::kArrowFirst) / spacing) && run.leaving.empty());
}

// (h) A turn-off ahead: the route swapped for one that is the same for 40 m ahead of the car and then turns right, the
// car driving on at 30 m/s. Nothing moves, and nothing is laid while the arrows past the junction wait; those before it
// (and any within kSlideFrom of the new route) stay as they are; the rest are given up together, once, kRouteSettle
// after the swap, and fade out; new ones are laid round the corner from the last arrow kept on, and from then on every
// arrow is on the new route. Before the swap, 60 steps: time enough to lay the arrows out to kArrowReachDefault.
static void checkTurnOff(float spacing, double nose) {
    using namespace probe;
    const std::vector<V3> a = straightRoute(0.f);
    RouteLine line{};
    ArrowRun run;
    SimProps props;
    double y = 50;
    for (int k = 0; k < 60; ++k, y += 0.5) {
        readBehind(a, y, line);
        const ArrowTick r = step(run, line, carNorth(y), spacing, nose, props);
        CHECK(r.gaveUp == 0 && r.sliding == 0 && run.farSince < 0);
    }
    CHECK(run.arrows.size() >= size_t((kArrowReachDefault - kArrowFirst) / spacing));
    const float junction = float(kO.y + y + 40);
    std::vector<V3> b;
    for (const V3& p : a)
        if (p.y < junction) b.push_back(p);
    b.push_back({kO.x, junction, kO.z});
    for (int j = 1; j <= 20; ++j) b.push_back({kO.x + 10.f * float(j), junction, kO.z});
    const double from = (props.now + 1) * kTick;  // the first step on the new route
    int given = 0, gaveUp = 0, gone = 0;
    for (int k = 0; k < 60; ++k, y += 0.5) {
        readBehind(b, y, line);
        const V3 car = carNorth(y);
        const std::vector<PlacedArrow> before = run.arrows, leaving = run.leaving;
        const ArrowTick r = step(run, line, car, spacing, nose, props);
        const int went = checkLeaving(leaving, run, props, props.now * kTick);
        gone += went;
        checkHandles(run, props);
        CHECK(props.moved.empty() && r.sliding == 0 && r.distant == 0 && r.hidden == int(props.hid.size()) && r.hidden == r.passed + went);
        for (const PlacedArrow& p : before)  // the arrows out go only when passed
            if (props.wasHidden(p.prop)) CHECK(aheadOf(p, car) - nose <= 0);
        if (props.now * kTick - from < kRouteSettle) {
            CHECK(r.gaveUp == 0 && r.placed == 0);
            continue;
        }
        if (r.gaveUp) {
            ++given;
            gaveUp = r.gaveUp;
            // Kept: those up to the first that lies further than kSlideFrom from the new route, which is the first past
            // the junction by more than that. Given up: every one after it.
            std::vector<PlacedArrow> out;
            for (const PlacedArrow& p : before)
                if (!props.wasHidden(p.prop)) out.push_back(p);
            size_t kept = 0;
            while (kept < out.size() && project(line, out[kept].pos).off <= kSlideFrom) ++kept;
            for (size_t j = 0; j < out.size(); ++j) CHECK((j < kept) == (out[j].pos.y <= junction + kSlideFrom));
            CHECK(kept > 0 && r.gaveUp == int(out.size() - kept) && run.leaving.size() == out.size() - kept && r.placed > 0);
            const double last = kept ? project(line, out[kept - 1].pos).along : 0.0;
            for (size_t j = kept; j < run.arrows.size(); ++j) {  // laid round the corner, from the last arrow kept on
                const PlacedArrow& p = run.arrows[j];
                CHECK(p.pos.x > kO.x && project(line, p.pos).off < 1e-3);
                CHECK(near(project(line, p.pos).along, last + spacing * double(j - kept + 1), 1e-3));
            }
        }
        for (const PlacedArrow& p : run.arrows) CHECK(project(line, p.pos).off < (p.pos.y > junction ? kSlideFrom + 1e-3 : 0.01));
    }
    CHECK(given == 1 && gone == gaveUp && run.leaving.empty() && run.arrows.size() >= size_t((kArrowReachDefault - kArrowFirst) / spacing));
}

// (i) A route that ends 40.5 m ahead: arrows from 8 m to its end and none past it. With no route they all go
// (checkNoRoute), and when it comes back they are laid again. Then the route ends sooner, short of some arrows.
static void checkRouteEnd(float spacing, double nose) {
    using namespace probe;
    const V3 o{-4323.f, -2043.5f, 18.9f}, car{o.x + 3.f, o.y, o.z + 0.7f};
    std::vector<V3> pts;
    for (float y : {-5.f, 2.f, 13.f, 20.f, 31.f, 40.5f}) pts.push_back({o.x, o.y + y, o.z});
    RouteLine line{};
    readLine(pts, 0, line);
    CHECK(line.whole);
    ArrowRun run;
    const std::vector<PlacedArrow>& arrows = run.arrows;
    SimProps props;
    for (int k = 0; k < 20; ++k) step(run, line, car, spacing, nose, props);
    CHECK(arrows.size() == size_t(32.5 / spacing) + 1);
    if (!arrows.empty()) {
        const double far = project(line, arrows.back().pos).along;
        CHECK(near(project(line, arrows.front().pos).along, 5.0 + kArrowFirst, 1e-3) && far <= lineLength(line) && far > lineLength(line) - spacing);
    }
    checkNoRoute(run, car, spacing, nose, props);
    ArrowTick r = step(run, line, car, spacing, nose, props);
    CHECK(!r.noRoute && r.placed == kArrowPlaceMax && near(project(line, arrows.front().pos).along, 5.0 + kArrowFirst, 1e-3));
    for (int k = 0; k < 20; ++k) step(run, line, car, spacing, nose, props);
    // A line that ends 20 m ahead (25 m along). As part of a longer route, the arrows past its end are no sign of a
    // change; as the whole route, those more than kArrowOffRoute past its end are: kRouteSettle later they are given up
    // together, and none is laid past the end.
    const size_t had = arrows.size();
    const std::vector<V3> shorter(pts.begin(), pts.begin() + 4);
    readLine(shorter, 0, line);
    line.whole = false;
    r = step(run, line, car, spacing, nose, props);
    CHECK(r.gaveUp == 0 && r.hidden == 0 && r.placed == 0 && arrows.size() == had && run.farSince < 0);
    line.whole = true;
    size_t beyond = 0;
    for (const PlacedArrow& a : arrows) beyond += project(line, a.pos).along > lineLength(line) + kArrowOffRoute;
    CHECK(beyond > 0 && beyond < had);
    const double from = (props.now + 1) * kTick;
    int given = 0;
    for (int k = 0; k < 30; ++k) {
        r = step(run, line, car, spacing, nose, props);
        CHECK(r.placed == 0 && r.sliding == 0 && props.moved.empty());
        if (props.now * kTick - from < kRouteSettle) CHECK(r.gaveUp == 0 && arrows.size() == had);
        else CHECK(r.gaveUp == (given++ ? 0 : int(beyond)) && arrows.size() == had - beyond);
    }
    CHECK(given > 0);
    for (const PlacedArrow& a : arrows) CHECK(project(line, a.pos).along <= lineLength(line));
}

// The car leaves the route: it turns off it (90 degrees, to the right) or round (180) where it stands, and the game's
// new line starts 4 m from it in its new direction. The arrows left on the old road lie before the new line's first
// point, further from it than the car is: none is passed, moved or given up for kRouteSettle, and nothing is laid; then
// all are given up together (they are not slid) and fade out, the new arrows are laid from kArrowFirst ahead of the
// car, and all are on the new line from then on. Before the turn, 60 steps: time enough to lay the arrows out to
// kArrowReachDefault at the closest spacing.
static void checkLeave(float spacing, double turnDeg, double nose) {
    using namespace probe;
    const V3 o{-4323.f, -2043.5f, 18.9f};
    std::vector<V3> a;
    for (int i = 0; i <= 40; ++i) a.push_back({o.x, o.y + 10.f * float(i), o.z});
    RouteLine line{};
    ArrowRun run;
    const std::vector<PlacedArrow>& arrows = run.arrows;
    SimProps props;
    V3 car{};
    for (int k = 0; k < 60; ++k) {  // north along the old route, 3 m right of it
        const double y = 50 + 0.5 * k;
        car = {o.x + 3.f, float(o.y + y), o.z + 0.7f};
        readLine(a, size_t(std::floor((y - 5.0) / 10.0)), line);
        const ArrowTick r = step(run, line, car, spacing, nose, props);
        CHECK(r.gaveUp == 0 && r.sliding == 0 && run.farSince < 0);
    }
    const size_t had = arrows.size();
    CHECK(had >= size_t((kArrowReachDefault - kArrowFirst) / spacing));
    const double t = turnDeg * kPi / 180.0;
    const V3 d{float(std::sin(t)), float(std::cos(t)), 0.f}, turn = car;
    std::vector<V3> b;  // every 10 m from 4 m on
    for (int i = 0; i <= 30; ++i) b.push_back({turn.x + d.x * (4.f + 10.f * float(i)), turn.y + d.y * (4.f + 10.f * float(i)), o.z});
    const double from = (props.now + 1) * kTick;  // the first step after the turn
    int given = 0, gone = 0;
    for (int k = 0; k < 60; ++k) {
        const double s = 0.5 * k;  // driven along the new direction; points 5 m or more behind the car are trimmed
        car = {float(turn.x + d.x * s), float(turn.y + d.y * s), turn.z};
        readLine(b, s < 9.0 ? 0 : size_t(std::floor((s - 9.0) / 10.0)), line);
        const std::vector<PlacedArrow> leaving = run.leaving;
        const ArrowTick r = step(run, line, car, spacing, nose, props);
        gone += checkLeaving(leaving, run, props, props.now * kTick);
        checkHandles(run, props);
        CHECK(props.moved.empty() && r.sliding == 0 && r.distant == 0);
        CHECK(arrows.size() <= size_t(mostAt(kArrowReachDefault, spacing)));
        if (props.now * kTick - from < kRouteSettle) {
            CHECK(r.gaveUp == 0 && r.placed == 0 && props.hid.empty() && arrows.size() == had);
            continue;
        }
        if (!given++) {
            CHECK(r.gaveUp == int(had) && run.leaving.size() == had && r.placed == kArrowPlaceMax);
            CHECK(!arrows.empty() && near(project(line, arrows.front().pos).along - project(line, car).along, kArrowFirst, 1e-3));
        } else {
            CHECK(r.gaveUp == 0);
        }
        for (const PlacedArrow& p : arrows) CHECK(project(line, p.pos).off < 0.01);
    }
    CHECK(given > 0 && gone == int(had) && run.leaving.empty() && arrows.size() >= size_t((kArrowReachDefault - kArrowFirst) / spacing));
}

// The Draw Distance row at its most. A route straight north from kO for 1500 m, a point every 10 m; the car driven
// along it 1 m a step from 20 m to 700 m, the game trimming the route's head as it goes, the line read and made as the
// plugin does for the reach in effect (arrowReach): 201 m with the arrows 3 m apart, 335 m at 5 m, 536 m at 8 m, the
// row's 600 m from 9 m on. The line ahead never has more than kAheadPoints points (its work 2 kSmoothHalf more), and at
// 600 m it comes within 40 of that. No arrow ever slides, is given up or is left far behind, and no place goes
// unfilled; there are never more than kArrowMost, and the list never outgrows the room the plugin gives it. No arrow
// lies beyond the reach in effect, and once the line is laid out (the arrows come kArrowPlaceMax a step) the farthest
// lies within a spacing of it. Then, the car standing, the route moves a lane (3.5 m) to the right: the domino takes
// every arrow of the long line across, the farthest starting as long after the nearest as the front takes to run from
// the one to the other at kSlideDomino.speed (within two steps); none is given up or laid, all end on the new route,
// and no domino runs on.
static void checkLongReach(float spacing, double nose) {
    using namespace probe;
    std::vector<V3> pts;
    for (int i = 0; i <= 150; ++i) pts.push_back({kO.x, kO.y + 10.f * float(i), kO.z});
    const float reach = float(arrowReach(kArrowReachMost, int(spacing)));
    CHECK(reach == (spacing >= 9.f ? float(kArrowReachMost) : float(kArrowMost - 3) * spacing));
    RouteLine raw{}, kept{}, was{}, eased{}, ahead{};
    std::vector<V3> work;
    ArrowRun run;
    run.arrows.reserve(kArrowMost);
    const size_t room = run.arrows.capacity();
    SimProps props;
    size_t most = 0, points = 0;
    int full = 0;
    for (double y = 20; y <= 700; y += 1.0) {
        const V3 car = carNorth(y);
        readLine(pts, size_t(std::floor((y - 5.0) / 10.0)), raw, reach);
        std::swap(kept, was);
        lineAhead(was, raw, car, reach, kept, eased, ahead, work);
        CHECK(ahead.pts.size() <= kAheadPoints && work.size() <= kAheadPoints + 2 * kSmoothHalf);
        points = std::max(points, ahead.pts.size());
        const ArrowTick r = step(run, ahead, car, spacing, nose, props, reach);
        CHECK(r.gaveUp == 0 && r.sliding == 0 && r.distant == 0 && !r.starved && run.leaving.empty() && run.farSince < 0);
        CHECK(run.arrows.size() <= size_t(kArrowMost) && run.arrows.capacity() == room);
        most = std::max(most, run.arrows.size());
        if (run.arrows.empty()) continue;
        const double far = double(run.arrows.back().pos.y) - car.y;  // the route runs north: metres ahead of the car
        CHECK(far <= reach + 0.01);
        if (r.placed == kArrowPlaceMax) continue;  // still being laid out
        ++full;
        CHECK(far > reach - spacing - 0.01);
    }
    CHECK(full > 600 && most + 2 >= size_t(reach / spacing) && most <= size_t(mostAt(reach, spacing)));
    if (reach == float(kArrowReachMost)) CHECK(points + 40 > kAheadPoints);
    const double y = 700;
    std::vector<V3> moved = pts;
    for (V3& p : moved) p.x += 3.5f;
    RouteLine line{};
    readLine(moved, size_t(std::floor((y - 5.0) / 10.0)), line, reach);
    const std::vector<PlacedArrow> start = run.arrows;
    ArrowTick r{};
    for (int k = 0; k < 360; ++k) {
        r = step(run, line, carNorth(y), spacing, nose, props, reach);
        CHECK(r.gaveUp == 0 && props.placed.empty() && run.arrows.size() == start.size());
    }
    CHECK(r.sliding == 0 && r.off == 0 && std::isinf(run.domino) && start.size() >= 2);
    if (start.size() < 2 || run.arrows.size() != start.size()) return;
    for (const PlacedArrow& a : run.arrows) CHECK(!a.sliding && project(line, a.pos).off < 1e-3);
    CHECK(near((props.firstMove[size_t(start.back().prop)] - props.firstMove[size_t(start.front().prop)]) * kTick,
               (double(start.back().pos.y) - start.front().pos.y) / kSlideDomino.speed, 2 * kTick));
}

// The far rule. The car beside a straight route, 10 m short of kArrowFar from it: arrows only within kArrowFar of it,
// none where the next one would be further. Moved to 10 m beyond kArrowFar: every arrow goes at once as left far
// behind, none as passed, none is given up, and none is laid.
static void checkFar(float spacing, double nose) {
    using namespace probe;
    const V3 o{-4323.f, -2043.5f, 18.9f};
    std::vector<V3> a;
    for (int i = 0; i <= 40; ++i) a.push_back({o.x, o.y + 10.f * float(i), o.z});
    RouteLine line{};
    readLine(a, 9, line);  // from y 90
    ArrowRun run;
    const std::vector<PlacedArrow>& arrows = run.arrows;
    SimProps props;
    V3 car{o.x + kArrowFar - 10.f, o.y + 100.f, o.z};
    for (int k = 0; k < 40; ++k) {
        const ArrowTick r = step(run, line, car, spacing, nose, props);
        CHECK(r.gaveUp == 0 && r.hidden == 0 && r.sliding == 0 && run.farSince < 0 && !r.starved);
    }
    CHECK(!arrows.empty());
    if (arrows.empty()) return;
    for (const PlacedArrow& p : arrows) CHECK(flatDist(p.pos, car) <= kArrowFar);
    const double next = project(line, arrows.back().pos).along + spacing;
    CHECK(flatDist(pointAlong(line, next).pos, car) > kArrowFar && next <= project(line, car).along + kArrowReachDefault);
    const size_t had = arrows.size();
    car.x = o.x + kArrowFar + 10.f;
    const ArrowTick r = step(run, line, car, spacing, nose, props);
    CHECK(r.distant == int(had) && r.passed == 0 && r.hidden == int(had) && r.gaveUp == 0 && r.placed == 0 && arrows.empty() && run.leaving.empty());
}

// The car's front. Arrows laid 5 m apart along a straight route with the car standing: none goes, not even the first,
// laid kArrowFirst ahead of the car's origin, and each shows the fade step of its distance, or less while it fades in
// (fadedIn), from the step it is laid in, where that is 1, sent at once (with a nose, the first is laid within the
// fade, and stays below full). Then the car driven on 5 cm a step, its origin 3 m to the right of the route. Every
// step, for every arrow that was out: it goes in this step exactly when the car's origin is now nose or less short of
// its plane; otherwise it shows the fade step of what is left beyond nose, or less while it fades in, which is full at
// kArrowFade and more, falls as the car comes on once it has faded in, and is sent only when it changes; it shows its
// last step (1) just before it goes. With nose 0 that is the plane itself, as before the nose was known.
static void checkNose(double nose) {
    using namespace probe;
    const V3 o{-4323.f, -2043.5f, 18.9f};
    std::vector<V3> a;
    for (int i = 0; i <= 40; ++i) a.push_back({o.x, o.y + 10.f * float(i), o.z});
    RouteLine line{};
    readLine(a, 0, line);
    ArrowRun run;
    const std::vector<PlacedArrow>& arrows = run.arrows;
    SimProps props;
    V3 car{o.x + 3.f, o.y + 5.f, o.z + 0.7f};
    for (int k = 0; k < 60; ++k) {
        step(run, line, car, 5.f, nose, props);
        const double t = props.now * kTick;
        CHECK(props.hid.empty());
        for (int p : props.placed) {
            const PlacedArrow* laid = byProp(arrows, p);
            CHECK(laid != nullptr);
            if (!laid) continue;
            CHECK(laid->laid == t && laid->step == 1 && props.wasFaded(p));
        }
        for (const PlacedArrow& b : arrows) CHECK(b.step == fadedIn(fadeStep(aheadOf(b, car) - nose), b, t));
    }
    CHECK(!arrows.empty() && (arrows.front().step < kFadeSteps) == (nose > 0));
    int gone = 0, between = 0;
    for (int k = 1; k <= 400; ++k) {  // 20 m
        const std::vector<PlacedArrow> before = arrows;
        car.y = float(o.y + 5.0 + 0.05 * k);
        step(run, line, car, 5.f, nose, props);
        CHECK(props.moved.empty() && run.leaving.empty());
        for (const PlacedArrow& b : before) {
            const double left = aheadOf(b, car) - nose;
            const bool hid = std::find(props.hid.begin(), props.hid.end(), b.prop) != props.hid.end();
            const bool faded =
                std::any_of(props.faded.begin(), props.faded.end(), [&](const std::pair<int, int>& f) { return f.first == b.prop; });
            CHECK(hid == (left <= 0));
            if (hid) {  // its handle may already carry an arrow laid in the same step, at the far end, which is faded
                ++gone;
                const bool fresh = std::find(props.placed.begin(), props.placed.end(), b.prop) != props.placed.end();
                CHECK(b.step == 1 && (!faded || fresh));
                continue;
            }
            const PlacedArrow* now = byProp(arrows, b.prop);
            CHECK(now != nullptr);
            if (!now) continue;
            const double t = props.now * kTick;
            CHECK(now->step == fadedIn(fadeStep(left), *now, t) && now->step > 0 && faded == (now->step != b.step));
            if (inStep(t - kTick - now->laid) == kFadeSteps) CHECK(now->step <= b.step);  // faded in: it only falls
            if (left >= kArrowFade) CHECK(now->step == inStep(t - now->laid));
            if (fadeStep(left) < kFadeSteps) ++between;
        }
    }
    CHECK(gone >= 3 && between > 0);
}

// A lane change on a straight road, the car driving at 24 m/s with the route's first point behind it: the route moves
// 3.5 m to the right. No arrow goes but those the car passes, and none is laid but beyond the farthest, on the new
// route; with every arrow starting at once (kSlideAtOnce: the slide's own law), every arrow out at the change moves in
// every step, nearer its place each time (by kSlideLeast's share of a step at least), until it lies exactly on the new
// route; all are there within 0.9 s (the eased slide of 3.5 m arrives after 0.87 s), in the order and at the spacing
// along the route they had; sliding then ends at 0, and nothing moves again.
static void checkLaneChange(float spacing, double nose) {
    using namespace probe;
    // What the slide's numbers mean: a route that turns by more than 30 degrees is not the same road there, and an
    // arrow's last jump onto its place is no longer than the slowest step of a slide at 60 fps.
    CHECK(near(std::acos(double(kSlideTurn)) * 180.0 / kPi, 30.0, 0.05) && kOnLine <= kSlideLeast * kTick);
    const std::vector<V3> b = straightRoute(3.5f);
    ArrowRun run;
    SimProps props;
    double y = 50;
    fillStraight(run, straightRoute(0.f), y, spacing, nose, props);
    std::map<int, double> onWay;  // the arrows out at the change still on their way, and how far each was from its place
    for (const PlacedArrow& a : run.arrows) onWay[a.prop] = 1e9;
    RouteLine line{};
    bool arrived = false;
    for (int k = 1; k <= 60; ++k) {
        y += 0.4;
        const V3 car = carNorth(y);
        readBehind(b, y, line);
        const std::vector<PlacedArrow> before = run.arrows;
        const ArrowTick r = stepAtOnce(run, line, car, spacing, nose, props);
        checkHandles(run, props);
        CHECK(r.gaveUp == 0 && r.distant == 0 && run.leaving.empty() && run.farSince < 0);
        CHECK(r.passed == int(props.hid.size()) && r.hidden == r.passed);
        if (k == 1) CHECK(r.off == int(onWay.size()) && near(r.offMost, 3.5, 1e-3));
        for (int p : props.hid) {  // passed, and no other way out
            const PlacedArrow* a = byProp(before, p);
            CHECK(a != nullptr && aheadOf(*a, car) - nose <= 0);
            onWay.erase(p);
        }
        for (int p : props.placed) {  // beyond the farthest, on the new route
            const PlacedArrow* a = byProp(run.arrows, p);
            CHECK(a != nullptr && !before.empty());
            if (a && !before.empty())
                CHECK(!a->sliding && project(line, a->pos).off < 1e-3 &&
                      project(line, a->pos).along > project(line, before.back().pos).along + 0.5 * spacing);
        }
        for (const auto& m : props.moved) CHECK(onWay.count(m.first) == 1);  // nothing else moves
        for (auto it = onWay.begin(); it != onWay.end();) {
            const PlacedArrow* a = byProp(run.arrows, it->first);
            CHECK(a != nullptr && props.wasMoved(it->first));
            if (!a) {
                it = onWay.erase(it);
                continue;
            }
            const double off = project(line, a->pos).off;
            CHECK(off < it->second && (!a->sliding || it->second - off >= kSlideLeast * kTick - 1e-3 || k == 1));
            it->second = off;
            if (a->sliding) {
                ++it;
                continue;
            }
            CHECK(off < 1e-3);  // it took its place exactly
            it = onWay.erase(it);
        }
        CHECK(r.sliding == int(onWay.size()));
        if (k * kTick >= 0.9) CHECK(onWay.empty());
        if (arrived) CHECK(props.moved.empty());
        arrived = onWay.empty();
        for (size_t j = 1; j < run.arrows.size(); ++j)  // their order and spacing along the route
            CHECK(near(project(line, run.arrows[j].pos).along - project(line, run.arrows[j - 1].pos).along, spacing, 0.01));
    }
    CHECK(arrived);
}

// Two lanes, then back in mid-slide, the car standing, every arrow starting at once (kSlideAtOnce): the route moves 7 m
// to the right and, a sixth of a second later, back again. Nothing is hidden, laid or given up; every arrow moves in
// every step until all are back, keeps its place along the route, and ends exactly on the route it started on; then
// nothing changes.
static void checkTwoLanesBack(float spacing, double nose) {
    using namespace probe;
    const std::vector<V3> a = straightRoute(0.f), b = straightRoute(7.f);
    ArrowRun run;
    SimProps props;
    const double y = 50;
    fillStraight(run, a, y, spacing, nose, props);
    const std::vector<PlacedArrow> start = run.arrows;
    RouteLine line{};
    readBehind(b, y, line);
    bool arrived = false;
    for (int k = 0; k < 90; ++k) {
        if (k == 10) readBehind(a, y, line);
        const ArrowTick r = stepAtOnce(run, line, carNorth(y), spacing, nose, props);
        CHECK(props.hid.empty() && props.placed.empty() && r.gaveUp == 0 && run.leaving.empty() && run.arrows.size() == start.size());
        CHECK(arrived ? props.calls() == 0 : props.moved.size() == start.size());
        for (size_t j = 0; j < start.size() && j < run.arrows.size(); ++j)
            CHECK(run.arrows[j].prop == start[j].prop && near(project(line, run.arrows[j].pos).along, project(line, start[j].pos).along, 1e-3));
        CHECK(r.sliding == 0 || r.sliding == int(start.size()));
        arrived = arrived || r.sliding == 0;
        if (arrived) CHECK(k > 10);
    }
    CHECK(arrived);
    for (const PlacedArrow& p : run.arrows) CHECK(!p.sliding && project(line, p.pos).off < 1e-3);
}

// Under the threshold: the route moves 0.8 m to the right, the car standing: not a call. Then, the car driving on, no
// arrow moves, those out stay 0.8 m from the new route, and the new ones are laid on it, none beside it (r.beside).
static void checkUnderThreshold(float spacing, double nose) {
    using namespace probe;
    const std::vector<V3> b = straightRoute(0.8f);
    ArrowRun run;
    SimProps props;
    double y = 50;
    fillStraight(run, straightRoute(0.f), y, spacing, nose, props);
    std::set<int> old;
    for (const PlacedArrow& p : run.arrows) old.insert(p.prop);
    RouteLine line{};
    readBehind(b, y, line);
    for (int k = 0; k < 30; ++k) {
        const ArrowTick r = step(run, line, carNorth(y), spacing, nose, props);
        CHECK(props.calls() == 0 && r.sliding == 0 && r.gaveUp == 0 && run.farSince < 0);
    }
    int laid = 0;
    for (int k = 0; k < 80; ++k) {
        y += 0.5;
        readBehind(b, y, line);
        const ArrowTick r = step(run, line, carNorth(y), spacing, nose, props);
        CHECK(props.moved.empty() && r.sliding == 0 && r.gaveUp == 0 && run.leaving.empty());
        CHECK(r.beside == 0 && r.besideLeft == 0);
        for (int p : props.hid) old.erase(p);
        laid += r.placed;
        for (const PlacedArrow& p : run.arrows)
            CHECK(old.count(p.prop) ? near(project(line, p.pos).off, 0.8, 1e-3) : project(line, p.pos).off < 1e-3);
    }
    CHECK(laid > 0 && !old.empty());
}

// Nine metres to the right, the car standing: too far to slide. Not a call for kRouteSettle; then every arrow is given
// up at once and fades out (checkLeaving), while new ones are laid on the new route from kArrowFirst ahead of the car,
// kArrowPlaceMax a step at most. Nothing ever moves.
static void checkNineMetres(float spacing, double nose) {
    using namespace probe;
    const std::vector<V3> b = straightRoute(9.f);
    ArrowRun run;
    SimProps props;
    const double y = 50;
    const V3 car = carNorth(y);
    fillStraight(run, straightRoute(0.f), y, spacing, nose, props);
    const size_t had = run.arrows.size();
    RouteLine line{};
    readBehind(b, y, line);
    const double from = (props.now + 1) * kTick;
    int given = 0, gone = 0;
    for (int k = 0; k < 60; ++k) {
        const std::vector<PlacedArrow> leaving = run.leaving;
        const ArrowTick r = step(run, line, car, spacing, nose, props);
        gone += checkLeaving(leaving, run, props, props.now * kTick);
        checkHandles(run, props);
        CHECK(props.moved.empty() && r.sliding == 0 && r.placed <= kArrowPlaceMax);
        if (props.now * kTick - from < kRouteSettle) {
            CHECK(props.calls() == 0 && r.gaveUp == 0 && run.arrows.size() == had);
            continue;
        }
        if (!given++) {
            CHECK(r.gaveUp == int(had) && run.leaving.size() == had && r.placed == kArrowPlaceMax);
            CHECK(near(project(line, run.arrows.front().pos).along - project(line, car).along, kArrowFirst, 1e-3));
        } else {
            CHECK(r.gaveUp == 0);
        }
        for (const PlacedArrow& p : run.arrows) CHECK(project(line, p.pos).off < 1e-3);
        if (given == 2) {  // with both lists out, recycleArrows takes every arrow away at once, and the run is as new
            ArrowRun copy = run;
            SimProps p = props;
            const size_t out = copy.arrows.size() + copy.leaving.size();
            p.nextStep();
            CHECK(!copy.arrows.empty() && !copy.leaving.empty() && recycleArrows(copy, p) == int(out) && p.hid.size() == out);
            CHECK(copy.arrows.empty() && copy.leaving.empty() && copy.farSince < 0 && copy.last < 0 && std::count(p.used.begin(), p.used.end(), 1) == 0);
        }
    }
    CHECK(given > 0 && gone == int(had) && run.leaving.empty() && run.arrows.size() >= size_t((kArrowReachDefault - kArrowFirst) / spacing));
}

// The route blinks, the car standing: no route for 0.2 s, then the same route again: not a call. Then no route for
// longer (checkNoRoute).
static void checkBlink(float spacing, double nose) {
    using namespace probe;
    const std::vector<V3> a = straightRoute(0.f);
    ArrowRun run;
    SimProps props;
    const double y = 50;
    fillStraight(run, a, y, spacing, nose, props);
    const size_t had = run.arrows.size();
    RouteLine line{};
    readBehind(a, y, line);
    for (int k = 0; k < 42; ++k) {
        const ArrowTick r = step(run, k < 12 ? RouteLine{} : line, carNorth(y), spacing, nose, props);
        CHECK(props.calls() == 0 && r.gaveUp == 0 && r.noRoute == (k < 12) && run.arrows.size() == had);
    }
    CHECK(run.farSince < 0);
    checkNoRoute(run, carNorth(y), spacing, nose, props);
}

// The route's first point 20 m ahead of the car when the route moves 3.5 m to the right, the car standing: the arrows
// short of that point (the one beside it too) are never moved, as the line's first segment extended back is not the
// road, and those beyond it slide onto the new route (all starting at once, kSlideAtOnce, so that the first step moves
// every one of them). Then the car drives on, the game keeping the route's first point 20 m or more ahead of it: those
// arrows go only as the car passes them, and nothing else changes.
static void checkBeforeLine(float spacing, double nose) {
    using namespace probe;
    const std::vector<V3> b = straightRoute(3.5f);
    ArrowRun run;
    SimProps props;
    double y = 50;
    fillStraight(run, straightRoute(0.f), y, spacing, nose, props);
    auto ahead = [&](double at, RouteLine& l) { readLine(b, size_t(std::ceil((at + 20.0) / 10.0)), l); };
    RouteLine line{};
    ahead(y, line);
    std::set<int> before;
    for (const PlacedArrow& p : run.arrows)
        if (p.pos.y <= line.pts[0].y) before.insert(p.prop);
    CHECK(!before.empty() && before.size() < run.arrows.size());
    for (int k = 0; k < 60; ++k) {
        const ArrowTick r = stepAtOnce(run, line, carNorth(y), spacing, nose, props);
        CHECK(props.hid.empty() && props.placed.empty() && r.gaveUp == 0 && run.farSince < 0);
        if (k == 0) CHECK(props.moved.size() == run.arrows.size() - before.size());
        for (const auto& m : props.moved) CHECK(before.count(m.first) == 0);
    }
    for (const PlacedArrow& p : run.arrows)
        CHECK(before.count(p.prop) ? p.pos.x == kO.x : !p.sliding && project(line, p.pos).off < 1e-3);
    for (int k = 0; k < 80; ++k) {
        y += 0.5;
        const V3 car = carNorth(y);
        ahead(y, line);
        const std::vector<PlacedArrow> was = run.arrows;
        const ArrowTick r = step(run, line, car, spacing, nose, props);
        CHECK(props.moved.empty() && r.gaveUp == 0 && r.sliding == 0 && run.farSince < 0 && r.hidden == r.passed);
        for (int p : props.hid) {
            const PlacedArrow* a = byProp(was, p);
            CHECK(a != nullptr && aheadOf(*a, car) - nose <= 0);
            before.erase(p);
        }
    }
    CHECK(before.empty());
}

// Chevrons that cannot be moved, the car standing, the route moving 3.5 m to the right, every arrow starting at once
// (kSlideAtOnce). When none can be: in the first step every arrow is asked to move once, is refused, and is given up
// where it lies, so that it fades out (checkLeaving) while new ones are laid on the new route from kArrowFirst ahead of
// the car; nothing is ever moved or counted as sliding. When one cannot, in mid-slide: it alone is given up, where it
// lies, and the rest slide on to the new route.
static void checkStuck(float spacing, double nose) {
    using namespace probe;
    const std::vector<V3> b = straightRoute(3.5f);
    const double y = 50;
    const V3 car = carNorth(y);
    RouteLine line{};
    readBehind(b, y, line);
    {
        ArrowRun run;
        SimProps props;
        fillStraight(run, straightRoute(0.f), y, spacing, nose, props);
        const std::vector<PlacedArrow> before = run.arrows;
        props.allStuck = true;
        int gone = 0;
        for (int k = 0; k < 60; ++k) {
            const std::vector<PlacedArrow> leaving = run.leaving;
            const ArrowTick r = stepAtOnce(run, line, car, spacing, nose, props);
            gone += checkLeaving(leaving, run, props, props.now * kTick);
            checkHandles(run, props);
            CHECK(props.moved.empty() && r.sliding == 0 && r.placed <= kArrowPlaceMax && run.farSince < 0);
            for (const PlacedArrow& p : run.arrows) CHECK(project(line, p.pos).off < 1e-3);
            if (k > 0) {
                CHECK(props.refused.empty() && r.gaveUp == 0);
                continue;
            }
            CHECK(r.gaveUp == int(before.size()) && props.refused.size() == before.size() && run.leaving.size() == before.size());
            for (size_t j = 0; j < before.size() && j < run.leaving.size(); ++j)
                CHECK(run.leaving[j].prop == before[j].prop && same(run.leaving[j].pos, before[j].pos));
            CHECK(r.placed == kArrowPlaceMax && near(project(line, run.arrows.front().pos).along - project(line, car).along, kArrowFirst, 1e-3));
        }
        CHECK(gone == int(before.size()) && run.leaving.empty() && run.arrows.size() >= size_t((kArrowReachDefault - kArrowFirst) / spacing));
    }
    ArrowRun run;
    SimProps props;
    fillStraight(run, straightRoute(0.f), y, spacing, nose, props);
    const size_t had = run.arrows.size(), m = 3;
    for (int k = 0; k < 5; ++k) CHECK(stepAtOnce(run, line, car, spacing, nose, props).sliding == int(had));
    const PlacedArrow was = run.arrows[m];
    props.stuck.insert(was.prop);
    ArrowTick r = stepAtOnce(run, line, car, spacing, nose, props);
    checkHandles(run, props);
    CHECK(r.gaveUp == 1 && r.sliding == int(had - 1) && props.refused.size() == 1 && props.moved.size() == had - 1);
    CHECK(run.leaving.size() == 1 && run.leaving[0].prop == was.prop && same(run.leaving[0].pos, was.pos));
    for (int k = 0; k < 60; ++k) {
        r = stepAtOnce(run, line, car, spacing, nose, props);
        checkHandles(run, props);
        CHECK(props.refused.empty() && r.gaveUp == 0 && props.hid.size() == (props.wasHidden(was.prop) ? 1u : 0u));
    }
    CHECK(r.sliding == 0 && run.leaving.empty() && run.arrows.size() == had - 1);
    for (const PlacedArrow& p : run.arrows) CHECK(!p.sliding && project(line, p.pos).off < 1e-3);
}

// A slide that the line's start overtakes, the car standing, every arrow starting at once (kSlideAtOnce): the route
// moves 3.5 m to the right, and three steps later the game keeps its first point 20 m ahead of the car. The arrows that
// then lie before that point stop where they are, part-way across, are no longer counted as sliding and are never moved
// again; the rest slide on to the new route, and then nothing slides.
static void checkSlideCut(float spacing, double nose) {
    using namespace probe;
    const std::vector<V3> b = straightRoute(3.5f);
    ArrowRun run;
    SimProps props;
    const double y = 50;
    const V3 car = carNorth(y);
    fillStraight(run, straightRoute(0.f), y, spacing, nose, props);
    RouteLine line{};
    readBehind(b, y, line);
    for (int k = 0; k < 3; ++k) CHECK(stepAtOnce(run, line, car, spacing, nose, props).sliding == int(run.arrows.size()));
    readLine(b, size_t(std::ceil((y + 20.0) / 10.0)), line);
    std::map<int, V3> cut;  // the arrows before the line's first point, and where each lay
    for (const PlacedArrow& p : run.arrows)
        if (project(line, p.pos).first) cut[p.prop] = p.pos;
    CHECK(!cut.empty() && cut.size() < run.arrows.size());
    ArrowTick r{};
    bool arrived = false;
    for (int k = 0; k < 60; ++k) {
        r = stepAtOnce(run, line, car, spacing, nose, props);
        checkHandles(run, props);
        CHECK(props.hid.empty() && props.placed.empty() && r.gaveUp == 0 && run.farSince < 0);
        for (const PlacedArrow& p : run.arrows) CHECK(!(cut.count(p.prop) && p.sliding));
        for (const auto& mv : props.moved) CHECK(cut.count(mv.first) == 0);
        if (arrived) CHECK(props.moved.empty());
        arrived = r.sliding == 0;
    }
    CHECK(arrived);
    for (const PlacedArrow& p : run.arrows) {
        CHECK(!p.sliding);
        const auto it = cut.find(p.prop);
        CHECK(it != cut.end() ? same(p.pos, it->second) && p.pos.x > kO.x && p.pos.x < kO.x + 3.5f : project(line, p.pos).off < 1e-3);
    }
}

// Landing on another, the car standing, every arrow starting at once (kSlideAtOnce): the route moves 3.5 m to the right
// and, a metre past one arrow (A), turns 25 degrees to the right, so that the next arrow's place lies within half the
// spacing of A's. In the first step that arrow alone is given up, at once, and the arrows after it are still judged:
// the next one slides. Once the slides end and the rest is laid again, no arrow lies within half the spacing of the one
// before it.
static void checkLanding(double nose) {
    using namespace probe;
    constexpr float spacing = 3.f;
    constexpr size_t m = 5;  // A
    ArrowRun run;
    SimProps props;
    const double y = 50;
    fillStraight(run, straightRoute(0.f), y, spacing, nose, props);
    const std::vector<PlacedArrow> before = run.arrows;
    const float corner = before[m].pos.y + 1.f;
    const double turn = 25.0 * kPi / 180.0;
    std::vector<V3> b;
    for (const V3& p : straightRoute(3.5f))
        if (p.y < corner) b.push_back(p);
    b.push_back({kO.x + 3.5f, corner, kO.z});
    for (int j = 1; j <= 30; ++j)
        b.push_back({float(kO.x + 3.5 + 10.0 * j * std::sin(turn)), float(corner + 10.0 * j * std::cos(turn)), kO.z});
    RouteLine line{};
    readBehind(b, y, line);
    CHECK(project(line, before[m + 1].pos).along - project(line, before[m].pos).along < kSlideApart * spacing);
    const ArrowTick r = stepAtOnce(run, line, carNorth(y), spacing, nose, props);
    CHECK(r.gaveUp == 1 && run.leaving.size() == 1 && run.leaving[0].prop == before[m + 1].prop && props.hid.empty());
    for (size_t j = 0; j <= m; ++j) CHECK(props.wasMoved(before[j].prop));
    CHECK(props.wasMoved(before[m + 2].prop) && byProp(run.arrows, before[m + 2].prop) != nullptr);
    for (int k = 0; k < 60; ++k) stepAtOnce(run, line, carNorth(y), spacing, nose, props);
    CHECK(run.leaving.empty() && run.arrows.size() > m + 2);
    for (size_t j = 1; j < run.arrows.size(); ++j)
        CHECK(project(line, run.arrows[j].pos).along - project(line, run.arrows[j - 1].pos).along >= kSlideApart * spacing);
}

// The time between steps, every arrow starting at once (kSlideAtOnce): in the first step of a run the arrows start to
// slide but nothing moves, not even an arrow that is all but at its place; a gap of 2 s moves them as kStepMost would,
// and one frame as one frame, by the slide's own law. A step with no route moves nothing either, and the arrows stay on
// their way. A leaving arrow a second after it was given up (as after a pause) is hidden at once, never sent a step
// below 0.
static void checkTimeStep(double nose) {
    using namespace probe;
    constexpr float spacing = 5.f;
    ArrowRun run;
    SimProps props;
    const double y = 50;
    const V3 car = carNorth(y);
    fillStraight(run, straightRoute(0.f), y, spacing, nose, props);
    RouteLine line{};
    readBehind(straightRoute(3.5f), y, line);
    const double t = run.last;
    ArrowRun first = run;
    SimProps p = props;
    first.last = -1;
    p.nextStep();
    const float reach = kArrowReachDefault;
    ArrowTick r = stepArrows(first, line, kSlideAtOnce, 0.0, car, spacing, reach, nose, false, t + kTick, p);
    CHECK(r.sliding == int(run.arrows.size()) && p.calls() == 0);
    for (size_t j = 0; j < run.arrows.size(); ++j) CHECK(same(first.arrows[j].pos, run.arrows[j].pos) && first.arrows[j].sliding);
    RouteLine close{};
    readBehind(straightRoute(0.01f), y, close);
    first.last = -1;
    p.nextStep();
    r = stepArrows(first, close, kSlideAtOnce, 0.0, car, spacing, reach, nose, false, t + 2 * kTick, p);
    CHECK(r.sliding == int(run.arrows.size()) && p.calls() == 0);
    p.nextStep();
    r = stepArrows(first, RouteLine{}, kSlideAtOnce, 0.0, car, spacing, reach, nose, false, t + 3 * kTick, p);
    CHECK(r.noRoute && r.sliding == int(run.arrows.size()) && p.calls() == 0);
    for (double gap : {2.0, kTick}) {
        ArrowRun g = run;
        p = props;
        p.nextStep();
        r = stepArrows(g, line, kSlideAtOnce, 0.0, car, spacing, reach, nose, false, t + gap, p);
        // From rest: the easing in's step, unless the easing out's is shorter or kSlideLeast's longer.
        const double dt = std::min(gap, kStepMost), ease = 3.5 * (1.0 - std::exp(-dt / kSlideTau));
        const double left = 3.5 - std::max(std::min(ease, kSlideGain * dt * dt / 2), kSlideLeast * dt);
        CHECK(r.sliding == int(g.arrows.size()) && p.moved.size() == g.arrows.size());
        for (const PlacedArrow& a : g.arrows) CHECK(near(project(line, a.pos).off, left, 2e-3));
    }
    {  // a tick a second after an arrow was given up (as after a pause): hidden at once, never sent a step below 0
        SimProps q;
        q.used.assign(1, 1);
        ArrowRun late;
        PlacedArrow a{};
        a.prop = 0;
        a.step = kFadeSteps;
        giveUp(late, a, 0.0);
        CHECK(fadeLeaving(late, 1.0, [](const PlacedArrow&) { return kFadeSteps; }, q) == 1 && late.leaving.empty() &&
              q.wasHidden(0) && q.faded.empty());
    }
}

// ---- the domino and the aim ----
// After a step: no arrow was given up, and each arrow's slide ends with the move of share 1: one that no longer slides
// has the whole way of its last slide done (or never moved), one that still slides in a slide it was aimed for has not.
static void checkSlideEnds(const probe::ArrowRun& run, const SimProps& props, const probe::ArrowTick& r) {
    CHECK(r.gaveUp == 0 && run.leaving.empty());
    for (const probe::PlacedArrow& a : run.arrows) {
        const size_t p = size_t(a.prop);
        if (!a.sliding) CHECK(!props.inSlide[p] && (props.firstMove[p] < 0 || props.done[p] == 1.0));
        else if (props.inSlide[p]) CHECK(props.done[p] < 1.0);
    }
}

// The arrows laid in a step, the last r.placed of the run's: while the line's last arrow before them waits off its
// place (it does not slide, has not moved since it was laid, and lies more than kSlideFrom to one side of the line),
// each lies as far to that side (within 1e-3), and r.beside counts them all and r.besideLeft is that side; else each
// lies on the line, and both are 0. Either way each lies a spacing beyond the arrow before it along the line, in line
// with it, and fades in as every arrow laid does: it was laid at the step's time and shows 1, which the props object
// was told once. Returns how many were laid beside.
static int checkLaid(const probe::ArrowRun& run, const probe::ArrowTick& r, const SimProps& props,
                     const probe::RouteLine& line, float spacing) {
    using namespace probe;
    const double now = props.now * kTick;  // the step's time, as step hands it to stepArrows
    const std::vector<PlacedArrow>& v = run.arrows;
    CHECK(r.placed >= 0 && size_t(r.placed) <= v.size());
    const size_t from = v.size() - std::min(v.size(), size_t(std::max(r.placed, 0)));
    double left = 0, along = 0;
    if (from > 0) {
        const PlacedArrow& last = v[from - 1];
        const double side = sideOf(line, last.pos, &along, nullptr);
        if (!last.sliding && props.firstMove[size_t(last.prop)] < 0 && std::fabs(side) > kSlideFrom) left = side;
    }
    const int beside = left != 0 ? int(v.size() - from) : 0;
    CHECK(r.beside == beside && (beside > 0 ? near(r.besideLeft, left, 1e-3) : r.besideLeft == 0));
    for (size_t j = from; j < v.size(); ++j) {
        const double before = along;
        CHECK(near(sideOf(line, v[j].pos, &along, nullptr), left, 1e-3));
        if (j > 0) CHECK(near(along - before, spacing, 1e-3));
        const int told = int(std::count_if(props.faded.begin(), props.faded.end(),
                                           [&](const std::pair<int, int>& f) { return f.first == v[j].prop; }));
        const auto toOne = std::count(props.faded.begin(), props.faded.end(), std::make_pair(v[j].prop, 1));
        CHECK(v[j].laid == now && v[j].step == 1 && told == 1 && toOne == 1);
    }
    return beside;
}

// Whether every arrow laid in a step lies in the old lane of the route-change tests: on the straight route north
// through kO.
static bool laidInOldLane(const probe::ArrowRun& run, const probe::ArrowTick& r) {
    const std::vector<probe::PlacedArrow>& v = run.arrows;
    for (size_t j = v.size() - std::min(v.size(), size_t(std::max(r.placed, 0))); j < v.size(); ++j)
        if (std::fabs(double(v[j].pos.x) - kO.x) >= 1e-3) return false;
    return true;
}

// The arrows laid beside the line in a drive, each with the arrow before it in route order when it was laid: the step
// each was laid in and the step of each one's first move (-1: none yet), read from the props after every step until
// the car passes the arrow, which it may only once the arrow has moved, and its prop is free to be laid again.
struct BesideLog {
    struct Seen {
        int laid, moved;  // laid: -1 for an arrow laid before it was followed
    };
    std::vector<Seen> seen;                        // every arrow followed
    std::vector<std::pair<size_t, size_t>> pairs;  // the arrow before and the one laid beside, as places in `seen`
    std::map<int, size_t> out;                     // the props of the arrows followed that are still out
    // After a step that laid `beside` arrows beside the line, the last of the run's (checkLaid).
    void step(const probe::ArrowRun& run, const SimProps& props, int beside) {
        for (int p : props.hid) {
            const auto it = out.find(p);
            if (it == out.end()) continue;
            CHECK(seen[it->second].moved >= 0);
            out.erase(it);
        }
        for (const auto& o : out)
            if (seen[o.second].moved < 0) seen[o.second].moved = props.firstMove[size_t(o.first)];
        const size_t n = run.arrows.size();
        for (size_t j = n - size_t(beside); j < n && j > 0; ++j) {
            const int before = run.arrows[j - 1].prop, prop = run.arrows[j].prop;
            if (!out.count(before)) {
                out[before] = seen.size();
                seen.push_back({-1, props.firstMove[size_t(before)]});
            }
            out[prop] = seen.size();
            seen.push_back({props.now, props.firstMove[size_t(prop)]});
            pairs.push_back({out[before], out[prop]});
        }
    }
};

// The step, counted from the route's move (0: the step that sees it), in which an arrow `ahead` metres before the car
// starts when the domino starts at one `first` metres ahead: the front lies kSlideDomino.speed's step beyond the first in
// the step that sees it and moves on that much each step.
static int dominoStep(double ahead, double first) {
    return std::max(0, int(std::ceil((ahead - first) / (probe::kSlideDomino.speed * kTick))) - 1);
}

// The domino, the car standing on the straight road: the route moves a lane (3.5 m) to the right. The arrows start one
// after another from the car outwards, each in the step the front reaches it (within a step, for the clock's rounding):
// each one's first move comes no earlier than the one before it in route order, and the farthest one's as long after
// the nearest one's as the front takes to run from the one to the other at kSlideDomino.speed (within two steps). Every
// arrow ends exactly on the new route, none is given up, nothing is laid or taken away, and once all have arrived no
// domino runs and nothing moves. Then with kSlideAtOnce, from the same start: every arrow's first move comes in the step
// that sees the move.
static void checkDomino(float spacing, double nose) {
    using namespace probe;
    const double y = 50;
    const V3 car = carNorth(y);
    ArrowRun run;
    SimProps props;
    fillStraight(run, straightRoute(0.f), y, spacing, nose, props);
    const ArrowRun filled = run;
    const SimProps filledProps = props;
    const std::vector<PlacedArrow> start = run.arrows;
    RouteLine line{};
    readBehind(straightRoute(3.5f), y, line);
    const double me = project(line, car).along, first = project(line, start.front().pos).along - me;
    const int from = props.now + 1;  // the step that sees the move
    bool arrived = false;
    for (int k = 0; k < 360; ++k) {
        const ArrowTick r = step(run, line, car, spacing, nose, props);
        checkSlideEnds(run, props, r);
        checkHandles(run, props);
        CHECK(props.hid.empty() && props.placed.empty() && run.arrows.size() == start.size());
        if (arrived) CHECK(props.calls() == 0 && props.aims.empty());
        arrived = r.sliding == 0 && r.off == 0;
        if (arrived) CHECK(std::isinf(run.domino));
    }
    CHECK(arrived);
    for (size_t j = 0; j < start.size() && j < run.arrows.size(); ++j) {
        const PlacedArrow& a = run.arrows[j];
        CHECK(a.prop == start[j].prop && !a.sliding && project(line, a.pos).off < 1e-3);
        const int moved = props.firstMove[size_t(a.prop)] - from;
        CHECK(std::abs(moved - dominoStep(project(line, start[j].pos).along - me, first)) <= 1);
        if (j > 0) CHECK(moved >= props.firstMove[size_t(start[j - 1].prop)] - from);
    }
    const double spread = project(line, start.back().pos).along - project(line, start.front().pos).along;
    CHECK(near((props.firstMove[size_t(start.back().prop)] - props.firstMove[size_t(start.front().prop)]) * kTick,
               spread / kSlideDomino.speed, 2 * kTick));
    // Every arrow at once.
    run = filled;
    props = filledProps;
    const ArrowTick r = stepAtOnce(run, line, car, spacing, nose, props);
    CHECK(r.sliding == int(start.size()) && props.moved.size() == start.size() && props.aims.size() == start.size());
}

// The domino with the car driving at 30 m/s: the route moves a lane to the right as it drives. The front, which runs
// ahead of the car, reaches every arrow out at the change before the car does: each one moves before it is passed, the
// farthest sooner than the front, at kSlideDomino.speed, would take to run the reach. None is given up; a new one is
// laid on the new route, or, while the line's last arrow waits, beside it in line with that arrow (checkLaid), and at
// least one is laid so; in the end every arrow lies on the new route.
static void checkDominoDriving(float spacing, double nose) {
    using namespace probe;
    double y = 50;
    ArrowRun run;
    SimProps props;
    fillStraight(run, straightRoute(0.f), y, spacing, nose, props);
    std::map<int, int> out;  // the arrows out at the change, until passed: the step of each one's first move (-1: none)
    for (const PlacedArrow& a : run.arrows) out[a.prop] = -1;
    const int farthest = run.arrows.back().prop;
    const std::vector<V3> b = straightRoute(3.5f);
    RouteLine line{};
    const int from = props.now + 1;
    int last = -1, beside = 0;
    for (int k = 0; k < 300; ++k) {
        y += 0.5;
        readBehind(b, y, line);
        const ArrowTick r = step(run, line, carNorth(y), spacing, nose, props);
        checkSlideEnds(run, props, r);
        checkHandles(run, props);
        for (int p : props.hid) {  // passed: only after it moved
            const auto it = out.find(p);
            CHECK(it != out.end() && it->second >= 0);
            if (it != out.end()) out.erase(it);
        }
        for (const auto& m : props.moved) {
            const auto it = out.find(m.first);
            if (it != out.end() && it->second < 0) it->second = props.now;
            if (m.first == farthest && last < 0) last = props.now;
        }
        beside += checkLaid(run, r, props, line, spacing);
    }
    CHECK(last >= from && (last - from) * kTick < kArrowReachDefault / kSlideDomino.speed && out.count(farthest) == 1);
    CHECK(beside > 0);
    for (const PlacedArrow& a : run.arrows) CHECK(!a.sliding && project(line, a.pos).off < 1e-3);
}

// The route moves a lane and, half a second later, back, the car standing: the arrows the front had not reached by
// then never move; those it had slide back, and every arrow ends on the route it started on, none given up.
static void checkDominoBack(float spacing, double nose) {
    using namespace probe;
    const double y = 50;
    const V3 car = carNorth(y);
    ArrowRun run;
    SimProps props;
    fillStraight(run, straightRoute(0.f), y, spacing, nose, props);
    RouteLine line{};
    readBehind(straightRoute(3.5f), y, line);
    std::set<int> still;  // the arrows not yet moved when the route moves back
    for (int k = 0; k < 360; ++k) {
        if (k == 30) {
            readBehind(straightRoute(0.f), y, line);
            for (const PlacedArrow& a : run.arrows)
                if (props.firstMove[size_t(a.prop)] < 0) still.insert(a.prop);
        }
        const ArrowTick r = step(run, line, car, spacing, nose, props);
        checkSlideEnds(run, props, r);
        for (const auto& m : props.moved) CHECK(k < 30 || still.count(m.first) == 0);
    }
    CHECK(!still.empty() && still.size() < run.arrows.size());
    for (const PlacedArrow& a : run.arrows) CHECK(!a.sliding && project(line, a.pos).off < 1e-3);
}

// Slow Shift, the car standing: the route moves a lane, and nothing moves for kSlideCalm.wait; then the arrows go to it
// as a slower domino, and all arrive. A route moving a lane and back every 1.5 s for 12 s moves nothing at all. A route
// moving a lane and, 1.5 s later, another: nothing moves until it has stayed in the second for kSlideCalm.wait.
static void checkCalm(float spacing, double nose) {
    using namespace probe;
    const double y = 50;
    const V3 car = carNorth(y);
    enum { kOnce, kToAndFro, kTwice };
    for (int how : {kOnce, kToAndFro, kTwice}) {
        ArrowRun run;
        SimProps props;
        fillStraight(run, straightRoute(0.f), y, spacing, nose, props);
        RouteLine line{};
        const int from = props.now + 1;
        const int settled = how == kToAndFro ? 720 : how == kTwice ? 90 : 0;  // the step from which the route stays put
        int firstMove = -1;
        for (int k = 0; k < 1500; ++k) {
            const bool back = how == kToAndFro && k < settled && (k / 90) % 2 == 1;  // where it was, every other 1.5 s
            readBehind(straightRoute(back ? 0.f : how == kTwice && k >= settled ? 7.f : 3.5f), y, line);
            const ArrowTick r = step(run, line, car, spacing, nose, props, kArrowReachDefault, kSlideCalm);
            checkSlideEnds(run, props, r);
            if (!props.moved.empty() && firstMove < 0) firstMove = props.now - from;
        }
        CHECK(firstMove * kTick >= settled * kTick + kSlideCalm.wait - 1.5 * kTick);
        CHECK(firstMove * kTick <= settled * kTick + kSlideCalm.wait + 1.5 * kTick);
        for (const PlacedArrow& a : run.arrows) CHECK(!a.sliding && project(line, a.pos).off < 1e-3);
    }
}

// The domino with the car driving at 30 m/s, the route moving a lane (3.5 m) as it drives, once to the right and once
// to the left: every arrow laid while the line's last arrow waits lies in the old lane, in line with that arrow
// (checkLaid), r.besideLeft being 3.5 with the route moved right and -3.5 with it moved left, and there is at least
// one. Each of them moves first no earlier than the arrow before it in route order, and no later than the front takes
// to run a spacing at kSlideDomino.speed, and a step, after it. Once the last arrow has started, new ones are laid on
// the line, r.beside 0 (there are such). In the end every arrow lies on the new route, none was given up, and no domino
// runs.
static void checkBesideDomino(float spacing, double nose) {
    using namespace probe;
    const int within = int(std::ceil(spacing / (kSlideDomino.speed * kTick))) + 1;
    for (float side : {3.5f, -3.5f}) {
        double y = 50;
        ArrowRun run;
        SimProps props;
        fillStraight(run, straightRoute(0.f), y, spacing, nose, props);
        const std::vector<V3> b = straightRoute(side);
        RouteLine line{};
        BesideLog log;
        int onLine = 0;  // arrows laid on the line after the first one laid beside it
        for (int k = 0; k < 300; ++k) {
            y += 0.5;
            readBehind(b, y, line);
            const ArrowTick r = step(run, line, carNorth(y), spacing, nose, props);
            checkSlideEnds(run, props, r);
            checkHandles(run, props);
            const int beside = checkLaid(run, r, props, line, spacing);
            if (beside > 0) CHECK(near(r.besideLeft, side, 1e-3) && laidInOldLane(run, r));
            if (!log.pairs.empty()) onLine += r.placed - beside;
            log.step(run, props, beside);
        }
        CHECK(!log.pairs.empty() && onLine > 0);
        for (const auto& q : log.pairs) {
            const int before = log.seen[q.first].moved, moved = log.seen[q.second].moved;
            CHECK(before >= 0 && moved >= before && moved <= before + within);
        }
        for (const PlacedArrow& a : run.arrows) CHECK(!a.sliding && project(line, a.pos).off < 1e-3);
        CHECK(std::isinf(run.domino));
    }
}

// Slow Shift, the car driving at 30 m/s, the route moving a lane (3.5 m) to the right as it drives: nothing moves for
// kSlideCalm.wait (within a step and a half), and the arrows laid meanwhile, and those laid later while the line's last
// arrow still waits, lie in the old lane, in line with it (checkLaid). Then the slower domino: every arrow laid beside
// moves first no earlier than the arrow before it in route order, and no later than kSlideCalm's front takes to run a
// spacing, and two steps, after it, so that none waits the rule's wait anew: arrows laid within kSlideCalm.wait before
// the front reaches the last one laid beside are among them. In the end every arrow lies on the new route, none given
// up.
static void checkBesideCalm(float spacing, double nose) {
    using namespace probe;
    const int within = int(std::ceil(spacing / (kSlideCalm.speed * kTick))) + 2;
    const int wait = int(std::lround(kSlideCalm.wait / kTick));
    double y = 50;
    ArrowRun run;
    SimProps props;
    fillStraight(run, straightRoute(0.f, 1000), y, spacing, nose, props);
    const std::vector<V3> b = straightRoute(3.5f, 1000);
    RouteLine line{};
    BesideLog log;
    const int from = props.now + 1;  // the step that sees the move
    int firstMove = -1;
    for (int k = 0; k < 900; ++k) {
        y += 0.5;
        readBehind(b, y, line);
        const ArrowTick r = step(run, line, carNorth(y), spacing, nose, props, kArrowReachDefault, kSlideCalm);
        checkSlideEnds(run, props, r);
        checkHandles(run, props);
        if (!props.moved.empty() && firstMove < 0) firstMove = props.now;
        const int beside = checkLaid(run, r, props, line, spacing);
        if (beside > 0) CHECK(near(r.besideLeft, 3.5, 1e-3) && laidInOldLane(run, r));
        log.step(run, props, beside);
    }
    CHECK(firstMove >= 0 && near((firstMove - from) * kTick, kSlideCalm.wait, 1.5 * kTick));
    CHECK(!log.pairs.empty());
    if (log.pairs.empty()) return;
    const int end = log.seen[log.pairs.back().second].moved;  // the front reaches the last arrow laid beside
    int late = 0;  // arrows laid beside within kSlideCalm.wait before that
    for (const auto& q : log.pairs) {
        const BesideLog::Seen &before = log.seen[q.first], &a = log.seen[q.second];
        CHECK(before.moved >= 0 && a.moved >= before.moved && a.moved <= before.moved + within);
        late += a.laid > end - wait;
    }
    CHECK(end > 0 && late > 0);
    for (const PlacedArrow& a : run.arrows) CHECK(!a.sliding && project(line, a.pos).off < 1e-3);
}

// Slow Shift, the car driving at 30 m/s, the route moving a lane (3.5 m) to the right and back every 1.5 s for 12 s,
// and staying back: no arrow ever moves, and every arrow laid lies in the first lane: on the line while the route is
// back, beside it while it is away, in line with the line's last arrow (checkLaid); both kinds are laid. In the end
// every arrow lies on the route, and none slides.
static void checkBesideBack(float spacing, double nose) {
    using namespace probe;
    double y = 50;
    ArrowRun run;
    SimProps props;
    const std::vector<V3> first = straightRoute(0.f, 1000), away = straightRoute(3.5f, 1000);
    fillStraight(run, first, y, spacing, nose, props);
    RouteLine line{};
    int beside = 0, onLine = 0;
    for (int k = 0; k < 900; ++k) {
        y += 0.5;
        const bool isAway = k < 720 && (k / 90) % 2 == 0;
        readBehind(isAway ? away : first, y, line);
        const ArrowTick r = step(run, line, carNorth(y), spacing, nose, props, kArrowReachDefault, kSlideCalm);
        checkSlideEnds(run, props, r);
        checkHandles(run, props);
        CHECK(props.moved.empty() && props.aims.empty() && r.sliding == 0);
        const int n = checkLaid(run, r, props, line, spacing);
        CHECK(n == (isAway ? r.placed : 0) && laidInOldLane(run, r));
        beside += n;
        onLine += r.placed - n;
    }
    CHECK(beside > 0 && onLine > 0);
    for (const PlacedArrow& a : run.arrows) CHECK(!a.sliding && project(line, a.pos).off < 1e-3);
}

// Tidy, the car standing at the line's first point: the route moves 0.5 m to the right: under kSlideFrom, so nothing
// moves while no domino runs. Then it also moves a lane to the right from 60 m ahead on (over 30 m): the domino that
// starts there takes the arrows it has passed along, those 0.5 m off included, all but the one within kSlideTidyFrom
// of the line's first point, which never moves. In the end every other arrow lies on the route; none is given up.
static void checkTidy(float spacing, double nose) {
    using namespace probe;
    const double y = 50;
    const V3 car = carNorth(y);
    ArrowRun run;
    SimProps props;
    RouteLine line{};
    readLine(straightRoute(0.f), 5, line);
    for (int k = 0; k < kFillSteps; ++k) step(run, line, car, spacing, nose, props);
    readLine(straightRoute(0.5f), 5, line);
    for (int k = 0; k < 60; ++k) {
        const ArrowTick r = step(run, line, car, spacing, nose, props);
        CHECK(props.calls() == 0 && props.aims.empty() && r.sliding == 0 && r.off == 0 && std::isinf(run.domino));
    }
    std::vector<V3> c;
    for (const V3& p : straightRoute(0.5f)) {
        const double beyond = p.y - (kO.y + y + 60.0);
        c.push_back({float(p.x + 3.0 * std::min(std::max(beyond / 30.0, 0.0), 1.0)), p.y, p.z});
    }
    readLine(c, 5, line);
    std::set<int> within;  // the arrows within kSlideTidyFrom of the line's first point
    for (const PlacedArrow& a : run.arrows)
        if (project(line, a.pos).along <= kSlideTidyFrom) within.insert(a.prop);
    CHECK(within.size() == 1);
    for (int k = 0; k < 360; ++k) {
        const ArrowTick r = step(run, line, car, spacing, nose, props);
        checkSlideEnds(run, props, r);
        for (const auto& m : props.moved) CHECK(within.count(m.first) == 0);
    }
    for (const PlacedArrow& a : run.arrows) {
        const double off = project(line, a.pos).off;
        CHECK(!a.sliding && (within.count(a.prop) ? near(off, 0.5, 1e-3) : off < 1e-3));
    }
}

// The aim's budget: one aim a step, every arrow starting at once (kSlideAtOnce), the car standing, the route moving a
// lane: the arrows start one a step, in route order, each moving first in the step it is aimed in (none before), and
// all arrive. Then the domino with no aim at all for half a second: nothing moves, and the front goes on; when aims
// come again, every arrow it has passed starts in that step.
static void checkAimBudget(float spacing, double nose) {
    using namespace probe;
    const double y = 50;
    const V3 car = carNorth(y);
    RouteLine line{};
    readBehind(straightRoute(3.5f), y, line);
    {
        ArrowRun run;
        SimProps props;
        fillStraight(run, straightRoute(0.f), y, spacing, nose, props);
        const std::vector<PlacedArrow> start = run.arrows;
        props.aimBudget = 1;
        for (size_t k = 0; k < start.size() + 360; ++k) {
            const ArrowTick r = stepAtOnce(run, line, car, spacing, nose, props);
            checkSlideEnds(run, props, r);
            if (k < start.size()) {
                CHECK(props.aims.size() == 1 && props.aims[0].first == start[k].prop);
                CHECK(props.firstMove[size_t(start[k].prop)] == props.now);
            }
        }
        for (const PlacedArrow& a : run.arrows) CHECK(!a.sliding && project(line, a.pos).off < 1e-3);
    }
    ArrowRun run;
    SimProps props;
    fillStraight(run, straightRoute(0.f), y, spacing, nose, props);
    const double me = project(line, car).along, first = project(line, run.arrows.front().pos).along - me;
    props.aimBudget = 0;
    for (int k = 0; k < 30; ++k) {
        step(run, line, car, spacing, nose, props);
        CHECK(props.calls() == 0 && !props.aimsRefused.empty());
    }
    props.aimBudget = -1;
    const ArrowTick r = step(run, line, car, spacing, nose, props);
    checkSlideEnds(run, props, r);
    size_t passed = 0;
    for (const PlacedArrow& a : run.arrows) {
        const bool reached = dominoStep(project(line, a.pos).along - me, first) <= 30;
        passed += reached;
        CHECK(props.wasMoved(a.prop) == reached);
    }
    CHECK(passed > 1);
}

// Aiming again, every arrow starting at once, the car standing. A slide to a place that stays is aimed once. One to a
// place that moves on 2 m while it slides is aimed again whenever its place has moved more than kAimAgain from where
// it was aimed, at once and not sooner. With no aim for a second in mid-slide, every arrow slides on, only as far as
// where it was aimed, and goes on sliding there until aims come again.
static void checkAimAgain(float spacing, double nose) {
    using namespace probe;
    const double y = 50;
    const V3 car = carNorth(y);
    for (int part = 0; part < 3; ++part) {
        ArrowRun run;
        SimProps props;
        fillStraight(run, straightRoute(0.f), y, spacing, nose, props);
        std::map<int, std::vector<LinePoint>> aims;  // each arrow's aims, in order
        RouteLine line{};
        float side = 3.5f;
        for (int k = 0; k < 360; ++k) {
            if (part == 1 && k < 30) side = 3.5f + 2.f * float(k + 1) / 30.f;  // 2 m in half a second
            if (part == 2) props.aimBudget = k >= 5 && k < 65 ? 0 : -1;
            if (part == 2 && k == 5) side = 4.5f;
            readBehind(straightRoute(side), y, line);
            const std::vector<PlacedArrow> before = run.arrows;
            const ArrowTick r = stepAtOnce(run, line, car, spacing, nose, props);
            checkSlideEnds(run, props, r);
            for (const auto& a : props.aims) aims[a.first].push_back(a.second);
            for (const PlacedArrow& a : run.arrows) {
                const LinePoint q = pointAlong(line, project(line, a.pos).along);
                if (part == 1 && a.sliding) CHECK(std::hypot(q.pos.x - a.aimed.pos.x, q.pos.y - a.aimed.pos.y) <= kAimAgain);
                if (part == 2 && k >= 5 && k < 15) CHECK(props.wasMoved(a.prop) && a.sliding);  // on, unaimed
                // Refused: on only to where it was aimed, and still sliding there.
                if (part == 2 && k >= 5 && k < 65) CHECK(a.pos.x <= kO.x + 3.5f + 1e-3f && a.sliding);
            }
        }
        for (const PlacedArrow& a : run.arrows) {
            CHECK(!a.sliding && project(line, a.pos).off < 1e-3);
            const std::vector<LinePoint>& v = aims[a.prop];
            if (part == 0) CHECK(v.size() == 1);
            if (part == 1) CHECK(v.size() >= 2 && v.size() <= 1 + size_t(std::ceil(2.0 / kAimAgain)));
            if (part == 2) CHECK(v.size() == 2);
            for (size_t j = 1; j < v.size(); ++j)
                CHECK(std::hypot(v[j].pos.x - v[j - 1].pos.x, v[j].pos.y - v[j - 1].pos.y) > kAimAgain);
        }
    }
}

// The line of the close-hold tests, the car y metres north of kO: the straight route `base` metres to the right of the
// one through kO, from `from` metres north of kO on, a point every metre (as the line ahead holds them), lying `side`
// metres to the right of it up to kHeldWhole ahead of the car and leading back onto it over the next kHeldBack (a
// smoothstep: with 4 m its direction stays within 22 degrees of the route's), the route's own beyond.
constexpr double kHeldWhole = 25.0, kHeldBack = 15.0;
static probe::RouteLine movedNear(double y, double side, double base = 0, int from = 0) {
    probe::RouteLine l{};
    for (int i = from; i <= 400; ++i) {
        const double w = 1.0 - smoothStep((i - y - kHeldWhole) / kHeldBack);
        probe::lineAdd(l, {float(kO.x + base + side * w), float(kO.y + i), kO.z});
    }
    return l;
}

// Held closely (stepArrows' tight), the car standing 50 m north of kO with its arrows out: the line moves to the right
// at 2 m/s for 2 s, to 4 m, up to kHeldWhole ahead of the car, leading back onto the route by kHeldWhole + kHeldBack,
// which is tight, then stays. Every near arrow (within tight, and more than kSlideTidyFrom along the line) stays within
// 0.5 m of its place while the line moves and ends within kOnLine of it; no arrow beyond tight ever moves; no domino
// ever runs (near arrows start none); none is given up. So with kAimMax aims a step, and with one (no longer within
// 0.5 m then: the farther ones wait their turn), the aims a step grants going to the nearest arrows that ask (every
// refused one lies further on); every move comes after the arrow's first aim, and every slide ends within kAimAgain of
// where the arrow was last aimed (SimProps). With tight 0 the same line moves no arrow while each place lies within
// kSlideFrom of its arrow; then the domino takes them, and in the end every arrow lies within kSlideFrom of its place
// (one that arrived as the domino ended stays where the line then left it, as in 0.7.2).
static void checkHeldClose(float spacing, double nose) {
    using namespace probe;
    const double y = 50, tight = kHeldWhole + kHeldBack;
    const V3 car = carNorth(y);
    for (double held : {tight, 0.0})
        for (int budget : {kAimMax, 1}) {
            ArrowRun run;
            SimProps props;
            fillStraight(run, straightRoute(0.f), y, spacing, nose, props);
            props.aimBudget = budget;
            const double me = project(movedNear(y, 0), car).along;
            std::set<int> beyond;  // the arrows beyond tight
            for (const PlacedArrow& a : run.arrows)
                if (project(movedNear(y, 0), a.pos).along - me > tight) beyond.insert(a.prop);
            CHECK(!beyond.empty() && beyond.size() + 3 <= run.arrows.size());
            bool dominoRan = false;
            RouteLine line{};
            for (int k = 1; k <= 360; ++k) {
                const double side = std::min(2.0 * k * kTick, 4.0);
                line = movedNear(y, side);
                const ArrowTick r = step(run, line, car, spacing, nose, props, kArrowReachDefault, kSlideDomino, held);
                checkSlideEnds(run, props, r);
                checkHandles(run, props);
                for (const auto& m : props.moved) CHECK(beyond.count(m.first) == 0);
                double granted = -1e9, refused = 1e9;  // the farthest aim granted and the nearest refused, along the line
                for (const auto& a : props.aims) granted = std::max(granted, project(line, a.second.pos).along);
                for (int p : props.aimsRefused) refused = std::min(refused, project(line, props.laid[size_t(p)]).along);
                CHECK(granted < refused);
                dominoRan = dominoRan || !std::isinf(run.domino);
                if (held == 0) {
                    if (side <= kSlideFrom) CHECK(props.moved.empty() && props.aims.empty());
                    continue;
                }
                CHECK(std::isinf(run.domino));
                for (const PlacedArrow& a : run.arrows) {
                    const LineSpot s = project(line, a.pos);
                    const double d = flatDist(a.pos, pointAlong(line, s.along).pos);
                    if (budget == kAimMax && s.along - me <= tight && s.along > kSlideTidyFrom) CHECK(d <= 0.5);
                }
            }
            CHECK(dominoRan == (held == 0));
            for (const PlacedArrow& a : run.arrows) {
                const double d = project(line, a.pos).off;
                CHECK(!a.sliding && d <= (held > 0 ? kOnLine : kSlideFrom));
                if (beyond.count(a.prop)) CHECK(d < 1e-6);
            }
        }
}

// Held closely beside the rest, the line moving as in checkHeldClose, kAimMax aims a step. (1) The whole route moving
// 2 m to the right 0.3 s in (the game laying it again a little aside): the arrows beyond tight go there as a domino,
// which ends once they have arrived though the arrows of the stretch still slide (those never keep it running): from
// 1.9 s on, every arrow beyond tight lies on its place and no domino runs. (2) The line beginning 1 m ahead of the car
// (the game's route just laid again): an arrow within kSlideTidyFrom of its first point is not held closely, and comes
// to lie more than 0.5 m from its place, while those further on within tight stay within 0.5 m of theirs. None is given
// up.
static void checkHeldBeside(float spacing, double nose) {
    using namespace probe;
    const double y = 50, tight = kHeldWhole + kHeldBack, settled = 1.9;
    const V3 car = carNorth(y);
    for (bool head : {false, true}) {
        ArrowRun run;
        SimProps props;
        fillStraight(run, straightRoute(0.f), y, spacing, nose, props);
        props.aimBudget = kAimMax;
        bool apart = false;  // (2): an arrow near the line's head came to lie more than 0.5 m from its place
        for (int k = 1; k <= 150; ++k) {
            const double t = k * kTick, base = !head && t >= 0.3 ? 2.0 : 0.0;
            const RouteLine line = movedNear(y, std::min(2.0 * t, 4.0), base, head ? int(y) + 1 : 0);
            const double me = project(line, car).along;
            const ArrowTick r = step(run, line, car, spacing, nose, props, kArrowReachDefault, kSlideDomino, tight);
            checkSlideEnds(run, props, r);
            checkHandles(run, props);
            CHECK(r.gaveUp == 0);
            for (const PlacedArrow& a : run.arrows) {
                const LineSpot s = project(line, a.pos);
                const double d = flatDist(a.pos, pointAlong(line, s.along).pos);
                if (head && s.along <= kSlideTidyFrom) apart = apart || d > 0.5;
                if (head && s.along > kSlideTidyFrom && s.along - me <= tight) CHECK(d <= 0.5);
                if (!head && t >= settled && s.along - me > tight) CHECK(!a.sliding && d < 1e-3);
            }
            if (!head && t >= settled) CHECK(std::isinf(run.domino));
        }
        if (head) CHECK(apart);
    }
}

// ---- the slide's course ----
// A props object for slideArrow alone: it moves every chevron it is asked to, and keeps the shares it was told.
struct MoveLog {
    std::vector<double> shares;
    bool move(int, const probe::LinePoint&, double share) {
        shares.push_back(share);
        return true;
    }
};

// One slide, from `from` to a place `to` that stands, pointing north, in steps of dt (20 s at most): the way each step
// closed (flat), and how much of the way was behind it after each; the shares the moves were told; the arrow as it
// ended.
struct SlideRun {
    std::vector<double> steps, gone, shares;
    probe::PlacedArrow end;
};
static SlideRun slideRun(probe::V3 from, probe::V3 to, double dt, double tau) {
    using namespace probe;
    SlideRun s{};
    PlacedArrow a{};
    a.pos = from;
    a.dir = {0.f, 1.f, 0.f};
    const LinePoint q{to, a.dir};
    MoveLog log;
    const double d0 = flatDist(from, to);
    double left = d0;
    for (int k = 0; k < int(20.0 / dt); ++k) {
        CHECK(slideArrow(a, q, left, dt, tau, log));
        const double now = flatDist(a.pos, to);
        s.steps.push_back(left - now);
        s.gone.push_back(d0 - now);
        left = now;
        if (!a.sliding) break;
    }
    s.shares = log.shares;
    s.end = a;
    return s;
}

// The slide's own law, to a place that stands d0 metres to the east, at 30, 60, 120 and 240 fps and at both time
// constants (kSlideTau's and Slow Shift's). Its first step is no longer than a step from rest at kSlideGain, or
// kSlideLeast's if that is longer; its speed (a step over dt) rises by no more than kSlideGain * dt from one step to
// the next, from rest at the first; it has one peak: once a step is shorter than the one before, no later step is
// longer than the one before it, but for the arriving one, by kOnLine at most. What is left never grows, every step
// before the arriving one closes kSlideLeast * dt at least, every step moves the chevron, told the share it closes (1
// in the arriving one only), and it arrives: on the place exactly, pointing its way, not sliding, with no speed. At
// equal times the four frame rates agree within 2 cm (3 cm with Slow Shift's tau). The 4 m slide with kSlideTau has the
// course the law was chosen for: at 60 fps its first step is 2.1 cm, its peak 18.8 m/s, 95 % of the way is behind it
// after 0.53 s and it arrives after 0.90 s, each within 3 %; and at every frame rate 0.750, 2.29 and 3.55 m are behind
// it after 0.1, 0.2 and 0.4 s, within 1 cm. A step in which no time passes (dt 0) moves nothing and tells the props
// object nothing: an arrow that did not slide slides after it, still at rest, so that its next step is no longer than a
// first step from rest; one that slides keeps its place, its direction and its speed.
static void checkSlideMotion() {
    using namespace probe;
    const double rates[] = {30, 60, 120, 240};
    for (double d0 : {0.05, 0.3, 1.0, 4.0, 8.0})
        for (double tau : {kSlideTau, kSlideCalm.tau}) {
            std::vector<SlideRun> runs;
            for (double fps : rates) {
                const double dt = 1.0 / fps;
                const V3 from{1.f, 2.f, 0.f}, to{float(1.0 + d0), 2.f, 0.f};
                const SlideRun s = slideRun(from, to, dt, tau);
                const size_t n = s.steps.size();
                CHECK(n > 0 && s.shares.size() == n);
                if (n == 0 || s.shares.size() != n) continue;
                CHECK(s.steps[0] <= std::max(kSlideGain * dt * dt / 2, kSlideLeast * dt) + 1e-6);
                bool fell = false;
                for (size_t k = 0; k < n; ++k) {
                    const double before = k > 0 ? s.steps[k - 1] : 0.0, arriving = k + 1 == n ? kOnLine : 0.0;
                    CHECK(s.steps[k] >= -1e-6);                                 // what is left never grows
                    CHECK(s.steps[k] - before <= kSlideGain * dt * dt + 1e-6);  // the speed's rise
                    if (k + 1 < n) CHECK(s.steps[k] >= kSlideLeast * dt - 1e-6 && s.shares[k] > 0 && s.shares[k] < 1);
                    if (fell) CHECK(s.steps[k] <= before + arriving + 1e-6);
                    fell = fell || (k > 0 && s.steps[k] < before - 1e-6);
                }
                CHECK(s.shares[n - 1] == 1.0 && same(s.end.pos, to) && same(s.end.dir, {0.f, 1.f, 0.f}));
                CHECK(!s.end.sliding && s.end.speed == 0 && near(s.gone[n - 1], d0, 1e-6));
                if (d0 == 4.0 && tau == kSlideTau) {
                    const double when[] = {0.1, 0.2, 0.4}, gone[] = {0.750, 2.29, 3.55};
                    for (int j = 0; j < 3; ++j) {
                        const size_t k = size_t(std::lround(when[j] * fps)) - 1;
                        CHECK(k < n && near(s.gone[k], gone[j], 0.01));
                    }
                }
                if (d0 == 4.0 && tau == kSlideTau && fps == 60) {
                    double peak = 0, t95 = -1;
                    for (size_t k = 0; k < n; ++k) {
                        peak = std::max(peak, s.steps[k] / dt);
                        if (t95 < 0 && s.gone[k] >= 0.95 * d0) t95 = double(k + 1) * dt;
                    }
                    CHECK(near(s.steps[0], 0.021, 0.03 * 0.021) && near(peak, 18.8, 0.03 * 18.8));
                    CHECK(near(t95, 0.53, 0.03 * 0.53) && near(double(n) * dt, 0.90, 0.03 * 0.90));
                }
                runs.push_back(s);
            }
            if (runs.size() != std::size(rates)) continue;
            // At equal times (every 1/30 s, which each rate's steps meet), the way behind each slide within 2 cm of
            // the 240 fps one's, 3 cm with Slow Shift's tau, whose slides of 1 and 8 m differ by up to 2.4 cm (the
            // easing in hands over to the easing out at a step's end); an arrived slide has all of it behind it.
            const double agree = tau == kSlideTau ? 0.02 : 0.03;
            const SlideRun& fine = runs.back();
            for (size_t r = 0; r + 1 < runs.size(); ++r) {
                const int per = int(std::lround(rates[r] / 30.0)), finePer = 8;
                const size_t steps =
                    std::max(runs[r].gone.size() / size_t(per), fine.gone.size() / size_t(finePer)) + 1;
                for (size_t j = 1; j <= steps; ++j) {
                    auto at = [&](const SlideRun& s, int stepsPer) {
                        const size_t k = j * size_t(stepsPer) - 1;
                        return k < s.gone.size() ? s.gone[k] : d0;
                    };
                    CHECK(near(at(runs[r], per), at(fine, finePer), agree));
                }
            }
        }
    for (double fps : rates) {  // a 4 m slide with a step of dt 0 before its first step, and one after its sixth
        const double dt = 1.0 / fps;
        const V3 from{1.f, 2.f, 0.f}, to{5.f, 2.f, 0.f};
        const LinePoint q{to, {0.f, 1.f, 0.f}};
        MoveLog log;
        PlacedArrow a{};
        a.pos = from;
        a.dir = q.dir;
        CHECK(slideArrow(a, q, flatDist(a.pos, to), 0.0, kSlideTau, log));
        CHECK(same(a.pos, from) && a.sliding && a.speed == 0 && log.shares.empty());
        CHECK(slideArrow(a, q, flatDist(a.pos, to), dt, kSlideTau, log));
        CHECK(flatDist(a.pos, from) <= std::max(kSlideGain * dt * dt / 2, kSlideLeast * dt) + 1e-6);
        for (int k = 0; k < 5; ++k) CHECK(slideArrow(a, q, flatDist(a.pos, to), dt, kSlideTau, log));
        const PlacedArrow b = a;
        const size_t moves = log.shares.size();
        CHECK(b.sliding && b.speed > 0);
        CHECK(slideArrow(a, q, flatDist(a.pos, to), 0.0, kSlideTau, log));
        CHECK(same(a.pos, b.pos) && same(a.dir, b.dir) && a.speed == b.speed && a.sliding);
        CHECK(log.shares.size() == moves);
    }
}

// The same 4 m slide far out, from x = y = 16,000 m north-east (floats lie about a millimetre apart there), at each of
// the four frame rates: it arrives within 1.2 s, on its place exactly.
static void checkSlideFarOut() {
    using namespace probe;
    for (double fps : {30.0, 60.0, 120.0, 240.0}) {
        const double side = 4.0 / std::sqrt(2.0);
        const V3 from{16000.f, 16000.f, 0.f}, to{float(16000.0 + side), float(16000.0 + side), 0.f};
        const SlideRun s = slideRun(from, to, 1.0 / fps, kSlideTau);
        CHECK(!s.end.sliding && same(s.end.pos, to) && double(s.steps.size()) / fps <= 1.2);
    }
}

// The line of the follow tests: straight north along x = side, from 50 m south of the origin to 300 m north of it, a
// point every metre, the car at the origin.
static probe::RouteLine northAt(double side) {
    probe::RouteLine l{};
    for (int i = -50; i <= 300; ++i) probe::lineAdd(l, {float(side), float(i), 0.f});
    l.whole = true;
    return l;
}

// A run of arrows lying at the given places, pointing north, laid by props.
static probe::ArrowRun runAt(const std::vector<probe::V3>& at, SimProps& props) {
    probe::ArrowRun run;
    for (const probe::V3& p : at) {
        int prop = -1;
        CHECK(props.place({p, {0.f, 1.f, 0.f}}, &prop));
        run.arrows.push_back({p, {0.f, 1.f, 0.f}, prop, probe::kFadeSteps, false, 0.0, 0.0});
    }
    return run;
}

// Arrows held closely, as an arrow following a moving place sees them: holdArrows with the stretch 40 m ahead of the
// car held closely (the domino's rule, every aim granted), arrows 15 to 30 m ahead, every one of them on its place. The
// line `side(t)` metres to the east at the time t, stepped at fps for `until` seconds; after each step k, every arrow
// handed to look(k, t, the props, the arrow, how far it moved in the step (flat), how far it lies from its place).
template <class Side, class Look>
static void followRun(double fps, double until, Side side, Look look) {
    using namespace probe;
    const double dt = 1.0 / fps, tight = 40.0;
    SimProps props;
    ArrowRun run = runAt({{0.f, 15.f, 0.f}, {0.f, 20.f, 0.f}, {0.f, 25.f, 0.f}, {0.f, 30.f, 0.f}}, props);
    const auto stay = [](const LineSpot&) { return AtEnd::Stay; };
    for (int k = 1; k * dt <= until + 1e-9; ++k) {
        const double t = k * dt;
        const RouteLine line = northAt(side(t));
        const double me = project(line, {0.f, 0.f, 0.f}).along;
        const std::vector<PlacedArrow> before = run.arrows;
        props.nextStep();
        const Held h = holdArrows(run, line, me, kSlideDomino, tight, 5.f, dt, false, t, stay, props);
        CHECK(h.gaveUp == 0 && run.arrows.size() == before.size() && std::isinf(run.domino));
        checkSlideState(run);
        for (size_t j = 0; j < run.arrows.size() && j < before.size(); ++j) {
            const PlacedArrow& a = run.arrows[j];
            const double off = flatDist(a.pos, pointAlong(line, project(line, a.pos).along).pos);
            look(k, t, props, a, flatDist(a.pos, before[j].pos), off);
        }
    }
}

// Arrows held closely following a line that moves to the east at 0.01, 0.05, 0.2, 0.5, 1 and 2 m/s for 2 s and then
// stands, at 30, 60 and 144 fps. While the line moves faster than kSlideLeast, each arrow moves in every step from its
// first move on; at any speed it never lies further than v * tau + 1 cm behind its place, nor, while the line moves
// slower than kSlideLeast, more than kOnLine and one step's travel of the line; its speed never rises by more than
// kSlideGain * dt from one step to the next; it is aimed at most 1 + ceil(way / kAimAgain) times, way being how far the
// line moves; and once the line stands it arrives within 1 s and lies on its place: within kOnLine of it, which is on
// it for an arrow held closely (one nearer is not off, and stays). Every move comes after the arrow's first aim, and
// every slide ends within kAimAgain of where it was last aimed (SimProps).
static void checkFollowMotion() {
    using namespace probe;
    constexpr double moving = 2.0;
    for (double v : {0.01, 0.05, 0.2, 0.5, 1.0, 2.0})
        for (double fps : {30.0, 60.0, 144.0}) {
            const double dt = 1.0 / fps;
            std::map<int, double> speed;  // each arrow's speed in the last step
            std::map<int, int> aims, firstMove;
            followRun(fps, moving + 1.5, [&](double t) { return v * std::min(t, moving); },
                      [&](int k, double t, const SimProps& props, const PlacedArrow& a, double moved, double off) {
                          for (const auto& m : props.aims)
                              if (m.first == a.prop) ++aims[a.prop];
                          const bool was = props.wasMoved(a.prop);
                          if (was && !firstMove.count(a.prop)) firstMove[a.prop] = k;
                          if (v > kSlideLeast && t <= moving + 1e-9 && firstMove.count(a.prop)) CHECK(was);
                          CHECK(off <= v * kSlideTau + 0.01);
                          if (v < kSlideLeast && t <= moving + 1e-9) CHECK(off <= kOnLine + v * dt + 1e-6);
                          CHECK(moved / dt - speed[a.prop] <= kSlideGain * dt + 1e-6 / dt);
                          speed[a.prop] = moved / dt;
                          if (t >= moving + 1.0) CHECK(!a.sliding && off <= kOnLine + 1e-6);
                      });
            CHECK(firstMove.size() == 4 && aims.size() == 4);
            for (const auto& n : aims) CHECK(n.second >= 1 && n.second <= 1 + int(std::ceil(v * moving / kAimAgain)));
        }
}

// An arrow held closely following its place at 1 m/s for 1 s, at 30, 60 and 144 fps, when the place leaps 3 m, once
// onward and once back, and then stands: in the step its leapt place is aimed, the arrow starts anew from rest (its
// step is no longer than a slide's first: checkSlideMotion); its speed never rises by more than kSlideGain * dt from
// one step to the next; it is at rest in no step from its first move until it arrives; and it arrives, on its place
// exactly, within 1.2 s of the leap.
static void checkLeapMotion() {
    using namespace probe;
    constexpr double v = 1.0, leapAt = 1.0;
    for (double leap : {3.0, -3.0})
        for (double fps : {30.0, 60.0, 144.0}) {
            const double dt = 1.0 / fps;
            std::map<int, double> speed;
            std::map<int, int> firstMove, arrived;
            followRun(fps, leapAt + 2.0, [&](double t) { return t < leapAt - 1e-9 ? v * t : v * leapAt + leap; },
                      [&](int k, double t, const SimProps& props, const PlacedArrow& a, double moved, double off) {
                          (void)off;
                          if (props.wasMoved(a.prop) && !firstMove.count(a.prop)) firstMove[a.prop] = k;
                          if (std::fabs(t - leapAt) < dt / 2)
                              CHECK(moved <= std::max(kSlideGain * dt * dt / 2, kSlideLeast * dt) + 1e-6);
                          CHECK(moved / dt - speed[a.prop] <= kSlideGain * dt + 1e-6 / dt);
                          speed[a.prop] = moved / dt;
                          if (firstMove.count(a.prop) && !arrived.count(a.prop)) CHECK(props.wasMoved(a.prop));
                          if (t > leapAt && !a.sliding && !arrived.count(a.prop)) arrived[a.prop] = k;
                      });
            CHECK(arrived.size() == 4);
            for (const auto& n : arrived) CHECK(n.second * dt <= leapAt + 1.2);
        }
}

// Why arrows are given up (holdArrows' GivenUp), each in a case built for it: arrows 5 m apart on a straight line north
// (the car 10 m along it), every one starting at once (kSlideAtOnce). Far, the third of four arrows: 9 m to the east of
// its place (Distance); 2 m to the east of it, pointing 45 degrees away from the line (Turn); 4 m below a line that has
// no point on its level (Level); beyond the line's last point, which the end rule calls far (End). Each is said with
// how far it lies from its place and how far ahead of the car, and nothing goes in the first step; kRouteSettle later
// the far tail (it and the arrow after it) goes, and the reason is said again. The same through stepArrows (its end
// rule is offRoute's, which says far there too): its tick says all of it as holdArrows did. Alone: an arrow whose place
// lies within half the spacing of the one before it (landed), one whose chevron cannot be moved (unmoved), and one the
// end rule gives up, which is counted in gaveUp alone. gaveUp is the far tail's arrows and those given up alone.
static void checkGaveUpWhy() {
    using namespace probe;
    constexpr float spacing = 5.f;
    auto line = [](float east, float to) {
        RouteLine l{};
        for (float y = 0.f; y <= to; y += 1.f) lineAdd(l, {east, y, 0.f});
        l.whole = true;
        return l;
    };
    const double me = 10.0;
    auto ends = [](AtEnd past) {
        return [past](const LineSpot& s) { return s.last && s.off > kArrowOffRoute ? past : AtEnd::Stay; };
    };
    auto check = [&](const GivenUp& g, int gaveUp, Far reason, double by, double ahead, int tail) {
        CHECK(g.reason == reason && near(g.farBy, by, 1e-3) && near(g.farAhead, ahead, 1e-3));
        CHECK(g.tail == tail && gaveUp == tail && g.landed == 0 && g.unmoved == 0);
    };
    struct Case {
        Far reason;
        V3 third;  // where the third arrow lies (the others lie on the line)
        float to;  // the line's last point's y
        double by, ahead;
    };
    const Case cases[] = {{Far::Distance, {9.f, 30.f, 0.f}, 100.f, 9.0, 20.0},
                          {Far::Turn, {2.f, 30.f, 0.f}, 100.f, 2.0, 20.0},
                          {Far::Level, {0.f, 30.f, -4.f}, 100.f, 0.0, 20.0},
                          {Far::End, {0.f, 40.f, 0.f}, 30.f, 10.0, 30.0}};
    // A case's four arrows, laid by props: the third where the case says, the last beyond the line's end for End.
    auto arrowsOf = [](const Case& c, SimProps& props) {
        const float last = c.reason == Far::End ? 45.f : 35.f;
        ArrowRun run = runAt({{0.f, 20.f, 0.f}, {0.f, 25.f, 0.f}, c.third, {0.f, last, 0.f}}, props);
        if (c.reason == Far::Turn) run.arrows[2].dir = {0.70710678f, 0.70710678f, 0.f};
        return run;
    };
    for (const Case& c : cases) {
        SimProps props;
        const RouteLine l = line(0.f, c.to);
        ArrowRun run = arrowsOf(c, props);
        props.nextStep();
        Held h = holdArrows(run, l, me, kSlideAtOnce, 0.0, spacing, kTick, false, 0.0, ends(AtEnd::Far), props);
        check(h.given, h.gaveUp, c.reason, c.by, c.ahead, 0);
        CHECK(run.arrows.size() == 4 && run.leaving.empty());
        props.nextStep();
        h = holdArrows(run, l, me, kSlideAtOnce, 0.0, spacing, kTick, false, kRouteSettle, ends(AtEnd::Far), props);
        check(h.given, h.gaveUp, c.reason, c.by, c.ahead, 2);
        CHECK(run.arrows.size() == 2 && run.leaving.size() == 2);
        if (c.reason == Far::Level) CHECK(h.otherLevel && near(h.levelBy, 4.0, 1e-3));
        SimProps stepProps;  // the same through stepArrows, the car `me` along the line
        ArrowRun stepRun = arrowsOf(c, stepProps);
        for (double t : {0.0, kRouteSettle}) {
            stepProps.nextStep();
            const ArrowTick r = stepArrows(stepRun, l, kSlideAtOnce, 0.0, {0.f, float(me), 0.f}, spacing,
                                           float(kArrowReachDefault), kNose, false, t, stepProps);
            check(r.given, r.gaveUp, c.reason, c.by, c.ahead, t > 0 ? 2 : 0);
        }
    }
    {  // landed: the second arrow's place lies 2 m on from the first's, within half the spacing
        SimProps props;
        ArrowRun run = runAt({{0.f, 20.f, 0.f}, {0.f, 22.f, 0.f}}, props);
        props.nextStep();
        const Held h = holdArrows(run, line(3.5f, 100.f), me, kSlideAtOnce, 0.0, spacing, kTick, false, 0.0,
                                  ends(AtEnd::Far), props);
        CHECK(h.gaveUp == 1 && h.given.landed == 1 && h.given.unmoved == 0);
        CHECK(h.given.tail == 0 && h.given.reason == Far::None && run.arrows.size() == 1 && run.leaving.size() == 1);
    }
    {  // unmoved: the second arrow's chevron cannot be moved
        SimProps props;
        ArrowRun run = runAt({{0.f, 20.f, 0.f}, {0.f, 25.f, 0.f}}, props);
        props.stuck.insert(run.arrows[1].prop);
        props.nextStep();
        const Held h = holdArrows(run, line(3.5f, 100.f), me, kSlideAtOnce, 0.0, spacing, kTick, false, 0.0,
                                  ends(AtEnd::Far), props);
        CHECK(h.gaveUp == 1 && h.given.unmoved == 1 && h.given.landed == 0);
        CHECK(h.given.tail == 0 && h.given.reason == Far::None && run.arrows.size() == 1 && run.leaving.size() == 1);
    }
    {  // at an end: the second arrow lies beyond the line's last point, and the end rule gives it up
        SimProps props;
        ArrowRun run = runAt({{0.f, 20.f, 0.f}, {0.f, 40.f, 0.f}}, props);
        props.nextStep();
        const Held h = holdArrows(run, line(0.f, 30.f), me, kSlideAtOnce, 0.0, spacing, kTick, false, 0.0,
                                  ends(AtEnd::GiveUp), props);
        CHECK(h.gaveUp == 1 && h.given.landed == 0 && h.given.unmoved == 0);
        CHECK(h.given.tail == 0 && h.given.reason == Far::None && run.arrows.size() == 1 && run.leaving.size() == 1);
    }
}

// ---- fade in ----
// One step of stepArrows at the time `now`, at a frame rate of the test's own, with the Draw Distance row's default
// reach and the Lane Changes row's default domino.
static probe::ArrowTick stepAt(probe::ArrowRun& run, const probe::RouteLine& line, probe::V3 car, float spacing,
                               double nose, double now, SimProps& props) {
    props.nextStep();
    const probe::ArrowTick r = probe::stepArrows(run, line, probe::kSlideDomino, 0.0, car, spacing,
                                                 float(probe::kArrowReachDefault), nose, false, now, props);
    checkSlideState(run);
    checkGivenUp(r);
    return r;
}

// What a run's chevrons showed after the step before, by prop, the step their own rule gave them then, and the fades
// each has been told since it was laid.
struct FadeLog {
    std::map<int, int> was, rule, fades;
};

// The fade in of a run's chevrons after a step at the time t, dt after the step before, `rule` giving the step each
// one's own rule gives it (the front's, or its distance's for a hint): each shows the lesser of that and inStep of its
// age, at least 1. One laid in this step shows 1 at once and is told so; one laid before is told a fade exactly when
// its step changed, once. While it fades in and its rule's step does not fall, it shows no less than it did, and while
// that stays the same it rises evenly: by no more than kFadeSteps' share of dt over kFadeIn in a step, rounded up, and
// one for the clock's rounding. From kFadeIn after it was laid it shows its rule's step. One fade in is told kFadeSteps
// times at most.
template <class Rule>
static void checkFadingIn(const std::vector<probe::PlacedArrow>& run, const SimProps& props, double t, double dt,
                          Rule rule, FadeLog& log) {
    using namespace probe;
    const int rise = int(std::ceil(dt / kFadeIn * kFadeSteps)) + 1;
    FadeLog next;
    for (const PlacedArrow& a : run) {
        const int r = rule(a);
        const int told = int(std::count_if(props.faded.begin(), props.faded.end(),
                                           [&](const std::pair<int, int>& f) { return f.first == a.prop; }));
        const double age = t - a.laid;
        CHECK(a.step == std::min(r, inStep(age)) && a.step >= 1 && told <= 1);
        if (age >= kFadeIn) CHECK(a.step == r);
        const bool fresh = std::find(props.placed.begin(), props.placed.end(), a.prop) != props.placed.end();
        int fades = told;
        if (fresh) {
            CHECK(a.laid == t && a.step == 1 && told == 1);
        } else if (log.was.count(a.prop)) {
            const int was = log.was[a.prop], wasRule = log.rule[a.prop];
            fades += log.fades[a.prop];
            CHECK((told == 1) == (a.step != was));
            if (age - dt < kFadeIn && r >= wasRule) CHECK(a.step >= was);
            if (age - dt < kFadeIn && r == wasRule) CHECK(a.step - was <= rise);
        } else {
            CHECK(false);  // every arrow was out in the step before, or laid in this one
        }
        if (age < kFadeIn + dt) CHECK(fades <= kFadeSteps);
        next.was[a.prop] = a.step;
        next.rule[a.prop] = r;
        next.fades[a.prop] = fades;
    }
    log = next;
}

// checkFadingIn on the arrows at `fps` frames a second, the car's front `nose` ahead of its origin, along a straight
// route north from kO. First the car stands 3 m to the right of the route for a second while the line is laid and
// fades in: nothing but placing and fades happens, and once every arrow has faded in, nothing at all; at kNose the
// first arrow lies within the front's fade from the step it is laid in, and shows that fade's step once it has faded
// in. Then the car drives north at 20 m/s for 6 s, and arrows laid at the far end fade in as the first ones did.
static void checkFadeIn(double fps, double nose) {
    using namespace probe;
    const double dt = 1.0 / fps;
    const std::vector<V3> pts = straightRoute(0.f, 1000);
    RouteLine line{};
    ArrowRun run;
    SimProps props;
    FadeLog log;
    auto front = [nose](V3 car) {
        return [nose, car](const PlacedArrow& a) { return fadeStep(aheadOf(a, car) - nose); };
    };
    int k = 0, withinFront = 0;
    double lastLaid = 0;
    for (; k * dt < 1.0; ++k) {
        const V3 car = carNorth(5.0);
        readBehind(pts, 5.0, line);
        stepAt(run, line, car, 5.f, nose, k * dt, props);
        CHECK(props.hid.empty() && props.moved.empty() && props.calls() == props.placed.size() + props.faded.size());
        checkFadingIn(run.arrows, props, k * dt, dt, front(car), log);
        for (int p : props.placed) {
            lastLaid = k * dt;
            const PlacedArrow* a = byProp(run.arrows, p);
            if (a && fadeStep(aheadOf(*a, car) - nose) < kFadeSteps) ++withinFront;
        }
        if (k * dt - lastLaid > kFadeIn + dt / 2) CHECK(props.calls() == 0);
    }
    CHECK(run.arrows.size() >= 30 && (withinFront > 0) == (nose > 0) && lastLaid < 0.5);
    if (!run.arrows.empty()) CHECK(run.arrows.front().step == fadeStep(kArrowFirst - nose));
    const double t0 = k * dt;
    int laid = 0;
    for (; k * dt < t0 + 6.0; ++k) {
        const double y = 5.0 + 20.0 * (k * dt - t0);
        const V3 car = carNorth(y);
        readBehind(pts, y, line);
        stepAt(run, line, car, 5.f, nose, k * dt, props);
        CHECK(props.moved.empty() && run.leaving.empty());
        checkFadingIn(run.arrows, props, k * dt, dt, front(car), log);
        laid += int(props.placed.size());
    }
    CHECK(laid >= 20);
}

// A hairpin: north from kO for 40 m, a point every 2 m; round to the left on a half circle 10 m across; then south
// for 340 m, 10 m to the left of the way north, a point every 2 m.
static std::vector<probe::V3> hairpin() {
    std::vector<probe::V3> v;
    for (int y = 0; y < 40; y += 2) v.push_back({kO.x, kO.y + float(y), kO.z});
    for (int i = 0; i <= 8; ++i)
        v.push_back({float(kO.x - 5.0 + 5.0 * std::cos(kPi * i / 8)), float(kO.y + 40.0 + 5.0 * std::sin(kPi * i / 8)),
                     kO.z});
    for (int y = 38; y >= -300; y -= 2) v.push_back({kO.x - 10.f, kO.y + float(y), kO.z});
    return v;
}

// A line laid afresh on the hairpin, at `nose`, the car standing on the way north 10 m from its start: the arrows on
// the way south that lie north of the car have their planes behind it, and are neither passed nor set to 0 by the
// front's rule, which ends before them: every arrow that points south (on the way south, or on the half circle's
// second half) shows its fade in's step alone, up to kFadeSteps, where it stays, and every other arrow the lesser of
// the front's step and its fade in's; no fade is to 0. Then the car drives the route at 10 m/s, round the hairpin and
// 140 m south: in every step the front's rule takes the arrows it reaches, from the first up to the first it shows
// fully, each showing the lesser of the front's step and its fade in's.
static void checkFadeInBend(double nose) {
    using namespace probe;
    RouteLine line{};
    for (const V3& p : hairpin()) lineAdd(line, p);
    line.whole = true;
    ArrowRun run;
    SimProps props;
    V3 car{kO.x, kO.y + 10.f, kO.z + 0.7f};
    int behind = 0;
    for (int k = 0; k < 60; ++k) {
        step(run, line, car, 5.f, nose, props);
        const double t = props.now * kTick;
        CHECK(props.hid.empty() && props.moved.empty() && run.leaving.empty());
        for (const auto& f : props.faded) CHECK(f.second > 0);
        behind = 0;
        for (const PlacedArrow& a : run.arrows) {
            const int byFront = fadeStep(aheadOf(a, car) - nose);
            CHECK(a.step == (a.dir.y < 0 ? inStep(t - a.laid) : fadedIn(byFront, a, t)));
            if (a.pos.x == kO.x - 10.f && a.pos.y > car.y) {
                ++behind;
                CHECK(byFront == 0 && a.step >= 1 && (t - a.laid < kFadeIn || a.step == kFadeSteps));
            }
        }
    }
    CHECK(behind >= 4 && run.arrows.size() >= 30);
    const double s0 = project(line, car).along;
    for (int k = 1; k * kTick * 10.0 <= 40.0 - 10.0 + 5.0 * kPi + 140.0; ++k) {
        car = pointAlong(line, s0 + k * kTick * 10.0).pos;
        car.z += 0.7f;
        step(run, line, car, 5.f, nose, props);
        const double t = props.now * kTick;
        for (const PlacedArrow& a : run.arrows) {
            const int byFront = fadeStep(aheadOf(a, car) - nose);
            CHECK(a.step == fadedIn(byFront, a, t));
            if (byFront == kFadeSteps) break;
        }
    }
    CHECK(car.x == kO.x - 10.f && car.y < kO.y - 90.f);
}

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
// A line through pts, as lineAdd keeps them.
static probe::RouteLine lineThrough(const std::vector<probe::V3>& pts, bool whole = true) {
    probe::RouteLine l{};
    for (const probe::V3& p : pts) probe::lineAdd(l, p);
    l.whole = whole;
    return l;
}

// The turn from the piece a to b to the piece b to c, in degrees, to the left positive.
static double turnAt(const probe::V3& a, const probe::V3& b, const probe::V3& c) {
    const double from = std::atan2(double(b.y) - a.y, double(b.x) - a.x), to = std::atan2(double(c.y) - b.y, double(c.x) - b.x);
    return std::remainder(to - from, 2 * kPi) * 180.0 / kPi;
}

// The angle between two flat directions, in degrees.
static double apart(const probe::V3& a, const probe::V3& b) {
    return std::fabs(std::remainder(std::atan2(double(b.y), double(b.x)) - std::atan2(double(a.y), double(a.x)), 2 * kPi)) * 180.0 / kPi;
}

// A route as the game draws one, flat: from `back` metres south of kO northwards, in straight pieces and arcs with a
// point every `step` metres along each and at its end; a corner turns the way on at the last point.
struct Pen {
    std::vector<probe::V3> pts;
    double x, y, h = kPi / 2;
    explicit Pen(double back = 0) : pts{{kO.x, float(kO.y - back), kO.z}}, x(kO.x), y(kO.y - back) {}
    // len metres, turning `deg` degrees in all on the way (to the left positive; 0: straight).
    Pen& go(double len, double deg, double step) {
        const double x0 = x, y0 = y, h0 = h, c = deg * kPi / 180.0 / len;
        for (double u = std::min(step, len);; u = std::min(u + step, len)) {
            x = c == 0 ? x0 + u * std::cos(h0) : x0 + (std::sin(h0 + c * u) - std::sin(h0)) / c;
            y = c == 0 ? y0 + u * std::sin(h0) : y0 + (std::cos(h0) - std::cos(h0 + c * u)) / c;
            h = h0 + c * u;
            pts.push_back({float(x), float(y), kO.z});
            if (u >= len) return *this;
        }
    }
    Pen& corner(double deg) {
        h += deg * kPi / 180.0;
        return *this;
    }
};

// The route of the steadiness and drive tests: 120 m north, a point every 14 m; a 90 degree corner to the right; 70 m
// east; an S bend, 90 degrees to the left and 90 to the right on 25 m arcs, a point every 4 m; 150 m east.
static std::vector<probe::V3> turnsRoute() {
    Pen p;
    p.go(120, 0, 14).corner(-90).go(70, 0, 14).go(25 * kPi / 2, 90, 4).go(25 * kPi / 2, -90, 4).go(150, 0, 14);
    return p.pts;
}

// smoothLine. A straight comes back as it was: every point on it, its height too, 1 m apart but for the last
// kSmoothHalf steps (where the route's last point, nearer than a step, weighs more), the same length within a
// millimetre. A 90 degree corner, wherever it falls between the 1 m points: no point further than 2 m from the route,
// the pieces turning one way only and by 12.7 degrees at most from one to the next (12.68 with the corner on a point;
// the tests' points are floats some 4 km out, which add a few hundredths), and 10 m before and after the corner the
// route itself; with the corner on a point it is cut by 1.48 m (2.1 m from the corner point). A single 45 degree step:
// turned over 16 m, cut by 1.05 m. Two 45 degree steps 10 m apart: one sweep, every piece from the first that turns to
// the last turning the same way. A bend of 100 m radius: cut by 8 cm. z is smoothed with x and y. The two ends are
// exact for every line; whole is carried. Fewer than two points: nothing; shorter than a step: the two points. A part
// between whole metres along the route is the whole route's smoothed points there, exactly, and one between any two
// places lies within 5 cm of it. A part ending between two steps ends exactly at hi, and a part's work holds no more
// than smoothPoints of its length and 2 kSmoothHalf.
static void checkSmooth() {
    using namespace probe;
    RouteLine out{};
    std::vector<V3> work;
    auto ends = [&](const RouteLine& raw) { CHECK(same(out.pts.front(), raw.pts.front()) && same(out.pts.back(), raw.pts.back())); };

    std::vector<V3> s;  // a straight, rising 3 cm a metre, in uneven pieces
    const double pieces[] = {7, 15, 11, 9, 13, 14, 3.3};
    double u = 0;
    for (int k = 0; u < 150; u += pieces[k++ % 7]) s.push_back({float(kO.x + 0.6 * u), float(kO.y + 0.8 * u), float(kO.z + 0.03 * u)});
    const RouteLine straight = lineThrough(s);
    smoothLine(straight, out, work);
    ends(straight);
    CHECK(near(lineLength(out), lineLength(straight), 1e-3) && out.whole);
    CHECK(out.pts.size() + 1 >= smoothPoints(lineLength(straight)) && out.pts.size() <= smoothPoints(lineLength(straight)));
    for (size_t i = 0; i < out.pts.size(); ++i) {
        const LineSpot q = project(straight, out.pts[i]);
        CHECK(q.off <= 2e-3 && near(out.pts[i].z, kO.z + 0.03 * q.along, 1e-3));
        if (i > 0 && out.at[i] < lineLength(out) - kSmoothHalf - 1) CHECK(near(out.at[i] - out.at[i - 1], 1.0, 1e-3));
    }

    for (double phase : {0.0, 0.25, 0.5, 0.75}) {
        Pen p(phase);
        const RouteLine raw = lineThrough(p.go(60 + phase, 0, 12).corner(-90).go(60, 0, 12).pts);
        const V3 corner{kO.x, kO.y + 60.f, kO.z};
        smoothLine(raw, out, work);
        ends(raw);
        double cut = 0, fromCorner = 1e9, turnMost = 0;
        for (size_t i = 0; i < out.pts.size(); ++i) {
            const LineSpot q = project(raw, out.pts[i]);
            cut = std::max(cut, q.off);
            fromCorner = std::min(fromCorner, flatDist(out.pts[i], corner));
            if (std::fabs(q.along - (60 + phase)) >= 10) CHECK(q.off <= 2e-3);
            if (i == 0 || i + 1 == out.pts.size()) continue;
            const double t = turnAt(out.pts[i - 1], out.pts[i], out.pts[i + 1]);
            CHECK(t <= 0.1 && t >= -12.75);
            turnMost = std::max(turnMost, -t);
        }
        CHECK(cut <= 2.0);
        if (phase == 0) CHECK(near(cut, 1.481, 0.005) && near(fromCorner, 2.095, 0.005) && near(turnMost, 12.68, 0.03));
    }

    {
        const RouteLine raw = lineThrough(Pen().go(50, 0, 10).corner(-45).go(50, 0, 10).pts);
        smoothLine(raw, out, work);
        ends(raw);
        double cut = 0, from = -1, to = -1;
        for (size_t i = 0; i < out.pts.size(); ++i) {
            cut = std::max(cut, project(raw, out.pts[i]).off);
            if (i == 0 || i + 1 == out.pts.size() || turnAt(out.pts[i - 1], out.pts[i], out.pts[i + 1]) > -0.1) continue;
            if (from < 0) from = project(raw, out.pts[i]).along;
            to = project(raw, out.pts[i]).along;
        }
        CHECK(near(cut, 1.048, 0.005) && to - from <= 16.0 + 1e-3 && to - from > 15.0);
    }
    for (double phase : {0.0, 0.5}) {
        const RouteLine raw = lineThrough(Pen(phase).go(50 + phase, 0, 10).corner(-45).go(10, 0, 10).corner(-45).go(50, 0, 10).pts);
        smoothLine(raw, out, work);
        ends(raw);
        std::vector<double> t;
        for (size_t i = 1; i + 1 < out.pts.size(); ++i) t.push_back(turnAt(out.pts[i - 1], out.pts[i], out.pts[i + 1]));
        const auto turning = [](double d) { return d < -0.1; };
        const size_t from = size_t(std::find_if(t.begin(), t.end(), turning) - t.begin());
        const size_t to = t.size() - size_t(std::find_if(t.rbegin(), t.rend(), turning) - t.rbegin());
        CHECK(from < to && std::all_of(t.begin() + std::ptrdiff_t(from), t.begin() + std::ptrdiff_t(to), turning));
        CHECK(std::none_of(t.begin(), t.end(), [](double d) { return d > 0.1; }));
    }
    {
        const RouteLine raw = lineThrough(Pen().go(150, 150 / 100.0 * 180 / kPi, 4).pts);  // centred 100 m west of kO
        smoothLine(raw, out, work);
        ends(raw);
        double cut = 0;
        for (size_t i = 20; i + 20 < out.pts.size(); ++i)
            cut = std::max(cut, 100.0 - std::hypot(double(out.pts[i].x) - (kO.x - 100.0), double(out.pts[i].y) - kO.y));
        CHECK(near(cut, 0.079, 0.005));
    }

    {  // flat for 30 m, then rising 20 cm a metre: the middle point there takes a share of the rise
        std::vector<V3> r;
        for (int k = 0; k <= 6; ++k) r.push_back({kO.x, kO.y + 10.f * float(k), kO.z + 2.f * float(std::max(k - 3, 0))});
        const RouteLine raw = lineThrough(r, false);
        smoothLine(raw, out, work);
        ends(raw);
        CHECK(!out.whole && out.pts.size() == 61);
        CHECK(near(out.pts[20].z, kO.z, 1e-4) && near(out.pts[30].z - kO.z, 0.2 * 120 / 81, 1e-3) && near(out.pts[40].z - kO.z, 2.0, 1e-3));
        for (const V3& q : out.pts) CHECK(project(raw, q).off <= 2e-3);
    }

    RouteLine raw = lineThrough({kO});
    out.whole = true;
    smoothLine(raw, out, work);
    CHECK(out.pts.empty() && out.at.empty() && !out.whole);
    smoothLine(RouteLine{}, out, work);
    CHECK(out.pts.empty() && out.at.empty() && !out.whole);
    raw = lineThrough({kO, {kO.x + 0.6f, kO.y, kO.z + 0.1f}});
    smoothLine(raw, out, work);
    CHECK(out.pts.size() == 2 && out.whole && near(lineLength(out), 0.6, 1e-4));
    ends(raw);

    raw = lineThrough(Pen().go(60, 0, 12).corner(-90).go(60, 0, 12).pts);
    RouteLine whole{};
    smoothLine(raw, whole, work);
    smoothLine(raw, out, work, 20, 75);
    CHECK(out.pts.size() == 56 && !out.whole);
    for (size_t i = 0; i < out.pts.size(); ++i) CHECK(same(out.pts[i], whole.pts[20 + i]));
    smoothLine(raw, out, work, 100);
    CHECK(out.pts.size() == whole.pts.size() - 100 && out.whole);
    for (size_t i = 0; i < out.pts.size(); ++i) CHECK(same(out.pts[i], whole.pts[100 + i]));
    smoothLine(raw, out, work, 23.4, 63.3);
    CHECK(out.pts.size() == smoothPoints(63.3 - 23.4) && !out.whole && near(project(whole, out.pts[0]).along, 23.4, 1e-3));
    for (const V3& q : out.pts) CHECK(project(whole, q).off <= 0.05);
    smoothLine(lineThrough(straightRoute(0.f)), out, work, 0.0, 63.3);
    CHECK(near(out.pts.back().y, kO.y + 63.3, 1e-3));
    smoothLine(lineThrough(straightRoute(0.f)), out, work, 100.0, 140.0);
    CHECK(work.size() <= smoothPoints(40.0) + 2 * size_t(kSmoothHalf));
}

// keepBehind, along the straight route, a point every 10 m: what the game trimmed is kept back to the last point
// kStepBehind (56 m) or more behind the car; nothing when the route was laid again or turned round, or when there was
// no line before; with this tick's route empty or a single point, only that; at most kArrowReadMax points. lineAhead
// with the car 30 m past the route's end makes its last kLineBehind, and with the car 30 m before its start, reach and
// kArrowReadBeyond from its first point.
static void checkKeepBehind() {
    using namespace probe;
    const std::vector<V3> pts = straightRoute(0.f);
    auto from = [&](size_t first, size_t end) {  // the route's points first to end, not the whole route
        return lineThrough(std::vector<V3>(pts.begin() + std::ptrdiff_t(first), pts.begin() + std::ptrdiff_t(end)), false);
    };
    auto equal = [](const RouteLine& a, const RouteLine& b) {
        return a.pts.size() == b.pts.size() && a.whole == b.whole && std::equal(a.pts.begin(), a.pts.end(), b.pts.begin(), same);
    };
    RouteLine out{};
    const RouteLine was = from(0, 21);
    CHECK(kStepBehind == 56.0);
    keepBehind(was, from(2, 21), {kO.x, kO.y + 12.f, kO.z}, out);  // back to 44 m before the line: from its first point
    CHECK(equal(out, was));
    const RouteLine again = out;
    keepBehind(again, from(3, 21), {kO.x, kO.y + 14.f, kO.z}, out);
    CHECK(equal(out, was));
    keepBehind(was, from(3, 21), {kO.x + 3.f, kO.y + 67.f, kO.z}, out);  // 11 m along: from the point at 10 m
    CHECK(equal(out, from(1, 21)));
    keepBehind(was, from(3, 21), {kO.x + 3.f, kO.y + 65.f, kO.z}, out);  // 9 m along: from the point at 0 m
    CHECK(equal(out, was));
    keepBehind(was, from(2, 21), {kO.x, kO.y + 83.f, kO.z}, out);  // the game's first point is 63 m behind the car
    CHECK(equal(out, from(2, 21)));
    RouteLine now = from(2, 41);
    now.whole = true;
    keepBehind(was, now, {kO.x, kO.y + 12.f, kO.z}, out);
    CHECK(out.whole && out.pts.size() == 41 && same(out.pts[0], pts[0]));
    const std::vector<V3> moved = straightRoute(3.5f);
    now = lineThrough(std::vector<V3>(moved.begin() + 2, moved.end()), false);
    keepBehind(was, now, {kO.x, kO.y + 12.f, kO.z}, out);  // laid again
    CHECK(equal(out, now));
    now = lineThrough({pts[3], pts[2], pts[1]}, false);  // turned round
    keepBehind(was, now, {kO.x, kO.y + 12.f, kO.z}, out);
    CHECK(equal(out, now));
    keepBehind(RouteLine{}, from(2, 21), {kO.x, kO.y + 12.f, kO.z}, out);
    CHECK(equal(out, from(2, 21)));
    keepBehind(was, RouteLine{}, {kO.x, kO.y + 12.f, kO.z}, out);
    CHECK(out.pts.empty());
    keepBehind(was, lineThrough({pts[2]}, false), {kO.x, kO.y + 12.f, kO.z}, out);
    CHECK(out.pts.size() == 1 && same(out.pts[0], pts[2]));
    std::vector<V3> dense;
    for (int k = 0; k < 400; ++k) dense.push_back({kO.x, kO.y + 0.1f * float(k), kO.z});
    const RouteLine all = lineThrough(dense, false);
    keepBehind(all, lineThrough(std::vector<V3>(dense.begin() + 300, dense.end()), false), kO, out);
    CHECK(out.pts.size() == size_t(kArrowReadMax) + 100 && same(out.pts[0], dense[300 - kArrowReadMax]));
    {
        RouteLine kept{}, eased{}, ahead{};
        std::vector<V3> work;
        const RouteLine now = lineThrough(pts, false);
        lineAhead(RouteLine{}, now, {kO.x, kO.y + 430.f, kO.z}, 200.f, kept, eased, ahead, work);
        CHECK(near(lineLength(ahead), kLineBehind, 1e-2));
        lineAhead(RouteLine{}, now, {kO.x, kO.y - 30.f, kO.z}, 200.f, kept, eased, ahead, work);
        CHECK(near(lineLength(ahead), 200.0 + kArrowReadBeyond, 1e-2));
    }
}

// The smoothed line's steadiness: the turns route with its head cut 0.37 m further each time, 200 times, from 70 m on
// (so the cut passes the corner), and with tails of different length. Every point of each smoothed line more than 9 m
// from both its ends lies within 5 cm of the uncut route's smoothed line. And the way the hints' stretch is smoothed, a
// part of the whole route from the cut on: every point of it.
static void checkSmoothSteady() {
    using namespace probe;
    const std::vector<V3> pts = turnsRoute();
    const RouteLine full = lineThrough(pts);
    CHECK(full.pts.size() == pts.size());
    RouteLine first{}, out{};
    std::vector<V3> work;
    smoothLine(full, first, work);
    for (int k = 1; k <= 200; ++k) {
        const double cut = 70.0 + 0.37 * k;
        const size_t end = pts.size() - 2 * size_t(k % 7);
        RouteLine raw{};
        lineAdd(raw, pointAlong(full, cut).pos);
        for (size_t i = 0; i < end; ++i)
            if (full.at[i] > cut) lineAdd(raw, pts[i]);
        raw.whole = end == pts.size();
        smoothLine(raw, out, work);
        CHECK(out.whole == raw.whole);
        double most = 0;
        for (size_t i = 0; i < out.pts.size(); ++i)
            if (out.at[i] > 9.0 && out.at[i] < lineLength(out) - 9.0) most = std::max(most, project(first, out.pts[i]).off);
        CHECK(most <= 0.05);
        smoothLine(full, out, work, cut, cut + 150.0 + 3.0 * (k % 7));
        most = 0;
        for (const V3& p : out.pts) most = std::max(most, project(first, p).off);
        CHECK(most <= 0.05);
    }
}

// A drive along the turns route with the line made as the plugin makes it (lineAhead): the car 1 m to the right of the
// smoothed route, 0.5 m a step, the game trimming the route's head every step, for 40 steps to the last point 1 m or more
// behind the car, then for 40 to the first one 2 m or more ahead of it, and so on. No arrow ever slides or is given up,
// every arrow laid is passed, and the line never has more than kAheadPoints points (its work 2 kSmoothHalf more). Two
// neighbouring arrows differ in direction by no more than the turn the steady smoothed route makes over the spacing and
// 2 m (an arrow points along the 1 m piece it lies on, whose ends fall where the line's first point puts them): 64
// degrees 3 m apart, 74 at 5 m, 86 at 8 m and 89 at 10 m, where the game's corner turns two of them 90 degrees at once.
static void checkSmoothDrive(float spacing, double nose) {
    using namespace probe;
    const std::vector<V3> pts = turnsRoute();
    const RouteLine full = lineThrough(pts);
    RouteLine steady{}, raw{}, kept{}, was{}, eased{}, ahead{};
    std::vector<V3> work;
    smoothLine(full, steady, work);
    double bound = 0;
    for (size_t v = 1; v + 1 < steady.pts.size(); ++v) {
        double turn = 0;
        for (size_t u = v; u + 1 < steady.pts.size() && steady.at[u] <= steady.at[v] + spacing + 2.0; ++u)
            turn += std::fabs(turnAt(steady.pts[u - 1], steady.pts[u], steady.pts[u + 1]));
        bound = std::max(bound, turn);
    }
    CHECK(bound < 90.0);
    ArrowRun run;
    SimProps props;
    size_t first = 0;
    int placed = 0, passed = 0;
    double most = 0;
    const float reach = kArrowReachDefault;
    for (int k = 0; 10.0 + 0.5 * k + nose < lineLength(steady) - 1.0; ++k) {
        const LinePoint c = pointAlong(steady, 10.0 + 0.5 * k);
        const V3 car{c.pos.x + c.dir.y, c.pos.y - c.dir.x, c.pos.z + 0.7f};
        const double me = project(full, car).along;
        const bool ahead2 = (k / 40) % 2 == 1;
        while (first + 2 < pts.size() && (ahead2 ? full.at[first] < me + 2.0 : full.at[first + 1] <= me - 1.0)) ++first;
        readLine(pts, first, raw, reach);
        std::swap(kept, was);
        lineAhead(was, raw, car, reach, kept, eased, ahead, work);
        CHECK(ahead.pts.size() <= kAheadPoints && work.size() <= kAheadPoints + 2 * kSmoothHalf);
        const ArrowTick r = step(run, ahead, car, spacing, nose, props, reach);
        CHECK(r.gaveUp == 0 && r.sliding == 0 && r.distant == 0 && props.moved.empty() && run.leaving.empty() && run.farSince < 0);
        placed += r.placed;
        passed += r.passed;
        for (size_t i = 1; i < run.arrows.size(); ++i) most = std::max(most, apart(run.arrows[i - 1].dir, run.arrows[i].dir));
    }
    CHECK(most <= bound && most > 0);
    CHECK(placed == passed + int(run.arrows.size()) && passed > int((lineLength(steady) - 40.0) / spacing));
}

// ---- Lead Me Back ----
// A bend to the left of `radius` metres from kO, heading north there, a point every `step` radians, over `turn` radians.
static std::vector<probe::V3> leftBend(double radius, double step, double turn) {
    std::vector<probe::V3> v;
    for (int i = 0; i * step <= turn + 1e-9; ++i)
        v.push_back({float(kO.x - radius + radius * std::cos(i * step)), float(kO.y + radius * std::sin(i * step)), kO.z});
    return v;
}

// sideOf: left (positive) and right of a straight line, before its first point and beyond its last (to the end segment
// extended), and of a bend of 100 m radius, where its left is towards the bend's middle. At a corner's outside, the
// distance from the corner itself.
static void checkSideOf() {
    using namespace probe;
    const RouteLine straight = lineThrough(straightRoute(0.f));
    double along = 0;
    V3 dir{};
    CHECK(near(sideOf(straight, {kO.x - 3.f, kO.y + 25.f, kO.z}, &along, &dir), 3.0, 1e-3) && near(along, 25.0, 1e-3) && dir.y == 1.f);
    CHECK(near(sideOf(straight, {kO.x + 2.f, kO.y + 30.f, kO.z + 5.f}, &along, nullptr), -2.0, 1e-3) && near(along, 30.0, 1e-3));
    CHECK(near(sideOf(straight, {kO.x - 3.f, kO.y - 20.f, kO.z}, &along, nullptr), 3.0, 1e-3) && near(along, -20.0, 1e-3));
    CHECK(near(sideOf(straight, {kO.x + 1.5f, kO.y + 430.f, kO.z}, nullptr, nullptr), -1.5, 1e-3));
    const std::vector<V3> arc = leftBend(100.0, 0.05, 3.0);
    const RouteLine bend = lineThrough(arc);
    const V3 mid{kO.x - 100.f, kO.y, kO.z};
    for (size_t i = 1; i + 1 < arc.size(); ++i)
        for (double side : {3.0, -4.0}) {
            const double a = double(i) * 0.05;
            const V3 p{float(mid.x + (100.0 - side) * std::cos(a)), float(mid.y + (100.0 - side) * std::sin(a)), kO.z};
            CHECK(near(sideOf(bend, p, &along, &dir), side, 0.01) && near(along, bend.at[i], 0.1));
        }
    for (bool last : {false, true}) {  // 20 m before the first point and beyond the last, 3 m to the left
        const V3 a = last ? arc[arc.size() - 2] : arc[0], b = last ? arc.back() : arc[1], from = last ? b : a;
        const double len = flatDist(a, b), ux = (double(b.x) - a.x) / len, uy = (double(b.y) - a.y) / len, s = last ? 20.0 : -20.0;
        const V3 p{float(from.x + s * ux - 3.0 * uy), float(from.y + s * uy + 3.0 * ux), kO.z};
        CHECK(near(sideOf(bend, p, &along, nullptr), 3.0, 1e-3) && near(along, last ? lineLength(bend) + 20.0 : -20.0, 1e-3));
    }
    const RouteLine ell = lineThrough({kO, V3{kO.x + 10, kO.y, kO.z}, V3{kO.x + 10, kO.y + 10, kO.z}});
    CHECK(near(sideOf(ell, V3{kO.x + 12, kO.y - 2, kO.z}, nullptr, nullptr), -std::hypot(2.0, 2.0), 1e-3));
}

// turnWithin: nothing on a straight; 5.7 degrees over 10 m on a bend of 100 m radius (a point every metre, taken at the
// middles of its pieces, where the direction is the piece's own); well over kNudgeBend at a junction corner of the
// smoothed kind, and nothing over the stretch before the smoothing reaches it; nothing over a stretch shorter than
// `over`, counted within the line where it reaches before the line's start or beyond its end; as the stretch's end
// moves on into the corner, never stepping (by more than kTurnStepMost a centimetre, the corner turning 11.25 degrees a
// metre at its steepest), and growing, never falling, until it is three times kNudgeBend (beyond, the largest angle
// lies between the points taken every kSmoothStep, and may fall back a little).
constexpr double kTurnStepMost = 0.2;
static void checkTurnWithin() {
    using namespace probe;
    CHECK(turnWithin(lineThrough(straightRoute(0.f)), 0, 400, kNudgeBendOver) < 1e-3);
    const RouteLine bend = lineThrough(leftBend(100.0, 0.01, 2.0));
    CHECK(near(turnWithin(bend, 0.5, lineLength(bend) - 0.5, kNudgeBendOver), 5.73, 0.05));
    CHECK(near(turnWithin(bend, 20.5, 40.5, kNudgeBendOver), 5.73, 0.05) && turnWithin(bend, 20.5, 29.5, kNudgeBendOver) == 0);
    RouteLine corner{};
    std::vector<V3> work;
    smoothLine(lineThrough({kO, {kO.x, kO.y + 100.f, kO.z}, {kO.x + 100.f, kO.y + 100.f, kO.z}}), corner, work);
    CHECK(turnWithin(corner, 0, lineLength(corner), kNudgeBendOver) > 45.0 && turnWithin(corner, 0, 85, kNudgeBendOver) < 1e-3);
    double was = 0;
    for (double to = 85; to <= 110; to += 0.01) {
        const double now = turnWithin(corner, 3.3, to, kNudgeBendOver);
        if (was < 3.0 * kNudgeBend) CHECK(now >= was - 1e-9);
        CHECK(std::fabs(now - was) <= kTurnStepMost);
        was = now;
    }
    CHECK(was > 45.0);
    CHECK(turnWithin(bend, -5.0, 8.0, kNudgeBendOver) == 0 && turnWithin(bend, lineLength(bend) - 5.0, lineLength(bend) + 10.0, kNudgeBendOver) == 0);
}

// A straight road north for the nudge watch's tests, a point every 10 m from 100 m behind kO, `routeLeft` metres to the
// left of kO; and the car y metres north of kO and `left` metres to the left of it.
static probe::RouteLine northRoad(double routeLeft) {
    std::vector<probe::V3> pts;
    for (int i = -10; i <= 300; ++i) pts.push_back({float(kO.x - routeLeft), kO.y + 10.f * float(i), kO.z});
    return lineThrough(pts);
}
static probe::V3 carLeft(double y, double left) { return {float(kO.x - left), float(kO.y + y), kO.z + 0.7f}; }

// One tick of the nudge watch, checking what must always hold: the line is never bent beyond the car (off is at most
// the car's distance from the route less kNudgeFrom) and is bent to the car's side; the stretch is full and a lead back
// within kNudgeBackLeast to kNudgeBackMost; a jump is one of kJumpLeast to kJumpMost.
static probe::Nudge nudged(probe::NudgeWatch& w, const probe::RouteLine& route, probe::V3 car, double now) {
    using namespace probe;
    const double side = sideOf(route, car, nullptr, nullptr);
    const Nudge n = nudgeStep(w, route, car, now);
    CHECK(std::fabs(n.off) <= std::max(std::fabs(side) - kNudgeFrom, 0.0) + 1e-9 && n.off * side >= 0);
    CHECK(n.full == kNudgeFull && n.back >= n.full + kNudgeBackLeast - 1e-9 && n.back <= n.full + kNudgeBackMost + 1e-9);
    CHECK(n.jumped == 0 || (std::fabs(n.jumped) >= kJumpLeast && std::fabs(n.jumped) <= kJumpMost));
    return n;
}

// nudgeStep. A new watch, whatever it held: no nudge, no jump, the watch taking the car, the time and the side; a route
// of fewer than two points: none, and the watch untouched. The amount: the car at 20 m/s along a straight route, held
// 0.5, 1, 1.005, 2, 4, 6, 7, 8 and 10 m to its left: off 0, 0, 0, 1, 3, 5, 2.5, 0 and 0 from the second tick on (each 0
// exact: under kNudgeLeast is none), and the same to the right, negative. The car moving from the route to 10 m aside
// at 1 m/s sideways, either way: off never steps by more than 2.6 times the car's own sideways step (2.5 is the
// amount's steepest, where it falls away). The stretch: at 0, 20 and 40 m/s, full is kNudgeFull and back lies 15, 30
// and 40 m beyond it. The car's speed: smoothed over kNudgeSpeedTau, each tick's kNudgeTickSpeedMost at most.
static void checkNudgeStep() {
    using namespace probe;
    const RouteLine road = northRoad(0);
    {
        NudgeWatch w;
        w.speed = 7;
        w.along = 0;
        const Nudge n = nudgeStep(w, road, carLeft(0, 4.0), 5.0);
        CHECK(n.off == 0 && n.jumped == 0 && n.full == kNudgeFull && n.back == double(kNudgeFull) + kNudgeBackLeast);
        CHECK(w.when == 5.0 && near(w.side, 4.0, 1e-3) && w.speed == 0 && w.along == 1 && w.bend == 1);
        const Nudge none = nudgeStep(w, RouteLine{}, carLeft(10, 4.0), 6.0);
        CHECK(none.off == 0 && none.jumped == 0 && w.when == 5.0);
    }
    constexpr double v = 20.0;
    const double held[] = {0.5, 1, 1.005, 2, 4, 6, 7, 8, 10}, amount[] = {0, 0, 0, 1, 3, 5, 2.5, 0, 0};
    for (double sign : {1.0, -1.0})
        for (size_t i = 0; i < std::size(held); ++i) {
            NudgeWatch w;
            for (int k = 0; k <= 60; ++k) {
                const Nudge n = nudged(w, road, carLeft(v * k * kTick, sign * held[i]), k * kTick);
                if (k > 0) CHECK(amount[i] == 0 ? n.off == 0 : near(n.off, sign * amount[i], 1e-3));
            }
        }
    for (double sign : {1.0, -1.0}) {
        NudgeWatch w;
        double was = 0, sideWas = 0;
        for (int k = 0; k * kTick <= 10.0; ++k) {
            const V3 car = carLeft(v * k * kTick, sign * k * kTick);
            const double side = sideOf(road, car, nullptr, nullptr);
            const Nudge n = nudged(w, road, car, k * kTick);
            if (k > 0) CHECK(std::fabs(n.off - was) <= 2.6 * std::fabs(side - sideWas));
            was = n.off;
            sideWas = side;
        }
        CHECK(was == 0 && std::fabs(sideWas) > kNudgeGone);
    }
    const double speeds[] = {0, 20, 40}, leads[] = {15, 30, 40};
    for (size_t i = 0; i < 3; ++i) {
        NudgeWatch w;
        Nudge n{};
        for (int k = 0; k * kTick <= 5.0; ++k) n = nudged(w, road, carLeft(speeds[i] * k * kTick, 3.0), k * kTick);
        CHECK(n.full == kNudgeFull && near(n.back - n.full, leads[i], 0.01));
    }
    {
        const RouteLine r = lineThrough(straightRoute(0.f));
        NudgeWatch w;
        nudgeStep(w, r, carNorth(10), 0.0);
        nudgeStep(w, r, carNorth(13), 0.5);
        CHECK(near(w.speed, 6.0 * (1.0 - std::exp(-1.0)), 1e-6));
        w = NudgeWatch{};
        nudgeStep(w, r, carNorth(10), 0.0);
        nudgeStep(w, r, carNorth(2010), 0.1);
        CHECK(near(w.speed, kNudgeTickSpeedMost * (1.0 - std::exp(-0.1 / kNudgeSpeedTau)), 1e-6));
    }
}

// nudgeStep, the car's direction. Crossing the route square at 10 m/s, from 20 m to its left to 20 m to its right: no
// nudge, and the direction's share 0, in every tick from the first in which it moves (kNudgeMoving, smoothed and in the
// tick) on. At 10 m/s from 6 m to the route's left towards it, at 10 degrees to it: the whole nudge; at 22.5 degrees:
// 0.58 of it ((cos 22.5 degrees - kNudgeAlongNone) / (kNudgeAlongFull - kNudgeAlongNone)). Reversing along it 3 m to its
// left at 3 m/s for 2 s, then standing for 2: none once it moves, and still none standing (the share it last left is
// kept). Standing 3 m to its left from the start: the whole nudge, from the second tick on (nothing says the car does
// not drive along the route). Driving along it 3 m to its left at 20 m/s, stopping over 2 s and standing for 5: the
// whole nudge throughout, also through the tick it stops in.
static void checkNudgeAlong() {
    using namespace probe;
    const RouteLine road = northRoad(0);
    NudgeWatch w;
    for (int k = 0; k * kTick <= 4.0; ++k) {
        const Nudge n = nudged(w, road, carLeft(100.0, 20.0 - 10.0 * k * kTick), k * kTick);
        if (w.speed >= kNudgeMoving) CHECK(n.off == 0 && w.along == 0);
    }
    CHECK(w.speed >= kNudgeMoving);
    for (double deg : {10.0, 22.5}) {
        const double a = deg * kPi / 180.0, share = deg < 15.0 ? 1.0 : (std::cos(a) - kNudgeAlongNone) / (kNudgeAlongFull - kNudgeAlongNone);
        w = NudgeWatch{};
        for (int k = 0; 6.0 - 10.0 * std::sin(a) * k * kTick > 1.0; ++k) {
            const double t = k * kTick, left = 6.0 - 10.0 * std::sin(a) * t;
            const Nudge n = nudged(w, road, carLeft(10.0 * std::cos(a) * t, left), t);
            if (w.speed >= kNudgeMoving) CHECK(near(w.along, share, 0.02) && near(n.off, (left - kNudgeFrom) * w.along, 2e-3));
        }
    }
    w = NudgeWatch{};
    bool reversed = false;
    for (int k = 0; k * kTick <= 4.0; ++k) {
        const Nudge n = nudged(w, road, carLeft(-3.0 * std::min(k * kTick, 2.0), 3.0), k * kTick);
        reversed = reversed || w.speed >= kNudgeMoving;
        if (reversed) CHECK(n.off == 0);
    }
    CHECK(reversed && w.speed < kNudgeMoving);
    w = NudgeWatch{};
    for (int k = 0; k * kTick <= 2.0; ++k) {
        const Nudge n = nudged(w, road, carLeft(0, 3.0), k * kTick);
        if (k > 0) CHECK(near(n.off, 2.0, 1e-3));
    }
    w = NudgeWatch{};
    for (int k = 0; k * kTick <= 9.0; ++k) {
        const double t = k * kTick, u = std::min(std::max(t - 2.0, 0.0), 2.0), y = 20.0 * (std::min(t, 2.0) + u - u * u / 4.0);
        const Nudge n = nudged(w, road, carLeft(y, 3.0), t);
        if (k > 0) CHECK(near(n.off, 2.0, 1e-3));
    }
}

// nudgeStep, the jump. The car at 25 m/s 3.9 m to the left of the route, which moves 3.9 m in one tick: to the car,
// jumped 3.9 in that tick and 0 in the next; away from it, -3.9. A move of 1 m or of 8 m: none. The car itself moving 2 m
// to the left in the tick the route moves 3.9 m to the left: still 3.9; the car moving 3 m to the left in a tick with
// the route staying: none.
static void checkNudgeJump() {
    using namespace probe;
    constexpr double v = 25.0;
    constexpr int at = 60;  // the tick the route moves in
    // routeLeft: where the route lies from that tick on; carMoves: the car's own move to the left in it.
    auto drive = [&](double routeLeft, double carMoves, double jumped) {
        const RouteLine road = northRoad(0), moved = northRoad(routeLeft);
        NudgeWatch w;
        for (int k = 0; k <= at + 30; ++k) {
            const Nudge n = nudged(w, k < at ? road : moved, carLeft(v * k * kTick, 3.9 + (k < at ? 0.0 : carMoves)), k * kTick);
            if (k == at) CHECK(near(n.jumped, jumped, 1e-3));
            if (k != at) CHECK(n.jumped == 0);
        }
    };
    drive(3.9, 0, 3.9);
    drive(-3.9, 0, -3.9);
    for (double by : {1.0, -1.0, 8.0, -8.0}) drive(by, 0, 0);
    drive(3.9, 2.0, 3.9);
    drive(0, 3.0, 0);
}

// nudgeStep at a junction corner, of the smoothed kind (90 degrees to the right, 60 m ahead), the car driving round it
// 3 m to the route's left at 15 and at 25 m/s, at 60 and at 30 ticks a second: no nudge in any tick in which turnWithin
// over the stretch finds kNudgeBend or more, off never stepping between two ticks after the first two (the new watch's),
// going or coming back, by more than kBendStepPerMetre for each metre the car drove in that tick, and whole again (2 m)
// once the corner and its smoothing are behind the car. A bend of 150 m radius, the car 3 m inside it at 15 m/s: the
// whole nudge in every tick (10 m of it turn 3.8 degrees).
// The nudge is continuous in the car's place, not in time: where the smoothed corner begins, its turn grows by up to
// about 6 degrees a metre, so the bend share falls through its 3 degrees within about half a metre of driving, and the
// whole nudge with it (4.05 m of nudge for each metre driven at the steepest). At 15 m/s and 60 ticks a second that is
// two to three ticks, about 1 m of the 2 m nudge a tick; at 25 m/s, or at 30 ticks a second, one or two; at both, one:
// the arrows of the stretch then slide back to the route as a domino, and out again once the corner is behind the car.
constexpr double kBendStepPerMetre = 4.4;
static void checkNudgeBend() {
    using namespace probe;
    RouteLine corner{}, path{};
    std::vector<V3> work;
    smoothLine(lineThrough({{kO.x, kO.y - 100.f, kO.z}, {kO.x, kO.y + 60.f, kO.z}, {kO.x + 300.f, kO.y + 60.f, kO.z}}), corner, work);
    nudgeLine(corner, -1e9, Nudge{3.0, 1e12, 2e12, 0}, path);
    const double at = project(corner, {kO.x, kO.y + 60.f, kO.z}).along, from = project(path, carLeft(0, 3.0)).along;
    for (double v : {15.0, 25.0})
        for (double tick : {kTick, 2 * kTick}) {
            NudgeWatch w;
            double was = 0;
            int none = 0;
            for (int k = 0; k * tick <= 10.0; ++k) {
                const LinePoint c = pointAlong(path, from + v * k * tick);
                const V3 car{c.pos.x, c.pos.y, c.pos.z + 0.7f};
                const Nudge n = nudged(w, corner, car, k * tick);
                const double me = project(corner, car).along;
                if (turnWithin(corner, me, me + n.back, kNudgeBendOver) >= kNudgeBend) {
                    CHECK(n.off == 0);
                    ++none;
                }
                if (k > 1) CHECK(std::fabs(n.off - was) <= kBendStepPerMetre * v * tick);
                if (me > at + kSmoothHalf * double(kSmoothStep)) CHECK(near(n.off, 2.0, 1e-3));
                was = n.off;
            }
            CHECK(none > 0 && near(was, 2.0, 1e-3));
        }
    constexpr double v = 15.0;
    const RouteLine bend = lineThrough(leftBend(150.0, 1.0 / 150.0, 2.5));
    NudgeWatch w;
    for (int k = 0; k * kTick <= 6.0; ++k) {
        const double a = v * k * kTick / 150.0;
        const V3 car{float(kO.x - 150.0 + 147.0 * std::cos(a)), float(kO.y + 147.0 * std::sin(a)), kO.z + 0.7f};
        const Nudge n = nudged(w, bend, car, k * kTick);
        if (k > 0) CHECK(near(n.off, 2.0, 2e-3) && w.bend == 1);  // the route's 1 m chords lie up to 1 mm inside the circle
    }
}

// nudgeLine, as the line ahead holds points a metre apart, the car 30 m along, with the shortest lead (full kNudgeFull,
// back kNudgeBackLeast beyond it): off 0 gives the route. With 5 m to the left and to the right and 3.6 m to the
// right, on a straight and on a bend of 100 m radius: every point up to full lies off to the left of the route's within
// a centimetre, every point beyond back is the route's own, and between them each lies the share w of off from the
// route's, to its side, w never rising with the distance ahead; each piece points within 27 degrees of the route's on
// the straight (the most is atan(1.5 * 5 / 15), 26.6) and within kSlideTurn on the bend; whole is carried. With the car
// beyond the line's last point, or a line shorter than full, the whole line lies off. No allocation once sized. A route
// that turns straight back, so that a point's two neighbours are one place: every point finite. Points a metre apart,
// off 2 m, full 8 m and back 23 m: the point 12 m ahead lies 2 m times 1 - u²(3 - 2u) aside, u being 4 / 15.
static void checkNudgeLine() {
    using namespace probe;
    std::vector<V3> work;
    RouteLine straight{}, bend{}, out{};
    smoothLine(lineThrough(straightRoute(0.f)), straight, work);
    smoothLine(lineThrough(leftBend(100.0, 0.01, 3.0)), bend, work);
    constexpr double me = 30, back = kNudgeFull + kNudgeBackLeast;
    for (const RouteLine* line : {&straight, &bend})
        for (bool whole : {true, false})
            for (double off : {5.0, -5.0, -3.6}) {
                RouteLine route = *line;
                route.whole = whole;
                nudgeLine(route, me, Nudge{0, kNudgeFull, back, 0}, out);
                CHECK(out.pts.size() == route.pts.size() && out.whole == whole);
                for (size_t i = 0; i < route.pts.size() && i < out.pts.size(); ++i) CHECK(same(out.pts[i], route.pts[i]));
                const Nudge n{off, kNudgeFull, back, 0};
                nudgeLine(route, me, n, out);
                const size_t room = out.pts.capacity();
                CHECK(out.pts.size() == route.pts.size() && out.whole == whole);
                double share = 1;
                for (size_t i = 0; i < route.pts.size() && i < out.pts.size(); ++i) {
                    const double ahead = route.at[i] - me, side = sideOf(route, out.pts[i], nullptr, nullptr);
                    const double w = flatDist(out.pts[i], route.pts[i]) / std::fabs(off);
                    if (ahead <= n.full) CHECK(near(side, off, 0.01) && near(w, 1.0, 0.002));
                    if (ahead >= n.back) CHECK(same(out.pts[i], route.pts[i]));
                    CHECK(w <= share + 1e-4 && (w < 1e-4 || side * off > 0));
                    share = w;
                    if (i == 0) continue;
                    const double turn = apart(V3{out.pts[i].x - out.pts[i - 1].x, out.pts[i].y - out.pts[i - 1].y, 0.f},
                                              V3{route.pts[i].x - route.pts[i - 1].x, route.pts[i].y - route.pts[i - 1].y, 0.f});
                    CHECK(turn <= (line == &straight ? 27.0 : std::acos(double(kSlideTurn)) * 180.0 / kPi));
                }
                nudgeLine(route, me, n, out);
                CHECK(out.pts.capacity() == room);
                nudgeLine(route, lineLength(route) + 10.0, n, out);  // the car beyond the line's last point
                for (size_t i = 0; i < route.pts.size() && i < out.pts.size(); ++i)
                    CHECK(near(sideOf(route, out.pts[i], nullptr, nullptr), off, 0.01));
            }
    const RouteLine shortLine = lineThrough({kO, {kO.x, kO.y + 5.f, kO.z}});
    nudgeLine(shortLine, 0, Nudge{4, kNudgeFull, back, 0}, out);
    CHECK(out.pts.size() == 2 && near(out.pts[0].x, kO.x - 4.0, 1e-3) && near(out.pts[1].x, kO.x - 4.0, 1e-3) && out.whole);
    {
        RouteLine o{};
        nudgeLine(lineThrough({kO, V3{kO.x + 5, kO.y, kO.z}, kO}), 0.0, Nudge{1.0, kNudgeFull, double(kNudgeFull) + 15.0, 0.0}, o);
        CHECK(o.pts.size() == 3);
        for (const V3& p : o.pts) CHECK(std::isfinite(p.x) && std::isfinite(p.y));
    }
    {
        std::vector<V3> dense;
        for (int k = 0; k <= 40; ++k) dense.push_back({kO.x, kO.y + float(k), kO.z});
        RouteLine o{};
        nudgeLine(lineThrough(dense), 0.0, Nudge{2.0, 8.0, 23.0, 0.0}, o);
        const double u = 4.0 / 15.0, w = 1.0 - u * u * (3.0 - 2.0 * u);
        CHECK(o.pts.size() == dense.size() && near(o.pts[12].x, kO.x - 2.0 * w, 1e-3));
    }
}

// The plugin's tick with Lead Me Back, as route_probe.cpp makes it at the reach given: the line ahead from the game's
// route as it keeps it (readBehind's way), the nudge watch on that, and the arrows held against the nudge line, its
// stretch closely, while there is a nudge, and against the line ahead otherwise, with the domino, and one started when
// the route jumps or the nudge ends.
struct NudgeRig {
    float reach = probe::kArrowReachDefault;
    probe::RouteLine raw{}, was{}, kept{}, eased{}, ahead{}, bent{};
    std::vector<probe::V3> work;
    probe::NudgeWatch watch;
    probe::ArrowRun run;
    SimProps props;
    probe::Nudge nudge{};
    double me = 0;                           // the car along the line ahead
    const probe::RouteLine* line = nullptr;  // the line the arrows were held against
    probe::ArrowTick tick(const std::vector<probe::V3>& route, double y, probe::V3 car, float spacing, double nose) {
        using namespace probe;
        readLine(route, size_t(std::max(std::floor((y + 100.0 - 5.0) / 10.0), 0.0)), raw, reach);
        std::swap(kept, was);
        lineAhead(was, raw, car, reach, kept, eased, ahead, work);
        props.nextStep();
        const double now = props.now * kTick;
        const bool nudgedBefore = nudge.off != 0;
        nudge = nudgeStep(watch, ahead, car, now);
        me = project(ahead, car).along;
        line = &ahead;
        double tight = 0;
        if (nudge.off != 0) {
            nudgeLine(ahead, me, nudge, bent);
            line = &bent;
            tight = nudge.back;
        }
        const ArrowTick r = stepArrows(run, *line, kSlideDomino, tight, car, spacing, reach, nose, false, now, props);
        if (nudge.jumped != 0 || (nudgedBefore && nudge.off == 0)) startDomino(run);
        checkSlideState(run);
        checkGivenUp(r);
        return r;
    }
};

// A route north from 100 m behind kO, a point every 10 m, `left` metres to the left of the one through kO.
static std::vector<probe::V3> northRoute(double left) {
    std::vector<probe::V3> pts;
    for (int i = 0; i <= 400; ++i) pts.push_back({float(kO.x - left), float(kO.y - 100.0 + 10.0 * i), kO.z});
    return pts;
}

// Lead Me Back whole, the car at 25 m/s, at the least and the default reach; none given up, and every arrow between the
// route and the car (0.3 m of slack) while the route stays. (a) The lane change to the left (3.9 m over 2 s), and the
// game's route following 1.5 s after it ends: before the route moves no arrow beyond back moves; the jump is reported,
// and from 1.5 s after it on every arrow more than kSlideTidyFrom along the line ahead is within kSlideTidy of the route,
// some of those out at the jump among them. (b) The car swerving 3 m to the left, 3 m to the right and back over 6 s,
// the route staying: no arrow beyond back ever moves, none travels further sideways in total than the car does, and in
// the end every arrow lies within kOnLine of the route.
static void checkNudgeWhole(float spacing, double nose) {
    using namespace probe;
    constexpr double v = 25.0, change = 3.9, moves = 5.5, settled = 1.5;
    for (float reach : {float(kArrowReachLeast), float(kArrowReachDefault)})
        for (bool swerve : {false, true}) {
            NudgeRig g;
            g.reach = reach;
            const std::vector<V3> route = northRoute(0), moved = northRoute(change);
            std::set<int> before;              // the arrows out at the jump
            std::map<int, double> sides, way;  // each arrow's side of the route at the last tick, and its way sideways
            double carWay = 0, carWas = 0;
            int checked = 0;
            for (int k = 0; k * kTick <= 10.0; ++k) {
                const double t = k * kTick, y = v * t;
                const double left = swerve ? 3.0 * std::sin(2.0 * kPi * std::min(std::max(t - 2.0, 0.0), 6.0) / 6.0)
                                           : change * smoothStep((t - 2.0) / 2.0);
                const bool after = !swerve && t >= moves - 1e-9;
                if (after && before.empty())
                    for (const PlacedArrow& a : g.run.arrows) before.insert(a.prop);
                const V3 car = carLeft(y, left);
                const ArrowTick r = g.tick(after ? moved : route, y, car, spacing, nose);
                checkHandles(g.run, g.props);
                CHECK(r.gaveUp == 0 && g.run.leaving.empty() && r.distant == 0);
                if (after) {
                    if (k == int(std::ceil(moves / kTick - 1e-9))) CHECK(near(g.nudge.jumped, change, 1e-3) && g.nudge.off == 0);
                    if (t < moves + settled) continue;
                    for (const PlacedArrow& a : g.run.arrows) {
                        const LineSpot s = project(g.ahead, a.pos);
                        if (s.along <= kSlideTidyFrom) continue;
                        CHECK(s.off <= kSlideTidy);
                        checked += int(before.count(a.prop));
                    }
                    continue;
                }
                for (const auto& m : g.props.moved) CHECK(project(g.ahead, m.second.pos).along - g.me <= g.nudge.back);
                const double c = sideOf(g.ahead, car, nullptr, nullptr);
                if (k > 0) carWay += std::fabs(c - carWas);
                carWas = c;
                for (int p : g.props.hid) sides.erase(p);
                for (const PlacedArrow& a : g.run.arrows) {
                    const double s = sideOf(g.ahead, a.pos, nullptr, nullptr);
                    CHECK(s >= std::min(c, 0.0) - 0.3 && s <= std::max(c, 0.0) + 0.3);
                    const auto it = sides.find(a.prop);
                    if (it != sides.end()) way[a.prop] += std::fabs(s - it->second);
                    sides[a.prop] = s;
                }
            }
            if (!swerve) CHECK(checked > 0);
            if (!swerve) continue;
            CHECK(near(carWay, 12.0, 0.05));
            for (const auto& p : way) CHECK(p.second <= carWay);
            for (const PlacedArrow& a : g.run.arrows) CHECK(project(g.ahead, a.pos).off <= kOnLine);
        }
}

// (c) The car holding 0.6 m to the left of the route at 25 m/s with 0.2 m of wander, as a driver holds a lane, for 20 s:
// no arrow ever moves, or is aimed.
static void checkNudgeWander(float spacing, double nose) {
    using namespace probe;
    NudgeRig g;
    const std::vector<V3> route = northRoute(0);
    for (int k = 0; k * kTick <= 20.0; ++k) {
        const double t = k * kTick, y = 25.0 * t;
        g.tick(route, y, carLeft(y, 0.6 + 0.12 * std::sin(2 * kPi * t / 0.7) + 0.08 * std::sin(2 * kPi * t / 2.9 + 1.0)), spacing, nose);
        CHECK(g.props.moved.empty() && g.props.aims.empty() && g.nudge.off == 0);
    }
    CHECK(!g.run.arrows.empty());
}

// (e) The nudge ending over a tick or a few, its steps before the last small: the car 3 m to the left of the route at
// 20 m/s (the whole nudge, 2 m), the route staying, veers towards it and across it after 3 s, its way turning through
// the given angles from the route's direction in successive ticks and then holding 45 degrees, so that the direction's
// share, and the nudge with it, falls to none within those ticks and stays so. The arrows of the stretch that had not
// followed the last small steps lie up to kSlideFrom off the route as it ends, perhaps with none further off to start a
// domino: one starts as the nudge ends. From 1 s after it on, every arrow more than kSlideTidyFrom along the line ahead
// lies within kSlideTidy of the route. None is given up.
static void checkNudgeEnds(float spacing, double nose) {
    using namespace probe;
    constexpr double v = 20.0, aside = 3.0, veer = 3.0, settled = 1.0, until = veer + 2.0;
    const std::vector<std::vector<double>> ways = {{45}, {17, 45}, {16, 17, 45}, {16, 17, 18, 45}};  // degrees
    for (const std::vector<double>& way : ways) {
        NudgeRig g;
        const std::vector<V3> route = northRoute(0);
        double y = 0, left = aside, ended = -1;
        int checked = 0;
        for (int k = 0; k * kTick <= until; ++k) {
            const double t = k * kTick;
            const int n = k - int(std::lround(veer / kTick));  // ticks since the veer began
            if (k > 0) {
                const double deg = n < 0 ? 0.0 : way[std::min(size_t(n), way.size() - 1)];
                y += v * kTick * std::cos(deg * kPi / 180.0);
                left -= v * kTick * std::sin(deg * kPi / 180.0);
            }
            const ArrowTick r = g.tick(route, y, carLeft(y, left), spacing, nose);
            checkHandles(g.run, g.props);
            CHECK(r.gaveUp == 0 && g.run.leaving.empty());
            if (n == -1) CHECK(near(g.nudge.off, aside - kNudgeFrom, 1e-3));
            if (n >= 0 && ended < 0 && g.nudge.off == 0) ended = t;
            if (ended >= 0) CHECK(g.nudge.off == 0);
            if (ended < 0 || t < ended + settled) continue;
            for (const PlacedArrow& a : g.run.arrows) {
                const LineSpot s = project(g.ahead, a.pos);
                if (s.along <= kSlideTidyFrom) continue;
                CHECK(s.off <= kSlideTidy);
                ++checked;
            }
        }
        CHECK(ended >= 0 && ended <= veer + double(way.size() - 1) * kTick + 1e-9 && checked > 0);
    }
}

// ---- backing up ----
// The nose of the longest car believed in, at the largest size: the furthest ahead of its origin an arrow is gone.
const double kNoseLong = probe::goneAt(probe::kNoseMost, probe::kChevronSizeMost);

// How far ahead of the car, along the line, the place p lies.
static double alongAhead(const probe::RouteLine& line, probe::V3 car, probe::V3 p) {
    return probe::project(line, p).along - probe::project(line, car).along;
}

// The arrows lie in route order, a spacing apart along the line (within 1 cm).
static bool evenRow(const probe::RouteLine& line, const std::vector<probe::PlacedArrow>& arrows, float spacing) {
    for (size_t j = 1; j < arrows.size(); ++j) {
        const double apart = probe::project(line, arrows[j].pos).along - probe::project(line, arrows[j - 1].pos).along;
        if (!near(apart, spacing, 0.01)) return false;
    }
    return true;
}

// The arrows given up in the step at the time t: those on the leaving list since then.
static std::vector<const probe::PlacedArrow*> givenNow(const probe::ArrowRun& run, double t) {
    std::vector<const probe::PlacedArrow*> v;
    for (const probe::PlacedArrow& a : run.leaving)
        if (a.left == t) v.push_back(&a);
    return v;
}

// A straight route north, the car 3 m to the right of it, at `fps` frames a second and kNose: it drives forward 100 m
// at 15 m/s, backs up 60 m at `speed`, stands for a second, jumps back 50 m in one tick (a stall), stands for a second,
// then drives forward at 15 m/s until it has passed every arrow laid before the first one. Driving forward none is laid
// there. While it backs up and stands, after each tick: at most kArrowPlaceMax arrows are laid; those laid before the
// first one (refilled) are the first ones of the list, laid in this tick (laid is now) and showing step 1, and each
// fades in (it shows the lesser of the front's step and inStep of its age); every arrow shows the front's step, or less
// while it fades in; the row is even and in route order; and the first arrow lies less than kArrowFirst and a spacing
// ahead of the car along the line (and 1 mm for the floats), or this tick laid kArrowPlaceMax before it (it catches
// up). That is the bound that holds: the car moves 0.5 m a tick at most here, less than the least spacing, so one arrow
// a tick catches up when it backs up smoothly; after the jump the near end lays kArrowPlaceMax a tick, and is caught up
// within ceil(50 / (kArrowPlaceMax * spacing)) + 1 ticks. None laid before the first one is hidden or given up while
// the car backs up or stands. Driving forward again, each is passed in the step the car's origin comes within the nose
// of its plane, as any arrow is, and all of them are.
static void checkBackUp(float spacing, double speed, double fps) {
    using namespace probe;
    const double dt = 1.0 / fps;
    const std::vector<V3> pts = straightRoute(0.f, 1000);
    RouteLine line{};
    ArrowRun run;
    SimProps props;
    std::set<int> refilled;  // laid before the first one, and still out
    int k = 0, laidBefore = 0, behind = 0;
    double y = 50;
    V3 car = carNorth(y), prev = car;
    auto tick = [&](double at) {
        y = at;
        prev = car;
        car = carNorth(y);
        readBehind(pts, y, line);
        return stepAt(run, line, car, spacing, kNose, (k++) * dt, props);
    };
    // After a step while the car backs up or stands: what is said above. False once the run holds more arrows than
    // there can be (kArrowMost), which ends the drive.
    auto backing = [&](const ArrowTick& r) {
        const double t = (k - 1) * dt;
        CHECK(r.placed <= kArrowPlaceMax && int(props.placed.size()) == r.placed && r.refilled <= r.placed);
        CHECK(r.refilled <= int(run.arrows.size()));
        for (int j = 0; j < std::min(r.refilled, int(run.arrows.size())); ++j) {
            const PlacedArrow& a = run.arrows[size_t(j)];
            CHECK(a.laid == t && a.step == 1 && props.inUse(a.prop) &&
                  std::count(props.placed.begin(), props.placed.end(), a.prop) == 1);
            refilled.insert(a.prop);
        }
        laidBefore += r.refilled;
        bool shows = true;
        for (const PlacedArrow& a : run.arrows)
            shows = shows && a.step == fadedIn(fadeStep(aheadOf(a, car) - kNose), a, t);
        CHECK(shows);
        for (int p : props.hid) CHECK(!refilled.count(p));
        for (const PlacedArrow& a : run.leaving) CHECK(!refilled.count(a.prop));
        CHECK(evenRow(line, run.arrows, spacing));
        if (!run.arrows.empty())
            CHECK(alongAhead(line, car, run.arrows.front().pos) < kArrowFirst + spacing + 1e-3 ||
                  r.refilled == kArrowPlaceMax);
        behind += !run.arrows.empty() && alongAhead(line, car, run.arrows.front().pos) >= kArrowFirst + spacing + 1e-3;
        CHECK(run.arrows.size() <= size_t(kArrowMost));
        return run.arrows.size() <= size_t(kArrowMost);
    };
    for (; y < 150.0;) CHECK(tick(std::min(y + 15.0 * dt, 150.0)).refilled == 0);
    bool ok = true;
    for (; ok && y > 90.0;) ok = backing(tick(std::max(y - speed * dt, 90.0)));
    CHECK(laidBefore >= int((60.0 - kArrowFirst) / spacing) && behind == 0);
    for (int i = 0; ok && i * dt < 1.0; ++i) ok = backing(tick(y));
    ok = ok && backing(tick(y - 50.0));
    const int catchUp = int(std::ceil(50.0 / (kArrowPlaceMax * spacing))) + 1;
    for (int i = 0; ok && i * dt < 1.0; ++i) ok = backing(tick(y));
    if (!ok) return;
    CHECK(behind > 0 && behind <= catchUp);
    const size_t were = refilled.size();
    CHECK(were > 0);
    int passed = 0;
    for (int i = 0; !refilled.empty() && i * dt < 20.0; ++i) {
        const std::vector<PlacedArrow> before = run.arrows;
        const ArrowTick r = tick(y + 15.0 * dt);
        CHECK(r.refilled == 0);
        for (int p : props.hid) {
            if (!refilled.count(p)) continue;
            const PlacedArrow* a = byProp(before, p);
            CHECK(a != nullptr && aheadOf(*a, prev) - kNose > 0 && aheadOf(*a, car) - kNose <= 0);
            refilled.erase(p);
            ++passed;
        }
    }
    CHECK(refilled.empty() && passed == int(were));
}

// Driving forward no arrow is laid before the first one, nor taken off the far end: on the test road (its bend and
// hairpin, the game trimming its route), with the car's origin 3 m to the right of the route, at each of kSpacings,
// at the default and the longest car's nose; and with Lead Me Back through a lane change that the route follows and
// a swerve. A car standing still lays nothing once its line is out, and takes nothing. One rocking half a metre to and
// fro (a quarter either way, a second each time) where an arrow would first be laid before the first one, at the
// default and the longest car's nose and with its origin on the route's line and 3 m to its right: no place is laid
// twice, and none hidden or given up, over five rockings at 30, 60 and 144 frames a second; and an arrow was laid
// there. A route whose first point lies 20 m ahead of the car (a race's whole course, from its start line), at each of
// kSpacings: the car standing until its line is laid out, then backing up to 60 m short of that point at 5 m/s, and
// standing again: nothing is laid before the first arrow, and every arrow lies on the line, from its first point on, a
// spacing apart.
static void checkBackUpNot() {
    using namespace probe;
    const std::vector<V3> road = roadPoints();
    RouteLine full{}, line{};
    for (const V3& p : road) lineAdd(full, p);
    double total = 0;
    for (const Piece& p : kRoad) total += p.len;
    for (float spacing : kSpacings)
        for (double nose : {kNose, kNoseLong}) {
            ArrowRun run;
            SimProps props;
            size_t first = 0;
            int placed = 0;
            for (int k = 0; 10.0 + 0.5 * k + nose < total - 1.0; ++k) {
                const V3 car = carAt(10.0 + 0.5 * k);
                if (k % 3 == 2) {  // the game's trimming, as in checkDrive
                    const double me = project(full, car).along;
                    const bool ahead = (k / 3) % 2 == 1;
                    while (first + 2 < road.size() &&
                           (ahead ? full.at[first] < me + 2.0 : full.at[first + 1] <= me - 1.0))
                        ++first;
                }
                readLine(road, first, line);
                const ArrowTick r = step(run, line, car, spacing, nose, props);
                CHECK(r.refilled == 0 && r.trimmed == 0 && r.gaveUp == 0);
                placed += r.placed;
            }
            CHECK(placed > int(400.0 / spacing));
        }
    for (float spacing : {float(kArrowSpacingLeast), 5.f, float(kArrowSpacingMost)})
        for (bool swerve : {false, true}) {
            NudgeRig g;
            const std::vector<V3> route = northRoute(0), moved = northRoute(3.9);
            int nudged = 0;
            for (int k = 0; k * kTick <= 10.0; ++k) {
                const double t = k * kTick, y = 25.0 * t;
                const double left = swerve ? 3.0 * std::sin(2.0 * kPi * std::min(std::max(t - 2.0, 0.0), 6.0) / 6.0)
                                           : 3.9 * smoothStep((t - 2.0) / 2.0);
                const ArrowTick r = g.tick(!swerve && t >= 5.5 ? moved : route, y, carLeft(y, left), spacing, kNose);
                CHECK(r.refilled == 0 && r.trimmed == 0);
                nudged += g.nudge.off != 0;
            }
            CHECK(nudged > 0);
        }
    const std::vector<V3> pts = straightRoute(0.f, 1000);
    for (double nose : {kNose, kNoseLong})
        for (float side : {0.f, 3.f}) {
            const float spacing = 5.f;
            auto stepAtY = [&](ArrowRun& run, SimProps& props, double y, double now) {
                RouteLine l{};
                readBehind(pts, y, l);
                props.nextStep();
                const V3 car{kO.x + side, float(kO.y + y), kO.z + 0.7f};
                const ArrowTick r = stepArrows(run, l, kSlideDomino, 0.0, car, spacing, float(kArrowReachDefault), nose,
                                               false, now, props);
                checkSlideState(run);
                checkGivenUp(r);
                return r;
            };
            ArrowRun run;
            SimProps props;
            double t = 0;
            for (int k = 0; k < 120; ++k, t += kTick) {  // standing: the line is laid out, and fades in
                const ArrowTick r = stepAtY(run, props, 100.0, t);
                CHECK(r.refilled == 0 && r.trimmed == 0 && props.hid.empty() && run.leaving.empty());
                if (k >= 60) CHECK(props.calls() == 0);
            }
            CHECK(!run.arrows.empty());
            if (run.arrows.empty()) continue;
            // Where an arrow would first be laid before the first one: kArrowFirst short of the place before it. The
            // car backs up to a quarter of a metre short of there, at 1 m/s.
            const double edge = double(run.arrows.front().pos.y) - kO.y - spacing - kArrowFirst;
            for (double y = 100.0; y > edge + 0.25; t += kTick) {
                y = std::max(y - kTick, edge + 0.25);
                CHECK(stepAtY(run, props, y, t).refilled == 0);
            }
            for (double fps : {30.0, 60.0, 144.0}) {
                ArrowRun rock = run;
                SimProps p = props;
                std::map<long, int> lays;  // by place, in centimetres north of kO
                std::set<int> laid;
                int lost = 0, trimmed = 0;
                for (int k = 0; k / fps < 10.0; ++k) {
                    const ArrowTick r = stepAtY(rock, p, edge + 0.25 * std::cos(kPi * k / fps), t + k / fps);
                    for (int q : p.placed) {
                        const PlacedArrow* a = byProp(rock.arrows, q);
                        CHECK(a != nullptr);
                        if (a) ++lays[std::lround((double(a->pos.y) - kO.y) * 100.0)];
                        laid.insert(q);
                    }
                    for (int q : p.hid) lost += laid.count(q) > 0;
                    for (const PlacedArrow& a : rock.leaving) lost += laid.count(a.prop) > 0;
                    trimmed += r.trimmed;
                }
                CHECK(lost == 0 && !lays.empty() && trimmed <= 1);
                for (const auto& n : lays) CHECK(n.second == 1);
            }
        }
    readLine(pts, 0, line);  // from kO on
    for (float spacing : kSpacings) {
        ArrowRun run;
        SimProps props;
        bool onLine = true;  // no arrow before the line's first point, and the row even
        auto standOrBack = [&](double y) {
            const ArrowTick r = step(run, line, carNorth(y), spacing, kNose, props);
            CHECK(r.refilled == 0);
            for (const PlacedArrow& a : run.arrows) onLine = onLine && project(line, a.pos).along >= -1e-3;
            onLine = onLine && evenRow(line, run.arrows, spacing);
        };
        for (int k = 0; k < 2 * kFillSteps; ++k) standOrBack(-20.0);
        CHECK(!run.arrows.empty());
        for (double y = -20.0; y > -60.0;) standOrBack(y = std::max(y - 5.0 * kTick, -60.0));
        for (int k = 0; k * kTick < 1.0; ++k) standOrBack(-60.0);
        CHECK(onLine && !run.arrows.empty());
    }
}

// A route north from 60 m behind kO, a point every metre; from kO a bend of `radius` metres turning `turnDeg` degrees
// to the left (to the right with `right`), a point every 2 degrees; then straight on for 100 m, a point every metre.
static std::vector<probe::V3> bendRoute(double radius, int turnDeg, bool right) {
    const double sgn = right ? -1.0 : 1.0, turn = turnDeg * kPi / 180.0;
    std::vector<probe::V3> v;
    for (int y = -60; y < 0; ++y) v.push_back({kO.x, kO.y + float(y), kO.z});
    for (int i = 0; 2 * i <= turnDeg; ++i) {
        const double a = 2.0 * i * kPi / 180.0;
        v.push_back({float(kO.x + sgn * radius * (std::cos(a) - 1.0)), float(kO.y + radius * std::sin(a)), kO.z});
    }
    const double ex = sgn * radius * (std::cos(turn) - 1.0), ey = radius * std::sin(turn);
    for (int i = 1; i <= 100; ++i)
        v.push_back({float(kO.x + ex - sgn * std::sin(turn) * i), float(kO.y + ey + std::cos(turn) * i), kO.z});
    return v;
}

// The car `side` metres to the right of the line at s along it (to the left when negative).
static probe::V3 besideAt(const probe::RouteLine& line, double s, double side) {
    const probe::LinePoint p = probe::pointAlong(line, s);
    return {float(p.pos.x + side * p.dir.y), float(p.pos.y - side * p.dir.x), p.pos.z + 0.7f};
}

// One drive of checkBackUpBend on bendRoute(radius, turnDeg, right), the car's origin `side` metres to the right of the
// route's line: forward at 10 m/s from 40 m before the bend to 40 m beyond it, then backing up at 3 m/s to where it
// started. Driving forward, with `keeps` nothing is laid before the first arrow; without, only where the front's rule
// took an arrow that lay kArrowFirst or more ahead of the car along the line (within 5 cm). While it backs up, every
// arrow laid before the first one lies kArrowFirst or more ahead of the car both by its plane and along the line (1 mm
// for the floats) as it is laid; some are laid; no place is laid twice; and none laid then is given up. With `keeps`,
// none laid then is hidden either; without, one is hidden only as the front's rule passes it (its plane within the nose
// of the car's origin), and only where the line at the car's place runs against it (more than a right angle from its
// direction). alongOnly and planeOnly count the ticks whose place before the first arrow lies far enough ahead by one
// of the two rules alone.
static void backUpBend(double radius, int turnDeg, bool right, double side, double nose, float spacing, bool keeps,
                       int* alongOnly, int* planeOnly) {
    using namespace probe;
    const RouteLine line = lineThrough(bendRoute(radius, turnDeg, right));
    const double bendEnd = 60.0 + radius * turnDeg * kPi / 180.0;
    ArrowRun run;
    SimProps props;
    std::vector<V3> takenAhead;  // where the front's rule took an arrow kArrowFirst or more ahead along the line
    double s = 20.0;
    for (; s < bendEnd + 40.0; s += 10.0 * kTick) {
        const V3 car = besideAt(line, s, side);
        const std::vector<PlacedArrow> before = run.arrows;
        const ArrowTick r = step(run, line, car, spacing, nose, props);
        for (int j = 0; j < r.passed; ++j) {  // the front's rule takes them from the front of the order
            const V3 at = before[size_t(j)].pos;
            if (alongAhead(line, car, at) >= kArrowFirst) takenAhead.push_back(at);
        }
        for (int j = 0; j < std::min(r.refilled, int(run.arrows.size())); ++j) {
            const V3 at = run.arrows[size_t(j)].pos;
            auto there = [&](V3 e) { return flatDist(e, at) < 0.05; };
            CHECK(!keeps && std::any_of(takenAhead.begin(), takenAhead.end(), there));
        }
    }
    std::map<std::pair<long, long>, int> lays;  // by place, in centimetres
    std::set<int> laid;                          // the props of those laid then, while they are out
    int refilled = 0, gone = 0, early = 0, given = 0;
    for (; s > 20.0 && run.arrows.size() <= size_t(kArrowMost); s -= 3.0 * kTick) {
        const V3 car = besideAt(line, s, side);
        if (!run.arrows.empty()) {  // the place before the first arrow, as this tick finds it
            const double at = project(line, run.arrows.front().pos).along - spacing;
            const bool along = at - project(line, car).along >= kArrowFirst + 1e-3;
            const bool plane = aheadOf(pointAlong(line, at), car) >= kArrowFirst + 1e-3;
            *alongOnly += along && !plane;
            *planeOnly += plane && !along;
        }
        const std::vector<PlacedArrow> before = run.arrows;
        const ArrowTick r = step(run, line, car, spacing, nose, props);
        const V3 way = pointAlong(line, project(line, car).along).dir;  // the line's at the car's place
        for (int p : props.hid) {
            if (!laid.erase(p)) continue;
            const PlacedArrow* a = byProp(before, p);
            ++gone;
            early += a == nullptr || aheadOf(*a, car) - nose > 0 || flatDot(a->dir, way) >= 0;
        }
        for (const PlacedArrow& a : run.leaving) given += laid.count(a.prop) > 0;
        for (int j = 0; j < std::min(r.refilled, int(run.arrows.size())); ++j) {
            const PlacedArrow& a = run.arrows[size_t(j)];
            CHECK(aheadOf(a, car) >= kArrowFirst - 1e-3 && alongAhead(line, car, a.pos) >= kArrowFirst - 1e-3);
            ++lays[{std::lround(a.pos.x * 100.0), std::lround(a.pos.y * 100.0)}];
            laid.insert(a.prop);
        }
        refilled += r.refilled;
    }
    CHECK(given == 0 && early == 0 && (!keeps || gone == 0));
    CHECK(refilled > 0 && run.arrows.size() <= size_t(kArrowMost));
    for (const auto& n : lays) CHECK(n.second == 1);
}

// Backing up round a tight bend (backUpBend): one of 10 m radius turning 90 degrees, and hairpins of 12 m radius (the
// test road's), 8 m and 6 m, to the left and to the right, the car's origin on the route's line and 3 m to either side
// of it (inside the bend and outside), at kNose and the longest car's nose, at the least, the default and the largest
// spacing. Inside a bend an arrow's plane lies nearer the car than its place along the line, outside it further: some
// places are refused by one rule alone, for each rule. Round the bend and the 12 m hairpin nothing is laid before the
// first arrow driving forward, and no arrow laid there goes while the car backs up. Round the tighter hairpins both
// are limits of the front's rule, which takes an arrow once the car's origin comes within the nose of its plane. The
// arrows laid on the leg beyond the bend while the car backs along it point the way it then backs along the leg before
// it, and the front's rule takes them as its origin comes past their planes there, as it takes any arrow laid beyond
// such a bend. The near end cannot tell that the car will back round the bend: when they are laid the line ahead of
// the car is straight, and the game keeps little of the route behind it. There, none is laid twice, and one goes only
// as the front's rule passes it once the line where the car is runs against it. Driving forward at the longest nose,
// the front's rule reaches across the bend's mouth and takes arrows beyond it before the car comes to them; the near
// end lays some of those places again, and only those.
static void checkBackUpBend() {
    struct Bend {
        double radius;
        int turnDeg;
        bool keeps;  // nothing is laid before the first arrow driving forward, and none laid there goes backing up
    };
    int alongOnly = 0, planeOnly = 0;
    for (const Bend& bend : {Bend{10.0, 90, true}, Bend{12.0, 180, true}, Bend{8.0, 180, false}, Bend{6.0, 180, false}})
        for (bool right : {false, true})
            for (double side : {-3.0, 0.0, 3.0})
                for (double nose : {kNose, kNoseLong})
                    for (float spacing : {float(probe::kArrowSpacingLeast), 5.f, float(probe::kArrowSpacingMost)})
                        backUpBend(bend.radius, bend.turnDeg, right, side, nose, spacing, bend.keeps, &alongOnly,
                                   &planeOnly);
    CHECK(alongOnly > 0 && planeOnly > 0);
}

// The far end. (a) A straight route north, the car 3 m to the right of it standing until its line is laid out to the
// reach and has faded in, then backing up 60 m at 5 m/s: after each tick every arrow on the route lies within the reach
// and a spacing of the car along the line; each one given up in the tick (trimmed) lay further than that, beyond every
// arrow left; none is given up otherwise (gaveUp 0); those given up fade out and go (checkLeaving); and the arrows on
// the route are never more than before the car backed up, or than lie a spacing apart from kArrowFirst ahead of the
// car to a spacing beyond the reach, whichever is more. (b) Driving forward 60 m at 15 m/s, standing 2 s, then creeping
// on 1 cm a tick until an arrow is laid at the far end, and jittering there by up to 3 cm either way for 3 s: none is
// taken off. (c) A route that ends 150 m ahead of the car, within the reach: backing up 40 m, none is taken off, the
// last arrow stays, and the near end is laid again. (d) The reach lowered from 200 m to 100 m between two ticks, the
// car standing: in that tick every arrow more than a spacing beyond 100 m is given up, and none nearer. (e) The car
// standing until its line is laid out, then backing up at 5 m/s; after a second the route is cut short 40 m ahead of
// it as the car jumps back 25 m (a stall): the arrows beyond the route's new end are a far tail, and while it waits
// (farSince) nothing is laid at either end nor taken off the far end, though places before the first arrow have come
// due; once it is given up, those are laid.
static void checkBackUpTrim(float spacing) {
    using namespace probe;
    const float reach = float(kArrowReachDefault);
    const std::vector<V3> pts = straightRoute(0.f, 1000);
    RouteLine line{};
    {
        ArrowRun run;
        SimProps props;
        double y = 150;
        for (int k = 0; k < 2 * kFillSteps; ++k) {
            readBehind(pts, y, line);
            CHECK(step(run, line, carNorth(y), spacing, kNose, props).trimmed == 0);
        }
        const size_t before = run.arrows.size();
        const size_t fits = size_t(std::floor((reach + spacing - kArrowFirst) / spacing)) + 1;
        int trimmed = 0, gone = 0;
        size_t most = 0;
        for (; y > 90.0 && run.arrows.size() <= size_t(kArrowMost);) {
            y = std::max(y - 5.0 * kTick, 90.0);
            const V3 car = carNorth(y);
            readBehind(pts, y, line);
            const std::vector<PlacedArrow> leaving = run.leaving;
            const ArrowTick r = step(run, line, car, spacing, kNose, props);
            const double t = props.now * kTick;
            gone += checkLeaving(leaving, run, props, t);
            CHECK(r.gaveUp == 0);
            double last = -1e9;
            for (const PlacedArrow& a : run.arrows) {
                last = std::max(last, alongAhead(line, car, a.pos));
                CHECK(alongAhead(line, car, a.pos) <= reach + spacing + 1e-3);
            }
            const std::vector<const PlacedArrow*> given = givenNow(run, t);
            CHECK(int(given.size()) == r.trimmed);
            for (const PlacedArrow* a : given) {
                const double ahead = alongAhead(line, car, a->pos);
                CHECK(ahead > reach + spacing && ahead > last && a->fadeFor == kCrossFade);
            }
            trimmed += r.trimmed;
            most = std::max(most, run.arrows.size());
        }
        CHECK(trimmed >= int(60.0 / spacing) - 1 && gone >= trimmed - 1 && most <= std::max(before, fits));
    }
    {
        ArrowRun run;
        SimProps props;
        double y = 50;
        for (; y < 110.0; y = std::min(y + 15.0 * kTick, 110.0)) {
            readBehind(pts, y, line);
            CHECK(step(run, line, carNorth(y), spacing, kNose, props).trimmed == 0);
        }
        readBehind(pts, y, line);
        for (int k = 0; k * kTick < 2.0; ++k) CHECK(step(run, line, carNorth(y), spacing, kNose, props).trimmed == 0);
        int placed = 0;
        for (int k = 0; placed == 0 && k < 2000; ++k) {  // a spacing at most, unless the far end lays nothing
            y += 0.01;
            readBehind(pts, y, line);
            const ArrowTick r = step(run, line, carNorth(y), spacing, kNose, props);
            CHECK(r.trimmed == 0);
            placed = r.placed;
        }
        CHECK(placed > 0);
        for (int k = 0; k * kTick < 3.0; ++k) {
            const double at = y + 0.03 * std::sin(1.7 * k);  // spread over 3 cm either way, with no order to it
            readBehind(pts, at, line);
            CHECK(step(run, line, carNorth(at), spacing, kNose, props).trimmed == 0);
        }
    }
    {
        const std::vector<V3> shortRoute = straightRoute(0.f, 200);
        ArrowRun run;
        SimProps props;
        double y = 50;
        readBehind(shortRoute, y, line);
        for (int k = 0; k < 2 * kFillSteps; ++k) step(run, line, carNorth(y), spacing, kNose, props);
        CHECK(line.whole && !run.arrows.empty());
        if (run.arrows.empty()) return;
        const int last = run.arrows.back().prop;
        CHECK(double(run.arrows.back().pos.y) - kO.y > 200.0 - spacing - 1e-3);
        int refilled = 0;
        for (; y > 10.0 && run.arrows.size() <= size_t(kArrowMost);) {
            y = std::max(y - 5.0 * kTick, 10.0);
            readBehind(shortRoute, y, line);
            const ArrowTick r = step(run, line, carNorth(y), spacing, kNose, props);
            CHECK(r.trimmed == 0 && r.gaveUp == 0 && !run.arrows.empty() && run.arrows.back().prop == last);
            refilled += r.refilled;
        }
        CHECK(refilled >= int(40.0 / spacing) - 1 && run.arrows.size() <= size_t(kArrowMost));
    }
    {
        ArrowRun run;
        SimProps props;
        const double y = 50;
        const V3 car = carNorth(y);
        readBehind(pts, y, line);
        for (int k = 0; k < 2 * kFillSteps; ++k) step(run, line, car, spacing, kNose, props);
        std::set<int> beyond;
        for (const PlacedArrow& a : run.arrows)
            if (alongAhead(line, car, a.pos) > 100.0 + spacing) beyond.insert(a.prop);
        const ArrowTick r = step(run, line, car, spacing, kNose, props, 100.f);
        std::set<int> given;
        for (const PlacedArrow* a : givenNow(run, props.now * kTick)) given.insert(a->prop);
        CHECK(!beyond.empty() && given == beyond && r.trimmed == int(beyond.size()) && r.gaveUp == 0);
        for (const PlacedArrow& a : run.arrows) CHECK(alongAhead(line, car, a.pos) <= 100.0 + spacing + 1e-3);
    }
    {
        ArrowRun run;
        SimProps props;
        double y = 150;
        readBehind(pts, y, line);
        for (int k = 0; k < 2 * kFillSteps; ++k) step(run, line, carNorth(y), spacing, kNose, props);
        for (int k = 0; k * kTick < 1.0; ++k) {
            y -= 5.0 * kTick;
            readBehind(pts, y, line);
            step(run, line, carNorth(y), spacing, kNose, props);
        }
        y -= 25.0;
        const std::vector<V3> cut = straightRoute(0.f, int(std::lround(y)) + 40);
        int waited = 0, refilled = 0;
        for (int k = 0; k * kTick < 1.0; ++k) {
            y -= 5.0 * kTick;
            readBehind(cut, y, line);
            const ArrowTick r = step(run, line, carNorth(y), spacing, kNose, props);
            if (run.farSince >= 0) {
                CHECK(r.placed == 0 && r.refilled == 0 && r.trimmed == 0 && r.gaveUp == 0);
                ++waited;
            } else if (waited > 0) {
                refilled += r.refilled;
            }
        }
        CHECK(waited > 0 && refilled > 0);
    }
}

// SimProps that has no more than `most` chevrons out at once (on the route and leaving): a place beyond that is
// refused, as when the game has no chevron to spare.
struct CappedProps : SimProps {
    size_t most = size_t(-1);
    size_t out() const { return size_t(std::count(used.begin(), used.end(), 1)); }
    bool place(const probe::LinePoint& at, int* handle) { return out() < most && SimProps::place(at, handle); }
};

// A straight route north at the least reach, the car 3 m to the right of it standing until its line is laid out and
// has faded in; then the props object has no more chevrons than are out, and the car backs up 30 m at 2 m/s. In every
// tick in which all of them are out and stay so, and a place before the first arrow has come due, the tick is starved
// and lays nothing (there are such ticks); the near end is laid again only once an arrow taken off the far end has
// faded out and gone, its chevron free; and never are more chevrons out than the props object has.
static void checkBackUpFull(float spacing) {
    using namespace probe;
    const float reach = float(kArrowReachLeast);
    const std::vector<V3> pts = straightRoute(0.f, 1000);
    RouteLine line{};
    ArrowRun run;
    CappedProps props;
    auto stepCapped = [&](V3 car) {
        props.nextStep();
        const ArrowTick r =
            stepArrows(run, line, kSlideDomino, 0.0, car, spacing, reach, kNose, false, props.now * kTick, props);
        checkSlideState(run);
        checkGivenUp(r);
        return r;
    };
    double y = 100;
    readBehind(pts, y, line);
    for (int k = 0; k < kFillSteps; ++k) stepCapped(carNorth(y));
    props.most = props.out();
    std::set<int> trimmedOff;  // arrows taken off the far end, while they fade out
    int starved = 0, refilled = 0;
    bool freed = false;
    for (; y > 70.0;) {
        y = std::max(y - 2.0 * kTick, 70.0);
        const V3 car = carNorth(y);
        readBehind(pts, y, line);
        const bool full = props.out() == props.most;
        const bool due = !run.arrows.empty() &&
                         alongAhead(line, car, run.arrows.front().pos) - spacing >= kArrowFirst + 1e-3;
        const ArrowTick r = stepCapped(car);
        CHECK(props.out() <= props.most);
        for (int p : props.hid) freed = freed || trimmedOff.erase(p) > 0;
        for (const PlacedArrow* a : givenNow(run, props.now * kTick)) trimmedOff.insert(a->prop);
        if (full && due && props.hid.empty()) {
            CHECK(r.starved && r.placed == 0);
            ++starved;
        }
        if (r.refilled > 0) CHECK(freed);
        refilled += r.refilled;
    }
    CHECK(starved > 0 && refilled >= int(30.0 / spacing) - 1);
}

// ---- hints ----
// The hints' radius at the Route Preview row's default, which every hint test but checkNearWithin uses, and where
// a hint shows nothing from on at it.
const float kHintsIn = float(probe::kNearWithinDefault), kHintsOut = kHintsIn + probe::kNearBand;

// The route of the hint tests: north from kO for 1000 m, a point every 14 m and at its end; round to the left on a half
// circle, a point every 2 m or less; then south, `side` metres to the left of the way out, a point every `step` metres,
// to 500 m south of kO, rising 1 mm a metre (1.5 m in all: within kLevelSame of a car on the way out wherever it is).
// A car on the way out has the way back `side` metres off.
static std::vector<probe::V3> uRoute(float side, float step = 14.f) {
    std::vector<probe::V3> v;
    for (float y = 0.f; y < 1000.f; y += 14.f) v.push_back({kO.x, kO.y + y, kO.z});
    const double r = side / 2.0;
    const int n = int(std::ceil(kPi * r / 2.0));
    for (int i = 0; i <= n; ++i)
        v.push_back({float(kO.x - r + r * std::cos(kPi * i / n)), float(kO.y + 1000.0 + r * std::sin(kPi * i / n)), kO.z});
    for (float y = 1000.f - step; y > -500.f; y -= step)
        v.push_back({kO.x - side, kO.y + y, kO.z + 0.001f * (1000.f - y)});
    v.push_back({kO.x - side, kO.y - 500.f, kO.z + 1.5f});
    return v;
}

// The car y metres north of kO, on the way out of uRoute.
static probe::V3 carOut(double y) { return {kO.x, float(kO.y + y), kO.z + 0.7f}; }

// What the plugin reads in a tick at that reach, the game keeping the route from its point `first` on: the line ahead,
// and where the arrows end along it, which is returned; with `stretch` set, also what a look along the whole route finds
// from nearFrom on (held against `was`, the stretch the last look found, when that is set).
static double lookAhead(const std::vector<probe::V3>& pts, size_t first, probe::V3 car, probe::RouteLine& ahead,
                        probe::RouteLine* stretch, const probe::RouteLine* was = nullptr, float reach = probe::kArrowReachDefault) {
    readLine(pts, first, ahead, reach);
    const double me = probe::project(ahead, car).along;
    if (stretch)
        probe::nearStretch(std::vector<probe::V3>(pts.begin() + std::ptrdiff_t(first), pts.end()), car,
                           probe::nearFrom(me, reach, kHintsIn), kHintsIn, *stretch, nullptr, was);
    return me + reach;
}

// One step of the hints, kTick after the one before, at the Route Preview row's default radius unless one is given.
static probe::NearTick nearTick(probe::ArrowRun& run, const probe::RouteLine& stretch, const probe::RouteLine& ahead, double to,
                                probe::V3 car, float spacing, SimProps& props, float within = kHintsIn) {
    props.nextStep();
    const probe::NearTick r = probe::stepNear(run, stretch, ahead, to, car, within, spacing, props.now * kTick, props);
    checkSlideState(run);
    return r;
}

// nearStep, and nearStretch on uRoute: with the car at the start, the stretch lies on the way back, in the route's
// order (so it points back), every point of it but its two ends within kHintsOut of the car and the ends beyond; it
// holds every point of the way back within kHintsOut, `along` is where on the route its point nearest the car lies, and
// `start` where its first point lies. No point of the way out is ever in it while `from` covers them, though they are
// nearer (with `from` short of them, they are what it finds). The way back 100 m off: none. `from` inside what would be
// the stretch: its first point is exactly the route's point at from, and start is from. With points 1 m apart, it stops
// at kNearPoints, its point nearest the car in the middle. Repeated points change nothing; fewer than two points give
// none. besideAhead, with the stretch it looks at reaching beyond both ends of the line ahead: beside the line itself,
// and not beyond either end. nearStep 70 m from the car, halfway from kHintsIn to kHintsOut: 4, a quarter of kFadeSteps
// rounded up.
static void checkNearLine() {
    using namespace probe;
    const int fullest = nearStep(0.0, kHintsIn);
    CHECK(fullest == int(std::ceil(kNearDim * kFadeSteps)) && nearStep(kHintsIn, kHintsIn) == fullest &&
          nearStep(-5.0, kHintsIn) == fullest);
    CHECK(nearStep(kHintsOut, kHintsIn) == 0 && nearStep(kHintsOut + 30.0, kHintsIn) == 0 &&
          nearStep(kHintsOut - 1e-6, kHintsIn) == 1);
    CHECK(nearStep(70.0, kHintsIn) == 4);
    for (double d = 0; d < 100; d += 0.05) {
        const int here = nearStep(d, kHintsIn), on = nearStep(d + 0.05, kHintsIn);
        CHECK(on <= here && here - on <= 1);
    }
    CHECK(fadeShare(fullest) <= kNearDim + 1.0 / kFadeSteps);

    const std::vector<V3> pts = uRoute(25.f);
    RouteLine full{}, s{};
    for (const V3& p : pts) lineAdd(full, p);
    auto back = [](const V3& p, float side) { return p.x == kO.x - side; };
    auto holds = [](const RouteLine& l, const V3& p) { return std::any_of(l.pts.begin(), l.pts.end(), [&](const V3& q) { return same(p, q); }); };
    V3 car = carOut(0);
    double along = -1, start = -1;
    CHECK(nearStretch(pts, car, kArrowReachDefault, kHintsIn, s, &along, nullptr, &start) && s.pts.size() >= 3 &&
          !s.whole);
    for (size_t j = 0; j < full.pts.size(); ++j)  // where its first point, a point of the route's, lies along the route
        if (same(full.pts[j], s.pts.front())) CHECK(start == full.at[j] && start > kArrowReachDefault);
    for (size_t i = 0; i < s.pts.size(); ++i) {
        CHECK(back(s.pts[i], 25.f) && (i == 0 || s.pts[i].y < s.pts[i - 1].y));
        if (i > 0 && i + 1 < s.pts.size()) CHECK(flatDist(s.pts[i], car) <= kHintsOut);
    }
    if (!s.pts.empty()) CHECK(flatDist(s.pts.front(), car) > kHintsOut && flatDist(s.pts.back(), car) > kHintsOut);
    CHECK(near(pointAlong(s, 0).dir.y, -1.0, 1e-6));
    size_t nearest = 0;
    for (size_t j = 0; j < full.pts.size(); ++j) {
        if (full.at[j] <= kArrowReachDefault) continue;
        if (flatDist(full.pts[j], car) <= kHintsOut) CHECK(holds(s, full.pts[j]));
        if (!nearest || flatDist(full.pts[j], car) < flatDist(full.pts[nearest], car)) nearest = j;
    }
    CHECK(along == full.at[nearest] && holds(s, full.pts[nearest]));
    for (double y : {0.0, 60.0, 150.0, 300.0, 500.0}) {
        car = carOut(y);
        CHECK(nearStretch(pts, car, y + kArrowReachDefault, kHintsIn, s));
        for (const V3& p : s.pts) CHECK(back(p, 25.f));
        CHECK(nearStretch(pts, car, y - kArrowReachDefault, kHintsIn, s) && !s.pts.empty() &&
              !back(s.pts[s.pts.size() / 2], 25.f));
    }
    CHECK(!nearStretch(uRoute(100.f), carOut(0), kArrowReachDefault, kHintsIn, s) && s.pts.empty() && s.at.empty());
    // From 1100 m along, past the turn: the way back there is 46 m from the car.
    car = carOut(900);
    CHECK(nearStretch(pts, car, 1100.0, kHintsIn, s, nullptr, nullptr, &start) && s.pts.size() >= 3 && start == 1100.0);
    if (s.pts.size() >= 3) {
        CHECK(same(s.pts[0], pointAlong(full, 1100.0).pos) && flatDist(s.pts[0], car) < kHintsOut);
        for (size_t i = 1; i < s.pts.size(); ++i) CHECK(back(s.pts[i], 25.f) && project(full, s.pts[i]).along > 1100.0);
    }
    // Repeated points, and points 3 cm from the one before: the same stretches.
    std::vector<V3> twice;
    for (const V3& p : pts) {
        twice.push_back(p);
        twice.push_back(p);
        twice.push_back({p.x + 0.03f, p.y, p.z});
    }
    for (const auto& c : {std::pair<double, double>{0.0, kArrowReachDefault}, {900.0, 1100.0}}) {
        RouteLine a{}, b{};
        double alongA = -1, alongB = -2;
        CHECK(nearStretch(pts, carOut(c.first), c.second, kHintsIn, a, &alongA) &&
              nearStretch(twice, carOut(c.first), c.second, kHintsIn, b, &alongB));
        CHECK(a.pts.size() == b.pts.size() && a.at == b.at && alongA == alongB);
        for (size_t i = 0; i < a.pts.size() && i < b.pts.size(); ++i) CHECK(same(a.pts[i], b.pts[i]));
    }
    // Points 1 m apart: kNearPoints, grown both ways in turn from the point nearest the car, all within kHintsOut.
    car = carOut(0);
    CHECK(nearStretch(uRoute(25.f, 1.f), car, kArrowReachDefault, kHintsIn, s) && int(s.pts.size()) == kNearPoints);
    size_t mid = 0;
    for (size_t i = 0; i < s.pts.size(); ++i) {
        CHECK(flatDist(s.pts[i], car) <= kHintsOut && back(s.pts[i], 25.f));
        if (flatDist(s.pts[i], car) < flatDist(s.pts[mid], car)) mid = i;
    }
    CHECK(mid == size_t(kNearPoints / 2) && s.pts[mid].y == kO.y);
    // Fewer than two points: none.
    CHECK(!nearStretch({}, car, -1.0, kHintsIn, s) && !nearStretch({kO}, kO, -1.0, kHintsIn, s) && s.pts.empty());
    CHECK(!nearStretch(pts, car, full.at.back(), kHintsIn, s) && s.pts.empty());
    const std::vector<V3> two = {kO, {kO.x, kO.y + 100.f, kO.z}};
    // The point at from, and the last within 5 cm of it.
    CHECK(!nearStretch(two, two[1], 99.98, kHintsIn, s) && s.pts.empty());
    CHECK(nearStretch(two, two[1], 99.5, kHintsIn, s) && s.pts.size() == 2 && near(s.pts[0].y, kO.y + 99.5, 1e-3));
    const RouteLine l = lineThrough({kO, V3{kO.x, kO.y + 100, kO.z}});
    CHECK(besideAhead(l, -10, 200, V3{kO.x + 1, kO.y + 50, kO.z}) && !besideAhead(l, -10, 200, V3{kO.x + 1, kO.y + 102, kO.z}) &&
          !besideAhead(l, -10, 200, V3{kO.x + 1, kO.y - 2, kO.z}));
}

// Where the hints' part of the route begins (nearFrom): where the arrows end, and never nearer than kHintsOut. At the
// least reach, the car driven along a straight route: the route's own way on beyond the arrows lies within kHintsOut (a
// stretch from where they end is found), but none from nearFrom is, and no hint is ever laid. The way back of uRoute is
// found from there as from the default reach.
static void checkNearReach() {
    using namespace probe;
    CHECK(nearFrom(10.0, float(kArrowReachLeast), kHintsIn) == 10.0 + kHintsOut &&
          nearFrom(10.0, float(kArrowReachDefault), kHintsIn) == 10.0 + kArrowReachDefault);
    CHECK(nearFrom(10.0, float(kArrowReachMost), kHintsIn) == 10.0 + kArrowReachMost);
    const std::vector<V3> pts = straightRoute(0.f);
    RouteLine ahead{}, stretch{}, on{};
    ArrowRun run;
    SimProps props;
    for (double y = 50; y < 250; y += 0.5) {
        const V3 car = carNorth(y);
        const size_t first = size_t(std::floor((y - 5.0) / 10.0));
        const double to = lookAhead(pts, first, car, ahead, &stretch, nullptr, float(kArrowReachLeast));
        CHECK(nearStretch(std::vector<V3>(pts.begin() + std::ptrdiff_t(first), pts.end()), car, to, kHintsIn, on) &&
              stretch.pts.empty());
        const NearTick r = nearTick(run, stretch, ahead, to, car, nearSpacing(5.f, kHintsIn), props);
        CHECK(r.placed == 0 && run.arrows.empty() && run.leaving.empty());
    }
    RouteLine least{}, most{};
    CHECK(nearStretch(uRoute(25.f), carOut(0), nearFrom(0.0, float(kArrowReachLeast), kHintsIn), kHintsIn, least) &&
          nearStretch(uRoute(25.f), carOut(0), nearFrom(0.0, float(kArrowReachDefault), kHintsIn), kHintsIn, most) &&
          least.at == most.at);
}

// The car standing; hints laid on the stretch, the line ahead at `to`, spacing `gap`: from the stretch's point nearest
// the car outwards, each at one end of the line, kNearPlaceMax a step at most and kNearMost in all, `gap` apart along
// the stretch, each showing nearStep of its distance, or less while it fades in (fadedIn), from the step it is laid in
// (sent at once: it is never the full step), which is never more than the fullest nor 0. Once they are all out,
// nothing changes but the fade in of those laid last, which only rises; by the end every one shows the step of its
// distance. 40 steps: time enough.
static void fillNear(probe::ArrowRun& run, SimProps& props, const probe::RouteLine& stretch, const probe::RouteLine& ahead,
                     double to, probe::V3 car, float gap) {
    using namespace probe;
    const double mid = std::min(std::max(project(stretch, car).along, 0.0), lineLength(stretch));
    for (int k = 0; k < 40; ++k) {
        const size_t had = run.arrows.size();
        const NearTick r = nearTick(run, stretch, ahead, to, car, gap, props);
        checkHandles(run, props);
        CHECK(r.hidden == 0 && r.gaveUp == 0 && !r.starved && props.hid.empty() && props.moved.empty() && run.leaving.empty());
        CHECK(r.placed == int(props.placed.size()) && r.placed <= kNearPlaceMax && int(run.arrows.size()) <= kNearMost);
        if (k == 0 && r.placed > 0) CHECK(near(project(stretch, props.laid[size_t(props.placed[0])]).along, mid, 1e-3));
        const double t = props.now * kTick;
        if (k > 0 && run.arrows.size() == had) {
            CHECK(props.calls() == props.faded.size());
            for (const auto& f : props.faded) {
                const PlacedArrow* a = byProp(run.arrows, f.first);
                CHECK(a != nullptr && t - a->laid < kFadeIn + kTick / 2);
            }
        }
        for (int p : props.placed) {
            const PlacedArrow* a = byProp(run.arrows, p);
            CHECK(a != nullptr && props.wasFaded(p));
            if (a) CHECK(a->prop == run.arrows.front().prop || a->prop == run.arrows.back().prop);
        }
        for (size_t j = 0; j < run.arrows.size(); ++j) {
            const PlacedArrow& a = run.arrows[j];
            CHECK(a.step == fadedIn(nearStep(flatDist(a.pos, car), kHintsIn), a, t) && a.step >= 1 &&
                  a.step <= nearStep(0.0, kHintsIn) && !a.sliding);
            if (j > 0) CHECK(near(project(stretch, a.pos).along - project(stretch, run.arrows[j - 1].pos).along, gap, 1e-3));
        }
    }
    for (const PlacedArrow& a : run.arrows) CHECK(a.step == nearStep(flatDist(a.pos, car), kHintsIn));
}

// The car standing 300 m along the way out of uRoute, the way back `side` metres off: the hints are every place `gap`
// apart from the stretch's point nearest the car on, both ways, that lies on the stretch and where a hint shows, and no
// other, as many as kNearMost lets; on the way back, pointing the way the route runs there. checkNearGone and the
// tests after it start from here.
struct NearStart {
    std::vector<probe::V3> pts;
    size_t first;  // the route's first point as the game keeps it: the last one at or behind the car
    probe::V3 car;
    probe::RouteLine ahead, stretch;
    double to;
    float gap;
    probe::ArrowRun run;
    SimProps props;
};

static void startNear(NearStart& n, float spacing, float side) {
    using namespace probe;
    n.pts = uRoute(side);
    n.first = 300 / 14;
    n.car = carOut(300);
    n.to = lookAhead(n.pts, n.first, n.car, n.ahead, &n.stretch);
    n.gap = nearSpacing(spacing, kHintsIn);
    CHECK(n.stretch.pts.size() >= 3);
    fillNear(n.run, n.props, n.stretch, n.ahead, n.to, n.car, n.gap);
    const double len = lineLength(n.stretch), mid = std::min(std::max(project(n.stretch, n.car).along, 0.0), len);
    auto shows = [&](double at) {
        return at >= 0 && at <= len && nearStep(flatDist(pointAlong(n.stretch, at).pos, n.car), kHintsIn) > 0;
    };
    int lo = 0, hi = 0;
    while (shows(mid - n.gap * (lo + 1))) ++lo;
    while (shows(mid + n.gap * (hi + 1))) ++hi;
    const std::vector<PlacedArrow>& hints = n.run.arrows;
    CHECK(int(hints.size()) == std::min(lo + hi + 1, kNearMost));
    if (lo + hi + 1 <= kNearMost && !hints.empty())
        CHECK(near(project(n.stretch, hints.front().pos).along, mid - n.gap * lo, 1e-3) &&
              near(project(n.stretch, hints.back().pos).along, mid + n.gap * hi, 1e-3));
    for (const PlacedArrow& a : hints) CHECK(a.pos.x == kO.x - side && a.dir.x == 0.f && a.dir.y == -1.f);
}

static void checkNearStanding(float spacing, float side) {
    NearStart n;
    startNear(n, spacing, side);
}

// The stretch gone, the car standing: for kRouteSettle nothing at all happens; then every hint is given up at once and
// fades out (checkLeaving), and all are gone kRouteSettle + kCrossFade after the stretch went. Nothing is placed.
static void checkNearGone(float spacing) {
    using namespace probe;
    NearStart n;
    startNear(n, spacing, 25.f);
    ArrowRun& run = n.run;
    SimProps& props = n.props;
    const size_t had = run.arrows.size();
    const double from = (props.now + 1) * kTick;
    bool given = false;
    int gone = 0;
    for (int k = 0; k < 60; ++k) {
        const std::vector<PlacedArrow> leaving = run.leaving;
        const NearTick r = nearTick(run, RouteLine{}, n.ahead, n.to, n.car, n.gap, props);
        const double t = props.now * kTick;
        gone += checkLeaving(leaving, run, props, t);
        checkHandles(run, props);
        CHECK(r.placed == 0 && props.moved.empty() && r.hidden == int(props.hid.size()));
        if (t - from < kRouteSettle) {
            CHECK(props.calls() == 0 && r.gaveUp == 0 && run.arrows.size() == had);
            continue;
        }
        CHECK(r.gaveUp == (given ? 0 : int(had)) && run.arrows.empty());
        given = true;
        if (t - from >= kRouteSettle + kCrossFade + 2 * kTick + 1e-9) CHECK(run.leaving.empty());
    }
    CHECK(had > 2 && given && gone == int(had) && run.leaving.empty());
}

// The stretch 3.5 m nearer the car, which stands: the hints slide, as arrows do. None is hidden or given up; each moves
// in every step, nearer its place each time, until it lies exactly on the new stretch, all within 0.9 s, in their order
// and `gap` apart; nothing else moves, and anything laid meanwhile is laid on the new stretch (the last hint is taken
// away first, so that one is).
static void checkNearSlide(float spacing) {
    using namespace probe;
    NearStart n;
    startNear(n, spacing, 25.f);
    RouteLine ahead{}, nearer{};
    lookAhead(uRoute(21.5f), n.first, n.car, ahead, &nearer);
    // The last hint taken away first, so that its place is free and a hint is laid there during the slide.
    n.props.nextStep();
    n.props.hide(n.run.arrows.back().prop);
    n.run.arrows.pop_back();
    int laid = 0;
    std::map<int, double> onWay;
    for (const PlacedArrow& a : n.run.arrows) onWay[a.prop] = 1e9;
    for (int k = 1; k <= 60; ++k) {
        const NearTick r = nearTick(n.run, nearer, ahead, n.to, n.car, n.gap, n.props);
        checkHandles(n.run, n.props);
        CHECK(r.gaveUp == 0 && r.hidden == 0 && n.props.hid.empty() && n.run.leaving.empty() && n.run.farSince < 0);
        for (const auto& m : n.props.moved) CHECK(onWay.count(m.first) == 1);
        for (int p : n.props.placed) {
            CHECK(project(nearer, n.props.laid[size_t(p)]).off < 1e-3);
            ++laid;
        }
        for (auto it = onWay.begin(); it != onWay.end();) {
            const PlacedArrow* a = byProp(n.run.arrows, it->first);
            CHECK(a != nullptr && n.props.wasMoved(it->first));
            if (!a) {
                it = onWay.erase(it);
                continue;
            }
            const double off = project(nearer, a->pos).off;
            CHECK(off < it->second);
            it->second = off;
            if (a->sliding) {
                ++it;
                continue;
            }
            CHECK(off < 1e-3);
            it = onWay.erase(it);
        }
        if (k * kTick >= 0.9) CHECK(onWay.empty());
        for (size_t j = 1; j < n.run.arrows.size(); ++j)
            CHECK(near(project(nearer, n.run.arrows[j].pos).along - project(nearer, n.run.arrows[j - 1].pos).along, n.gap, 1e-2));
    }
    CHECK(onWay.empty() && laid > 0);
}

// The stretch 9 m nearer the car, which stands: too far to slide. Not a call for kRouteSettle; then every hint is given
// up at once and fades out (checkLeaving), while new ones are laid on the new stretch from its point nearest the car.
// Nothing ever moves.
static void checkNearFar(float spacing) {
    using namespace probe;
    NearStart n;
    startNear(n, spacing, 25.f);
    RouteLine ahead{}, nearer{};
    lookAhead(uRoute(16.f), n.first, n.car, ahead, &nearer);
    const size_t had = n.run.arrows.size();
    const double from = (n.props.now + 1) * kTick;
    int given = 0, gone = 0;
    for (int k = 0; k < 60; ++k) {
        const std::vector<PlacedArrow> leaving = n.run.leaving;
        const NearTick r = nearTick(n.run, nearer, ahead, n.to, n.car, n.gap, n.props);
        gone += checkLeaving(leaving, n.run, n.props, n.props.now * kTick);
        checkHandles(n.run, n.props);
        CHECK(n.props.moved.empty() && r.placed <= kNearPlaceMax);
        if (n.props.now * kTick - from < kRouteSettle) {
            CHECK(n.props.calls() == 0 && r.gaveUp == 0 && n.run.arrows.size() == had && n.run.farSince >= 0);
            continue;
        }
        if (!given++) CHECK(r.gaveUp == int(had) && n.run.leaving.size() == had && r.placed == kNearPlaceMax);
        else CHECK(r.gaveUp == 0);
        for (const PlacedArrow& a : n.run.arrows) CHECK(project(nearer, a.pos).off < 1e-3);
    }
    CHECK(had > 2 && given > 0 && gone == int(had) && n.run.leaving.empty() && n.run.arrows.size() >= had);
}

// The stretch's first point moved on along it, the car standing, as when the line ahead reaches it: now from half way
// between two hints. Those before it are given up at once, alone; the rest stay as they are, and none is laid before
// the stretch's new first point.
static void checkNearCut(float spacing) {
    using namespace probe;
    NearStart n;
    startNear(n, spacing, 25.f);
    const std::vector<V3> route(n.pts.begin() + std::ptrdiff_t(n.first), n.pts.end());
    RouteLine full{}, cut{};
    for (const V3& p : route) lineAdd(full, p);
    const std::vector<PlacedArrow> before = n.run.arrows;
    const size_t m = before.size() / 2;
    CHECK(m > 0);
    if (!m) return;
    const double from = (project(full, before[m - 1].pos).along + project(full, before[m].pos).along) / 2;
    CHECK(nearStretch(route, n.car, from, kHintsIn, cut));
    NearTick r = nearTick(n.run, cut, n.ahead, n.to, n.car, n.gap, n.props);
    checkHandles(n.run, n.props);
    CHECK(r.gaveUp == int(m) && r.placed == 0 && r.hidden == 0 && n.props.moved.empty() && n.run.leaving.size() == m);
    for (size_t j = 0; j < before.size(); ++j) {
        const PlacedArrow* a = byProp(j < m ? n.run.leaving : n.run.arrows, before[j].prop);
        CHECK(a != nullptr && (j < m || same(a->pos, before[j].pos)));
    }
    for (int k = 0; k < 30; ++k) {
        r = nearTick(n.run, cut, n.ahead, n.to, n.car, n.gap, n.props);
        CHECK(r.gaveUp == 0 && r.placed == 0 && n.props.moved.empty());
    }
    for (const PlacedArrow& a : n.run.arrows) CHECK(project(full, a.pos).along > from);
}

// The line ahead beside the stretch, 2 m off, the car standing beside it before the stretch: with the arrows reaching
// past the hints' places none is ever laid; hints laid while the line ahead was elsewhere are all given up at once when
// it comes that close, and none is laid again. With the arrows ending short of some of them, only those beside the
// arrows are given up, alone, and none is laid there again: the one nearest the end lies beyond it, within a spacing.
// The line ahead going on behind the car, as keepBehind keeps it for the smoothing, holds no arrow: a stretch that
// crosses it 20 m behind the car gets the very hints it gets with the line ahead beginning at the car, one on the line.
static void checkNearAhead(float spacing) {
    using namespace probe;
    const float gap = nearSpacing(spacing, kHintsIn);
    std::vector<V3> a, f, s, c;
    for (int i = -15; i <= 24; ++i) {
        a.push_back({kO.x, kO.y + 10.f * float(i), kO.z});
        f.push_back({kO.x + 50.f, kO.y + 10.f * float(i), kO.z});
    }
    for (int i = 0; i <= 14; ++i) s.push_back({kO.x - 2.f, kO.y + 100.f - 14.f * float(i), kO.z});
    for (int i = 0; i <= 10; ++i) c.push_back({kO.x + 70.f - 14.f * float(i), kO.y - 20.f, kO.z});
    RouteLine ahead{}, elsewhere{}, stretch{}, cross{}, fromCar{};
    readLine(a, 0, ahead);
    readLine(f, 0, elsewhere);
    readLine(s, 0, stretch);
    readLine(c, 0, cross);
    readLine(a, 15, fromCar);  // from the point at the car on
    const V3 car{kO.x + 20.f, kO.y - 100.f, kO.z};
    const double me = project(ahead, car).along;
    {
        ArrowRun run;
        SimProps props;
        for (int k = 0; k < 60; ++k) {
            const NearTick r = nearTick(run, stretch, ahead, lineLength(ahead), car, gap, props);
            CHECK(props.calls() == 0 && r.placed == 0 && run.arrows.empty());
        }
    }
    {
        ArrowRun run;
        SimProps props;
        fillNear(run, props, stretch, elsewhere, lineLength(elsewhere), car, gap);
        const size_t had = run.arrows.size();
        NearTick r = nearTick(run, stretch, ahead, lineLength(ahead), car, gap, props);
        CHECK(had > 2 && r.gaveUp == int(had) && r.placed == 0 && run.arrows.empty() && run.leaving.size() == had);
        for (int k = 0; k < 40; ++k) {
            r = nearTick(run, stretch, ahead, lineLength(ahead), car, gap, props);
            CHECK(r.gaveUp == 0 && r.placed == 0 && run.arrows.empty());
        }
        CHECK(run.leaving.empty());
    }
    {
        ArrowRun run;
        SimProps props;
        fillNear(run, props, stretch, elsewhere, lineLength(elsewhere), car, gap);
        const size_t had = run.arrows.size();
        const double to = project(ahead, {kO.x, kO.y - 61.f, kO.z}).along;  // 39 m on: between two hints at every spacing
        NearTick r = nearTick(run, stretch, ahead, to, car, gap, props);
        CHECK(r.gaveUp > 0 && r.placed == 0 && !run.arrows.empty() && run.leaving.size() == size_t(r.gaveUp) &&
              run.arrows.size() + run.leaving.size() == had);
        for (const PlacedArrow& h : run.leaving) CHECK(project(ahead, h.pos).along >= me && project(ahead, h.pos).along <= to);
        for (int k = 0; k < 40; ++k) {
            r = nearTick(run, stretch, ahead, to, car, gap, props);
            CHECK(r.gaveUp == 0 && r.placed == 0);
        }
        for (const PlacedArrow& h : run.arrows) CHECK(project(ahead, h.pos).along > to);
        if (!run.arrows.empty()) CHECK(project(ahead, run.arrows.back().pos).along <= to + gap);
    }
    const V3 onLine{kO.x, kO.y, kO.z};
    ArrowRun behind, atCar;
    SimProps pb, pc;
    fillNear(behind, pb, cross, ahead, lineLength(ahead), onLine, gap);
    fillNear(atCar, pc, cross, fromCar, lineLength(fromCar), onLine, gap);
    CHECK(behind.arrows.size() >= 3 && behind.arrows.size() == atCar.arrows.size());
    for (size_t j = 0; j < behind.arrows.size() && j < atCar.arrows.size(); ++j) CHECK(same(behind.arrows[j].pos, atCar.arrows[j].pos));
    const double here = project(ahead, onLine).along;
    CHECK(std::any_of(behind.arrows.begin(), behind.arrows.end(), [&](const PlacedArrow& h) {
        const LineSpot q = project(ahead, h.pos);
        return q.off <= kNearClear && q.along < here;
    }));
}

// The car driving 500 m north along the way out, 0.5 m a step, against the way back 25 m off, the stretch looked for
// every `lookEvery` steps, the game trimming the route behind the car. New hints are laid only ahead of the car, at the
// list's front, and show step 1 when laid (with the stretch looked for every step; with an older stretch, no more than
// what the car comes nearer between two looks gives); each then rises a step at most at a time, to the fullest as it
// passes, falls again behind, and is hidden only from step 1, as nearStep gives 0: nothing pops. None is given up, the
// list stays in route order, `gap` apart, and there are never more than kNearMost.
static void checkNearDrive(float spacing, int lookEvery) {
    using namespace probe;
    const std::vector<V3> pts = uRoute(25.f);
    RouteLine back{}, ahead{}, stretch{};
    for (const V3& p : pts)
        if (p.x == kO.x - 25.f) lineAdd(back, p);
    const float gap = nearSpacing(spacing, kHintsIn);
    const int fullest = nearStep(0.0, kHintsIn), newest = nearStep(kHintsOut - 0.5 * lookEvery, kHintsIn);
    CHECK(lookEvery > 1 || newest == 1);
    ArrowRun run;
    SimProps props;
    double to = lookAhead(pts, 0, carOut(0), ahead, &stretch);
    fillNear(run, props, stretch, ahead, to, carOut(0), gap);
    struct Seen { int last, most; bool falling, born; };  // born: laid as the car came, not at the start
    std::map<int, Seen> seen;
    for (const PlacedArrow& a : run.arrows) seen[a.prop] = {a.step, a.step, false, false};
    int born = 0, passed = 0;
    for (int k = 1; k <= 1000; ++k) {
        const double y = 0.5 * k;
        const V3 car = carOut(y);
        to = lookAhead(pts, size_t(y / 14.0), car, ahead, k % lookEvery == 0 ? &stretch : nullptr);
        const std::vector<PlacedArrow> before = run.arrows;
        const NearTick r = nearTick(run, stretch, ahead, to, car, gap, props);
        checkHandles(run, props);
        CHECK(r.gaveUp == 0 && !r.starved && run.leaving.empty() && run.farSince < 0 && props.moved.empty());
        CHECK(int(run.arrows.size()) <= kNearMost && r.hidden == int(props.hid.size()) && r.placed <= 1);
        auto fresh = [&](int p) { return std::find(props.placed.begin(), props.placed.end(), p) != props.placed.end(); };
        for (int p : props.hid) {
            const PlacedArrow* b = byProp(before, p);
            CHECK(b != nullptr && (!props.wasFaded(p) || fresh(p)));
            if (b) CHECK(b->step == 1 && nearStep(flatDist(b->pos, car), kHintsIn) == 0);
            const auto it = seen.find(p);
            CHECK(it != seen.end());
            if (it == seen.end()) continue;
            if (it->second.born) {
                ++passed;
                CHECK(it->second.most == fullest);
            }
            seen.erase(it);
        }
        for (int p : props.placed) {
            CHECK(!run.arrows.empty() && run.arrows.front().prop == p);
            const PlacedArrow* a = byProp(run.arrows, p);
            CHECK(a && a->step >= 1 && a->step <= newest);
            if (a) seen[p] = {a->step, a->step, false, true};
            ++born;
        }
        for (size_t j = 0; j < run.arrows.size(); ++j) {
            const PlacedArrow& a = run.arrows[j];
            CHECK(a.step == fadedIn(nearStep(flatDist(a.pos, car), kHintsIn), a, props.now * kTick));
            if (j > 0) CHECK(near(project(back, a.pos).along - project(back, run.arrows[j - 1].pos).along, gap, 1e-2));
            if (fresh(a.prop)) continue;
            Seen& s = seen[a.prop];
            CHECK(std::abs(a.step - s.last) <= 1 && props.wasFaded(a.prop) == (a.step != s.last));
            if (a.step < s.last) s.falling = true;
            if (a.step > s.last) CHECK(!s.falling);
            s.last = a.step;
            s.most = std::max(s.most, a.step);
        }
    }
    CHECK(born > 20 && passed > 10);
}

// The car driving north along the way out towards the turn, 0.5 m a step from 700 m to 940 m, then standing for 60
// steps, the stretch looked for every `lookEvery` steps from where the arrows end. Once the line ahead has come round the
// turn it reaches down the way back towards the car, so the hints there are given up one after another while the car
// comes nearer to them, some of them where the step of their distance rises. A leaving hint's step never rises: it falls
// a step at a time at most, and the hint is hidden once, from step 1, kCrossFade after it was given up (checkLeaving).
// The hints that stay show the step of their distance, and every hint given up has gone by the end.
static void checkNearApproach(float spacing, int lookEvery) {
    using namespace probe;
    const std::vector<V3> pts = uRoute(25.f);
    RouteLine ahead{}, stretch{};
    const float gap = nearSpacing(spacing, kHintsIn);
    ArrowRun run;
    SimProps props;
    double to = lookAhead(pts, 700 / 14, carOut(700), ahead, &stretch);
    fillNear(run, props, stretch, ahead, to, carOut(700), gap);
    int given = 0, gone = 0, nearer = 0;
    for (int k = 1; k <= 540; ++k) {
        const double y = 700 + 0.5 * std::min(k, 480);
        const V3 car = carOut(y);
        to = lookAhead(pts, size_t(y / 14.0), car, ahead, k % lookEvery == 0 ? &stretch : nullptr);
        const std::vector<PlacedArrow> leaving = run.leaving;
        for (const PlacedArrow& b : leaving) nearer += nearStep(flatDist(b.pos, car), kHintsIn) > b.step;
        const NearTick r = nearTick(run, stretch, ahead, to, car, gap, props);
        gone += checkLeaving(leaving, run, props, props.now * kTick);
        checkHandles(run, props);
        given += r.gaveUp;
        CHECK(r.hidden == int(props.hid.size()) && props.moved.empty());
        for (const PlacedArrow& a : run.arrows)
            CHECK(a.step == fadedIn(nearStep(flatDist(a.pos, car), kHintsIn), a, props.now * kTick));
    }
    CHECK(given >= 3 && nearer > 0 && gone == given && run.leaving.empty());
}

// A route that passes a car on its way out twice more: north from kO for 1000 m, a point every 14 m; back south 25 m to
// the left of the way out, a point every 28 m, to 288 m south of kO; then north again `right` metres to the right of the
// way out, a point every 28 m half way between the left's, to 1300 m north of kO. With `right` 25 the two are as near
// the car as each other, and the nearest of their points lies on one side, then on the other, every 14 m it drives.
static std::vector<probe::V3> twoWays(float right) {
    std::vector<probe::V3> v;
    for (float y = 0.f; y < 1000.f; y += 14.f) v.push_back({kO.x, kO.y + y, kO.z});
    for (float y = 1000.f; y > -300.f; y -= 28.f) v.push_back({kO.x - 25.f, kO.y + y, kO.z});
    for (float y = -302.f; y < 1300.f; y += 28.f) v.push_back({kO.x + right, kO.y + y, kO.z});
    return v;
}

// Two later parts of the route as near the car as each other (twoWays), the car driving north from 300 m to 600 m along
// the way out. Looked for afresh every metre, the stretch goes from one side to the other and back again; held against
// the one the last look found, it stays on the side it was first found on (the left: the car starts level with one of its
// points). A part nearer by more than kNearKeep takes it over at once. Then the hints, 0.5 m a step, the stretch looked
// for as often as the plugin looks: looked for afresh, they are given up again and again; held against the last stretch,
// none is ever given up and every one lies on the left.
static void checkNearTwo(float spacing) {
    using namespace probe;
    const std::vector<V3> pts = twoWays(25.f);
    auto side = [](const RouteLine& l) { return l.pts.size() < 3 ? 0.f : l.pts[l.pts.size() / 2].x - kO.x; };
    RouteLine fresh{}, held{}, was{};
    int hops = 0;
    for (int y = 300; y <= 600; ++y) {
        const V3 car = carOut(y);
        const float before = side(fresh);
        CHECK(nearStretch(pts, car, y + kArrowReachDefault, kHintsIn, fresh));
        hops += y > 300 && side(fresh) != before;
        std::swap(held, was);
        CHECK(nearStretch(pts, car, y + kArrowReachDefault, kHintsIn, held, nullptr, &was) && side(held) == -25.f);
    }
    CHECK(hops >= 10);
    const std::vector<V3> far = twoWays(40.f), nearer = twoWays(12.f);
    for (int y = 300; y <= 600; y += 5) {
        const V3 car = carOut(y);
        CHECK(nearStretch(far, car, y + kArrowReachDefault, kHintsIn, was) && side(was) == -25.f);
        CHECK(nearStretch(nearer, car, y + kArrowReachDefault, kHintsIn, held, nullptr, &was) && side(held) == 12.f);
    }
    const float gap = nearSpacing(spacing, kHintsIn);
    const int lookEvery = int(std::lround(kNearScan / kTick));
    for (bool hold : {false, true}) {
        RouteLine ahead{}, stretch{}, last{};
        ArrowRun run;
        SimProps props;
        int gaveUp = 0;
        for (int k = 0; k <= 600; ++k) {
            const double y = 300 + 0.5 * k;
            const V3 car = carOut(y);
            const bool look = k % lookEvery == 0;
            if (look) std::swap(stretch, last);
            const double to = lookAhead(pts, size_t(y / 14.0), car, ahead, look ? &stretch : nullptr, hold ? &last : nullptr);
            const NearTick r = nearTick(run, stretch, ahead, to, car, gap, props);
            checkHandles(run, props);
            gaveUp += r.gaveUp;
            if (hold) CHECK(r.gaveUp == 0 && run.leaving.empty() && side(stretch) == -25.f);
            if (hold) for (const PlacedArrow& a : run.arrows) CHECK(a.pos.x == kO.x - 25.f);
        }
        CHECK(run.arrows.size() >= 3 && (hold ? gaveUp == 0 : gaveUp > int(run.arrows.size())));
    }
}

// The arrows, then the hints, given up while they fade in, the car standing: an arrow laid along a straight route five
// steps before, showing s < kFadeSteps, never shows more than s while it leaves, and goes within kCrossFade and a step;
// the arrows laid in their place meanwhile fade in afresh. The same for the hints on uRoute, given up three steps after
// the first was laid.
static void checkFadeInLeaving() {
    using namespace probe;
    auto leaves = [](ArrowRun& run, SimProps& props, auto&& tick) {
        const double t = props.now * kTick;
        std::map<int, int> shown;
        for (const PlacedArrow& a : run.arrows) shown[a.prop] = a.step;
        giveUpAll(run, t);
        CHECK(shown.size() >= 3 && run.leaving.size() == shown.size());
        for (const auto& s : shown) CHECK(s.second < kFadeSteps);
        for (int k = 0; k < 30 && !shown.empty(); ++k) {
            tick();
            const double now = props.now * kTick;
            for (auto it = shown.begin(); it != shown.end();) {
                const PlacedArrow* a = byProp(run.leaving, it->first);
                if (a) CHECK(a->step <= it->second && a->step >= 1 && now - t < kCrossFade + kTick / 2);
                if (!a) CHECK(props.wasHidden(it->first) && now - t > kCrossFade - 1e-9);
                it = a ? std::next(it) : shown.erase(it);
            }
        }
        CHECK(shown.empty() && run.leaving.empty());
    };
    {
        const std::vector<V3> pts = straightRoute(0.f);
        RouteLine line{};
        readBehind(pts, 5.0, line);
        ArrowRun run;
        SimProps props;
        auto tick = [&] {
            step(run, line, carNorth(5.0), 5.f, kNose, props);
            for (const PlacedArrow& a : run.arrows)
                CHECK(a.step == fadedIn(fadeStep(aheadOf(a, carNorth(5.0)) - kNose), a, props.now * kTick));
        };
        for (int k = 0; k < 5; ++k) tick();
        leaves(run, props, tick);
        CHECK(!run.arrows.empty());
    }
    {
        const std::vector<V3> pts = uRoute(25.f);
        const V3 car = carOut(300);
        RouteLine ahead{}, stretch{};
        const double to = lookAhead(pts, 300 / 14, car, ahead, &stretch);
        ArrowRun run;
        SimProps props;
        auto tick = [&] { nearTick(run, stretch, ahead, to, car, nearSpacing(5.f, kHintsIn), props); };
        for (int k = 0; k < 3; ++k) tick();
        leaves(run, props, tick);
    }
}

// Two later parts of a route that pass a car 300 m along its way out, one to each side: north from kO for 1000 m, a
// point every 14 m; back south `left` metres to the left of the way out, a point every 2 m, to 300 m south of kO; then
// north again `right` metres to the right of it, a point every 2 m, to 1300 m north of kO. Each has a point abeam of
// the car, so that the car is `left` metres from the one and `right` from the other.
static std::vector<probe::V3> twoSides(float left, float right) {
    std::vector<probe::V3> v;
    for (float y = 0.f; y < 1000.f; y += 14.f) v.push_back({kO.x, kO.y + y, kO.z});
    for (float y = 1000.f; y >= -300.f; y -= 2.f) v.push_back({kO.x - left, kO.y + y, kO.z});
    for (float y = -300.f; y <= 1300.f; y += 2.f) v.push_back({kO.x + right, kO.y + y, kO.z});
    return v;
}

// The hints' radius (nearStep, nearFrom, nearStretch, nearSpacing and stepNear given `within`) at the Route Preview
// row's least, default and most, 20, 60 and 150 m: nearStep is the fullest, kNearDim of kFadeSteps rounded up,
// within `within`, 0 from within + kNearBand on, and falls between, a step at most in 5 cm. nearFrom lies the reach
// on, or within + kNearBand when that is further. nearStretch, the car 300 m along the way out of uRoute, finds the way
// back 5 m inside within + kNearBand and not 5 m outside it; held against the stretch the last look found, the part
// that one lies on counts kNearKeep nearer within within + kNearBand, and no nearer beyond it (twoSides). For the
// spacings 3, 5 and 10: nearSpacing is the spacing, or the gap at which kNearMost hints cover 2 (within + kNearBand)
// where the spacing would not, so never less than the spacing (6.4 m at 5 and 60); and hints laid by stepNear on a
// straight stretch east through the car, 30 m longer than the range each way, lie that gap apart, kNearMost at most,
// the run reaching both ends of the range: a place one gap beyond either end hint would show nothing.
static void checkNearWithin() {
    using namespace probe;
    const int fullest = int(std::ceil(kNearDim * kFadeSteps));
    CHECK(near(nearSpacing(5.f, 60.f), 6.4, 1e-5) && near(nearSpacing(3.f, 20.f), 3.2, 1e-5) &&
          nearSpacing(10.f, 20.f) == 10.f && near(nearSpacing(10.f, 150.f), 13.6, 1e-5));
    for (int w : {kNearWithinLeast, kNearWithinDefault, kNearWithinMost}) {
        const float within = float(w), out = within + kNearBand;
        CHECK(nearStep(0.0, within) == fullest && nearStep(within, within) == fullest &&
              nearStep(-5.0, within) == fullest);
        CHECK(nearStep(out, within) == 0 && nearStep(out + 30.0, within) == 0 && nearStep(out - 1e-6, within) == 1);
        for (double d = within; d < out + 1.0; d += 0.05) {
            const int here = nearStep(d, within), on = nearStep(d + 0.05, within);
            CHECK(on <= here && here - on <= 1 && (here > 0) == (d < out));
        }
        for (int reach : {kArrowReachLeast, kArrowReachDefault, kArrowReachMost})
            CHECK(nearFrom(10.0, float(reach), within) == 10.0 + std::max(double(reach), double(out)));
        const V3 car = carOut(300);
        for (float side : {out - 5.f, out + 5.f}) {
            RouteLine s{};
            const double from = nearFrom(300.0, float(kArrowReachDefault), within);
            const bool found = nearStretch(uRoute(side), car, from, within, s);
            CHECK(found == (side < out));
            if (!found) continue;
            double nearest = 1e9;
            for (const V3& p : s.pts) nearest = std::min(nearest, flatDist(p, car));
            CHECK(s.pts.size() >= 3 && near(nearest, side, 1e-2));
        }
        // Held against the stretch the last look found (was), the left part of twoSides out - 5 off the car: with the
        // right out - 3 off, the look finds the left; with the car then 1.5 m to the right, the right 1 m the nearer, a
        // look afresh finds the right, and one held against the left keeps the left. With the right out + 5 off, the
        // look finds the left; with the car then 7 m to the right, the left out + 2 off and the right out - 2, one held
        // against the left finds the right: the left lies beyond the reach, and counts no nearer.
        auto onLeft = [](const RouteLine& l) { return l.pts.size() >= 2 && l.pts[l.pts.size() / 2].x < kO.x; };
        for (float right : {out - 3.f, out + 5.f}) {
            const std::vector<V3> pts = twoSides(out - 5.f, right);
            const bool keeps = right < out;  // the left stays within the reach once the car has moved
            const V3 moved{car.x + (keeps ? 1.5f : 7.f), car.y, car.z};
            const double from = nearFrom(300.0, float(kArrowReachDefault), within);
            RouteLine was{}, fresh{}, held{};
            CHECK(nearStretch(pts, car, from, within, was) && onLeft(was));
            CHECK(nearStretch(pts, moved, from, within, fresh) && !onLeft(fresh));
            CHECK(nearStretch(pts, moved, from, within, held, nullptr, &was) && onLeft(held) == keeps);
        }
        for (float spacing : {3.f, 5.f, 10.f}) {
            const float gap = nearSpacing(spacing, within);
            CHECK(gap >= spacing && gap * float(kNearMost - 1) >= 2.f * out - 1e-3f);
            CHECK(gap == spacing || near(gap * float(kNearMost - 1), 2.0 * out, 1e-3));
            std::vector<V3> east;
            for (double x = -out - 30.0; x <= out + 30.0 + 1e-9; x += 2.0)
                east.push_back({float(car.x + x), car.y, kO.z});
            const RouteLine stretch = lineThrough(east, false);
            ArrowRun run;
            SimProps props;
            for (int k = 0; k < 40; ++k) nearTick(run, stretch, RouteLine{}, 0.0, car, gap, props, within);
            const std::vector<PlacedArrow>& hints = run.arrows;
            CHECK(!hints.empty() && int(hints.size()) <= kNearMost && run.leaving.empty());
            if (hints.empty()) continue;
            for (size_t j = 1; j < hints.size(); ++j)
                CHECK(near(project(stretch, hints[j].pos).along - project(stretch, hints[j - 1].pos).along, gap, 1e-3));
            const double first = hints.front().pos.x - car.x, last = hints.back().pos.x - car.x;
            CHECK(nearStep(std::fabs(first - gap), within) == 0 && nearStep(std::fabs(last + gap), within) == 0);
        }
    }
}

// A step of the hints at the time `now`, at a frame rate of the test's own, at the Route Preview row's default.
static probe::NearTick nearAt(probe::ArrowRun& run, const probe::RouteLine& stretch, const probe::RouteLine& ahead,
                              double to, probe::V3 car, float spacing, double now, SimProps& props) {
    props.nextStep();
    const probe::NearTick r = probe::stepNear(run, stretch, ahead, to, car, kHintsIn, spacing, now, props);
    checkSlideState(run);
    return r;
}

// checkFadingIn on the hints at `fps` frames a second, the rule being the step of their distance (nearStep): the car
// standing 300 m along the way out of uRoute, the way back 25 m off, for a second while they are laid; then driving on
// at 15 m/s for 4 s, the stretch looked for in every step, so that hints are laid at its ends as it moves.
static void checkFadeInHints(double fps) {
    using namespace probe;
    const double dt = 1.0 / fps;
    const std::vector<V3> pts = uRoute(25.f);
    const float gap = nearSpacing(5.f, kHintsIn);
    RouteLine ahead{}, stretch{};
    ArrowRun run;
    SimProps props;
    FadeLog log;
    int laid = 0, k = 0;
    for (; k * dt < 5.0; ++k) {
        const double y = 300.0 + 15.0 * std::max(k * dt - 1.0, 0.0);
        const V3 car = carOut(y);
        const double to = lookAhead(pts, size_t(y / 14.0), car, ahead, &stretch);
        nearAt(run, stretch, ahead, to, car, gap, k * dt, props);
        checkFadingIn(run.arrows, props, k * dt, dt,
                      [car](const PlacedArrow& a) { return nearStep(flatDist(a.pos, car), kHintsIn); }, log);
        if (k * dt < 1.0) CHECK(props.hid.empty() && run.leaving.empty());
        if (k * dt >= 1.0) laid += int(props.placed.size());
    }
    CHECK(run.arrows.size() >= 3 && laid >= 3);
}

// fillPhases on runs of 0, 1 and kNearMost places: with none known, one known in the middle, the two ends known, all
// known. Known places never change, and a place past the run is never touched; with none known the first is 0; every
// place is one of the ring's; and along the run, a place that was not known is the one after the place before it, and
// one before the first known place is the one before the place after it (each modulo kPhaseRing).
static void checkHintPhases() {
    using namespace probe;
    for (int n : {0, 1, kNearMost})
        for (int pattern = 0; pattern < 4; ++pattern) {
            std::vector<int> phase(size_t(n) + 1, 99);
            for (int i = 0; i < n; ++i) phase[size_t(i)] = kNoPhase;
            if (pattern == 1 && n > 0) phase[size_t(n / 2)] = 7;
            if (pattern == 2 && n > 0) {
                phase[0] = 3;
                phase[size_t(n - 1)] = 5;
            }
            if (pattern == 3)
                for (int i = 0; i < n; ++i) phase[size_t(i)] = (3 * i + 1) % kPulseWave;
            const std::vector<int> was = phase;
            fillPhases(phase.data(), n);
            CHECK(phase[size_t(n)] == 99);
            int first = 0;
            while (first < n && was[size_t(first)] == kNoPhase) ++first;
            if (first == n && n > 0) CHECK(phase[0] == 0);
            for (int i = 0; i < n; ++i) {
                CHECK(phase[size_t(i)] >= 0 && phase[size_t(i)] < kPhaseRing);
                if (was[size_t(i)] != kNoPhase) CHECK(phase[size_t(i)] == was[size_t(i)]);
            }
            for (int i = 0; i + 1 < n; ++i)
                if (was[size_t(i + 1)] == kNoPhase || i < first)
                    CHECK(phase[size_t(i + 1)] == (phase[size_t(i)] + 1) % kPhaseRing);
        }
}

// The route arrows' wave, on a millisecond clock as the plugin keeps it: arrow `serial` (counted from the start) takes
// place serial % kPulseWave, and pulses when pulseCount passes the count it was made with. Made together, each pulses
// exactly once a second, 0.1 s after the arrow laid before it, across the wrap from place 9 to place 0 too. Made later,
// it waits for its place's next pulse rather than pulsing at once.
static void checkWave() {
    using namespace probe;
    CHECK(near(kPulseWave * kPulseStep, kPulsePeriod, 1e-12));
    constexpr int kSerials = 25, kMs = 5000;
    std::vector<int> at[kSerials];  // the milliseconds at which each pulsed
    for (int s = 0; s < kSerials; ++s) {
        int sent = pulseCount(0.0, s % kPulseWave);
        for (int ms = 1; ms <= kMs; ++ms) {
            const int due = pulseCount(ms / 1000.0, s % kPulseWave);
            if (due <= sent) continue;
            CHECK(due == sent + 1);
            sent = due;
            at[s].push_back(ms);
        }
    }
    for (int s = 0; s < kSerials; ++s) {
        CHECK(at[s].size() >= 4);
        for (size_t k = 1; k < at[s].size(); ++k) CHECK(std::abs(at[s][k] - at[s][k - 1] - 1000) <= 1);
        if (s == 0) continue;
        for (int t : at[s]) {
            if (t < 1000) continue;  // before the arrow laid before it has had a pulse of its own
            CHECK(std::any_of(at[s - 1].begin(), at[s - 1].end(), [&](int u) { return std::abs(t - 100 - u) <= 1; }));
        }
    }
    for (int made : {50, 420, 1730})
        for (int place = 0; place < kPulseWave; ++place) {
            const int sent = pulseCount(made / 1000.0, place);
            int first = made + 1;
            while (pulseCount(first / 1000.0, place) == sent) ++first;
            int front = 100 * place;  // the wave's next pulse for this place after `made`
            while (front <= made) front += 1000;
            CHECK(std::abs(first - front) <= 1);
        }
}

// The wave's clock (waveStep), a car driving `speed` along a row of arrows `spacing` apart, arrow i at place
// i % kPulseWave, for 10 s. Steady: the clock is time, however the car moves. Matching the car's speed: a pulse
// runs from each arrow to the next spacing / kPulseStep faster than the car drives, so it draws away from the car as
// it does from one standing still. At 60 ticks a second no arrow's count goes up by more than one in a tick; at 1000
// the time one front (the one that takes each arrow's count to kFront) takes from the first arrow of a wave to its last
// is told to 2 ms, and with it the pace at which the front draws away from the car.
static void checkWaveClock(double speed, double spacing) {
    using namespace probe;
    constexpr int kArrows = 2 * kPulseWave, kFront = 3;
    for (bool matching : {false, true})
        for (int hz : {60, 1000}) {
            Wave w;
            int sent[kArrows] = {};
            double pulsedAt[kArrows];  // when the front followed pulsed each arrow
            std::fill(pulsedAt, pulsedAt + kArrows, -1.0);
            for (int tick = 0; tick <= 10 * hz; ++tick) {
                const double t = double(tick) / hz;
                waveStep(w, matching, {float(speed * t), 0.f, 0.f}, 100.0 + t, spacing);
                if (tick == 0) CHECK(w.clock == 0);  // the first step only starts the clock
                for (int i = 0; i < kArrows; ++i) {
                    const int due = pulseCount(w.clock, i % kPulseWave);
                    if (tick == 0) sent[i] = due;
                    CHECK(due == sent[i] || due == sent[i] + 1);
                    if (due != sent[i] && due == kFront) pulsedAt[i] = t;
                    sent[i] = due;
                }
            }
            const double pace = matching ? 1.0 + speed * kPulseStep / spacing : 1.0;  // the clock's seconds a second
            CHECK(near(w.clock, 10.0 * pace, 1e-3 * pace));
            // The front runs through each of the two waves of arrows alike: from its first arrow to its last,
            // kPulseWave - 1 arrows on.
            for (int first : {0, kPulseWave}) {
                const double from = pulsedAt[first], to = pulsedAt[first + kPulseWave - 1];
                CHECK(from >= 0 && to > from);
                CHECK(near(to - from, (kPulseWave - 1) * kPulseStep / pace, 2.0 / hz + 1e-9));
                if (hz != 1000) continue;
                // As the car sees it: in that time the front gains those arrows on the road, less what the car drove.
                const double gained = (kPulseWave - 1) * spacing - speed * (to - from);
                CHECK(near(gained / (to - from), matching ? spacing / kPulseStep : spacing / kPulseStep - speed, 0.05 * spacing / kPulseStep));
            }
        }
}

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

// The wave in time with the music on a rig: a car on a straight row of arrows along x, `spacing` apart, arrow k at k *
// spacing, each with its place in the wave as fillPhases gives it (one laid at the far end the place after the last,
// one laid before the first the place before it), in a wave of `arrows` from one front to the next (step: pulseStep of
// them). As in the game, an arrow goes as the car's front reaches it (kNose), one is laid before the first while that
// place lies kArrowFirst or more ahead of the car, and at the far end they are laid up to kRig ahead and go beyond that
// and a spacing. The song's beat is renewed kAudio times a second, as the game's audio update renews it, and a tick
// reads the last renewal. Each tick, as the plugin does it: lead from the first arrow of the last tick's row, its place
// less the spacings it lies ahead of the car's front; waveToBeat with the step; the row stepped, the new arrows given
// their places and the counts they start from (runPhases); then wavePulses per arrow. Ticks at `hz` a second for kEnd
// seconds, the car driving at `speed` (0 standing, below 0 backing). At kSongAt the song changes to one at `nextBpm`
// (another beat in the bar too) from one tick to the next, and at kJumpAt the row is laid anew with every place moved
// on by 5 (lead jumps by 5 places). From the second second on, away from those two: the clock lies within what one tick
// and one audio update move it of waveShare of the song's true beat plus lead steps (modulo the period); the place at
// the car's front (lead) pulses at each beat that starts a period, within a tick before it and a tick and an audio
// update after it, and at no other time; each arrow pulses every 1 / (1 / T + step * v / spacing) seconds (T: the
// wave's period, v: the car's speed along the row), and an arrow d spacings further on (1, half a wave's arrows, a
// wave's less one) d steps of that later, within two ticks, or a tick and what the clock takes to rise by one audio
// update's move if that is longer. Throughout: the clock never runs back, no arrow's count rises by more than one in a
// tick, and no arrow pulses twice within half that interval (the shorter of the two songs'), so neither after the song
// change nor after the jump; and the clock is on the beat again within one period of each.
static void checkMusicWave(double bpm, double nextBpm, float spacing, double hz, double speed, int arrows) {
    using namespace probe;
    constexpr double kAudio = 94.0, kAudioFrom = 0.0037, kRig = 120.0, kEnd = 11.0, kSongAt = 4.5, kJumpAt = 8.0;
    const double step = pulseStep(arrows);
    const Song songs[2] = {{bpm, 0.21, 1}, {nextBpm, kSongAt + 0.137, 3}};
    auto songAt = [&](double t) -> const Song& { return songs[t < kSongAt ? 0 : 1]; };
    auto interval = [&](double b) { return 1.0 / (1.0 / wavePeriod(b) + step * speed / spacing); };
    const double slack = 1.0 / hz + 1.0 / kAudio;
    // A pulse comes late by up to a tick and the time the clock takes to rise by what one audio update moves the beat
    // (backing, the clock rises slower), and never early: two pulses lie within that, or two ticks if that is longer,
    // of where the song puts them.
    auto within = [&](double b) {
        return std::max(2.0 / hz, 1.0 / hz + 1.0 / (kAudio * (1.0 + step * speed * wavePeriod(b) / spacing)));
    };
    // The stretches in which the clock is on the beat: from the second second to the song change, and from one period
    // after each change (and the slack) to the next.
    const double steady[3][2] = {{1.0, kSongAt},
                                 {kSongAt + wavePeriod(nextBpm) + slack, kJumpAt},
                                 {kJumpAt + wavePeriod(nextBpm) + slack, kEnd + 1}};
    auto stretchOf = [&](double t) {
        for (int s = 0; s < 3; ++s)
            if (t >= steady[s][0] && t < steady[s][1]) return s;
        return -1;
    };
    struct Arrow { int k, phase, sent, laidAt; bool fresh; };  // fresh: laid in this tick
    struct Life { double born = -1, gone = 1e9; std::vector<double> pulses; };
    std::vector<Arrow> row;
    std::map<std::pair<int, int>, Life> lives;  // by (laid anew at the jump or not, k)
    std::vector<double> fronts;                 // when the place at the car's front pulsed, on the beat
    const V3 dir{1.f, 0.f, 0.f};
    auto at = [&](int k) { return LinePoint{{float(k * double(spacing)), 0.f, 0.f}, dir}; };
    Wave w;
    double lead = 0, frontWas = -1;  // the clock less lead steps, modulo the period, at the last tick in a stretch on
                                     // the beat
    int epoch = 0;
    for (int tick = 0; tick <= int(kEnd * hz); ++tick) {
        const double t = tick / hz;
        const V3 car{float(speed * t), 0.f, 0.f};
        const double u = kAudioFrom + std::floor((t - kAudioFrom) * kAudio) / kAudio;  // the last renewal
        const Beat beat = songBeat(songAt(u), u);
        CHECK(beatSound(beat));
        if (!row.empty()) lead = row.front().phase - (aheadOf(at(row.front().k), car) - kNose) / spacing;
        const double was = w.clock;
        waveToBeat(w, beat, lead, car, t, step);
        CHECK(w.clock >= was);
        if (stretchOf(t) >= 0) {
            const Song& song = songAt(t);
            const double target = waveShare(songBeat(song, t)) + lead * step / kPulsePeriod;
            const double rate = 1.0 / wavePeriod(song.bpm) + step * std::fabs(speed) / spacing;
            CHECK(waveApart(w.clock, target * kPulsePeriod) <= slack * rate + 1e-9);
            // The place at the car's front pulses as the clock less lead steps passes a whole period.
            const double x = w.clock - lead * step, front = x - std::floor(x / kPulsePeriod) * kPulsePeriod;
            if (frontWas >= 0 && stretchOf((tick - 1) / hz) == stretchOf(t) && front < frontWas - kPulsePeriod / 2)
                fronts.push_back(t);
            frontWas = front;
        }
        // The row's step: laid anew at the jump; arrows passed go, the far end follows the car, and arrows are laid
        // before the first one and at the far end.
        auto goes = [&](const Arrow& a) { lives[{a.laidAt, a.k}].gone = t; };
        if (t >= kJumpAt && epoch == 0) {
            epoch = 1;
            for (Arrow& a : row) {
                goes(a);
                a = Arrow{a.k, (a.phase + 5) % kPhaseRing, 0, epoch, true};
            }
        }
        while (!row.empty() && aheadOf(at(row.front().k), car) - kNose <= 0) {
            goes(row.front());
            row.erase(row.begin());
        }
        while (!row.empty() && aheadOf(at(row.back().k), car) > kRig + spacing) {
            goes(row.back());
            row.pop_back();
        }
        while (!row.empty() && aheadOf(at(row.front().k - 1), car) >= kArrowFirst)
            row.insert(row.begin(), Arrow{row.front().k - 1, kNoPhase, 0, epoch, true});
        for (int k = row.empty() ? int(std::ceil((car.x + kArrowFirst) / spacing)) : row.back().k + 1;
             aheadOf(at(k), car) <= kRig; ++k)
            row.push_back(Arrow{k, kNoPhase, 0, epoch, true});
        std::vector<int> phases;
        for (const Arrow& a : row) phases.push_back(a.phase);
        fillPhases(phases.data(), int(phases.size()));
        for (size_t i = 0; i < row.size(); ++i) {
            Arrow& a = row[i];
            if (!a.fresh) continue;
            a.fresh = false;
            a.phase = phases[i];
            a.sent = wavePulses(w.clock, a.phase, arrows);
            lives[{a.laidAt, a.k}].born = t;
        }
        CHECK(!row.empty());
        for (size_t i = 0; i + 1 < row.size(); ++i) CHECK(row[i + 1].phase == (row[i].phase + 1) % kPhaseRing);
        for (Arrow& a : row) {
            const int due = wavePulses(w.clock, a.phase, arrows);
            if (due <= a.sent) continue;
            CHECK(due == a.sent + 1);
            a.sent = due;
            lives[{a.laidAt, a.k}].pulses.push_back(t);
        }
    }
    // The place at the car's front: at each beat that starts a period, in a stretch on the beat, and at no other time.
    int beats = 0;
    for (int s = 0; s < 3; ++s) {
        const Song& song = songAt(steady[s][0]);
        const int n = beatsAWave(song.bpm);
        for (int j = int(std::ceil((steady[s][0] - song.from) * song.bpm / 60.0)); ; ++j) {
            const double b = song.from + j * 60.0 / song.bpm;
            if (b + slack >= std::min(steady[s][1], kEnd)) break;
            if (b - 2.0 / hz < steady[s][0] || ((j + song.barAt) % 4) % n != 0) continue;
            CHECK(std::any_of(fronts.begin(), fronts.end(),
                              [&](double f) { return f >= b - 1.0 / hz - 1e-9 && f <= b + slack + 1e-9; }));
            ++beats;
        }
    }
    for (double f : fronts) {
        const Song& song = songAt(f);
        const int n = beatsAWave(song.bpm);
        const int j = int(std::lround((f - song.from) * song.bpm / 60.0));
        bool onBeat = false;
        for (int i = j - 1; i <= j + 1; ++i) {
            const double b = song.from + i * 60.0 / song.bpm;
            onBeat = onBeat || (((i + song.barAt) % 4) % n == 0 && f >= b - 1.0 / hz - 1e-9 && f <= b + slack + 1e-9);
        }
        CHECK(onBeat);
    }
    CHECK(beats >= 4 && fronts.size() >= size_t(beats));
    const double shortest = std::min(interval(bpm), interval(nextBpm)), late = std::max(within(bpm), within(nextBpm));
    int intervals = 0, pairs = 0;
    for (const auto& entry : lives) {
        const std::vector<double>& p = entry.second.pulses;
        for (size_t i = 1; i < p.size(); ++i) {
            CHECK(p[i] - p[i - 1] >= shortest / 2 - late);
            const int s = stretchOf(p[i - 1]);
            if (s < 0 || stretchOf(p[i]) != s) continue;
            CHECK(near(p[i] - p[i - 1], interval(songAt(p[i]).bpm), within(songAt(p[i]).bpm)));
            ++intervals;
        }
        // The arrow d before this one (the one before it, half a wave and a wave less one before it), laid with it or
        // anew with it, pulsed d steps of the interval before each of its pulses in a stretch on the beat, while it was
        // out then.
        for (int d : {1, arrows / 2, arrows - 1}) {
            const auto before = lives.find({entry.first.first, entry.first.second - d});
            if (before == lives.end()) continue;
            for (double t : p) {
                const int s = stretchOf(t);
                if (s < 0) continue;
                const double then = t - d * step / kPulsePeriod * interval(songAt(t).bpm);
                const double off = within(songAt(t).bpm);
                if (stretchOf(then) != s || before->second.born > then - off || before->second.gone < then + off)
                    continue;
                const std::vector<double>& q = before->second.pulses;
                CHECK(std::any_of(q.begin(), q.end(), [&](double v) { return std::fabs(v - then) <= off; }));
                ++pairs;
            }
        }
    }
    CHECK(intervals > 50 && pairs > 50);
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
// The race's wave and Follows Music's at every Spacing: the arrows from one front to the next.
static std::vector<int> everyWave() {
    std::vector<int> waves{probe::kPulseWave};
    for (int s = probe::kArrowSpacingLeast; s <= probe::kArrowSpacingMost; ++s) waves.push_back(probe::musicWave(s));
    return waves;
}

// musicWave: 100 m in spacings, to the nearest whole one, at each Spacing from 3 to 10 (33, 25, 20, 17, 14, 13, 11 and
// 10 arrows): within half a spacing of 100 m, and never fewer than the race's arrows, beyond the Spacings too. The
// ring of places is 5105100, and every wave's arrows divide it.
static void checkMusicWaveArrows() {
    using namespace probe;
    const int want[] = {33, 25, 20, 17, 14, 13, 11, 10};
    CHECK(kMusicWaveLength == 100 && kArrowSpacingLeast == 3 && kArrowSpacingMost == 10);
    for (int s = kArrowSpacingLeast; s <= kArrowSpacingMost; ++s) {
        const int a = musicWave(s);
        CHECK(a == want[s - kArrowSpacingLeast]);
        CHECK(2 * std::abs(a * s - kMusicWaveLength) <= s);
        CHECK(a >= kPulseWave);
    }
    for (int s = 1; s <= 50; ++s) CHECK(musicWave(s) >= kPulseWave && (s < 10 || musicWave(s) == kPulseWave));
    CHECK(kPhaseRing == 5105100);
    for (int a : everyWave()) CHECK(kPhaseRing % a == 0);
}

// fillPhases across the ring's wrap: a run of kArrowMost places with place 0 known in its middle (those before it are
// kPhaseRing - 1, kPhaseRing - 2, ...), and one with kPhaseRing - 1 known there (those after it 0, 1, ...). Each place
// lies in the ring, and taken modulo any wave's arrows it is the one after its neighbour's: the wave runs on unbroken
// where the ring wraps, whichever wave runs.
static void checkPhaseRing() {
    using namespace probe;
    constexpr int kMid = kArrowMost / 2;
    for (int known : {0, kPhaseRing - 1}) {
        int phase[kArrowMost];
        std::fill(phase, phase + kArrowMost, kNoPhase);
        phase[kMid] = known;
        fillPhases(phase, kArrowMost);
        CHECK(phase[kMid] == known);
        CHECK(known == 0 ? phase[kMid - 1] == kPhaseRing - 1 : phase[kMid + 1] == 0);
        for (int i = 0; i < kArrowMost; ++i) CHECK(phase[i] >= 0 && phase[i] < kPhaseRing);
        for (int a : everyWave())
            for (int i = 0; i + 1 < kArrowMost; ++i) CHECK(phase[i + 1] % a == (phase[i] % a + 1) % a);
    }
}

// wavePulses, for the race's wave and Follows Music's at every Spacing, on a clock swept in steps of a ten thousandth
// of a period. With kPulseWave arrows it is pulseCount for every place of the race's wave (and for a place whole waves
// on in the ring, across its wrap too), over three periods from before the first pulse. In one period every place
// pulses exactly once, place 0 as the period starts and place i + 1 a step (pulseStep) after place i; two places a
// wave's arrows apart pulse together, also where the ring wraps between them.
static void checkWavePulses() {
    using namespace probe;
    constexpr int kSweep = 10000;  // the clock's steps a period
    CHECK(pulseStep(kPulseWave) == kPulseStep);
    for (int place = 0; place < kPulseWave; ++place)
        for (int k = 0; k <= 3 * kSweep; ++k) {
            const double clock = double(k) / kSweep - 0.5;
            const int want = pulseCount(clock, place);
            CHECK(wavePulses(clock, place, kPulseWave) == want);
            CHECK(wavePulses(clock, place + 7 * kPulseWave, kPulseWave) == want);
            CHECK(wavePulses(clock, kPhaseRing - kPulseWave + place, kPulseWave) == want);
        }
    for (int a : everyWave()) {
        const double step = pulseStep(a);
        CHECK(near(a * step, kPulsePeriod, 1e-12));
        std::vector<int> rose(size_t(a), -1);  // the sweep's step at which each place pulsed in the period from 5
        for (int p = 0; p < a; ++p) {
            int sent = wavePulses(5.0 - 1.0 / kSweep, p, a);
            for (int k = 0; k < kSweep; ++k) {
                const int due = wavePulses(5.0 + double(k) / kSweep, p, a);
                if (due == sent) continue;
                CHECK(due == sent + 1 && rose[size_t(p)] < 0);
                rose[size_t(p)] = k;
                sent = due;
            }
            CHECK(rose[size_t(p)] >= 0 && std::abs(rose[size_t(p)] - p * step * kSweep) <= 1);
        }
        CHECK(rose[0] == 0);
        for (int p = 0; p + 1 < a; ++p) CHECK(std::abs(rose[size_t(p + 1)] - rose[size_t(p)] - step * kSweep) <= 1);
        for (int k = 0; k <= 2 * kSweep; ++k) {
            const double clock = 3.0 + double(k) / kSweep;
            for (int p : {0, 1, a - 1, a + 3, kPhaseRing / 2})
                CHECK(wavePulses(clock, p, a) == wavePulses(clock, p + a, a));
            CHECK(wavePulses(clock, kPhaseRing - 1, a) == wavePulses(clock, a - 1, a));
        }
    }
}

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

// beatHeld: the hold is eight seconds. Not held before any beat; held on a beat; held up to but not at kBeatHold after
// the last; a beat within the hold starts it anew; another choice than Follows Music ends it at once, and Follows Music
// chosen again without a beat is not held. waveArrows: Follows Music's own wave while held, else the race's, at every
// Spacing.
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
    for (int s = kArrowSpacingLeast; s <= kArrowSpacingMost; ++s) {
        CHECK(waveArrows(true, s) == musicWave(s));
        CHECK(waveArrows(false, s) == kPulseWave);
    }
}

// A change of the wave's length played through with the logic alone, as the plugin does it. Follows Music throughout,
// ticks at 60 a second, the car standing or driving at 15 m/s, a Spacing of 5 m, and a row of chevrons ahead whose
// places fillPhases gives from one known near the ring's end (so that they cross its wrap). No beat for the first 4 s,
// a song's beat from then to 8 s (waveToBeat, lead from the first chevron), none after. Each tick: the beat's hold
// (beatHeld), the wave's arrows (waveArrows), the clock stepped with that wave's step, and when the arrows changed,
// every chevron's count taken anew from the clock as just stepped; then each chevron pulses when its count grows. The
// wave becomes Follows Music's own with the first beat, and the race's again kBeatHold after the last. At a change's
// tick no count grows after the recount. From each change on (and from the start), each chevron's first pulse is its
// place's next time in that wave, a period of the clock or less on; every chevron pulses once a period, and a step
// after the chevron before it: each within the clock's largest rise in a tick.
static void checkWaveLengthChange() {
    using namespace probe;
    constexpr int kRow = 40, kSpacing = 5;
    constexpr double hz = 60, kBeatFrom = 4.0, kBeatTo = 8.0, kEnd = kBeatTo + kBeatHold + 4.0, kFirst = 400.0;
    const Song song{133.0, 0.05, 0};
    for (double speed : {0.0, 15.0}) {
        int phase[kRow];
        std::fill(phase, phase + kRow, kNoPhase);
        phase[0] = kPhaseRing - 7;
        fillPhases(phase, kRow);
        BeatHold hold;
        Wave w;
        int arrows = kPulseWave, sent[kRow];
        double from = 0, most = 0, lastBeat = -1;  // the clock at the last change; its largest rise in a tick since
        std::vector<double> changedAt, pulses[kRow];  // when the arrows changed; the clock at each pulse since
        std::vector<int> waves;
        for (int i = 0; i < kRow; ++i) sent[i] = wavePulses(0.0, phase[i], arrows);
        auto since = [&] {  // the pulses since the last change, in its wave
            const double step = pulseStep(arrows), off = most + 1e-9;
            for (int i = 0; i < kRow; ++i) {
                const std::vector<double>& p = pulses[i];
                CHECK(p.size() >= 3);
                if (p.empty()) continue;
                const double r = p[0] - (phase[i] % arrows) * step;
                CHECK(p[0] > from && p[0] - from <= kPulsePeriod + off && r - std::round(r) >= -1e-9 &&
                      r - std::round(r) <= off);
                for (size_t k = 1; k < p.size(); ++k) CHECK(near(p[k] - p[k - 1], kPulsePeriod, off));
                if (i == 0) continue;
                for (double c : p) {
                    if (c - step - off <= from) continue;
                    CHECK(std::any_of(pulses[i - 1].begin(), pulses[i - 1].end(),
                                      [&](double v) { return std::fabs(v - (c - step)) <= off; }));
                }
            }
        };
        for (int tick = 0; tick <= int(kEnd * hz); ++tick) {
            const double t = tick / hz, x = speed * t;
            const V3 car{float(x), 0.f, 0.f};
            const bool onBeat = t >= kBeatFrom && t < kBeatTo;
            if (onBeat) lastBeat = t;
            const int want = waveArrows(beatHeld(hold, true, onBeat, t), kSpacing);
            const double step = pulseStep(want), was = w.clock;
            if (onBeat) waveToBeat(w, songBeat(song, t), phase[0] - (kFirst - x) / kSpacing, car, t, step);
            else waveStep(w, true, car, t, kSpacing, step);
            if (want != arrows) {
                since();
                arrows = want;
                for (int i = 0; i < kRow; ++i) {
                    sent[i] = wavePulses(w.clock, phase[i], arrows);
                    pulses[i].clear();
                }
                changedAt.push_back(t);
                waves.push_back(arrows);
                from = w.clock;
                most = 0;
            } else if (tick > 0) {
                most = std::max(most, w.clock - was);
            }
            for (int i = 0; i < kRow; ++i) {
                const int due = wavePulses(w.clock, phase[i], arrows);
                if (due <= sent[i]) continue;
                CHECK(due == sent[i] + 1 && (changedAt.empty() || changedAt.back() != t));
                sent[i] = due;
                pulses[i].push_back(w.clock);
            }
        }
        since();
        CHECK(changedAt.size() == 2 && waves.size() == 2);
        if (changedAt.size() != 2) continue;
        CHECK(changedAt[0] == kBeatFrom && waves[0] == musicWave(kSpacing));
        CHECK(changedAt[1] - lastBeat >= kBeatHold && changedAt[1] - lastBeat <= kBeatHold + 1.0 / hz + 1e-9);
        CHECK(waves[1] == kPulseWave);
    }
}

// ---- when the arrows are not wanted ----
// idleStep at the Fade When Stopped row's default time (kIdleAfterDefault, `after` here), a step every kTick: standing
// still is staying within kIdleRoom (flat) of where the standing began. Standing at one place: not idle before `after`,
// idle from then on. Moved beyond kIdleRoom: not idle at once, and the watch starts again from the new place. Rocking
// within the room there, and up and down: idle `after` after the move. Idle there, the watch started anew (as the
// plugin does for a new route or a row that changed), the car not moving: not idle before `after` from the fresh
// watch's first step, idle from then on. A creep that leaves the room every few seconds,
// smoothly or in stops and starts, never becomes idle.
static void checkIdle() {
    using namespace probe;
    const V3 o{-4323.f, -2043.5f, 18.9f};
    auto at = [](int k) { return k * kTick; };
    const double after = kIdleAfterDefault;
    Idle w;
    CHECK(w.since < 0 && !w.idle);
    int k = 0, idleFrom = -1;
    for (; at(k) < after + 1.0; ++k) {
        const bool idle = idleStep(w, o, at(k), after);
        CHECK(idle == w.idle && idle == (at(k) >= after) && same(w.at, o) && w.since == 0.0);
        if (idle && idleFrom < 0) idleFrom = k;
    }
    CHECK(idleFrom > 0 && at(idleFrom) >= after && at(idleFrom) < after + kTick);
    const V3 moved{o.x + kIdleRoom + 0.01f, o.y, o.z};
    const double t = at(k);
    CHECK(!idleStep(w, moved, t, after) && !w.idle && same(w.at, moved) && w.since == t);
    for (++k; at(k) < t + after + 1.0; ++k) {
        const float r = 0.6f * kIdleRoom * float(std::sin(0.7 * k));  // at most 1 m off, flat
        CHECK(idleStep(w, {moved.x + r, moved.y + r / 2.f, moved.z + 2.f * r}, at(k), after) == (at(k) - t >= after) &&
              same(w.at, moved));
    }
    CHECK(w.idle);
    const double fresh = at(k);
    w = Idle{};
    int freshFrom = -1;
    for (; at(k) < fresh + after + 1.0; ++k) {
        const bool idle = idleStep(w, moved, at(k), after);
        CHECK(idle == (at(k) - fresh >= after) && w.since == fresh);
        if (idle && freshFrom < 0) freshFrom = k;
    }
    CHECK(freshFrom > 0 && at(freshFrom) >= fresh + after && at(freshFrom) < fresh + after + kTick);
    Idle creep, stops;
    for (k = 0; at(k) < 60.0; ++k) {
        CHECK(!idleStep(creep, {o.x, float(o.y + 0.2 * at(k)), o.z}, at(k), after));                        // 0.2 m/s
        CHECK(!idleStep(stops, {o.x, float(o.y + 1.6 * std::floor(at(k) / 8.0)), o.z}, at(k), after));  // 1.6 m / 8 s
    }
}

// idleStep at other times than the default, a step every kTick: with `after` 0 (Fade When Stopped off) it never says
// idle, standing a minute; with the row's least, default and most it says idle from that many seconds of standing on,
// and not before, and a move beyond kIdleRoom starts the watch anew from there, idle again `after` later.
static void checkIdleAfter() {
    using namespace probe;
    const V3 o{-4323.f, -2043.5f, 18.9f};
    auto at = [](int k) { return k * kTick; };
    Idle never;
    for (int k = 0; at(k) < 60.0; ++k) CHECK(!idleStep(never, o, at(k), 0.0) && !never.idle);
    for (int after : {kIdleAfterLeast, kIdleAfterDefault, kIdleAfterMost}) {
        Idle w;
        int k = 0;
        for (; at(k) < after + 1.0; ++k) CHECK(idleStep(w, o, at(k), after) == (at(k) >= after));
        CHECK(w.idle);
        const V3 moved{o.x, o.y + kIdleRoom + 0.01f, o.z};
        const double t = at(k);
        CHECK(!idleStep(w, moved, t, after) && w.since == t);
        for (++k; at(k) < t + after + 1.0; ++k) CHECK(idleStep(w, moved, at(k), after) == (at(k) - t >= after));
        CHECK(w.idle);
    }
}

// routeSlot, a step every kTick from the clock's 0, `usable` a bit for each slot (1 << k). kSlotOrder is the order of
// slotRank. From a fresh choice: nothing usable gives slot 0; the first usable slot in kSlotOrder is followed at once
// (slot 1 alone, slot 2 alone, slots 1 and 2, slots 1 to 3, and slot 0 with the others). Then, from slot 0 followed
// while it holds a route, slot 1's held or not: slot 0's lost with slot 1's held: slot 0 until kSlotFallAfter has passed
// since the last step slot 0 held one, slot 1 from then on. Slot 2's (a race's way to its checkpoint) beside slot 1's
// (its whole course): slot 2 at once. Nothing usable for a step: slot 2 still, and again the step after. Slot 2's gone
// for less than kSlotFallAfter, slot 1's held: slot 2 throughout. Slot 2's gone for good: slot 2 until kSlotFallAfter,
// then slot 1. Slot 0's back: slot 0 at once. A clock that starts again lower, slot 0 holding none: slot 0 for
// kSlotFallAfter from the lower clock's first step, then slot 1.
static void checkRouteSlot() {
    using namespace probe;
    auto at = [](int k) { return k * kTick; };
    for (int i = 0; i < kRouteSlots; ++i) CHECK(slotRank(kSlotOrder[i]) == i);
    const struct { unsigned usable; int slot; } fresh[] = {{0u, 0}, {2u, 1}, {4u, 2}, {6u, 2}, {14u, 3}, {7u, 0}, {15u, 0}};
    for (const auto& f : fresh) {
        SlotChoice c;
        for (int k = 0; k < 10; ++k) CHECK(routeSlot(c, f.usable, at(k)) == f.slot);
    }
    SlotChoice c;
    int k = 0;
    // From followed slot `from` on, `usable` every step until `to` is followed: it must be `from` until kSlotFallAfter
    // after `lost` (the last step `from` held a route), `to` from then on, and the first step of `to` within a tick of it.
    auto fall = [&](int from, unsigned usable, int to) {
        const double lost = at(k - 1);
        int fellAt = -1;
        for (; at(k) < lost + kSlotFallAfter + 1.0; ++k) {
            const int s = routeSlot(c, usable, at(k));
            CHECK(s == (at(k) - lost >= kSlotFallAfter ? to : from));
            if (s == to && fellAt < 0) fellAt = k;
        }
        CHECK(fellAt > 0 && at(fellAt) >= lost + kSlotFallAfter && at(fellAt) < lost + kSlotFallAfter + kTick);
    };
    for (; k < 60; ++k) CHECK(routeSlot(c, k % 2 == 0 ? 3u : 1u, at(k)) == 0);
    fall(0, 2u, 1);
    CHECK(routeSlot(c, 6u, at(k++)) == 2);
    CHECK(routeSlot(c, 0u, at(k++)) == 2);
    CHECK(routeSlot(c, 4u, at(k++)) == 2);
    for (const int gap = k + int(kSlotFallAfter / kTick) - 2; k < gap; ++k) CHECK(routeSlot(c, 2u, at(k)) == 2);
    CHECK(routeSlot(c, 6u, at(k++)) == 2);
    fall(2, 2u, 1);
    CHECK(routeSlot(c, 3u, at(k++)) == 0);
    CHECK(routeSlot(c, 1u, at(k) + 50.0) == 0);
    int backAt = -1;
    for (k = 0; at(k) < kSlotFallAfter + 1.0; ++k) {
        const int s = routeSlot(c, 2u, at(k));
        CHECK(s == (at(k) >= kSlotFallAfter ? 1 : 0));
        if (s == 1 && backAt < 0) backAt = k;
    }
    CHECK(backAt > 0 && at(backAt) >= kSlotFallAfter && at(backAt) < kSlotFallAfter + kTick);
}

// Not wanted (on foot, or stopped), the car standing on uRoute's way out with arrows and hints out: as the plugin does,
// both runs are given up at once over kIdleFade (no kRouteSettle wait) and stepped with no line and no stretch. Every
// arrow and hint fades out a step at a time at most (checkLeaving) and is hidden kIdleFade after; nothing is placed,
// moved or given up by the steps meanwhile. Wanted again: the arrows are laid afresh from the car, the first kArrowFirst
// ahead of it, and the hints on their stretch, as many as before.
static void checkNotWanted(float spacing) {
    using namespace probe;
    NearStart n;
    startNear(n, spacing, 25.f);
    ArrowRun arrows;
    SimProps props;
    for (int k = 0; k < 60; ++k) step(arrows, n.ahead, n.car, spacing, kNose, props);
    const size_t had = arrows.arrows.size(), hints = n.run.arrows.size();
    CHECK(had > 2 && hints > 2 && arrows.leaving.empty() && n.run.leaving.empty());
    const RouteLine none{};
    int gone = 0, hintsGone = 0;
    for (int k = 0; k < int(std::lround((kIdleFade + 0.5) / kTick)); ++k) {
        // In the step about to come, at its time, before the runs are stepped.
        giveUpAll(arrows, (props.now + 1) * kTick, kIdleFade);
        giveUpAll(n.run, (n.props.now + 1) * kTick, kIdleFade);
        CHECK(arrows.arrows.empty() && n.run.arrows.empty());
        if (k == 0) CHECK(arrows.leaving.size() == had && n.run.leaving.size() == hints);
        const std::vector<PlacedArrow> leaving = arrows.leaving, hintsLeaving = n.run.leaving;
        const ArrowTick r = step(arrows, none, n.car, spacing, kNose, props);
        const NearTick q = nearTick(n.run, none, none, n.to, n.car, n.gap, n.props);
        gone += checkLeaving(leaving, arrows, props, props.now * kTick, kIdleFade);
        hintsGone += checkLeaving(hintsLeaving, n.run, n.props, n.props.now * kTick, kIdleFade);
        checkHandles(arrows, props);
        checkHandles(n.run, n.props);
        CHECK(r.placed == 0 && q.placed == 0 && r.gaveUp == 0 && q.gaveUp == 0 && props.moved.empty() && n.props.moved.empty());
    }
    CHECK(gone == int(had) && hintsGone == int(hints) && arrows.leaving.empty() && n.run.leaving.empty());
    const ArrowTick r = step(arrows, n.ahead, n.car, spacing, kNose, props);
    CHECK(r.placed > 0 && !arrows.arrows.empty());
    if (!arrows.arrows.empty())
        CHECK(near(project(n.ahead, arrows.arrows.front().pos).along - project(n.ahead, n.car).along, kArrowFirst, 1e-3));
    for (int k = 0; k < 60; ++k) {
        step(arrows, n.ahead, n.car, spacing, kNose, props);
        nearTick(n.run, n.stretch, n.ahead, n.to, n.car, n.gap, n.props);
    }
    CHECK(arrows.arrows.size() == had && n.run.arrows.size() == hints && arrows.leaving.empty() && n.run.leaving.empty());
}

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
// names, About last. The rows: the eleven of every arrow tab in its order (written out here), with their sections and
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

    const char* const page[] = {"Show Arrows", "Colour", "Size", "Tilt", "Pulse", "Draw Distance", "Spacing",
                                "Lane Changes", "Route Preview", "Only In A Vehicle", "Fade When Stopped",
                                "Style", "Opacity", "Line Width", "Swell", "Sensitivity", "Beat Colours"};
    const Section sections[] = {kSecTop,   kSecLook,  kSecLook,  kSecLook, kSecLook, kSecWhere,
                                kSecWhere, kSecWhere, kSecWhere, kSecWhen, kSecWhen,
                                kSecLine,  kSecLine,  kSecLine,  kSecLine, kSecLine, kSecLine};
    const RowKind kinds[] = {kSwitch, kList,  kNumber,    kNumber, kList,     kNumber,
                             kNumber, kList,  kNumberOff, kSwitch, kNumberOff,
                             kList,   kNumber, kNumber,   kNumber, kNumber,   kList};
    CHECK(kRowCount == 17 && sizeof page / sizeof page[0] == 17 && sizeof sections / sizeof sections[0] == 17 &&
          sizeof kinds / sizeof kinds[0] == 17);
    CHECK(shownOf(kRowOpacity, kRows[kRowOpacity].def) == "100 %" && shownOf(kRowOpacity, 0) == "10 %");
    CHECK(opacityShare(100) == 1.f && std::fabs(opacityShare(40) - 0.4f) < 1e-6f && opacityShare(150) == 1.f);
    {
        Settings a, b;
        b.opacity = 50;
        CHECK(marksBetween(a, b).opacity && !marksBetween(a, b).layAgain && !marksBetween(a, b).colour);
    }
    // The Line rows (local): their defaults, values and labels.
    CHECK(valueOf(kRowStyle, kRows[kRowStyle].def) == "Arrows" && valueOf(kRowStyle, 1) == "Line");
    CHECK(shownOf(kRowSensitivity, kRows[kRowSensitivity].def) == "100 %" && shownOf(kRowSensitivity, 0) == "25 %" &&
          shownOf(kRowSensitivity, kRows[kRowSensitivity].count - 1) == "200 %");
    CHECK(shownOf(kRowLineWidth, kRows[kRowLineWidth].def) == "0.15 m" && shownOf(kRowLineWidth, 0) == "0.05 m" &&
          shownOf(kRowLineWidth, kRows[kRowLineWidth].count - 1) == "0.60 m");
    CHECK(shownOf(kRowSwell, kRows[kRowSwell].def) == "150 %" && shownOf(kRowSwell, 0) == "0 %" &&
          shownOf(kRowSwell, kRows[kRowSwell].count - 1) == "10000 %");
    CHECK(valueOf(kRowBeatColours, kRows[kRowBeatColours].def) == "Off" && valueOf(kRowBeatColours, 2) == "Every Bar" &&
          valueOf(kRowBeatColours, 3) == "Sweep" && valueOf(kRowBeatColours, 4) == "Wave");
    {
        Settings a, b;
        b.style = kStyleLine;
        CHECK(marksBetween(a, b).layAgain && !marksBetween(a, b).colour);
        b = a;
        b.lineWidth = 0.4f;
        CHECK(marksBetween(a, b).poseAgain && !marksBetween(a, b).layAgain);
        b = a;
        b.beatColours = kBeatColoursWave;
        CHECK(marksBetween(a, b).colour);
        // Round the wheel from every colour in it back to itself; Route Blue to Blue; White starts at Red.
        const int n = int(sizeof kBeatColourOrder / sizeof kBeatColourOrder[0]);
        for (int c : kBeatColourOrder) {
            int at = c;
            for (int k = 0; k < n; ++k) at = nextBeatColour(at);
            CHECK(at == c && nextBeatColour(c) != c);
        }
        CHECK(nextBeatColour(0) == 7 && nextBeatColour(1) == 4 && nextBeatColour(probe::kIconPresetGame) == 4);
    }
    {
        // Arrows are not scaled; a line piece is as long and as wide as asked, at any size.
        const probe::LineScale none = probe::lineScale(false, 2.f, 5.f, 0.25f, 2.f);
        CHECK(none.along == 1.f && none.across == 1.f);
        for (float size : {1.f, 2.f, 5.f})
            for (float length : {3.f, 5.5f, 10.f}) {
                const probe::LineScale s = probe::lineScale(true, size, length, 0.25f, 1.f);
                CHECK(std::fabs(s.along * 2 * probe::kChevronHalfLong * size - length) < 1e-4f);
                CHECK(std::fabs(s.across * probe::kChevronWide * size - 0.25f) < 1e-5f);
                CHECK(std::fabs(probe::lineScale(true, size, length, 0.25f, 2.f).across - 2 * s.across) < 1e-5f);
            }
        // A piece's solid stretch (from its notch's apex to its point) along the chord to the next arrow: centred on
        // the chord and kChordCover of it long, so that it reaches half of the rest into each neighbour.
        auto solid = [](const probe::LinePiece& p, double* from, double* to, probe::V3 o, probe::V3 d) {
            const double mid = (double(p.at.x) - o.x) * d.x + (double(p.at.y) - o.y) * d.y;
            *from = mid - p.length / 2 + probe::kChevronNotch * p.length;
            *to = mid + p.length / 2;
        };
        const probe::V3 o{100.f, 200.f, 10.f}, east{1.f, 0.f, 0.f}, north{0.f, 1.f, 0.f};
        for (int spacing : {3, 5, 10}) {
            const probe::V3 q{o.x + float(spacing), o.y, 12.f};
            const probe::LinePiece p = probe::linePiece(o, north, &q, spacing);  // its own direction does not count
            CHECK(std::fabs(p.dir.x - 1.f) < 1e-6f && std::fabs(p.dir.y) < 1e-6f && p.dir.z == 0.f);
            CHECK(std::fabs(p.at.y - o.y) < 1e-4f && std::fabs(p.at.z - 11.f) < 1e-5f);
            double from = 0, to = 0;
            solid(p, &from, &to, o, east);
            const double over = (probe::kChordCover - 1) * spacing / 2;
            CHECK(std::fabs(from + over) < 1e-3 && std::fabs(to - spacing - over) < 1e-3);
        }
        {
            // A right-angled bend: the piece before it ends at the corner, the one after starts there, and neither runs
            // on past it by more than its share of kChordCover (twice the spacing's half once, laid along its own way).
            const int spacing = 3;
            const probe::V3 a{o.x, o.y, o.z}, corner{o.x + 3.f, o.y, o.z}, b{o.x + 3.f, o.y + 3.f, o.z};
            const probe::LinePiece in = probe::linePiece(a, east, &corner, spacing),
                                   out = probe::linePiece(corner, east, &b, spacing);
            double from = 0, to = 0;
            solid(in, &from, &to, a, east);
            CHECK(to - 3.0 <= (probe::kChordCover - 1) * spacing / 2 + 1e-3);
            solid(out, &from, &to, corner, north);
            CHECK(from >= -(probe::kChordCover - 1) * spacing / 2 - 1e-3 && std::fabs(out.dir.y - 1.f) < 1e-6f);
        }
        {
            // No next arrow, one too far (a gap in the run) or on top of it: a spacing on along its own direction.
            const probe::V3 far{o.x + 20.f, o.y, o.z}, same{o.x + 0.1f, o.y, o.z};
            for (const probe::V3* q : {static_cast<const probe::V3*>(nullptr), &far, &same}) {
                const probe::LinePiece p = probe::linePiece(o, north, q, 5);
                CHECK(std::fabs(p.dir.y - 1.f) < 1e-6f && std::fabs(p.length - probe::pieceLength(5)) < 1e-5f);
                CHECK(std::fabs(p.at.x - o.x) < 1e-4f && p.at.z == o.z);
            }
        }
        // The swell: full as a piece's pulse comes, back to 1 after kLineSwellShare of the period, none at 0 %.
        const int arrows = 10, phase = 3;
        const double at = probe::pulseStep(arrows) * phase;
        CHECK(std::fabs(probe::lineSwell(at, phase, arrows, 150) - 2.5f) < 1e-4f);
        CHECK(std::fabs(probe::lineSwell(at + 5 * probe::kPulsePeriod, phase + arrows, arrows, 200) - 3.f) < 1e-4f);
        const float half = probe::lineSwell(at + probe::kLineSwellShare * probe::kPulsePeriod / 2, phase, arrows, 100);
        CHECK(half > 1.2f && half < 1.3f);
        CHECK(probe::lineSwell(at + probe::kLineSwellShare * probe::kPulsePeriod + 1e-6, phase, arrows, 400) == 1.f);
        CHECK(probe::lineSwell(at - 0.01, phase, arrows, 150) == 1.f);
        CHECK(probe::lineSwell(at, phase, arrows, 0) == 1.f && probe::lineSwell(at, probe::kNoPhase, arrows, 150) == 1.f);
    }
    {
        // The music heard: a kick (60 Hz, falling off over 0.1 s) every 0.5 s from 1 s on, over a hi-hat-like 6 kHz
        // tone and a steady quiet 80 Hz hum. Each kick is an onset within 20 ms of its start, nothing else is, and at
        // every sensitivity the same; with the kicks no louder than the hum, none at 25 %.
        const double rate = 48000, pi = 3.14159265358979323846;
        auto run = [&](double kickGain, int sensitivity, std::vector<double>* at) {
            probe::Ear e;
            probe::earStart(e, rate);
            std::vector<float> x(size_t(rate * 5.2));
            for (size_t i = 0; i < x.size(); ++i) {
                const double t = i / rate;
                double v = 0.05 * std::sin(2 * pi * 6000 * t) + 0.05 * std::sin(2 * pi * 80 * t);
                if (t >= 1.0) {
                    const double k = std::fmod(t - 1.0, 0.5);
                    v += kickGain * std::exp(-k / 0.1) * std::sin(2 * pi * 60 * k);
                }
                x[i] = float(v);
            }
            for (size_t i = 0; i < x.size(); i += 480)  // fed in 10 ms packets, as the loopback gives them
                probe::earFeed(e, x.data() + i, std::min<size_t>(480, x.size() - i), 100.0 + i / rate, sensitivity);
            for (unsigned k = e.count > probe::kEarOnsets ? e.count - probe::kEarOnsets : 0; k < e.count; ++k)
                at->push_back(e.onsets[k % probe::kEarOnsets].at - 100.0);
            return e.count;
        };
        for (int sensitivity : {50, 100, 200}) {
            std::vector<double> at;
            const unsigned n = run(0.8, sensitivity, &at);
            // The hum's start is heard once, in the first 0.1 s; then the nine kicks from 1.0 to 5.0 s.
            CHECK(n == 10 && at.size() == 10);
            if (at.size() == 10) {
                CHECK(at[0] < 0.1);
                for (int k = 0; k < 9; ++k) CHECK(at[k + 1] >= 1.0 + 0.5 * k && at[k + 1] < 1.0 + 0.5 * k + 0.02);
            }
        }
        std::vector<double> quiet;
        CHECK(run(0.02, 25, &quiet) == 1);
        {
            // The tone: kicks every 0.5 s for 45 s, over loud hi-hats for the first 15 s, a bass line for the next 15
            // and hi-hats again for the last 15. Once the range has both, the onsets in the bass part are dark and
            // those in the last part bright; each in 0 to 1.
            probe::Ear t;
            probe::earStart(t, rate);
            std::vector<float> x(size_t(rate * 45));
            for (size_t i = 0; i < x.size(); ++i) {
                const double s = i / rate, k = std::fmod(s, 0.5);
                double v = 0.6 * std::exp(-k / 0.1) * std::sin(2 * pi * 60 * k);
                v += s >= 15 && s < 30 ? 0.3 * std::sin(2 * pi * 110 * s)
                                       : 0.3 * std::sin(2 * pi * 7000 * s) + 0.2 * std::sin(2 * pi * 4100 * s);
                x[i] = float(v);
            }
            std::vector<probe::Onset> seen;
            for (size_t i = 0; i < x.size(); i += 480) {
                const unsigned was = t.count;
                probe::earFeed(t, x.data() + i, std::min<size_t>(480, x.size() - i), i / rate, 100);
                for (unsigned k = was; k < t.count; ++k) seen.push_back(t.onsets[k % probe::kEarOnsets]);
            }
            float darkMost = 0, brightLeast = 1;
            for (const probe::Onset& o : seen) {
                CHECK(o.tone >= 0.f && o.tone <= 1.f);
                if (o.at > 18 && o.at < 30) darkMost = std::max(darkMost, o.tone);
                if (o.at > 33) brightLeast = std::min(brightLeast, o.tone);
            }
            CHECK(seen.size() > 70);
            CHECK(darkMost < 0.3f && brightLeast > 0.7f);
            // The colours they give, from Route Blue (the middle of the order): the bass part walks one step an onset
            // to the warm end and holds there, the hi-hat part after it to the cool end.
            int c = solo::kBeatColourOrder[4], steps = 0;
            for (const probe::Onset& o : seen) {
                if (o.at <= 15 || o.at >= 30) continue;
                const int was = c;
                c = solo::musicBeatColour(c, o.tone, 0.5f);
                steps += c != was;
            }
            CHECK((c == solo::kBeatColourOrder[0] || c == solo::kBeatColourOrder[1]) && steps >= 3);
            steps = 0;
            for (const probe::Onset& o : seen) {
                if (o.at <= 30) continue;
                const int was = c;
                c = solo::musicBeatColour(c, o.tone, 0.5f);
                steps += c != was;
            }
            CHECK((c == solo::kBeatColourOrder[6] || c == solo::kBeatColourOrder[7]) && steps >= 5);
        }
        {
            // Loudness: kicks every 0.5 s for 12 s, each second one at a little over half the other's amplitude. Every kick is
            // an onset; the loud ones come out above 1 and the soft ones below, all within kLoudLeast to kLoudMost, and
            // a loud one's swell is wider than a soft one's.
            probe::Ear l;
            probe::earStart(l, rate);
            std::vector<float> x(size_t(rate * 12));
            for (size_t i = 0; i < x.size(); ++i) {
                const double s = i / rate, k = std::fmod(s, 0.5);
                const double gain = int(s / 0.5) % 2 ? 0.45 : 0.8;
                x[i] = float(gain * std::exp(-k / 0.1) * std::sin(2 * pi * 60 * k));
            }
            for (size_t i = 0; i < x.size(); i += 480)
                probe::earFeed(l, x.data() + i, std::min<size_t>(480, x.size() - i), i / rate, 100);
            CHECK(l.count == 24);
            float loudLeast = 9, softMost = 0;
            for (unsigned k = l.count - probe::kEarOnsets; k < l.count - 1; ++k) {  // the last one may still be open
                const probe::Onset& o = l.onsets[k % probe::kEarOnsets];
                CHECK(o.loud >= probe::kLoudLeast && o.loud <= probe::kLoudMost);
                if (int(std::lround(o.at / 0.5)) % 2) softMost = std::max(softMost, o.loud);
                else loudLeast = std::min(loudLeast, o.loud);
            }
            CHECK(loudLeast > 1.f && softMost < 1.f);
            probe::Ear two;
            two.onsets[0] = {1.0, 1.f, 0.5f, 1.5f};
            two.onsets[1] = {3.0, 1.f, 0.5f, 0.6f};
            two.count = 2;
            CHECK(probe::shockSwell(two, 1.0, 0, 100) > probe::shockSwell(two, 3.0, 0, 100));
            CHECK(std::fabs(probe::shockSwell(two, 1.0, 0, 100) - 2.5f) < 1e-5f);
        }
        {
            // musicBeatColour on its own: from a colour outside the order, straight home; one step towards home a
            // turn; at home it holds, and an accent steps to the side the tone leans to; the ends stay in range.
            const int* o = solo::kBeatColourOrder;
            CHECK(solo::musicBeatColour(-1, 0.f, 0.5f) == o[0] && solo::musicBeatColour(-1, 1.f, 0.5f) == o[7]);
            CHECK(solo::musicBeatColour(1, 0.55f, 0.5f) == o[4]);  // White (1) is not in the order: home 4
            CHECK(solo::musicBeatColour(o[0], 0.9f, 0.5f) == o[1] && solo::musicBeatColour(o[7], 0.1f, 0.5f) == o[6]);
            CHECK(solo::musicBeatColour(o[3], 0.40f, 0.5f) == o[3] && solo::musicBeatColour(o[3], 0.52f, 0.5f) == o[3]);
            CHECK(solo::musicBeatColour(o[3], 0.40f, 0.9f) == o[2] && solo::musicBeatColour(o[3], 0.47f, 0.9f) == o[4]);
            CHECK(solo::musicBeatColour(o[0], 0.01f, 1.f) == o[0] && solo::musicBeatColour(o[7], 0.99f, 1.f) == o[7]);
        }
        // A swell from an onset at 1 s: full on a piece at the car at once, 200 m out a second later, gone after
        // kShockFade; none at 0 %.
        probe::Ear e;
        e.onsets[0] = {1.0, 1.f};
        e.count = 1;
        // The onset whose swell is on a piece: at the car at 1 s, 200 m out a second later, none before or after it.
        CHECK(probe::shockReached(e, 1.0, 0) == 1.0 && probe::shockReached(e, 2.0, 200) == 1.0);
        CHECK(probe::shockReached(e, 1.99, 200) < 0 && probe::shockReached(e, 1.0 + probe::kShockFade, 0) < 0);
        CHECK(std::fabs(probe::shockSwell(e, 1.0, 0, 1000) - 11.f) < 1e-4f);
        CHECK(std::fabs(probe::shockSwell(e, 1.0, 0, 150) - 2.5f) < 1e-5f);
        CHECK(probe::shockSwell(e, 1.5, 200, 150) == 1.f &&
              std::fabs(probe::shockSwell(e, 1.0 + 200 / probe::kShockSpeed, 200, 100) - 2.f) < 1e-4f);
        CHECK(probe::shockSwell(e, 1.0 + probe::kShockFade, 0, 150) == 1.f && probe::shockSwell(e, 0.99, 0, 150) == 1.f);
        CHECK(probe::shockSwell(e, 1.0, 0, 0) == 1.f);
        const float half = probe::shockSwell(e, 1.0 + probe::kShockFade / 2, 0, 100);
        CHECK(half > 1.2f && half < 1.3f);
    }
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
        {kRowTilt, 0, probe::kChevronTiltMost, kTiltStep, 17, double(d.tilt)},
        {kRowDistance, probe::kArrowReachLeast, probe::kArrowReachMost, kReachStep, 56, double(d.reach)},
        {kRowSpacing, probe::kArrowSpacingLeast, probe::kArrowSpacingMost, kSpacingStep, 8, double(d.spacing)},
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
          valueOf(kRowLane, kRows[kRowLane].def) == "Lead Me Back");
    // The Pulse row's four choices in their order, Follows Music the last.
    CHECK(kPulseChoices == 4 && kPulseOff == 0 && kPulseSteady == 1 && kPulseSpeed == 2 && kPulseMusic == 3);
    CHECK(valueOf(kRowPulse, kPulseSteady) == "Steady" && valueOf(kRowPulse, kPulseMusic) == "Follows Music");

    struct OffRow { int row; double least, most, step; int count; double def; };
    const OffRow offs[] = {
        {kRowHints, probe::kNearWithinLeast, probe::kNearWithinMost, kHintsStep, 15, double(d.hintsWithin)},
        {kRowFadeStopped, probe::kIdleAfterLeast, probe::kIdleAfterMost, kStoppedStep, 16, double(d.stoppedAfter)},
    };
    for (const OffRow& n : offs) {  // Off, then the values from the least to the most
        const Row& row = kRows[n.row];
        CHECK(row.kind == kNumberOff && row.step == n.step && row.count == n.count && row.lo == n.least);
        CHECK(rowNumber(n.row, 0) == 0 && rowNumber(n.row, 1) == n.least && rowNumber(n.row, row.count - 1) == n.most &&
              rowNumber(n.row, row.def) == n.def && row.def >= 1);
        for (int p = 2; p < row.count; ++p) CHECK(rowNumber(n.row, p) - rowNumber(n.row, p - 1) == n.step);
        CHECK(!std::strcmp(optionLabel(n.row, 0), "") && valueOf(n.row, 0) == "Off" && shownOf(n.row, 0) == "Off");
    }
    CHECK(d.hintsWithin == 60 && d.stoppedAfter == 10);

    struct SwitchRow { int row; bool def; };
    const SwitchRow switches[] = {{kRowArrows, d.arrows}, {kRowVehicleOnly, d.vehicleOnly}};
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
    CHECK(shownOf(kRowDistance, 55) == "600 m" && shownOf(kRowSpacing, 7) == "10 m");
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
    for (int r : {kRowArrows, kRowVehicleOnly}) {
        for (const char* w : {"on", "ON", "On", "1", "true", "True", "TRUE", "yes", "YES"}) CHECK(reads(r, w, 1, true));
        for (const char* w : {"off", "OFF", "0", "false", "FALSE", "no", "No"}) CHECK(reads(r, w, 0, true));
        for (const char* w : {"Onx", "", "2", "o", "of", "yess", "-1", "1.0"}) CHECK(refused(r, w));
    }
    for (int r : {kRowColour, kRowPulse, kRowLane})
        for (const char* w : {"0", "1", "3", "Teal", "", "Routes", "On"}) CHECK(refused(r, w));
    CHECK(reads(kRowColour, "race PINK", probe::kIconPresetGame, true) &&
          reads(kRowPulse, "follows SPEED", kPulseSpeed, true));
    CHECK(reads(kRowLane, "SLOW SHIFT", kLaneSlow, true) && reads(kRowPulse, "off", kPulseOff, true));
    CHECK(reads(kRowPulse, "FOLLOWS music", kPulseMusic, true) && reads(kRowPulse, "steady", kPulseSteady, true));
    for (const char* w : {"Follows", "Follows Musics", "Music"}) CHECK(refused(kRowPulse, w));

    for (int r : {kRowSize, kRowTilt, kRowDistance, kRowSpacing}) {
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

// The menu: a new one is closed, on the Waypoint tab and the first row, and asks for no key. The tab before and after:
// round the four tabs both ways from every tab, the selected row kept (one out of range too) and no position changed;
// four steps either way come back, having shown every tab once. In each arrow tab: Down goes round the eleven rows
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

// RouteArrows.ini at its defaults, as the design gives it (DESIGN-093 section 9), lines ending CR LF.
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
    "Synced Settings = Size, Tilt, Pulse, Draw Distance, Spacing, Lane Changes, Route Preview, Only In A Vehicle, "
    "Fade When Stopped, Style, Opacity, Line Width, Swell, Sensitivity, Beat Colours\r\n"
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
    "; How far the arrows lean back towards you, in degrees: 0 to 80 in steps of 5.\r\n"
    "Tilt = 0\r\n"
    "; The wave the arrows pulse in: Off, Steady, Follows Speed or Follows Music.\r\n"
    "Pulse = Follows Music\r\n"
    "\r\n"
    "; How far ahead the arrows reach, in metres: 50 to 600 in steps of 10.\r\n"
    "Draw Distance = 200\r\n"
    "; The gap between two arrows, in metres: 3 to 10.\r\n"
    "Spacing = 5\r\n"
    "; What the arrows do when you change lanes: Lead Me Back, Quick Shift or Slow Shift.\r\n"
    "Lane Changes = Lead Me Back\r\n"
    "; Dimmer arrows where a later part of the route passes within this many metres: "
    "Off, or 20 to 150 in steps of 10.\r\n"
    "Route Preview = 60\r\n"
    "\r\n"
    "; Shows the arrows only while you are in a vehicle. On or Off.\r\n"
    "Only In A Vehicle = On\r\n"
    "; Fades the arrows out when you have stood still for this many seconds: Off, or 2 to 30 in steps of 2.\r\n"
    "Fade When Stopped = 10\r\n"
    "\r\n"
    "; Arrows, or one Line along the route made of stretched, narrow arrows.\r\n"
    "Style = Arrows\r\n"
    "; How strongly the arrows or the Line show, in percent: 10 to 100 in steps of 10.\r\n"
    "Opacity = 100\r\n"
    "; How wide the Line is, in metres: 0.05 to 0.60 in steps of 0.05. Its pulse widens it.\r\n"
    "Line Width = 0.15\r\n"
    "; How much the Line's pulse widens it, in percent of its width: 0 to 10000 in steps of 50.\r\n"
    "Swell = 150\r\n"
    "; With Follows Music, how readily a beat in the music heard swells the Line: 25 to 200 in steps of 25.\r\n"
    "Sensitivity = 100\r\n"
    "; With music, the colour follows its tone: Off, Every Wave, Every Bar, Sweep or Wave (it runs out and stays).\r\n"
    "Beat Colours = Off\r\n"
    "\r\n"
    "[Missions]\r\n"
    "; The same settings as under [Waypoint].\r\n"
    "Show Arrows = On\r\n"
    "Colour = Race Pink\r\n"
    "Size = 2.0\r\n"
    "Tilt = 0\r\n"
    "Pulse = Follows Music\r\n"
    "Draw Distance = 200\r\n"
    "Spacing = 5\r\n"
    "Lane Changes = Lead Me Back\r\n"
    "Route Preview = 60\r\n"
    "Only In A Vehicle = On\r\n"
    "Fade When Stopped = 10\r\n"
    "Style = Arrows\r\n"
    "Opacity = 100\r\n"
    "Line Width = 0.15\r\n"
    "Swell = 150\r\n"
    "Sensitivity = 100\r\n"
    "Beat Colours = Off\r\n"
    "\r\n"
    "[Races]\r\n"
    "; The same settings as under [Waypoint].\r\n"
    "Show Arrows = On\r\n"
    "Colour = Race Pink\r\n"
    "Size = 2.0\r\n"
    "Tilt = 0\r\n"
    "Pulse = Follows Music\r\n"
    "Draw Distance = 200\r\n"
    "Spacing = 5\r\n"
    "Lane Changes = Lead Me Back\r\n"
    "Route Preview = 60\r\n"
    "Only In A Vehicle = On\r\n"
    "Fade When Stopped = 10\r\n"
    "Style = Arrows\r\n"
    "Opacity = 100\r\n"
    "Line Width = 0.15\r\n"
    "Swell = 150\r\n"
    "Sensitivity = 100\r\n"
    "Beat Colours = Off\r\n";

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
// of two sections; each of the 36 settings' lines broken alone; the notes' limit; Menu Key's names and what it refuses.
// The sections: the headers' forms and case; a line starting with '[' that is no section, with what follows it skipped;
// a row's line before any header; Menu Key and the notice inside a section and inside a skipped part; the file an
// earlier build wrote; found up to 36; hostile lines; and the fuzz: random bytes, the default text and the one with no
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

    CHECK(kIniSettings == 54);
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
    for (int row : {kRowHints, kRowFadeStopped}) {
        const Row& r = kRows[row];
        CHECK(r.kind == kNumberOff && r.count >= 3 && r.def >= 1 && r.def < r.count);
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
        for (const char* w : {"On", "on", "ON", "1", "yes", "TRUE"}) CHECK(reads(w, r.def, true));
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
        const Ini ini = parsed(text);
        CHECK(syncedAre(ini, synced) && samePositions(ini.pos, pos) && ini.notes.empty() &&
              ini.found == kIniSettings);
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
                                  "Synced Settings = Size, Tilt, Pulse, Draw Distance, Spacing, Lane Changes, Route "
                                  "Preview, Only In A Vehicle, Fade When Stopped, Style, Opacity, Line Width, Swell, "
                                  "Sensitivity, Beat Colours\r\n\r\n";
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
    const char* const rows[] = {"Show Arrows", "Colour", "Size", "Tilt", "Pulse", "Draw Distance", "Spacing",
                                "Lane Changes", "Route Preview", "Only In A Vehicle", "Fade When Stopped",
                                "Style", "Opacity", "Line Width", "Swell", "Sensitivity", "Beat Colours"};
    const char* const pulse[] = {"Off", "Steady", "Follows Speed", "Follows Music"};
    const char* const lane[] = {"Lead Me Back", "Quick Shift", "Slow Shift"};
    const char* const colour[] = {"Route Blue", "White", "Yellow", "Orange", "Red",
                                  "Pink",       "Purple", "Blue",  "Green",  "Race Pink"};
    CHECK(kRowCount == 17 && kPulseChoices == 4 && kLaneChoices == 3 && probe::kIconPresetCount == 10);
    for (int r = 0; r < kRowCount; ++r) CHECK(!std::strcmp(kRows[r].label, rows[r]));
    struct List { int row; const char* const* labels; int count; };
    for (const List& l : {List{kRowPulse, pulse, 4}, List{kRowLane, lane, 3}, List{kRowColour, colour, 10}}) {
        CHECK(kRows[l.row].kind == kList && kRows[l.row].count == l.count);
        for (int p = 0; p < l.count; ++p) CHECK(!std::strcmp(optionLabel(l.row, p), l.labels[p]));
    }
    CHECK(kPulseOff == 0 && !std::strcmp(kPulseLabels[kPulseSteady], "Steady") &&
          !std::strcmp(kPulseLabels[kPulseSpeed], "Follows Speed") &&
          !std::strcmp(kPulseLabels[kPulseMusic], "Follows Music"));
    CHECK(!std::strcmp(kLaneLabels[kLaneLead], "Lead Me Back") &&
          !std::strcmp(kLaneLabels[kLaneQuick], "Quick Shift") && !std::strcmp(kLaneLabels[kLaneSlow], "Slow Shift"));
    CHECK(std::string(kRows[kRowColour].note) ==
          "The arrows' colour: Route Blue, White, Yellow, Orange, Red, Pink, Purple, Blue, Green or Race Pink.");
    CHECK(std::string(kRows[kRowPulse].note) ==
          "The wave the arrows pulse in: Off, Steady, Follows Speed or Follows Music.");
    CHECK(std::string(kRows[kRowLane].note) ==
          "What the arrows do when you change lanes: Lead Me Back, Quick Shift or Slow Shift.");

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
// names' file at the defaults reads whole: every setting found, renamed, each kind's Pulse Follows Music and every
// other position the default, as before, and three notes, the Pulse ones. The file an earlier build wrote (kIni090),
// whose rows lie under no section, reads as before, renamed set. Each old file, read, written and read again, gives the
// same positions and synced rows, renamed unset and no note. A row's old name in Synced Settings reads as that row.
static void checkOldNames() {
    using namespace solo;
    struct Key { const char* was; int row; };
    const Key keys[] = {{"Distance", kRowDistance}, {"Nearby Route Hints", kRowHints}};
    struct Value { int row; const char* was; int pos; bool note; };
    const Value values[] = {{kRowPulse, "Matches Your Speed", kPulseMusic, true},
                            {kRowPulse, "Constant", kPulseSteady, false},
                            {kRowPulse, "Matches The Music", kPulseMusic, false},
                            {kRowLane, "Nudge Me Over", kLaneLead, false},
                            {kRowLane, "Follow The Route", kLaneQuick, false},
                            {kRowLane, "Calm", kLaneSlow, false},
                            {kRowColour, "Route", 0, false}};
    CHECK(std::size(kOldKeys) == std::size(keys) && std::size(kOldValues) == std::size(values));
    for (size_t i = 0; i < std::min(std::size(keys), std::size(kOldKeys)); ++i)
        CHECK(!std::strcmp(kOldKeys[i].was, keys[i].was) && kOldKeys[i].row == keys[i].row);
    for (size_t i = 0; i < std::min(std::size(values), std::size(kOldValues)); ++i)
        CHECK(kOldValues[i].row == values[i].row && !std::strcmp(kOldValues[i].was, values[i].was) &&
              kOldValues[i].pos == values[i].pos && (&kOldValues[i] == &kOldPulseDefault) == values[i].note);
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
        // Six rows are new since that file (Style, Opacity, Line Width, Swell, Sensitivity, Beat Colours): not found
        // in it.
        CHECK(samePositions(old.pos, def) && old.found == kIniSettings - kRouteKinds * 6 && old.renamed &&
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
    const int rows[] = {kRowSize,        kRowTilt,        kRowPulse, kRowDistance, kRowSpacing,   kRowLane,
                        kRowHints,       kRowVehicleOnly, kRowFadeStopped, kRowStyle, kRowOpacity, kRowLineWidth,
                        kRowSwell,       kRowSensitivity, kRowBeatColours};
    bool want[kRowCount] = {};
    for (int r : rows) want[r] = true;
    CHECK(std::size(rows) == 15 && kRowCount == 17 && !want[kRowArrows] && !want[kRowColour]);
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

    const std::string line = "\r\nSynced Settings = Size, Tilt, Pulse, Draw Distance, Spacing, Lane Changes, Route "
                             "Preview, Only In A Vehicle, Fade When Stopped, Style, Opacity, Line Width, Swell, "
                             "Sensitivity, Beat Colours\r\n";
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

// One kind's values from its rows' positions, as the plugin's setters store them.
static solo::Settings settingsOf(const int pos[solo::kRowCount]) {
    using namespace solo;
    Settings s;
    s.arrows = pos[kRowArrows] != 0;
    s.colour = pos[kRowColour];
    s.size = float(rowNumber(kRowSize, pos[kRowSize]));
    s.tilt = int(rowNumber(kRowTilt, pos[kRowTilt]));
    s.pulse = pos[kRowPulse];
    s.reach = int(rowNumber(kRowDistance, pos[kRowDistance]));
    s.spacing = int(rowNumber(kRowSpacing, pos[kRowSpacing]));
    s.lane = pos[kRowLane];
    s.hintsWithin = int(rowNumber(kRowHints, pos[kRowHints]));
    s.vehicleOnly = pos[kRowVehicleOnly] != 0;
    s.stoppedAfter = int(rowNumber(kRowFadeStopped, pos[kRowFadeStopped]));
    return s;
}

// A change of the kind of route followed: Settings{} is the waypoint's route's defaults, and a mission's and a race's
// differ from it only in Colour; between equal values nothing is marked; for each single row of each kind changed to
// each of its positions: another Size or Spacing lays the arrows again, another Tilt poses them anew, another Colour
// sets the chevron kind, any other row marks nothing, both ways; 20,000 random pairs mark each of the three exactly
// when its rows differ. Then whether any kind's Show Arrows is on, for all eight ways the three can be.
static void checkSoloMarks() {
    using namespace solo;
    int def[kRouteKinds][kRowCount];
    defaultPositions(def);
    auto sameSettings = [](const Settings& a, const Settings& b) {
        return a.arrows == b.arrows && a.colour == b.colour && a.size == b.size && a.tilt == b.tilt &&
               a.pulse == b.pulse && a.reach == b.reach && a.spacing == b.spacing && a.lane == b.lane &&
               a.hintsWithin == b.hintsWithin && a.vehicleOnly == b.vehicleOnly && a.stoppedAfter == b.stoppedAfter;
    };
    Settings raceDefaults{};
    raceDefaults.colour = probe::kIconPresetGame;
    CHECK(sameSettings(settingsOf(def[kRouteWaypoint]), Settings{}));
    CHECK(sameSettings(settingsOf(def[kRouteMission]), raceDefaults) &&
          sameSettings(settingsOf(def[kRouteRace]), raceDefaults));
    auto marks = [](const Settings& was, const Settings& now, bool lay, bool pose, bool colour) {
        const Marks m = marksBetween(was, now);
        return m.layAgain == lay && m.poseAgain == pose && m.colour == colour;
    };
    for (int k = 0; k < kRouteKinds; ++k) CHECK(marks(settingsOf(def[k]), settingsOf(def[k]), false, false, false));
    CHECK(marks(settingsOf(def[kRouteWaypoint]), settingsOf(def[kRouteMission]), false, false, true));
    CHECK(marks(settingsOf(def[kRouteMission]), settingsOf(def[kRouteRace]), false, false, false));
    for (int k = 0; k < kRouteKinds; ++k)
        for (int r = 0; r < kRowCount; ++r)
            for (int p = 0; p < kRows[r].count; ++p) {
                int pos[kRowCount];
                std::copy(def[k], def[k] + kRowCount, pos);
                pos[r] = p;
                const bool differs = p != def[k][r];
                const bool lay = differs && (r == kRowSize || r == kRowSpacing), pose = differs && r == kRowTilt;
                const bool colour = differs && r == kRowColour;
                CHECK(marks(settingsOf(def[k]), settingsOf(pos), lay, pose, colour));
                CHECK(marks(settingsOf(pos), settingsOf(def[k]), lay, pose, colour));
            }
    Random rnd{0x5EED0007};
    for (int i = 0; i < 20000; ++i) {
        int a[kRowCount], b[kRowCount];
        for (int r = 0; r < kRowCount; ++r) {
            a[r] = rnd.below(kRows[r].count);
            b[r] = rnd.below(2) ? a[r] : rnd.below(kRows[r].count);
        }
        const bool lay = a[kRowSize] != b[kRowSize] || a[kRowSpacing] != b[kRowSpacing];
        CHECK(marks(settingsOf(a), settingsOf(b), lay, a[kRowTilt] != b[kRowTilt], a[kRowColour] != b[kRowColour]));
    }

    for (unsigned on = 0; on < 8; ++on) {
        Settings sets[kRouteKinds];
        for (int k = 0; k < kRouteKinds; ++k) sets[k].arrows = (on >> k & 1) != 0;
        CHECK(anyArrowsOn(sets) == (on != 0));
    }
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
static bool sameGround(const probe::Ground& a, const probe::Ground& b, double tol) {
    return near(a.z, b.z, tol) && near(a.along, b.along, tol) && near(a.across, b.across, tol);
}

// A flat unit direction at that angle from +x, counter-clockwise, in degrees.
static probe::V3 heading(double deg) {
    return {float(std::cos(deg * kPi / 180)), float(std::sin(deg * kPi / 180)), 0.f};
}

// groundTurned: over random road normals (up to 40 degrees from straight up, every way), heights and pairs of
// directions, a road's slopes for an arrow pointing one way turned to another are groundFrom's for that way, and turned
// there and back they are what they were; z stays as it is. And plainly: a road rising 0.1 a metre north rises 0.1
// ahead of an arrow pointing north, falls 0.1 ahead of one pointing south, falls 0.1 to the right (south) of one
// pointing east and rises 0.1 to the right of one pointing west.
static void checkGroundTurned() {
    using namespace probe;
    Random r{0x2545F4914F6CDD1Dull};
    auto angle = [&](double most) { return most * (r.next() / 4294967296.0); };
    for (int k = 0; k < 4000; ++k) {
        const double tilt = angle(40.0) * kPi / 180, way = angle(2 * kPi);
        const V3 n{float(std::sin(tilt) * std::cos(way)), float(std::sin(tilt) * std::sin(way)), float(std::cos(tilt))};
        const V3 from = heading(angle(360.0)), to = heading(angle(360.0));
        const float z = float(angle(200.0) - 100.0);
        const Ground g = groundFrom(z, n, from), turned = groundTurned(g, from, to);
        CHECK(roadNormal(n) && turned.z == z && sameGround(turned, groundFrom(z, n, to), 1e-5));
        CHECK(sameGround(groundTurned(turned, to, from), g, 1e-5));
    }
    const Ground north{5.f, 0.1f, 0.f};
    CHECK(sameGround(groundTurned(north, heading(90), heading(90)), north, 1e-7));
    CHECK(sameGround(groundTurned(north, heading(90), heading(0)), Ground{5.f, 0.f, -0.1f}, 1e-7));
    CHECK(sameGround(groundTurned(north, heading(90), heading(180)), Ground{5.f, 0.f, 0.1f}, 1e-7));
    CHECK(sameGround(groundTurned(north, heading(90), heading(270)), Ground{5.f, -0.1f, 0.f}, 1e-7));
}

// groundBorrowed, for an arrow pointing north: with none found (none in the list, or every one not found), level and
// kNoGroundLift over the route. One found: its ground turned to north and kBorrowLift higher. Two found, pointing north
// too, 2 m and 6 m off: the nearer weighs three quarters in height and in both slopes; pointing other ways, each one's
// turned before they are mixed; both at the arrow's place: one of them alone; equally far: half each. Of many found,
// the two nearest; one not found is skipped though it lies nearest, the arrow's own entry among them. Then lists of 1
// to 12 random entries, some not found: the ground of the two found nearest p by flat distance, mixed so, worked out
// apart (an entry diagonally off p too, so that the distance is the straight one, not the sum of the two ways), and the
// same in every order (reversed, and turned round by one). The lift is a small one: over 0, well under kNoGroundLift.
static void checkGroundBorrowed() {
    using namespace probe;
    const V3 p{100.f, 200.f, 10.f}, north = heading(90), east = heading(0);
    const Ground lift{kNoGroundLift, 0.f, 0.f};
    auto at = [&](double dx, double dy) { return V3{float(p.x + dx), float(p.y + dy), p.z}; };
    auto lifted = [](Ground g) { return Ground{g.z + kBorrowLift, g.along, g.across}; };
    auto mix = [](Ground u, Ground v, float w) {  // u weighing w, v the rest
        return Ground{w * u.z + (1 - w) * v.z, w * u.along + (1 - w) * v.along, w * u.across + (1 - w) * v.across};
    };
    CHECK(kBorrowLift > 0 && kBorrowLift < 0.25 * kNoGroundLift);
    CHECK(sameGround(groundBorrowed(p, north, nullptr, 0), lift, 0));
    const Ground a{0.10f, 0.05f, -0.02f}, b{-0.06f, -0.03f, 0.04f};
    {
        const GroundAt none[] = {{at(3, 0), north, a, false}, {at(0, 5), north, b, false}};
        CHECK(sameGround(groundBorrowed(p, north, none, 2), lift, 0));
    }
    {
        const GroundAt one[] = {{at(4, 0), east, a, true}};
        CHECK(sameGround(groundBorrowed(p, north, one, 1), lifted(groundTurned(a, east, north)), 1e-7));
        CHECK(!sameGround(groundTurned(a, east, north), a, 1e-3));  // so the turn is seen
    }
    {
        const GroundAt two[] = {{at(0, 6), north, b, true}, {at(-2, 0), north, a, true}};
        CHECK(sameGround(groundBorrowed(p, north, two, 2), lifted(mix(a, b, 0.75f)), 1e-6));
        const GroundAt turned[] = {{at(0, 6), heading(30), b, true}, {at(-2, 0), heading(-60), a, true}};
        const Ground mixed = mix(groundTurned(a, heading(-60), north), groundTurned(b, heading(30), north), 0.75f);
        CHECK(sameGround(groundBorrowed(p, north, turned, 2), lifted(mixed), 1e-6));
        const GroundAt both[] = {{p, north, a, true}, {p, north, b, true}};
        const Ground one = groundBorrowed(p, north, both, 2);
        CHECK(sameGround(one, lifted(a), 1e-7) || sameGround(one, lifted(b), 1e-7));
        const GroundAt equal[] = {{at(3, 0), north, a, true}, {at(0, -3), north, b, true}};
        const Ground half{0.5f * (a.z + b.z), 0.5f * (a.along + b.along), 0.5f * (a.across + b.across)};
        CHECK(sameGround(groundBorrowed(p, north, equal, 2), lifted(half), 1e-6));
    }
    {
        const Ground c{0.30f, 0.2f, 0.1f}, e{-0.4f, -0.2f, 0.3f};
        const GroundAt many[] = {{at(0, 0.5), north, e, false}, {at(0, 9), north, c, true},
                                 {at(0, -3), north, b, true},   {p, north, e, false},
                                 {at(1, 0), north, a, true},    {at(-12, 0), north, c, true}};
        CHECK(sameGround(groundBorrowed(p, north, many, 6), lifted(mix(a, b, 0.75f)), 1e-6));
        // 4.24 m off diagonally, 5 m and 5.5 m along an axis: the two nearest are the diagonal one and the 5 m one (by
        // the sum of the two ways, the 5 m one and the 5.5 m one).
        const GroundAt diagonal[] = {
            {at(0, -5.5), north, c, true}, {at(3, 3), north, a, true}, {at(5, 0), north, b, true}};
        const double off = std::hypot(3.0, 3.0);
        CHECK(sameGround(groundBorrowed(p, north, diagonal, 3), lifted(mix(a, b, float(5 / (off + 5)))), 1e-6));
    }
    Random r{0x9E3779B97F4A7C15ull};
    auto any = [&](double most) { return most * (r.next() / 4294967296.0 - 0.5); };
    for (int k = 0; k < 2000; ++k) {
        const size_t n = 1 + size_t(r.below(12));
        GroundAt list[12], other[12];
        for (size_t i = 0; i < n; ++i) {
            const Ground g{float(any(1)), float(any(0.4)), float(any(0.2))};
            list[i] = {at(any(60), any(60)), heading(any(720)), g, r.below(3) > 0};
        }
        const V3 dir = heading(any(720));
        const Ground want = groundBorrowed(p, dir, list, n);
        CHECK(std::isfinite(want.z) && std::isfinite(want.along) && std::isfinite(want.across));
        std::vector<std::pair<double, size_t>> found;  // the entries found, by their flat distance from p
        for (size_t i = 0; i < n; ++i) {
            const double dx = double(list[i].pos.x) - p.x, dy = double(list[i].pos.y) - p.y;
            if (list[i].found) found.push_back({std::hypot(dx, dy), i});
        }
        std::sort(found.begin(), found.end());
        auto turned = [&](size_t j) {
            const GroundAt& e = list[found[j].second];
            return groundTurned(e.lies, e.dir, dir);
        };
        const double d1 = found.size() > 1 ? found[0].first : 0, d2 = found.size() > 1 ? found[1].first : 0;
        CHECK(sameGround(want,
                         found.empty()       ? lift
                         : found.size() == 1 ? lifted(turned(0))
                                             : lifted(mix(turned(0), turned(1), float(d2 / (d1 + d2)))),
                         1e-5));
        for (size_t i = 0; i < n; ++i) other[i] = list[n - 1 - i];
        CHECK(sameGround(groundBorrowed(p, dir, other, n), want, 1e-6));
        for (size_t i = 0; i < n; ++i) other[i] = list[(i + 1) % n];
        CHECK(sameGround(groundBorrowed(p, dir, other, n), want, 1e-6));
    }
}

// groundDiffers: from a ground, each of its three parts alone moved either way by just under kBorrowAgain does not
// differ, and by just over it does; a ground does not differ from itself, not even by 0.
static void checkGroundDiffers() {
    using namespace probe;
    const Ground b{1.f, 0.05f, -0.02f};
    for (int part = 0; part < 3; ++part)
        for (double sign : {-1.0, 1.0}) {
            Ground under = b, over = b;
            float* u = part == 0 ? &under.z : part == 1 ? &under.along : &under.across;
            float* o = part == 0 ? &over.z : part == 1 ? &over.along : &over.across;
            *u = float(*u + sign * 0.9 * kBorrowAgain);
            *o = float(*o + sign * 1.1 * kBorrowAgain);
            CHECK(!groundDiffers(under, b, kBorrowAgain) && !groundDiffers(b, under, kBorrowAgain));
            CHECK(groundDiffers(over, b, kBorrowAgain) && groundDiffers(b, over, kBorrowAgain));
        }
    CHECK(!groundDiffers(b, b, 0.f));
}

// ---- the arrows laid beside the line --------------------------------------------------------------------------------
// besideLine and waitsBeside, plainly. 3 m to the left of a point heading north lies 3 m west of it, 3 m to the right
// (-3) 3 m east, at its height and pointing as it does. Over random points, directions and sides up to kSlideMost
// either way: sideOf of a straight line through the point along its direction gives the side back (within 1e-3), at
// the point's place along the line. On an arc of 60 m radius made of 1 m pieces, turning left and turning right: the
// point beside the line's point `at` metres along it lies |left| from the line (within 2 % of that), on the side of
// left's sign, and within 0.3 m of `at` along it. waitsBeside of arrows made by hand beside a straight line: 3 m to the
// left, not sliding, off since 0: 3, its place along the line being project's; the same sliding, or off since -1: 0;
// 0.5 m to the left: 0; 3 m to the right: -3; and either way just beyond kSlideFrom that, just within it 0. Its place
// along the line comes out whether it waits or not.
static void checkBesideLine() {
    using namespace probe;
    const LinePoint p{{10.f, 20.f, 5.f}, {0.f, 1.f, 0.f}};
    const LinePoint west = besideLine(p, 3.0), east = besideLine(p, -3.0);
    CHECK(west.pos.x == 7.f && west.pos.y == 20.f && west.pos.z == 5.f && same(west.dir, p.dir));
    CHECK(east.pos.x == 13.f && east.pos.y == 20.f && east.pos.z == 5.f && same(east.dir, p.dir));
    Random r{0xD1B54A32D192ED03ull};
    auto any = [&](double most) { return most * (2.0 * (r.next() / 4294967296.0) - 1.0); };  // within most either way
    for (int k = 0; k < 4000; ++k) {
        const double a = any(kPi), left = any(kSlideMost);
        const LinePoint q{{float(kO.x + any(2000)), float(kO.y + any(2000)), float(kO.z + any(50))},
                          {float(std::cos(a)), float(std::sin(a)), 0.f}};
        const V3 back{float(q.pos.x - 50 * q.dir.x), float(q.pos.y - 50 * q.dir.y), q.pos.z};
        const V3 ahead{float(q.pos.x + 50 * q.dir.x), float(q.pos.y + 50 * q.dir.y), q.pos.z};
        const RouteLine line = lineThrough({back, ahead});
        double along = 0, at = 0;
        sideOf(line, q.pos, &at, nullptr);
        CHECK(near(sideOf(line, besideLine(q, left).pos, &along, nullptr), left, 1e-3) && near(along, at, 1e-3));
    }
    for (bool right : {false, true}) {
        std::vector<V3> arc = leftBend(60.0, 1.0 / 60.0, kPi);
        if (right)
            for (V3& v : arc) v.x = 2 * kO.x - v.x;
        const RouteLine line = lineThrough(arc);
        for (double at = 2.0; at < lineLength(line) - 2.0; at += 0.37)
            for (double left : {-double(kSlideMost), -3.5, -1.2, 1.2, 3.5, double(kSlideMost)}) {
                const V3 b = besideLine(pointAlong(line, at), left).pos;
                double along = 0;
                const double side = sideOf(line, b, &along, nullptr);
                CHECK(near(project(line, b).off, std::fabs(left), 0.02 * std::fabs(left)) && side * left > 0);
                CHECK(near(along, at, 0.3));
            }
    }
    const RouteLine straight = lineThrough(straightRoute(0.f));
    auto waits = [&](double left, bool sliding, double offSince) {
        PlacedArrow a{};
        a.pos = {float(kO.x - left), float(kO.y + 100.0), kO.z};
        a.dir = {0.f, 1.f, 0.f};
        a.sliding = sliding;
        a.offSince = offSince;
        double along = -1;
        const double w = waitsBeside(a, straight, &along);
        CHECK(along == project(straight, a.pos).along && near(along, 100.0, 1e-3));
        return w;
    };
    CHECK(near(waits(3, false, 0), 3.0, 1e-3) && near(waits(-3, false, 0), -3.0, 1e-3));
    CHECK(waits(3, true, 0) == 0 && waits(3, false, -1) == 0 && waits(0.5, false, 0) == 0);
    for (double sign : {1.0, -1.0}) {
        CHECK(near(waits(sign * (kSlideFrom + 0.01), false, 0), sign * (kSlideFrom + 0.01), 1e-3));
        CHECK(waits(sign * (kSlideFrom - 0.01), false, 0) == 0);
    }
}

// ---- the route's levels ---------------------------------------------------------------------------------------------
// project by x and y alone: the nearest point of all, the earlier segment on a tie. What project gives on a line whose
// heights are all the same, to the bit.
static probe::LineSpot flatProject(const probe::RouteLine& l, probe::V3 p) {
    probe::LineSpot best{};
    const size_t n = l.pts.size();
    for (size_t i = 0; i + 1 < n; ++i) {
        const probe::V3 a = l.pts[i], b = l.pts[i + 1];
        const double len = l.at[i + 1] - l.at[i];
        const double ux = (double(b.x) - a.x) / len, uy = (double(b.y) - a.y) / len;
        const double px = double(p.x) - a.x, py = double(p.y) - a.y;
        const double s = px * ux + py * uy, t = std::min(std::max(s, 0.0), len);
        const double ex = px - ux * t, ey = py - uy * t, off = std::sqrt(ex * ex + ey * ey);
        if (i > 0 && off >= best.off) continue;
        const bool first = i == 0 && s <= 0, last = i + 2 == n && s >= len;
        best = {l.at[i] + (first || last ? s : t), off, first, last};
    }
    return best;
}

static bool sameSpot(const probe::LineSpot& a, const probe::LineSpot& b) {
    return a.along == b.along && a.off == b.off && a.first == b.first && a.last == b.last;
}

// Random lines whose heights are all the same, or not numbers, and a random place near each, at a random height or at
// one that is not a number: 3000 of them, the same in every run. f(line, place, the line's height).
template <class F>
static void randomLevelLines(F f) {
    using namespace probe;
    Random r{0x9E3779B97F4A7C15ull};
    auto any = [&](double most) { return most * (2.0 * (r.next() / 4294967296.0) - 1.0); };  // within most either way
    for (int k = 0; k < 3000; ++k) {
        const int kind = k % 3;  // every height the same; every height not a number; and the place's not a number
        const float z = kind == 1 ? std::nanf("") : float(kO.z + any(30));
        std::vector<V3> v{{float(kO.x + any(500)), float(kO.y + any(500)), z}};
        double h = any(kPi);
        for (int i = 1 + r.below(30); i > 0; --i) {
            h += any(1.5);
            const double len = 0.06 + 20.0 * (r.next() / 4294967296.0);
            v.push_back({float(v.back().x + len * std::cos(h)), float(v.back().y + len * std::sin(h)), z});
        }
        const RouteLine line = lineThrough(v, false);
        if (line.pts.size() < 2) continue;
        const V3 base = line.pts[size_t(r.below(int(line.pts.size())))];
        const V3 p{float(base.x + any(40)), float(base.y + any(40)), kind == 2 ? std::nanf("") : float(z + any(4))};
        f(line, p, z);
    }
}

// project on a route over itself: a square loop of 40 m sides, clockwise from kO (north, east, south, west), a point
// every 10 m, then the same loop 4 m higher, 0.3 m inside the lower one, so that it lies 0.3 m to the right of it on
// every side. A place 0.2 m to the right of the lower loop, away from the corners, is 0.1 m from the upper one.
// From the lower loop's height (0.5 m over it) its spot is the lower loop's, level, stacked; from the
// upper's, the upper's, level, not stacked; from 10 m over both, the nearest of all (the upper's), neither level nor
// stacked; from a height that is not a number, the same. sideOf from the lower's height: 0.2 m to the right. And over
// random lines whose heights are all the same, or not numbers, from random places at random heights: project is what
// x and y alone give, to the bit, level when the place lies within kLevelSame of that height, never stacked.
static void checkLevels() {
    using namespace probe;
    std::vector<V3> pts;
    const double cx[5] = {0, 0, 40, 40, 0}, cy[5] = {0, 40, 40, 0, 0};  // the corners, round and back to the first
    for (int lap = 0; lap < 2; ++lap) {
        const double in = 0.3 * lap;
        auto corner = [&](int c) {
            return V3{float(kO.x + cx[c] + (cx[c] ? -in : in)), float(kO.y + cy[c] + (cy[c] ? -in : in)),
                      kO.z + 4.f * lap};
        };
        pts.push_back(corner(0));
        for (int c = 1; c <= 4; ++c)
            for (int k = 1; k <= 4; ++k) pts.push_back(between(corner(c - 1), corner(c), k / 4.0));
    }
    const RouteLine l = lineThrough(pts, false);
    CHECK(l.pts.size() == 34 && near(l.at[16], 160.0, 1e-3));
    const double upper = l.at[17], side = 40.0 - 0.6;  // where the upper loop begins along the route; its sides
    for (int c = 0; c < 4; ++c)
        for (double t = 5.0; t <= 35.0; t += 2.5) {
            const LinePoint q = pointAlong(l, c * 40.0 + t);  // on the lower loop; `at` 0.2 m to its right
            const V3 at{float(q.pos.x + 0.2 * q.dir.y), float(q.pos.y - 0.2 * q.dir.x), kO.z};
            const LineSpot low = project(l, {at.x, at.y, kO.z + 0.5f});
            CHECK(near(low.along, c * 40.0 + t, 1e-3) && near(low.off, 0.2, 1e-3) && low.level && low.stacked);
            CHECK(!low.first && !low.last);
            const LineSpot high = project(l, {at.x, at.y, kO.z + 4.5f});
            CHECK(near(high.along, upper + c * side + t - 0.3, 1e-3) && near(high.off, 0.1, 1e-3));
            CHECK(high.level && !high.stacked);
            const LineSpot over = project(l, {at.x, at.y, kO.z + 14.f});
            CHECK(sameSpot(over, high) && !over.level && !over.stacked);
            const LineSpot none = project(l, {at.x, at.y, std::nanf("")});
            CHECK(sameSpot(none, high) && !none.level && !none.stacked);
            double along = 0;
            CHECK(near(sideOf(l, {at.x, at.y, kO.z + 0.5f}, &along, nullptr), -0.2, 1e-3) && along == low.along);
        }
    randomLevelLines([](const RouteLine& line, V3 p, float z) {
        const LineSpot s = project(line, p);
        CHECK(sameSpot(s, flatProject(line, p)) && s.level == (std::fabs(double(z) - p.z) <= kLevelSame) && !s.stacked);
    });
}

// A multi-storey car park as the game's route goes up it: 60 m north to kO; round a rectangle 60 m north, 30 m east,
// 60 m south and 30 m west, clockwise, its west side a ramp 4 m up; round again 0.5 m inside it, 4 m higher; then
// 160 m north on the roof, 1 m inside the first round. So each round lies 0.5 m to the right of the one below it. A
// point every 10 m and at every corner.
static std::vector<probe::V3> carPark() {
    std::vector<probe::V3> v;
    for (int i = -6; i <= 0; ++i) v.push_back({kO.x, kO.y + 10.f * float(i), kO.z});
    const double cx[5] = {0, 0, 30, 30, 0}, cy[5] = {0, 60, 60, 0, 0};  // the corners, round and back to the first
    for (int lap = 0; lap < 2; ++lap) {
        const double in = 0.5 * lap;
        auto corner = [&](int c, double up) {
            return probe::V3{float(kO.x + cx[c] + (cx[c] ? -in : in)), float(kO.y + cy[c] + (cy[c] ? -in : in)),
                             float(kO.z + 4.0 * lap + up)};
        };
        if (lap > 0) v.push_back(corner(0, 0));
        for (int c = 1; c <= 4; ++c) {
            const int pieces = c % 2 ? 6 : 3;
            for (int k = 1; k <= pieces; ++k)
                v.push_back(probe::between(corner(c - 1, 0), corner(c, c == 4 ? 4 : 0), double(k) / pieces));
        }
    }
    for (int i = 0; i <= 16; ++i) v.push_back({kO.x + 1.f, kO.y + 1.f + 10.f * float(i), kO.z + 8.f});
    return v;
}

// A drive up the car park (carPark), the car 0.4 m to the right of the smoothed route and 0.5 m over it, 0.5 m a step,
// with the line made as the plugin makes it (lineAhead) and the game trimming the route's head as in checkSmoothDrive.
// The car lies 0.1 m (x and y) from the round above its own, and the arrows of one round over or under those of the
// next. No arrow is given up, slides or ever changes its height; the car's place along the route never falls back and
// is where it drives; the arrows laid are as many as the way driven and the spacing say, less what the two ends cost,
// never more than the reach holds; and the route is said to pass over or under the car (stacked).
static void checkLevelsDrive(float spacing, double nose) {
    using namespace probe;
    const std::vector<V3> pts = carPark();
    const RouteLine full = lineThrough(pts);
    RouteLine steady{}, raw{}, kept{}, was{}, eased{}, ahead{};
    std::vector<V3> work;
    smoothLine(full, steady, work);
    ArrowRun run;
    SimProps props;
    std::map<int, float> height;  // each arrow's height as it was laid
    size_t first = 0;
    int placed = 0, passed = 0, stacked = 0;
    double last = -1;  // the car's place along the smoothed route at the step before
    const float reach = kArrowReachDefault;
    for (int k = 0; 10.0 + 0.5 * k + nose < lineLength(steady) - 1.0; ++k) {
        const double s = 10.0 + 0.5 * k;
        const LinePoint c = pointAlong(steady, s);
        const V3 car{float(c.pos.x + 0.4 * c.dir.y), float(c.pos.y - 0.4 * c.dir.x), c.pos.z + 0.5f};
        const double me = project(full, car).along;
        const bool ahead2 = (k / 40) % 2 == 1;
        while (first + 2 < pts.size() && (ahead2 ? full.at[first] < me + 2.0 : full.at[first + 1] <= me - 1.0)) ++first;
        readLine(pts, first, raw, reach);
        std::swap(kept, was);
        lineAhead(was, raw, car, reach, kept, eased, ahead, work);
        const ArrowTick r = step(run, ahead, car, spacing, nose, props, reach);
        CHECK(r.gaveUp == 0 && r.sliding == 0 && r.distant == 0 && props.moved.empty() && run.leaving.empty());
        CHECK(run.farSince < 0 && !r.otherLevel && props.used.size() <= size_t(mostAt(reach, spacing)));
        placed += r.placed;
        passed += r.passed;
        stacked += r.stacked;
        for (int p : props.placed) height[p] = props.laid[size_t(p)].z;
        for (const PlacedArrow& a : run.arrows) CHECK(a.pos.z == height[a.prop]);
        const double along = project(steady, car).along;
        CHECK(along >= last && near(along, s, 0.1));
        last = along;
    }
    CHECK(stacked > 100 && placed == passed + int(run.arrows.size()));
    CHECK(passed > int((lineLength(steady) - 40.0) / spacing));
}

// The route laid anew on the storey above the arrows, same plan: the arrows laid along the straight route, the car
// standing, then the route 4 m higher. The first arrow's place lies on another level, 4 m above it (otherLevel,
// levelBy), and every arrow is the far tail: nothing moves, nothing is aimed or laid, and after kRouteSettle all are
// given up at once. Then new ones are laid on the new route, at its height.
static void checkLevelsAnew(float spacing, double nose) {
    using namespace probe;
    const std::vector<V3> low = straightRoute(0.f);
    std::vector<V3> high = low;
    for (V3& p : high) p.z += 4.f;
    ArrowRun run;
    SimProps props;
    const double y = 50;
    fillStraight(run, low, y, spacing, nose, props);
    const size_t had = run.arrows.size();
    RouteLine line{};
    readBehind(high, y, line);
    const double from = (props.now + 1) * kTick;  // the first step on the route above
    int given = 0, laid = 0;
    for (int k = 0; k < 90; ++k) {
        const ArrowTick r = step(run, line, carNorth(y), spacing, nose, props);
        CHECK(props.moved.empty() && props.aims.empty() && r.sliding == 0 && !r.stacked);
        given += r.gaveUp;
        if (props.now * kTick - from < kRouteSettle) {
            CHECK(r.gaveUp == 0 && r.placed == 0 && run.arrows.size() == had && run.farSince >= 0);
            CHECK(r.otherLevel && near(r.levelBy, 4.0, 1e-4));
            continue;
        }
        CHECK(given == int(had));
        laid += r.placed;
        for (int p : props.placed) {
            const LineSpot s = project(line, props.laid[size_t(p)]);
            CHECK(s.level && s.off < 1e-3 && props.laid[size_t(p)].z == kO.z + 4.f);
        }
    }
    CHECK(had > 10 && given == int(had) && laid > 10 && run.farSince < 0);
}

// The line's ends on a hill: an arrow nearest one of the line's ends keeps the end rules (atEnd) however far the end
// lies under it, and is never far for its level. The arrows laid out to the reach along a straight route rising 10 cm a
// metre, the car standing 50 m along it; then the line read shorter, from 10 m behind the car to 40 m ahead of it, as
// part of a longer route: the arrows past its end lie up to 16 m over it, more than kLevelSame those more than 20 m
// past it. And the route falling as steeply, the line's first point 40 m ahead of the car (the game has trimmed it past
// the arrows, as in checkBeforeLine): the arrows short of that point lie over it, more than kLevelSame those more than
// 20 m short of it. Both times every arrow stays where it is for twice kRouteSettle: nothing is given up, moved, passed
// or laid, and no place on another level is reported (otherLevel).
static void checkLevelsEnds(float spacing, double nose) {
    using namespace probe;
    const double y = 50;
    for (double rise : {0.1, -0.1}) {
        const bool last = rise > 0;  // the line's last point under the arrows; else its first
        std::vector<V3> hill = straightRoute(0.f);
        for (V3& p : hill) p.z = float(kO.z + rise * (double(p.y) - kO.y));
        const V3 car{kO.x + 3.f, float(kO.y + y), float(kO.z + rise * y + 0.7)};
        ArrowRun run;
        SimProps props;
        RouteLine line{};
        readBehind(hill, y, line);
        for (int k = 0; k < 30; ++k) step(run, line, car, spacing, nose, props);
        const std::vector<PlacedArrow> had = run.arrows;
        if (last) {
            readLine(std::vector<V3>(hill.begin() + 4, hill.begin() + 10), 0, line);
            line.whole = false;
        } else {
            readLine(hill, size_t((y + 40) / 10), line);
        }
        int over = 0;  // arrows nearest that end, more than kLevelSame over it
        for (const PlacedArrow& a : had) {
            const LineSpot s = project(line, a.pos);
            over += (last ? s.last : s.first) && !s.level;
        }
        CHECK(had.size() >= size_t((kArrowReachDefault - kArrowFirst) / spacing) && over > 0);
        for (int k = 0; k < 40; ++k) {
            const ArrowTick r = step(run, line, car, spacing, nose, props);
            CHECK(r.gaveUp == 0 && r.placed == 0 && r.hidden == 0 && r.sliding == 0 && !r.otherLevel);
            CHECK(props.moved.empty() && run.farSince < 0 && run.leaving.empty());
        }
        CHECK(run.arrows.size() == had.size());
        for (size_t k = 0; k < had.size() && k < run.arrows.size(); ++k)
            CHECK(run.arrows[k].prop == had[k].prop && same(run.arrows[k].pos, had[k].pos));
    }
}

// A route whose later part crosses the road out on a bridge: north from kO for 300 m, east 100 m, south 300 m, then
// west along kO's y, straight over kO, to 100 m west of it, a point every 10 m; all of it after the way out `up` metres
// higher, the way west rising `rise` a metre from 20 m west of kO on.
static std::vector<probe::V3> bridgeRoute(float up, float rise = 0.f) {
    std::vector<probe::V3> v;
    for (int i = 0; i < 30; ++i) v.push_back({kO.x, kO.y + 10.f * float(i), kO.z});
    for (int i = 0; i < 10; ++i) v.push_back({kO.x + 10.f * float(i), kO.y + 300.f, kO.z + up});
    for (int i = 0; i < 30; ++i) v.push_back({kO.x + 100.f, kO.y + 300.f - 10.f * float(i), kO.z + up});
    for (int i = 0; i <= 20; ++i) {
        const float x = 100.f - 10.f * float(i);
        v.push_back({kO.x + x, kO.y, kO.z + up + rise * std::max(-x - 20.f, 0.f)});
    }
    return v;
}

// The hints' stretch on bridgeRoute, the car on the way out at kO: 4 m up or down, none. At the car's height, the
// stretch as on one level: every inner point on the way west within kHintsOut, the nearest one kO's; 1.5 m up, the same
// one 1.5 m higher. Rising 10 cm a metre, it ends where the way west climbs more than kLevelSame from the car, every
// inner point within that. besideAhead: a point beside the line ahead is beside it 1.5 m above or below it too, and
// not 4 m above or below.
static void checkNearLevels() {
    using namespace probe;
    const V3 car = carOut(0);
    const double from = kArrowReachDefault;
    RouteLine flat{}, s{};
    double along = -1;
    CHECK(!nearStretch(bridgeRoute(4.f), car, from, kHintsIn, s) && s.pts.empty());
    CHECK(!nearStretch(bridgeRoute(-4.f), car, from, kHintsIn, s) && s.pts.empty());
    CHECK(nearStretch(bridgeRoute(0.f), car, from, kHintsIn, flat, &along) && flat.pts.size() >= 3);
    for (size_t i = 1; i + 1 < flat.pts.size(); ++i) CHECK(flat.pts[i].y == kO.y && flat.pts[i].z == kO.z);
    if (flat.pts.size() >= 3)
        CHECK(flatDist(flat.pts.front(), car) > kHintsOut && flatDist(flat.pts.back(), car) > kHintsOut);
        CHECK(flat.pts.size() == 19);
    CHECK(near(along, 300 + 100 + 300 + 100, 1e-3));  // the way west's point at kO
    CHECK(nearStretch(bridgeRoute(1.5f), car, from, kHintsIn, s) && s.pts.size() == flat.pts.size() && s.at == flat.at);
    for (size_t i = 0; i < s.pts.size() && i < flat.pts.size(); ++i)
        CHECK(s.pts[i].x == flat.pts[i].x && s.pts[i].y == flat.pts[i].y && s.pts[i].z == flat.pts[i].z + 1.5f);
    CHECK(nearStretch(bridgeRoute(0.f, 0.1f), car, from, kHintsIn, s) && s.pts.size() >= 3 &&
          s.pts.size() < flat.pts.size());
    for (size_t i = 1; i + 1 < s.pts.size(); ++i) CHECK(std::fabs(double(s.pts[i].z) - car.z) <= kLevelSame);
    if (s.pts.size() >= 3)
        CHECK(std::fabs(double(s.pts.back().z) - car.z) > kLevelSame && s.pts.back().x > kO.x - kHintsOut);
    const RouteLine l = lineThrough({kO, V3{kO.x, kO.y + 100, kO.z}});
    for (float z : {0.f, 1.5f, -1.5f, 4.f, -4.f})
        CHECK(besideAhead(l, -10, 200, V3{kO.x + 1, kO.y + 50, kO.z + z}) == (std::fabs(z) <= kLevelSame));
}

// A rolling line north from kO, a point every 5 m, `metres` long, its height a sine 8 m from trough to crest over 120 m
// (its crests at 30 m along it and every 120 m on); folded, it then turns east and comes back south beside itself, 30 m
// to the east, its height going on along the way.
static double rollingZ(double along) { return kO.z + 4.0 * std::sin(2 * kPi * along / 120.0); }
static std::vector<probe::V3> rollingRoute(int metres, bool folded = false) {
    std::vector<probe::V3> v;
    for (int i = 0; i <= metres / 5; ++i) v.push_back({kO.x, float(kO.y + 5.0 * i), float(rollingZ(5.0 * i))});
    if (!folded) return v;
    for (int i = 1; i <= 6; ++i)
        v.push_back({float(kO.x + 5.0 * i), float(kO.y + metres), float(rollingZ(metres + 5.0 * i))});
    for (int i = 1; i <= metres / 5; ++i)
        v.push_back({kO.x + 30.f, float(kO.y + metres - 5.0 * i), float(rollingZ(metres + 30 + 5.0 * i))});
    return v;
}

// Two storeys: the route north from 100 m south of kO to 100 m north of it, east 30 m, south 150 m climbing 3 m, west
// to `apart` metres east of the way north, and north again from there 3 m higher for 250 m: a point every 10 m. So the
// upper way north lies `apart` metres east of the lower one for 150 m, and passes over the lower way east.
static std::vector<probe::V3> twoStoreys(float apart) {
    std::vector<probe::V3> v;
    // Along the route: north 0 to 200 m, east to 230, south to 380, the upper way north from 410 less `apart` on.
    for (int i = -10; i <= 10; ++i) v.push_back({kO.x, kO.y + 10.f * float(i), kO.z});
    for (int i = 1; i <= 3; ++i) v.push_back({kO.x + 10.f * float(i), kO.y + 100.f, kO.z});
    for (int i = 1; i <= 15; ++i) v.push_back({kO.x + 30.f, kO.y + 100.f - 10.f * float(i), kO.z + 0.2f * float(i)});
    for (int i = 0; i <= 25; ++i) v.push_back({kO.x + apart, kO.y - 50.f + 10.f * float(i), kO.z + 3.f});
    return v;
}

// project's kLevelNear. On the rolling line, and on it folded: from a point on the line, all along it, as by x and y
// alone, level. From 5 and 10 m over it, all along it: the place under it, as by x and y alone, not level, never a
// crest further along or the way back beside it, whose heights come within kLevelSame of the point's. From 3 m over it:
// where the line climbs within kLevelNear to within kLevelSame of the point's height (on the slopes: about half the
// points), the place is there, level, stacked (the line under it lies nearer), no further than kLevelNear along from
// the one under it; elsewhere it is the one under it, not level. Two storeys (twoStoreys, 0 to 8 m apart), from 0.5 m
// over either way north, anywhere from half the gap beside the near way to half the gap beyond the far one: the place
// on its own storey, level, stacked where the other lies nearer; with the own storey 12 m off and the other 4 m (8 m
// apart), its own all the same. Over the upper way north just past the lower way east, from that way's height: its own
// way 9.5 m off, and exactly kLevelNear off (every coordinate exact in float), the lower way east, level, stacked; a
// millimetre more and 10.5 m off, the upper way, the nearest of all, not level. A tie: on a line north 100 m, east 20 m
// and back south, from midway between the ways north and south, 10 m from each, from the line's height (both on p's
// level) and from 5 m over it (neither): the earlier, on the way north. And over the random lines of checkLevels, with
// every height the same or not a number: what x and y alone give, to the bit.
static void checkLevelNear() {
    using namespace probe;
    for (bool folded : {false, true}) {
        const RouteLine l = lineThrough(rollingRoute(600, folded), false);
        for (double over : {0.0, 3.0, 5.0, 10.0}) {
            int level = 0, all = 0;
            for (double s = 0; s <= lineLength(l); s += 0.5) {
                const LinePoint q = pointAlong(l, s);
                const V3 p{q.pos.x, q.pos.y, float(q.pos.z + over)};
                const LineSpot a = project(l, p), flat = flatProject(l, p);
                ++all;
                level += a.level;
                if (over == 0.0 || !a.level) {
                    CHECK(sameSpot(a, flat) && a.level == (over == 0.0) && !a.stacked);
                    continue;
                }
                CHECK(over == 3.0 && std::fabs(a.along - flat.along) <= kLevelNear + 1e-6);
                CHECK(a.off <= kLevelNear + 1e-6);
                CHECK(std::fabs(double(pointAlong(l, a.along).pos.z) - p.z) <= kLevelSame + 1e-3 && a.stacked);
            }
            if (over == 3.0) CHECK(level > all / 4 && level < 3 * all / 4);
        }
    }
    for (float apart : {0.f, 2.f, 4.f, 6.f, 8.f}) {
        const RouteLine l = lineThrough(twoStoreys(apart));
        const double upper = 410.0 - apart;  // where the upper way north begins along the route
        CHECK(l.pts.size() == 65 && near(l.at[38], 380.0, 1e-3) && near(l.at[39], upper, 1e-3));
        for (int up = 0; up < 2; ++up)
            for (double y = -40; y <= 80; y += 20)
                for (double f : {-0.5, 0.0, 0.25, 0.75, 1.0, 1.5}) {
                    const V3 p{float(kO.x + f * apart), float(kO.y + y), float(kO.z + 0.5 + 3.0 * up)};
                    const double own = up ? std::fabs(f - 1) * apart : std::fabs(f) * apart;
                    const double other = up ? std::fabs(f) * apart : std::fabs(f - 1) * apart;
                    const LineSpot s = project(l, p);
                    CHECK(near(s.along, up ? upper + 50 + y : 100 + y, 1e-3) && near(s.off, own, 1e-3) && s.level);
                    CHECK(s.stacked == (other < own - 1e-3) && !s.first && !s.last);
                }
        for (double past : {9.5, double(kLevelNear), kLevelNear + 1e-3, 10.5}) {
            const LineSpot s = project(l, {kO.x + apart, float(kO.y + 100 + past), kO.z + 0.5f});
            if (past <= kLevelNear)
                CHECK(near(s.along, 200 + apart, 1e-3) && near(s.off, past, 1e-3) && s.level && s.stacked);
            else
                CHECK(near(s.along, upper + 150 + past, 1e-3) && s.off < 1e-3 && !s.level && !s.stacked);
            if (past == kLevelNear) CHECK(s.off == kLevelNear);  // on the bound itself, not a rounding short of it
        }
    }
    {
        std::vector<V3> v;
        for (int i = 0; i <= 10; ++i) v.push_back({kO.x, kO.y + 10.f * float(i), kO.z});
        for (int i = 10; i >= 0; --i) v.push_back({kO.x + 20.f, kO.y + 10.f * float(i), kO.z});
        const RouteLine u = lineThrough(v, false);
        for (float over : {0.f, 5.f})
            for (double y = 5; y <= 85; y += 10) {
                const LineSpot s = project(u, {kO.x + 10.f, float(kO.y + y), kO.z + over});
                CHECK(near(s.along, y, 1e-9) && s.off == 10.0 && s.level == (over == 0.f) && !s.stacked);
            }
    }
    randomLevelLines([](const RouteLine& line, V3 p, float z) {
        const LineSpot s = project(line, p);
        CHECK(sameSpot(s, flatProject(line, p)) && s.level == (std::fabs(double(z) - p.z) <= kLevelSame) && !s.stacked);
    });
}

// ---- the car in the air ---------------------------------------------------------------------------------------------
// airStep at 30, 60 and 144 frames a second: on the ground, false, and the watch cleared; in the air, true from the
// first tick in the air until kAirMost after it, false from then on; down for one tick, cleared, and in the air again,
// counted anew, after a flight of 2 s and after one longer than kAirMost.
static void checkAirStep() {
    using namespace probe;
    for (double fps : {30.0, 60.0, 144.0}) {
        const double dt = 1.0 / fps;
        Air a;
        int k = 0;
        auto now = [&] { return 50.0 + dt * k; };
        for (int i = 0; i < 10; ++i, ++k) CHECK(!airStep(a, false, now()) && a.since < 0);
        for (double flight : {2.0, kAirMost + 1.0}) {
            const double from = now();
            int yes = 0;
            for (; now() - from < flight; ++k) {
                const double t = now();
                const bool in = airStep(a, true, t);
                CHECK(a.since == from);
                if (t - from < kAirMost - 1e-9) CHECK(in);
                if (t - from > kAirMost + 1e-9) CHECK(!in);
                yes += in;
            }
            CHECK(std::abs(yes - int(std::min(flight, kAirMost) / dt)) <= 1);
            CHECK(!airStep(a, false, now()) && a.since < 0);
            ++k;
        }
    }
}

// A drive along the rolling line with jumps, as the plugin makes its line (lineAhead) from the route the game keeps
// (from the last point 5 m or more behind the car), the car 0.4 m to the right of the route and 0.7 m over it on the
// ground, at 20, 35 and 50 m/s, at 30, 60 and 144 frames a second and spacings 3, 5 and 10. It leaves the ground at the
// first crest 150 m or more on from its last take-off (at 150 m and at 390 m: the crests lie 120 m apart) for `flight`
// seconds, at the take-off's height: the line falls away under it by up to 8 m, and comes back up to 0.7 m under it at
// the next crest. stepArrows is told that the car is not in the air: its place alone must hold. No arrow is ever given
// up, taken off the far end or left far behind; in every tick the arrows passed are the first of the list, and after it
// none is left whose plane the car's origin has come within the nose of; and the arrows on the route are fewer than
// before by no more than those passed. In the end every arrow laid was passed or is still out.
// With `hover` (and no flight) the car does not jump: from 330 m to 350 m along (from a trough 20 m up the slope after
// it) it is `hover` metres higher than on the ground, as when it comes down onto a rising slope. The line ahead climbs
// to within kLevelSame of it there, its place is taken there (stacked), up to kLevelNear on, and when the car is down
// the far end may lose the arrows laid beyond the reach from there: no more than kLevelNear / spacing + 1 in all, each
// one of the last of the list, fading out. Else as above: none given up or left behind, none taken off the near end but
// those passed, and every arrow laid passed, taken off the far end or still out.
static void checkJump(double speed, double fps, float spacing, double flight, double hover = 0) {
    using namespace probe;
    const double dt = 1.0 / fps, metres = 600;
    const std::vector<V3> pts = rollingRoute(int(metres));
    const RouteLine full = lineThrough(pts);
    RouteLine raw{}, was{}, kept{}, eased{}, ahead{};
    std::vector<V3> work;
    ArrowRun run;
    SimProps props;
    const float reach = kArrowReachDefault;
    const double takeOff[] = {150, 390};
    double s = 10, up = -1, at = 0;  // the car along the route; when it left the ground, and at what height
    int placed = 0, passed = 0, trimmed = 0, stacked = 0, jumps = 0;
    for (int k = 0; s < metres - 40; ++k, s += speed * dt) {
        const double t = k * dt;
        if (up >= 0 && t - up >= flight - 1e-9) up = -1;
        if (up < 0 && flight > 0 && jumps < 2 && s >= takeOff[jumps]) {
            up = t;
            at = pointAlong(full, s).pos.z + 0.7;
            ++jumps;
        }
        const LinePoint c = pointAlong(full, s);
        const double over = hover > 0 && s >= 330 && s < 350 ? hover : 0.0;
        const V3 car{float(c.pos.x + 0.4 * c.dir.y), float(c.pos.y - 0.4 * c.dir.x),
                     float(up >= 0 ? at : c.pos.z + 0.7 + over)};
        readLine(pts, size_t(std::max(std::floor((s - 5.0) / 5.0), 0.0)), raw, reach);
        std::swap(kept, was);
        lineAhead(was, raw, car, reach, kept, eased, ahead, work);
        const std::vector<PlacedArrow> before = run.arrows;
        props.nextStep();
        const ArrowTick r = stepArrows(run, ahead, kSlideDomino, 0.0, car, spacing, reach, kNose, false, t, props);
        checkSlideState(run);
        checkGivenUp(r);
        CHECK(r.gaveUp == 0 && r.distant == 0 && (hover > 0 || (r.trimmed == 0 && run.leaving.empty())));
        CHECK(run.arrows.size() + size_t(r.passed + r.trimmed) >= before.size());
        for (int j = 0; j < r.passed && size_t(j) < before.size(); ++j)
            CHECK(props.wasHidden(before[size_t(j)].prop) && aheadOf(before[size_t(j)], car) - kNose <= 0);
        if (!run.arrows.empty()) CHECK(aheadOf(run.arrows.front(), car) - kNose > 0);
        // Taken off the far end: the last ones, fading out. Every other one not passed stays, in its order.
        const size_t keep = before.size() - std::min(before.size(), size_t(r.passed + r.trimmed));
        for (size_t j = size_t(r.passed) + keep; j < before.size(); ++j) CHECK(byProp(run.leaving, before[j].prop));
        bool inOrder = true;
        for (size_t j = size_t(r.passed), i = 0; inOrder && j < size_t(r.passed) + keep; ++j) {
            while (i < run.arrows.size() && run.arrows[i].prop != before[j].prop) ++i;
            inOrder = i < run.arrows.size();
        }
        CHECK(inOrder);
        placed += r.placed;
        passed += r.passed;
        trimmed += r.trimmed;
        stacked += r.stacked;
    }
    CHECK(placed == passed + trimmed + int(run.arrows.size()) && passed > int((metres - 300) / spacing));
    CHECK(hover > 0 ? stacked > 0 && trimmed <= int(kLevelNear / spacing) + 1 : jumps == 2);
}

// One tick of airDrive: its time, whether stepArrows was told that the car is in the air, whether the route was
// elsewhere (or gone), and the tick.
struct AirTick {
    double t;
    bool airborne, elsewhere;
    probe::ArrowTick r;
};

// checkAirRoute's drive: a straight route north (straightRoute, 1000 m), the car 3 m to its right from 50 m north of
// kO, driving north at 30 m/s, at `fps` and `spacing`, until `until` seconds. The game's route is another one, 400 m to
// the east (none, with `gone`), from `from` until `to` seconds, and the old one before and after; the car is in the air
// from `up` for `flight` seconds (up < 0: never), stepArrows being told what airStep says. After every tick:
// checkGivenUp; nothing moves; until arrows are given up, none is laid while the route is elsewhere, and every arrow
// laid lies on the old route; and no arrow is left whose plane the car's origin has come within the nose of, in the air
// too.
static std::vector<AirTick> airDrive(double fps, float spacing, bool gone, double from, double to, double up,
                                     double flight, double until, probe::ArrowRun& run) {
    using namespace probe;
    const double dt = 1.0 / fps;
    const std::vector<V3> pts = straightRoute(0.f, 1000), other = straightRoute(400.f, 1000);
    SimProps props;
    Air air;
    RouteLine line{};
    std::vector<AirTick> log;
    bool given = false;
    for (int k = 0; k * dt <= until + 1e-9; ++k) {
        const double t = k * dt, y = 50 + 30 * t;
        const V3 car = carNorth(y);
        const bool elsewhere = t >= from - 1e-9 && t < to - 1e-9;
        if (!elsewhere) readBehind(pts, y, line);
        else if (gone) lineClear(line);
        else readBehind(other, y, line);
        const bool airborne = airStep(air, up >= 0 && t >= up - 1e-9 && t < up + flight - 1e-9, t);
        props.nextStep();
        const float reach = kArrowReachDefault;
        const ArrowTick r = stepArrows(run, line, kSlideDomino, 0.0, car, spacing, reach, kNose, airborne, t, props);
        checkSlideState(run);
        checkGivenUp(r);
        given = given || r.gaveUp > 0;
        CHECK(props.moved.empty());
        if (!given) {
            CHECK(!elsewhere || r.placed == 0);
            for (int p : props.placed) CHECK(std::fabs(double(props.laid[size_t(p)].x) - kO.x) < 1e-3);
        }
        if (!run.arrows.empty()) CHECK(aheadOf(run.arrows.front(), car) - kNose > 0);
        log.push_back({t, airborne, elsewhere, r});
    }
    return log;
}

// The time of the first tick of a drive that gave up arrows (-1: none did), and whether rodeOut was 0 in every tick.
static double firstGiven(const std::vector<AirTick>& log) {
    for (const AirTick& x : log)
        if (x.r.gaveUp > 0) return x.t;
    return -1;
}
static bool noneRodeOut(const std::vector<AirTick>& log) {
    return std::all_of(log.begin(), log.end(), [](const AirTick& x) { return x.r.rodeOut == 0; });
}

// The game's route elsewhere for a moment while the car is in the air, as at a jump in a race (airDrive), at `fps` and
// `spacing`, the route another one 400 m away or none. The arrows laid out over 2 s on the ground; the car in the air
// from then for 1.0 s, and from 0.05 s into the flight the route elsewhere for 0.9 s, then the old one again: no arrow
// is given up, none laid while the route is elsewhere, rodeOut says how long it was (within a tick) in the tick it is
// back and is 0 in every other tick, and a second later the arrows are those of the same drive with the route never
// gone, at the same places (within a millimetre). The same on the ground: given up kRouteSettle after the route left
// (within a tick), as before, rodeOut 0. Elsewhere for 0.2 s, less than kRouteSettle, in the air and on the ground:
// nothing given up, rodeOut 0. Elsewhere from 0.05 s into the flight until 1.5 s after it: given up kRouteSettle after
// the landing, not sooner than that after the last tick in the air and not later than that after the first on the
// ground. A flight of 5 s with the route elsewhere from its first tick on: given up kAirMost and kRouteSettle after the
// take-off, within a tick. rodeOut is 0 in all of these.
static void checkAirRoute(double fps, float spacing) {
    using namespace probe;
    const double dt = 1.0 / fps, up = 2.0, from = 2.05;
    auto firstAt = [&](double when) { return std::ceil(when / dt - 1e-9) * dt; };  // the first tick at `when` or after
    for (bool gone : {false, true}) {
        {
            ArrowRun run, same;
            const std::vector<AirTick> log = airDrive(fps, spacing, gone, from, from + 0.9, up, 1.0, 4.5, run);
            airDrive(fps, spacing, gone, -1, -1, up, 1.0, 4.5, same);
            int back = 0;
            for (size_t i = 0; i < log.size(); ++i) {
                const AirTick& x = log[i];
                CHECK(x.r.gaveUp == 0 && (!x.elsewhere || x.airborne));
                if (i > 0 && log[i - 1].elsewhere && !x.elsewhere) {
                    ++back;
                    CHECK(near(x.r.rodeOut, 0.9, dt + 1e-9) && near(x.r.rodeOut, x.t - firstAt(from), 1e-9));
                } else {
                    CHECK(x.r.rodeOut == 0);
                }
            }
            CHECK(back == 1 && run.leaving.empty() && run.arrows.size() == same.arrows.size() && !run.arrows.empty());
            for (size_t j = 0; j < run.arrows.size() && j < same.arrows.size(); ++j)
                CHECK(dist(run.arrows[j].pos, same.arrows[j].pos) < 1e-3);
        }
        {
            ArrowRun run;
            const std::vector<AirTick> log = airDrive(fps, spacing, gone, from, from + 0.9, -1, 0, 4.5, run);
            const double at = firstGiven(log) - firstAt(from);
            CHECK(at >= kRouteSettle - 1e-9 && at < kRouteSettle + dt - 1e-9 && noneRodeOut(log));
            CHECK(!run.arrows.empty() && std::fabs(double(run.arrows.back().pos.x) - kO.x) < 1e-3);  // on the old route
        }
        for (double air : {-1.0, up}) {
            ArrowRun run;
            const std::vector<AirTick> log = airDrive(fps, spacing, gone, from, from + 0.2, air, 1.0, 4.0, run);
            CHECK(firstGiven(log) < 0 && noneRodeOut(log));
        }
        {
            ArrowRun run;
            const std::vector<AirTick> log = airDrive(fps, spacing, gone, from, up + 2.5, up, 1.0, 5.0, run);
            double lastAir = -1;
            for (const AirTick& x : log)
                if (x.airborne) lastAir = x.t;
            const double at = firstGiven(log);
            CHECK(lastAir > up + 1.0 - 2 * dt && at >= lastAir + kRouteSettle - 1e-9);
            CHECK(at <= lastAir + dt + kRouteSettle + 1e-9 && noneRodeOut(log));
        }
        {
            ArrowRun run;
            const std::vector<AirTick> log = airDrive(fps, spacing, gone, up, up + 6.0, up, 5.0, 8.0, run);
            const double at = firstGiven(log) - firstAt(up);
            CHECK(std::fabs(at - (kAirMost + kRouteSettle)) <= dt + 1e-9 && noneRodeOut(log));
        }
    }
}

// ---- lane steps -----------------------------------------------------------------------------------------------------
// The frames the lane-step checks lay their roads in: three ways round, each from another place.
struct Frame {
    probe::V3 o;  // the frame's origin
    double deg;   // the way ahead, turned this many degrees from north (counter-clockwise)
    double ax() const { return -std::sin(deg * kPi / 180.0); }
    double ay() const { return std::cos(deg * kPi / 180.0); }
    // The point `along` metres ahead of o and `left` metres to its left, rising `rise` a metre along.
    probe::V3 at(double along, double left, double rise = 0) const {
        return {float(o.x + along * ax() - left * ay()), float(o.y + along * ay() + left * ax()),
                float(o.z + rise * along)};
    }
    double along(const probe::V3& p) const { return (double(p.x) - o.x) * ax() + (double(p.y) - o.y) * ay(); }
    double left(const probe::V3& p) const { return (double(p.y) - o.y) * ax() - (double(p.x) - o.x) * ay(); }
};
const Frame kFrames[] = {{kO, 0.0}, {{1250.5f, 3871.25f, -2.f}, 117.0}, {{-830.f, 512.f, 60.f}, -63.4}};

// A straight road in a frame: a point every 10 m from `back` metres before the step to its start, at along 0; the
// step's end `run` metres along, `side` metres to the left; then a point every 10 m for `on` metres. Rising `rise` a
// metre along.
static std::vector<probe::V3> stepRoad(const Frame& f, double side, double run, double rise = 0, double back = 100,
                                       double on = 100) {
    std::vector<probe::V3> v;
    for (double a = -back; a <= 0; a += 10) v.push_back(f.at(a, 0, rise));
    for (double a = run; a <= run + on; a += 10) v.push_back(f.at(a, side, rise));
    return v;
}

// A shape as measured, "along/left" pairs in metres, laid in a frame.
static std::vector<probe::V3> measured(const Frame& f, const char* shape) {
    std::vector<probe::V3> v;
    for (const char* s = shape; *s;) {
        char* end = nullptr;
        const double along = std::strtod(s, &end), left = std::strtod(end + 1, &end);
        v.push_back(f.at(along, left));
        s = end;
        while (*s == ' ') ++s;
    }
    return v;
}

static bool sameLine(const probe::RouteLine& a, const probe::RouteLine& b) {
    return a.pts.size() == b.pts.size() && a.at == b.at && a.whole == b.whole &&
           std::equal(a.pts.begin(), a.pts.end(), b.pts.begin(), same);
}

// Where checkStretch has come to in the line as eased (out) and in the line it was made from (in).
struct Walk {
    size_t in, out;
};

// Out against in from w on, in's lane step between its points i and j eased over [mid - h, mid + h] (mid the step's
// middle along in): in's points before that stretch are out's, to the bit; then out holds the stretch's points, one
// every kStepEvery from mid - h and the last at mid + h (none where it would repeat the point before it), each where
// easeSteps' rule puts it, worked out here from in's points, within a millimetre, at its base point's height. On a
// straight road in frame f (`straight`) each lies as far along the road as in's own point there, and as far across as
// the smoothstep says, from the lane before the step to the lane after it, within 2 mm; so two neighbours lie no
// further apart across than the smoothstep's steepest allows for the kStepEvery between them, and a centimetre.
// Returns where the walk has come to: just past the stretch in both lines.
static Walk checkStretch(const probe::RouteLine& in, const probe::RouteLine& out, const Frame& f, size_t i, size_t j,
                         double h, Walk w, bool straight = true) {
    using namespace probe;
    const V3 pi = in.pts[i], pj = in.pts[j];
    const V3 back = pointAlong(in, in.at[i] - kStepBase).pos, on = pointAlong(in, in.at[j] + kStepBase).pos;
    const double al = flatDist(back, pi), cl = flatDist(pj, on);
    const double ax = (double(pi.x) - back.x) / al, ay = (double(pi.y) - back.y) / al;
    const double cx = (double(on.x) - pj.x) / cl, cy = (double(on.y) - pj.y) / cl;
    const double ml = std::hypot(ax + cx, ay + cy), mx = (ax + cx) / ml, my = (ay + cy) / ml;
    const double side = mx * (double(pj.y) - pi.y) - my * (double(pj.x) - pi.x);
    const double mid = (in.at[i] + in.at[j]) / 2.0, lo = mid - h, hi = mid + h;
    const double fromLeft = f.left(pi), frameSide = f.left(pj) - fromLeft;
    for (; w.in < in.pts.size() && in.at[w.in] < lo; ++w.in, ++w.out)
        CHECK(w.out < out.pts.size() && same(out.pts[w.out], in.pts[w.in]));
    double was = 0;
    for (int k = 0;; ++k) {
        const double d = std::min(lo + k * double(kStepEvery), hi), u = (d - lo) / (hi - lo);
        const V3 base = pointAlong(in, d).pos;
        const double across = mx * (double(base.y) - pi.y) - my * (double(base.x) - pi.x);
        const double made = d <= in.at[i] ? 0.0 : d >= in.at[j] ? 1.0 : std::min(std::max(across / side, 0.0), 1.0);
        const double shift = side * (u * u * (3.0 - 2.0 * u) - made);
        const V3 want{float(base.x - my * shift), float(base.y + mx * shift), base.z};
        if (w.out > 0 && w.out <= out.pts.size() && flatDist(out.pts[w.out - 1], want) <= kLineRepeat) {
            if (d >= hi) break;
            continue;
        }
        CHECK(w.out < out.pts.size());
        if (w.out >= out.pts.size()) return w;
        const V3 q = out.pts[w.out++];
        CHECK(flatDist(q, want) <= 1e-3 && q.z == base.z);
        if (straight) {
            const double left = f.left(q) - fromLeft;
            CHECK(near(f.along(q), f.along(base), 2e-3) && near(left, frameSide * smoothStep(u), 2e-3));
            const double steepest = kSmoothstepSteepest * std::fabs(frameSide) / (2 * h);
            if (k > 0) CHECK(std::fabs(left - was) <= steepest * kStepEvery + 0.01);
            was = left;
        }
        if (d >= hi) break;
    }
    while (w.in < in.pts.size() && in.at[w.in] <= hi + kLineRepeat) ++w.in;
    return w;
}

// The rest of out is the rest of in, to the bit.
static void checkTail(const probe::RouteLine& in, const probe::RouteLine& out, Walk w) {
    CHECK(out.pts.size() - w.out == in.pts.size() - w.in && out.whole == in.whole);
    for (; w.in < in.pts.size() && w.out < out.pts.size(); ++w.in, ++w.out) CHECK(same(out.pts[w.out], in.pts[w.in]));
}

// easeSteps on a straight road with a lane step 3.7 m to the right (and one to the left) between two points 6 m apart,
// the road rising 5 cm a metre, in each frame: in's points outside the eased stretch, mid - 20 to mid + 20 m along it
// (mid the step's middle), are out's, to the bit; across it the way across rises monotonely from 0 to 3.7 as the
// smoothstep, half of it at the middle (within 5 cm), two neighbours no further apart than its steepest allows (1.5 *
// 3.7 / 40 a metre, and a centimetre); every point at the road's own height (checkStretch). Eased: one found, one
// eased, 3.7 m to the right, 6 m of road, its middle ahead of the car's place as it lies, over 40 m; with the car past
// the middle, nothing ahead. Fewer than two points: out empty.
static void checkStepEased() {
    using namespace probe;
    for (const Frame& f : kFrames)
        for (double side : {-3.7, 3.7}) {
            const RouteLine in = lineThrough(stepRoad(f, side, 6.0, 0.05), false);
            RouteLine out{};
            const double mid = (in.at[10] + in.at[11]) / 2.0, me = mid - 53.0;
            const Eased e = easeSteps(in, me, out);
            CHECK(e.found == 1 && e.eased == 1 && near(e.side, side, 1e-3) && near(e.run, 6.0, 1e-3));
            CHECK(near(e.ahead, 53.0, 1e-9) && e.over == 40.0 && out.pts.size() == in.pts.size() - 4 + 21);
            checkTail(in, out, checkStretch(in, out, f, 10, 11, 20.0, Walk{0, 0}));
            bool half = false;
            for (const V3& q : out.pts) {
                CHECK(near(q.z, f.o.z + 0.05 * f.along(q), 2e-3));
                if (near(f.along(q), 3.0, 1e-2)) half = near(f.left(q), side / 2.0, 0.05);
            }
            CHECK(half);
            const Eased past = easeSteps(in, mid + 1.0, out);
            CHECK(past.found == 1 && past.eased == 1);
            CHECK(past.side == 0 && past.run == 0 && past.ahead == 0 && past.over == 0);
        }
    RouteLine out{};
    const Eased none = easeSteps(lineThrough({kO}), 0.0, out);
    CHECK(none.found == 0 && none.eased == 0 && out.pts.empty() && out.whole);
    CHECK(easeSteps(lineThrough({}, false), 0.0, out).found == 0 && out.pts.empty() && !out.whole);
}

// The three shapes measured in the game, each laid in three frames: the first gives one lane step, between its points
// 0.0/0.0 and 16.2/-4.6, 4.2 m to the right, eased over 40 m (the bend's end before it is none); the zig-zag at a
// junction and the road's own move of 2.4 m over 20 m give none, out being in to the bit. And none on made roads: a
// step of 2 m, one of 6 m, one of 3.7 m over 30 m of road, one between stretches 8 degrees apart, one with a 30 degree
// corner 10 m before it, one with that corner 10 m after it, one with the road weaving before it, one after it. And a
// step that starts with a slight piece, 0.7 m to the right over 6 m of road, then makes the rest, 3.3 m more over 3 m:
// the pair over the main move qualifies first, and is widened back to the point before the slight piece, one step 4 m
// to the right over 9 m of road, eased over 40 m about its own middle.
static void checkStepShapes() {
    using namespace probe;
    const char* const one = "-50.7/8.2 -45.0/8.0 -36.5/6.2 -28.0/3.8 -23.4/1.8 -18.8/0.0 -15.6/-0.2 -12.5/-0.4 "
                            "-8.2/-0.6 -4.1/0.1 0.0/0.0 2.6/-1.6 8.5/-4.1 16.2/-4.6 36.7/-5.9 55.3/-7.0 66.8/-7.6 "
                            "71.5/-7.9 80.7/-5.1 82.7/3.2";
    const char* const zigzag = "-33/-21.6 -27/-16.5 -19/-9.7 -12/-3.3 -7/0.4 -3/2.1 0/0.0 1/-1.2 4/-4.8 8/-6.2 13/-3.6 "
                               "18/-1.0 23/1.9 28/4.4 33/6.9";
    const char* const own = "-58.0/-0.5 -49.2/0.0 -40.5/0.2 -31.8/0.5 -25.6/0.6 -19.2/0.6 -13.7/0.5 -8.2/0.3 0.0/0.0 "
                            "9.9/1.1 19.8/2.4 31.9/2.4 44.0/2.5 66.2/8.8 72.6/30.6 72.3/35.7 71.9/44.5";
    RouteLine out{};
    auto none = [&](const std::vector<V3>& pts) {
        const RouteLine in = lineThrough(pts);
        const Eased e = easeSteps(in, 0.0, out);
        CHECK(e.found == 0 && e.eased == 0 && e.side == 0 && e.over == 0 && sameLine(out, in));
    };
    for (const Frame& f : kFrames) {
        const RouteLine in = lineThrough(measured(f, one));
        CHECK(in.pts.size() == 20);
        const Eased e = easeSteps(in, 0.0, out);
        CHECK(e.found == 1 && e.eased == 1 && e.over == 40.0);
        CHECK(near(e.side, -4.177, 0.01) && near(e.run, 16.314, 0.01));
        CHECK(near(e.ahead, (in.at[10] + in.at[13]) / 2.0, 1e-9) && out.whole);
        checkTail(in, out, checkStretch(in, out, f, 10, 13, 20.0, Walk{0, 0}, false));
        std::vector<V3> slight;
        for (double a = -100; a <= 0; a += 10) slight.push_back(f.at(a, 0));
        slight.push_back(f.at(6.0, -0.7));
        for (double a = 9; a <= 109; a += 10) slight.push_back(f.at(a, -4.0));
        const RouteLine back = lineThrough(slight);
        const Eased b = easeSteps(back, 0.0, out);
        CHECK(b.found == 1 && b.eased == 1 && b.over == 40.0 && near(b.side, -4.0, 1e-3) && near(b.run, 9.0, 1e-3));
        CHECK(near(b.ahead, (back.at[10] + back.at[12]) / 2.0, 1e-9));
        checkTail(back, out, checkStretch(back, out, f, 10, 12, 20.0, Walk{0, 0}));
        none(measured(f, zigzag));
        none(measured(f, own));
        none(stepRoad(f, 2.0, 6.0));
        none(stepRoad(f, -6.0, 6.0));
        none(stepRoad(f, 3.7, 30.0));
        std::vector<V3> turned = stepRoad(f, 0, 0, 0, 100, 0);  // the road before; after it, one 8 degrees to the left
        const Frame g{f.at(6.0, -3.7), f.deg + 8.0};
        for (double a = 0; a <= 100; a += 10) turned.push_back(g.at(a, 0));
        none(turned);
        // The step 3.7 m to the right over 6 m, the road turning 30 degrees at a corner 10 m before its start: the road
        // before the corner comes from 30 degrees to the left.
        const Frame before{f.at(-10.0, 0), f.deg + 30.0};
        std::vector<V3> v;
        for (double d = 90; d >= 10; d -= 10) v.push_back(before.at(-d, 0));
        v.push_back(f.at(-10.0, 0));
        for (double a = 0; a <= 106; a += a == 0 ? 6 : 10) v.push_back(f.at(a, a == 0 ? 0 : -3.7));
        none(v);
        // ...and at a corner 10 m after its end, the road after it turning 30 degrees to the left.
        const Frame after{f.at(16.0, -3.7), f.deg + 30.0};
        v.clear();
        for (double a = -100; a <= 0; a += 10) v.push_back(f.at(a, 0));
        v.push_back(f.at(6.0, -3.7));
        v.push_back(f.at(16.0, -3.7));
        for (double d = 10; d <= 90; d += 10) v.push_back(after.at(d, 0));
        none(v);
        // ...and with the road weaving 16 degrees each way over the 16 m before the step, or after it: it runs the
        // same way over those 16 m as after the step, but not straight.
        const double weave = 8.0 * std::tan(16.0 * kPi / 180.0);
        for (bool before : {true, false}) {
            v.clear();
            for (double a = -100; a <= -20; a += 10) v.push_back(f.at(a, 0));
            if (before) {
                v.push_back(f.at(-16.0, 0));
                v.push_back(f.at(-8.0, weave));
            } else {
                v.push_back(f.at(-10.0, 0));
            }
            v.push_back(f.at(0, 0));
            v.push_back(f.at(6.0, -3.7));
            if (before) {
                v.push_back(f.at(16.0, -3.7));
            } else {
                v.push_back(f.at(14.0, -3.7 + weave));
                v.push_back(f.at(22.0, -3.7));
            }
            for (double a = 32; a <= 106; a += 10) v.push_back(f.at(a, -3.7));
            none(v);
        }
    }
}

// Whether a line runs on unbroken: no piece of it longer than `longest`, none turning back against the one before.
static bool unbroken(const probe::RouteLine& l, double longest) {
    for (size_t k = 1; k < l.pts.size(); ++k) {
        const probe::V3 a = l.pts[k - 1], b = l.pts[k];
        if (!(probe::flatDist(a, b) <= longest)) return false;
        if (k >= 2) {
            const probe::V3 o = l.pts[k - 2];
            const double along = (double(a.x) - o.x) * (double(b.x) - a.x) + (double(a.y) - o.y) * (double(b.y) - a.y);
            if (!(along > 0)) return false;
        }
    }
    return true;
}

// A 30 degree corner after a one-piece lane step 4 m to the right over 3 m of road (5 m of route), the corner 16.5 m
// after the step's end: 19 m from the step's middle, so the stretch is 38 m long, centred on the middle; the line
// unbroken, in's own beyond the stretch.
static void checkStepCorner() {
    using namespace probe;
    for (const Frame& f : kFrames) {
        std::vector<V3> v;
        for (double a = -100; a <= 0; a += 10) v.push_back(f.at(a, 0));
        v.push_back(f.at(3.0, -4.0));
        v.push_back(f.at(19.5, -4.0));  // the corner
        const Frame g{f.at(19.5, -4.0), f.deg + 30.0};
        for (double d = 10; d <= 100; d += 10) v.push_back(g.at(d, 0));
        const RouteLine in = lineThrough(v);
        RouteLine out{};
        const Eased e = easeSteps(in, 0.0, out);
        CHECK(e.found == 1 && e.eased == 1 && near(e.over, 38.0, 1e-3));
        CHECK(near(e.side, -4.0, 1e-3) && near(e.run, 3.0, 1e-3));
        CHECK(near(e.ahead, (in.at[10] + in.at[11]) / 2.0, 1e-9));
        checkTail(in, out, checkStretch(in, out, f, 10, 11, 19.0, Walk{0, 0}));
        CHECK(unbroken(out, 10.0 + 1e-3));
    }
}

// Two lane steps opposite ways, each between two points 6 m apart and 3.7 m across, their middles `apart` metres apart
// along the route: 44 m, each eased over 40 m; 36 m, each over 36 m, the one stretch ending where the other begins. The
// line unbroken both times, and in's own outside the stretches. Nearer still, neither is eased.
static void checkStepPair() {
    using namespace probe;
    const double piece = std::hypot(6.0, 3.7);  // the step's own route
    for (double apart : {44.0, 36.0})
        for (const Frame& f : kFrames) {
            std::vector<V3> v;
            for (double a = -100; a <= 0; a += 10) v.push_back(f.at(a, 0));
            const double second = 6.0 + apart - piece;  // where the second step begins, along
            for (double a = 6; a < second - 0.5; a += 10) v.push_back(f.at(a, -3.7));
            const size_t i2 = v.size();
            v.push_back(f.at(second, -3.7));
            for (double a = second + 6.0; a <= second + 106.0; a += 10) v.push_back(f.at(a, 0));
            const RouteLine in = lineThrough(v);
            RouteLine out{};
            const Eased e = easeSteps(in, 0.0, out);
            const double h = std::min(20.0, apart / 2.0);
            CHECK(near((in.at[i2] + in.at[i2 + 1]) / 2.0 - (in.at[10] + in.at[11]) / 2.0, apart, 1e-3));
            CHECK(e.found == 2 && e.eased == 2 && near(e.over, 2.0 * h, 1e-3) && near(e.side, -3.7, 1e-3));
            const Walk w = checkStretch(in, out, f, 10, 11, h, Walk{0, 0});
            checkTail(in, out, checkStretch(in, out, f, i2, i2 + 1, h, w));
            CHECK(unbroken(out, 10.0 + 1e-3));
        }
    // Two such steps as near as the straight road each needs lets them lie, the second's start 16.5 m after the first's
    // end: 3.7 m across over 1 m of road each, half the way between their middles (10.2 m) gives a stretch under
    // kStepEaseLeast; 3.7 m across over 17.6 m of road each (18 m of route), half the way (17.2 m) is less than a
    // step's own road. Both found, neither eased: out is in, to the bit.
    for (double run : {1.0, 17.6})
        for (const Frame& f : kFrames) {
            std::vector<V3> v;
            for (double a = -100; a <= 0; a += 10) v.push_back(f.at(a, 0));
            v.push_back(f.at(run, -3.7));
            v.push_back(f.at(run + 16.5, -3.7));
            for (double a = 2 * run + 16.5; a <= 2 * run + 116.5; a += 10) v.push_back(f.at(a, 0));
            const RouteLine in = lineThrough(v);
            RouteLine out{};
            const Eased e = easeSteps(in, 0.0, out);
            const double mids = (in.at[12] + in.at[13]) / 2.0 - (in.at[10] + in.at[11]) / 2.0;
            CHECK(run > 10 ? mids / 2 < in.at[11] - in.at[10] && mids >= kStepEaseLeast : mids < kStepEaseLeast);
            CHECK(e.found == 2 && e.eased == 0 && e.over == 0 && near(e.side, -3.7, 1e-3) && sameLine(out, in));
        }
}

// How far to the left of the road through frame f's origin a line lies where it is `along` metres along the road; NaN
// where it does not reach.
static double leftAt(const probe::RouteLine& l, const Frame& f, double along) {
    for (size_t k = 1; k < l.pts.size(); ++k) {
        const double a = f.along(l.pts[k - 1]), b = f.along(l.pts[k]);
        if (a <= along && along <= b && b > a)
            return f.left(l.pts[k - 1]) + (along - a) / (b - a) * (f.left(l.pts[k]) - f.left(l.pts[k - 1]));
    }
    return std::nan("");
}

// A drive through a lane step 3.7 m to the right between two points 6 m apart, on a straight road with a point every
// 10 m, the car 0.5 m to the right of the route as eased and smoothed, 0.5 m a step, with the line made as the plugin
// makes it (lineAhead) and the game trimming the route's head as in checkSmoothDrive. No arrow is ever off its place,
// slides or is given up. From the tick the step comes into the line until the car has left its eased stretch, the
// eased line at fixed places of the stretch, every metre, moves by no more than 2 cm, and the line ahead too where the
// smoothing has the line it needs either side; the step is found and eased over 40 m all that time. Arrows 5 m apart
// or less: no two neighbours lie more than 0.8 m apart across the road (without the easing, 1.3 m and more).
static void checkStepDrive(const Frame& f, float spacing, double nose) {
    using namespace probe;
    std::vector<V3> pts;
    for (double a = -300; a <= 0; a += 10) pts.push_back(f.at(a, 0));
    for (double a = 6; a <= 606; a += 10) pts.push_back(f.at(a, -3.7));
    const RouteLine full = lineThrough(pts);
    RouteLine easedFull{}, steady{}, raw{}, kept{}, was{}, eased{}, ahead{};
    std::vector<V3> work;
    easeSteps(full, 0.0, easedFull);
    smoothLine(easedFull, steady, work);
    ArrowRun run;
    SimProps props;
    size_t first = 0;
    double most = 0;
    const float reach = kArrowReachDefault;
    constexpr int kPlaces = 39;  // the fixed places: from 16 m before the step's start, every metre
    double easedWas[kPlaces], aheadWas[kPlaces];
    for (int q = 0; q < kPlaces; ++q) easedWas[q] = aheadWas[q] = std::nan("");
    bool seen = false;
    int ticks = 0;
    for (int k = 0;; ++k) {
        const double s = 50.0 + 0.5 * k;
        const LinePoint c = pointAlong(steady, s);
        const V3 car{float(c.pos.x + 0.5 * c.dir.y), float(c.pos.y - 0.5 * c.dir.x), c.pos.z + 0.7f};
        const double carAlong = f.along(car);
        if (carAlong > 26.0) break;  // beyond the eased stretch (to 22.5 m along) and its smoothing
        const double me = project(full, car).along;
        const bool ahead2 = (k / 40) % 2 == 1;
        while (first + 2 < pts.size() && (ahead2 ? full.at[first] < me + 2.0 : full.at[first + 1] <= me - 1.0)) ++first;
        readLine(pts, first, raw, reach);
        std::swap(kept, was);
        const Eased e = lineAhead(was, raw, car, reach, kept, eased, ahead, work);
        const ArrowTick r = step(run, ahead, car, spacing, nose, props, reach);
        CHECK(r.gaveUp == 0 && r.sliding == 0 && r.off == 0 && r.distant == 0);
        CHECK(props.moved.empty() && run.leaving.empty());
        for (size_t i = 1; i < run.arrows.size(); ++i)
            most = std::max(most, std::fabs(f.left(run.arrows[i].pos) - f.left(run.arrows[i - 1].pos)));
        if (!seen && e.found == 0) continue;
        seen = true;
        ++ticks;
        CHECK(e.found == 1 && e.eased == 1);
        if (carAlong < 2.0) CHECK(e.over == 40.0 && near(e.side, -3.7, 1e-3));
        const double easedEnd = f.along(eased.pts.back());
        for (int q = 0; q < kPlaces; ++q) {
            const double along = -16.0 + q, l = leftAt(eased, f, along), m = leftAt(ahead, f, along);
            CHECK(!std::isnan(l));
            if (std::isnan(easedWas[q])) easedWas[q] = l;
            CHECK(near(l, easedWas[q], 0.02));
            if (std::isnan(m) || along + kSmoothHalf * double(kSmoothStep) + 1.0 > easedEnd) continue;
            if (std::isnan(aheadWas[q])) aheadWas[q] = m;
            CHECK(near(m, aheadWas[q], 0.02));
        }
        CHECK(near(easedWas[19], -1.85, 0.01));  // half-way across at the step's middle
    }
    CHECK(seen && ticks > 400);
    if (spacing <= 5.f) CHECK(most <= 0.8 && most > 0.06 * spacing);
}

// A random run of lines straight and gently curved (a radius of 300 m or more), a point every 3 to 12 m, with up to
// three moves to the side of 1.5 to 6.5 m over 0.5 to 25 m of road each, in random places and frames. The eased line
// lies nowhere further from in than its widest move, is in's own (to the bit) wherever no stretch can reach, has no
// point that is not a number, and never turns back on itself; no more steps are eased than found, nor found than
// kStepsMost. Many of them are eased.
static void checkStepRandom() {
    using namespace probe;
    Random rnd{0xA0761D6478BD642Full};
    auto uniform = [&](double lo, double hi) { return lo + (hi - lo) * (rnd.next() / 4294967296.0); };
    RouteLine in{}, out{};
    int eased = 0;
    for (int n = 0; n < 3000; ++n) {
        const Frame f{{float(uniform(-3000, 3000)), float(uniform(-3000, 3000)), float(uniform(-50, 200))},
                      uniform(-180, 180)};
        const double bend = rnd.below(2) ? 0.0 : uniform(-1.0 / 300, 1.0 / 300), every = uniform(3, 12);
        const int moves = rnd.below(4);
        double from[3], to[3], by[3], widest = 0;
        for (int m = 0; m < moves; ++m) {
            from[m] = uniform(40, 140) + 160 * m;
            to[m] = from[m] + uniform(0.5, 25);
            by[m] = (rnd.below(2) ? 1 : -1) * uniform(1.5, 6.5);
            widest = std::max(widest, std::fabs(by[m]));
        }
        // The road's point `a` along it, moved `left` across: the frame's curve, turned as it goes.
        auto road = [&](double a) {
            double left = 0;
            for (int m = 0; m < moves; ++m)
                left += by[m] * std::min(std::max((a - from[m]) / (to[m] - from[m]), 0.0), 1.0);
            const double turn = bend * a, along = bend ? std::sin(turn) / bend : a;
            const double side = bend ? (1 - std::cos(turn)) / bend : 0.0;
            return f.at(along - left * std::sin(turn), side + left * std::cos(turn), 0.01);
        };
        std::vector<double> at;
        for (double a = 0; a <= 520; a += every) at.push_back(a);
        for (int m = 0; m < moves; ++m) {
            at.push_back(from[m]);
            at.push_back(to[m]);
        }
        std::sort(at.begin(), at.end());
        lineClear(in);
        for (double a : at) lineAdd(in, road(a));
        in.whole = rnd.below(2);
        const Eased e = easeSteps(in, uniform(0, 500), out);
        CHECK(e.eased <= e.found && e.found <= kStepsMost && out.whole == in.whole);
        eased += e.eased;
        size_t k = 0;  // in's next point to find in out
        bool fine = true;
        for (size_t o = 0; o < out.pts.size(); ++o) {
            const V3 q = out.pts[o];
            fine = fine && !std::isnan(q.x) && !std::isnan(q.y) && !std::isnan(q.z);
            const LineSpot s = project(in, q);
            fine = fine && s.off <= widest + 1e-3;
            while (k < in.pts.size() && in.at[k] < s.along - kLineRepeat) {
                // An in point passed by: it must lie where a stretch can reach.
                bool reach = false;
                for (int m = 0; m < moves; ++m)
                    reach = reach || (in.at[k] > project(in, road(from[m])).along - kStepEase / 2 - 1.0 &&
                                      in.at[k] < project(in, road(to[m])).along + kStepEase / 2 + 1.0);
                fine = fine && reach;
                ++k;
            }
            if (k < in.pts.size() && same(q, in.pts[k])) ++k;
        }
        double longest = 0;
        for (size_t k = 1; k < in.pts.size(); ++k) longest = std::max(longest, flatDist(in.pts[k - 1], in.pts[k]));
        CHECK(fine && unbroken(out, longest + kLineRepeat + 1e-3));  // a point dropped as a repeat lengthens a piece
    }
    CHECK(eased > 500);
}

// The time one easeSteps call takes on a 700 m line of 512 points, a gentle bend with two lane steps in it, as the
// plugin calls it every tick: printed, not checked (it must stay under 50 microseconds).
static void timeEaseSteps() {
    using namespace probe;
    const Frame f = kFrames[1];
    RouteLine in{}, out{};
    for (int k = 0; k < 512; ++k) {
        const double a = 700.0 * k / 511, turn = a / 900.0;
        const double left = (a > 200 ? -3.7 : 0.0) + (a > 480 ? 3.7 : 0.0);
        lineAdd(in, f.at((900.0 - left) * std::sin(turn), 900.0 * (1 - std::cos(turn)) + left * std::cos(turn)));
    }
    out.pts.reserve(in.pts.size() + kEasedMore);
    out.at.reserve(in.pts.size() + kEasedMore);
    int found = 0;
    const int calls = 4000;
    const auto start = std::chrono::steady_clock::now();
    for (int c = 0; c < calls; ++c) found += easeSteps(in, 0.0, out).found;
    const auto took = std::chrono::steady_clock::now() - start;
    const double us = std::chrono::duration<double, std::micro>(took).count() / calls;
    CHECK(in.pts.size() == 512 && found == 2 * calls);
    std::printf("easeSteps on a 700 m line of 512 points: %.1f microseconds a call\n", us);
}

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

int main() {
    using namespace probe;

    // Route arrows: the line, the fade and the chevron's pose at the least, the default and the largest size, then the
    // drives with chevrons that come at once and ones that come slowly, at the least and the default reach, the
    // turn-off ahead and the route's end, the Draw Distance row at its most, the ways the route moves or goes, the
    // domino, Slow Shift, the arrows laid beside the line while its last arrow waits (with the domino, with Slow Shift,
    // and with a route that keeps coming back), the tidy rule, the aims and the arrows held closely, at each of
    // kSpacings, each with the arrows going at the car's origin (nose 0) and at the nose the plugin takes when the game
    // gives no box; then the nose itself, also the longest car's, at those sizes; landing on another, and the time
    // between steps.
    checkLine();
    // The point beside the line, and the line's last arrow waiting beside it.
    checkBesideLine();
    // The chevron's pose (rise along, rise to the right) at each tilt: level; sloping along; across; both; each clamped,
    // alone and together.
    const double poses[][2] = {{0, 0},      {0.08, 0},  {-0.12, 0}, {0, 0.05},  {0, -0.1},   {0.08, 0.06}, {-0.12, -0.04},
                               {1.0, 0},    {-0.7, 0},  {0, 0.5},   {0.1, -0.3}, {-0.7, -0.9}, {1.0, 0.4}};
    for (float size : {kChevronSizeLeast, kChevronSizeDefault, kChevronSizeMost})
        for (float yaw : {0.f, 27.8f, -140.f, 90.f})
            for (float tilt : {0.f, 5.f, 30.f, float(kChevronTiltMost)})
                for (const auto& pose : poses) checkChevronPose(yaw, pose[0], pose[1], size, tilt);
    // Tilted 30 degrees at size 2, a chevron's tip stands 0.45 m higher than its rear edge on a level road.
    {
        const ChevronPose q = chevronPose({0, 0, 0}, {0, 1, 0}, Ground{0, 0, 0}, 2.f, 30.f);
        CHECK(near(2 * kChevronHalfLong * 2.f * q.x.z, 0.45, 1e-4) && near(q.at.z, 0.03 + 0.2995, 1e-3));
    }
    // The ground an arrow borrows from its neighbours where the probe found no road: a road's slopes turned from one
    // arrow's way to another's, the borrowing, and when a borrowed ground is laid anew.
    checkGroundTurned();
    checkGroundBorrowed();
    checkGroundDiffers();
    for (float spacing : kSpacings)
        for (double nose : {0.0, kNose}) {
            for (int reach : {kArrowReachLeast, kArrowReachDefault}) {
                checkDrive(spacing, 0, nose, float(reach));
                checkDrive(spacing, 3, nose, float(reach));
            }
            checkTurnOff(spacing, nose);
            checkRouteEnd(spacing, nose);
            checkLeave(spacing, 90, nose);
            checkLeave(spacing, 180, nose);
            checkLongReach(spacing, nose);
            checkFar(spacing, nose);
            checkLaneChange(spacing, nose);
            checkTwoLanesBack(spacing, nose);
            checkUnderThreshold(spacing, nose);
            checkNineMetres(spacing, nose);
            checkBlink(spacing, nose);
            checkBeforeLine(spacing, nose);
            checkStuck(spacing, nose);
            checkSlideCut(spacing, nose);
            checkDomino(spacing, nose);
            checkDominoDriving(spacing, nose);
            checkDominoBack(spacing, nose);
            checkCalm(spacing, nose);
            checkBesideDomino(spacing, nose);
            checkBesideCalm(spacing, nose);
            checkBesideBack(spacing, nose);
            checkTidy(spacing, nose);
            checkAimBudget(spacing, nose);
            checkAimAgain(spacing, nose);
            checkHeldClose(spacing, nose);
            checkHeldBeside(spacing, nose);
        }
    checkNose(0.0);
    for (float size : {kChevronSizeLeast, kChevronSizeDefault, kChevronSizeMost})
        for (float front : {kNoseDefault, kNoseMost}) checkNose(goneAt(front, size));
    checkLanding(kNose);
    checkTimeStep(kNose);
    // The slide's course: its law at every frame rate and far out, arrows held closely following a line that moves at
    // each speed, and one whose place leaps; then why arrows are given up.
    checkSlideMotion();
    checkSlideFarOut();
    checkFollowMotion();
    checkLeapMotion();
    checkGaveUpWhy();
    // Fade in: the arrows laid with the car standing and driving at each frame rate, at the car's origin and at the
    // nose the plugin takes when the game gives no box; then on a hairpin. Arrows given up while they fade in are
    // checked with the hints (checkFadeInLeaving).
    for (double fps : {30.0, 60.0, 144.0, 240.0})
        for (double nose : {0.0, kNose}) checkFadeIn(fps, nose);
    for (double nose : {0.0, kNose}) checkFadeInBend(nose);
    // Backing up: arrows laid again before the first one and taken off the far end as the car backs up, at each speed,
    // frame rate and spacing; driving forward, standing and rocking at the edge, which lay nothing there; round a bend;
    // the far end on its own; and with no chevron to spare.
    for (float spacing : {float(kArrowSpacingLeast), 5.f, float(kArrowSpacingMost)})
        for (double speed : {2.0, 5.0, 15.0})
            for (double fps : {30.0, 60.0, 144.0}) checkBackUp(spacing, speed, fps);
    checkBackUpNot();
    checkBackUpBend();
    for (float spacing : kSpacings) {
        checkBackUpTrim(spacing);
        checkBackUpFull(spacing);
    }

    // The smoothed line: smoothLine and keepBehind, its steadiness as the route's head is cut, and a drive through a
    // corner and an S bend at each of kSpacings with the line made as the plugin makes it.
    checkSmooth();
    checkKeepBehind();
    checkSmoothSteady();
    for (float spacing : kSpacings) checkSmoothDrive(spacing, kNose);

    // The route's levels: project where the route lies over itself (and as by x and y alone wherever all heights are
    // equal), then at each of kSpacings a drive up a car park whose rounds lie over each other, the route laid anew
    // a storey up, and the line's ends on a hill; the hints' stretch and the line ahead only on the car's level.
    checkLevels();
    for (float spacing : kSpacings)
        for (double nose : {0.0, kNose}) {
            checkLevelsDrive(spacing, nose);
            checkLevelsAnew(spacing, nose);
            checkLevelsEnds(spacing, nose);
        }
    checkNearLevels();
    // A place by height only near by (kLevelNear), on a rolling line and two storeys.
    checkLevelNear();

    // The car in the air: airStep; a drive with jumps over the rolling line, at each speed, frame rate, spacing and
    // flight, and one with the car 3 m over a rising slope, with stepArrows told nothing of it; and the game's route
    // elsewhere or gone for a moment while the car is in the air, at each frame rate and spacing.
    checkAirStep();
    for (double speed : {20.0, 35.0, 50.0})
        for (double fps : {30.0, 60.0, 144.0})
            for (float spacing : {float(kArrowSpacingLeast), 5.f, float(kArrowSpacingMost)}) {
                for (double flight : {0.6, 1.2, 2.5}) checkJump(speed, fps, spacing, flight);
                checkJump(speed, fps, spacing, 0.0, 3.0);
            }
    for (double fps : {30.0, 60.0, 144.0})
        for (float spacing : {float(kArrowSpacingLeast), 5.f, float(kArrowSpacingMost)}) checkAirRoute(fps, spacing);

    // Lane steps: one eased on a straight road, the shapes measured in the game, one widened back over a slight first
    // piece and the ones that are no step, a corner near one, two near each other; a drive through one in each frame at
    // each of kSpacings; a random run; and the time one easeSteps call takes, printed.
    checkStepEased();
    checkStepShapes();
    checkStepCorner();
    checkStepPair();
    for (const Frame& f : kFrames)
        for (float spacing : kSpacings)
            for (double nose : {0.0, kNose}) checkStepDrive(f, spacing, nose);
    checkStepRandom();
    timeEaseSteps();

    // Lead Me Back: sideOf, turnWithin, the nudge watch (the amount, the car's direction, the jump, a corner ahead) and
    // the nudge line; then all of it with the arrows at the least, the default and the largest spacing: the lane change
    // and the route following it, the swerve, the car holding its lane, and the nudge ending within a few ticks.
    checkSideOf();
    checkTurnWithin();
    checkNudgeStep();
    checkNudgeAlong();
    checkNudgeJump();
    checkNudgeBend();
    checkNudgeLine();
    for (float spacing : {float(kArrowSpacingLeast), 5.f, float(kArrowSpacingMost)}) {
        checkNudgeWhole(spacing, kNose);
        checkNudgeWander(spacing, kNose);
        checkNudgeEnds(spacing, kNose);
    }

    // Hints: the stretch and the step, and where the stretch begins at the least reach; then, at each of kSpacings, the
    // hints with the car standing, the stretch gone, moved nearer a little and a lot, cut short by the line ahead, beside
    // the line ahead, and on a drive with the stretch looked for every step and as often as the plugin looks; then a way
    // back so near that kNearMost is the limit.
    checkNearLine();
    checkNearReach();
    for (float spacing : kSpacings) {
        checkNearStanding(spacing, 25.f);
        checkNearGone(spacing);
        checkNearSlide(spacing);
        checkNearFar(spacing);
        checkNearCut(spacing);
        checkNearAhead(spacing);
        checkNearDrive(spacing, 1);
        checkNearDrive(spacing, int(std::lround(kNearScan / kTick)));
        checkNearApproach(spacing, 1);
        checkNearApproach(spacing, int(std::lround(kNearScan / kTick)));
        checkNearTwo(spacing);
    }
    checkNearStanding(kSpacings[0], 10.f);
    // The hints' radius at the Route Preview row's least, default and most; their fade in at each frame rate;
    // arrows and hints given up while they fade in; and the hints' places in the wave.
    checkNearWithin();
    for (double fps : {30.0, 60.0, 144.0, 240.0}) checkFadeInHints(fps);
    checkFadeInLeaving();
    checkHintPhases();

    // The wave: nothing before an icon's time, one pulse a second after it, each icon 0.1 s behind the one before.
    CHECK(pulseCount(0.0, 0) == 0 && pulseCount(0.999, 0) == 0 && pulseCount(1.0, 0) == 1 && pulseCount(2.5, 0) == 2);
    CHECK(pulseCount(0.05, 1) == -1 && pulseCount(0.1, 1) == 0 && pulseCount(1.05, 1) == 0 && pulseCount(1.1, 1) == 1);
    CHECK(pulseCount(1.29, 3) == 0 && pulseCount(1.31, 3) == 1 && pulseCount(10.0, 3, 0.5, 2.0) == 4);
    checkWave();
    for (double speed : {0.0, 13.0, 30.0, 60.0})
        for (double spacing : {3.0, 5.0, 8.0, 10.0}) checkWaveClock(speed, spacing);
    checkWaveEdges();
    // The wave in time with the music: beatsAWave, beatSound, waveShare over simulated songs, clockTo and waveToBeat;
    // then on the rig at each tempo (the song changing to the next), spacing, frame rate and speed (standing, driving,
    // backing); and ticks with no beat.
    checkBeatsAWave();
    checkBeatSound();
    checkWaveShare();
    checkClockTo();
    const double tempos[] = {70, 100, 133, 174, 210};
    for (size_t i = 0; i < std::size(tempos); ++i)
        for (float spacing : {3.f, 5.f, 10.f})
            for (double hz : {30.0, 60.0, 144.0})
                for (double speed : {0.0, 15.0, 40.0, -5.0})
                    checkMusicWave(tempos[i], tempos[(i + 1) % std::size(tempos)], spacing, hz, speed, kPulseWave);
    checkMusicFallback();
    // Follows Music's own wave, 100 m from one front to the next: its arrows at each Spacing and the ring of places,
    // fillPhases across the ring's wrap, wavePulses; the rig above at each Spacing with that Spacing's wave (each
    // tempo, frame rate and speed); waveStep with a step; the beat's hold; and the wave's length changing and back.
    checkMusicWaveArrows();
    checkPhaseRing();
    checkWavePulses();
    for (int spacing = kArrowSpacingLeast; spacing <= kArrowSpacingMost; ++spacing)
        for (size_t i = 0; i < std::size(tempos); ++i)
            for (double hz : {30.0, 60.0, 144.0})
                for (double speed : {0.0, 15.0, 40.0, -5.0})
                    checkMusicWave(tempos[i], tempos[(i + 1) % std::size(tempos)], float(spacing), hz, speed,
                                   musicWave(spacing));
    checkWaveStepLength();
    checkBeatHeld();
    checkWaveLengthChange();

    // Which of the game's routes the arrows follow: the waypoint's, a mission's or a race's.
    checkRouteSlot();

    // When the arrows are not wanted: the watch for standing still and the gap before a step, then the arrows and hints
    // given up and laid again at each of kSpacings. Then the colour presets.
    checkIdle();
    checkIdleAfter();
    checkGap();
    for (float spacing : kSpacings) checkNotWanted(spacing);
    checkPresets();

    // The menu and its settings: the kinds of route, the rows and their values, the menu and its tabs, RouteArrows.ini,
    // the menu key, the controller's buttons, what the menu names for the input used last, the rows' and choices'
    // names, the Pulse row's default and the names of an earlier version read from RouteArrows.ini, the rows a first
    // install syncs, what a change of the kind of route followed marks, the notice to players who also run Kerosene,
    // and the timers with the State line's wrap.
    checkSoloRows();
    checkSoloValues();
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
    checkSyncDefault();
    checkSyncMark();
    checkSoloMarks();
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
