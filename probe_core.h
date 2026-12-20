// Route Arrows: the parts that need neither Windows nor the game (the route arrows' and the hints' decisions, the nudge
// and standing-still watches, and their chevrons' ground, pose, colours and pulse), so they can be tested natively.
// Plain C++17.
#pragma once
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <numeric>
#include <vector>

namespace probe {

struct V3 { float x, y, z; };

constexpr float kDegToRad = 0.017453292519943295f;

// ---- route arrows: the game's chevrons along the GPS route ahead, taken away as the car passes them ---------------------
// Distances along the route and the arrows' directions use x and y only; which stretch of the route a place lies on
// goes by height too (project), where the route passes over or under itself. The game trims points off the route's
// front as the car drives and replaces them all on a reroute, so nothing here relies on a distance from the line's
// first point staying the same from one tick to the next: each arrow keeps its own position and direction, which only
// a slide changes.
// The Draw Distance and Spacing rows' ranges, whole metres along the route: how far ahead of the car the farthest arrow
// may lie (the reach), and how far apart two arrows lie.
constexpr int kArrowReachLeast = 50, kArrowReachDefault = 200, kArrowReachMost = 600;
constexpr int kArrowSpacingLeast = 3, kArrowSpacingMost = 10;
constexpr float kArrowFirst = 8.f;                // a fresh line of arrows starts this far ahead
constexpr float kArrowFade = 8.f;                 // an arrow fades out over this before the car's front reaches it
constexpr float kArrowOffRoute = 2.f;             // an arrow nearest one of the line's ends and further than this from
                                                  // it shows that the route changed
// An arrow this far from the car in a straight line goes: the car has left it. It is the largest reach's rule at every
// reach, so that it never takes an arrow within the reach; one beyond a reach that was cut goes by the far end's own
// rule (stepArrows).
constexpr float kArrowFar = kArrowReachMost + 30.f;
constexpr float kArrowReadBeyond = 40.f;          // the route is read until it is this much longer than the reach,
constexpr int kArrowReadMax = 256;                // and at most this many points
constexpr int kArrowPlaceMax = 4;                 // arrows placed in one tick at most
constexpr int kFadeSteps = 15;                    // the fade step of an arrow fully shown; 0 is gone
constexpr float kArrowSlopeMax = 25.f;            // degrees: no road is steeper, so a steeper slope found is not the road's
constexpr float kArrowRollMax = 12.f;             // degrees across it: a kerb's or a barrier's face is not its slope
constexpr float kNormalUpLeast = 0.5f;            // the ground's normal as the game gives it points up this much or more,
constexpr float kNormalSlack = 0.05f;             // ...and is this near unit length: else it is no road's (roadNormal)
constexpr float kArrowClear = 0.03f;              // the chevron's lowest edge above the road
constexpr float kNoGroundLift = 0.2f;             // an arrow laid where the probe found no road, with no ground
                                                  // found under its run's arrows to borrow (groundBorrowed), lies
                                                  // this far over the route
constexpr double kGroundAgain = 0.25;             // seconds between two turns of probing again under chevrons laid where
constexpr int kGroundAgainMax = 2;                // ...no ground was found, and the chevrons probed again in a turn at most,
constexpr float kGroundAgainWithin = 250.f;       // ...only those this near the car: further out the game seldom has the
                                                  // road yet, and the turn would be long in coming round to the near ones
constexpr int kAimMax = 4;                        // slides aimed in one tick at most (Props::aim probes where each ends)
constexpr int kArrowMost = 70;  // the most arrows there can be, three of them being passed or placed: the game's icons
                                // give no more (the plugin's chevron records, less the hints')
// The reach in effect, whole metres: the Draw Distance row's, or where the arrows lie too close together for that, as
// far as kArrowMost of them go at the Spacing row's (3 m apart 201 m, 5 m apart 335 m; the largest reach from 9 m apart
// on).
constexpr int arrowReach(int reach, int spacing) { return std::min(reach, (kArrowMost - 3) * spacing); }
static_assert(arrowReach(kArrowReachDefault, kArrowSpacingLeast) == kArrowReachDefault,
              "room for every arrow at the default reach and the closest spacing");
// The car's front, metres ahead of its origin: taken when the game gives no usable model box, and the range a box's
// front is believed in (a 12 m vehicle at most, so that a fresh line of arrows starts beyond its front: see the check
// after kChevronHalfLong).
constexpr float kNoseDefault = 2.5f, kNoseLeast = 0.2f, kNoseMost = 6.f;
// When the route moves (a lane change, or the game laying it again along the same road), each arrow is held against
// its place on the new route: the route's point nearest to it, and the route's direction there.
constexpr float kSlideFrom = 1.f;     // an arrow further than this from its place on the route starts to slide there,
constexpr float kSlideMost = 8.f;     // ...unless it is further than this (two lanes and a little),
constexpr float kSlideTurn = 0.866f;  // ...or the route there points more than 30 degrees away from it (the cosine)
constexpr float kSlideApart = 0.5f;   // a sliding arrow whose place is closer than this share of the spacing to the
                                      // arrow before it would land on it: it alone is given up
constexpr double kSlideTau = 0.15;    // seconds: a slide closes 1 - 1/e of what is left in each of these (SlideRule::tau),
constexpr double kSlideGain = 150.0;  // ...once its speed, which rises by this at most (metres a second, per second),
                                      // has come up to that: it eases in from rest and out to its place
constexpr float kSlideLeast = 0.3f;   // ...and never slower than this, metres a second: too slow to be seen, it only
                                      // makes the slide end
constexpr float kOnLine = 0.002f;     // a sliding arrow this close to its place has arrived: the last step is too small
                                      // to be seen
constexpr double kRouteSettle = 0.3;  // seconds the route must stay elsewhere (or away) before arrows are given up
constexpr double kCrossFade = 0.3;    // seconds an arrow that is given up takes to fade out
constexpr double kFadeIn = 0.3;       // seconds a chevron laid takes to show fully: as long as kCrossFade, so that a
                                      // line laid again is a cross-fade
constexpr double kStepMost = 0.1;     // seconds: a longer gap between two steps counts as this much

inline double flatDist(V3 a, V3 b) {
    const double dx = double(a.x) - b.x, dy = double(a.y) - b.y;
    return std::sqrt(dx * dx + dy * dy);
}

// A route point this close to the last one kept (flat, metres) repeats it, and is skipped.
constexpr double kLineRepeat = 0.05;

// The route as read this tick. Built with lineAdd only, so no segment is shorter than kLineRepeat.
struct RouteLine {
    std::vector<V3> pts;
    std::vector<double> at;  // path length from pts[0] to each point
    bool whole;              // its last point is the route's own: it ends where the route does
};

inline void lineClear(RouteLine& l) {
    l.pts.clear();
    l.at.clear();
    l.whole = false;
}

// The route's next point, unless it repeats the last one. False once the line is `until` long.
inline bool lineAdd(RouteLine& l, V3 p, double until = std::numeric_limits<double>::infinity()) {
    if (l.pts.empty()) {
        l.at.push_back(0.0);
    } else {
        const double d = flatDist(l.pts.back(), p);
        if (d <= kLineRepeat) return true;
        l.at.push_back(l.at.back() + d);
    }
    l.pts.push_back(p);
    return l.at.back() < until;
}

inline double lineLength(const RouteLine& l) { return l.at.empty() ? 0.0 : l.at.back(); }

// A point of the route more than this above or below a place (the car's origin, an arrow, which keeps the route's
// own height) lies on another level: a car park's storeys lie 3 m and more apart, a road over a road further; the
// car's origin lies under a metre over its road.
constexpr float kLevelSame = 2.f;
// A part of the line on p's level is p's place only if it lies no more than this further from p (x and y) than the
// nearest part of all. A car park's storey or a road over a road is at hand where the car is on it; a car in the air
// is more than kLevelSame over the road under it, and on rolling ground a part of the route far along it may lie at
// the car's height: that is no place for it.
constexpr float kLevelNear = 10.f;

struct LineSpot {
    double along;      // from the line's first point to the nearest point; before the first point and beyond the last
                       // it is measured on the end segment extended, so it is negative before the line
    double off;        // from the point to the nearest point
    bool first, last;  // the nearest point is the line's first point, or its last
    bool level = true;     // the nearest point lies within kLevelSame of p's height: it is the nearest of those that
                           // do, and lies no more than kLevelNear further from p than the nearest of all. false: the
                           // line has none so near, and it is the nearest of all
    bool stacked = false;  // level, and a point of the line on another level lies nearer p (x and y) than it
};

// The point of the line nearest to p, x and y only, of those on p's level where the line has one near enough: each
// segment's nearest point to p (flat) has its height by the share of the way along the segment, and is on p's level
// when it lies within kLevelSame of p's height. Two are kept: the nearest of the segments on p's level, and the nearest
// of those that are not, the earlier on a tie. The level one is the place when it lies no more than kLevelNear further
// from p than the other (or there is no other); else the other is, not level. So where the route passes over or under
// itself, a place is taken on its own level, which is at hand; and a car in the air keeps its place on the road under
// it, as by x and y alone, though a part of the route further along lies at its height. With every height of the line
// the same, and with heights that are not numbers (level with nothing), the result is the nearest point of all, as by x
// and y alone, to the bit. Needs two points or more.
inline LineSpot project(const RouteLine& l, V3 p) {
    LineSpot on{}, other{};  // the nearest point on p's level, and the nearest not
    bool anyOn = false, anyOther = false;
    const size_t n = l.pts.size();
    for (size_t i = 0; i + 1 < n; ++i) {
        const V3 a = l.pts[i], b = l.pts[i + 1];
        const double len = l.at[i + 1] - l.at[i];
        const double ux = (double(b.x) - a.x) / len, uy = (double(b.y) - a.y) / len;
        const double px = double(p.x) - a.x, py = double(p.y) - a.y;
        const double s = px * ux + py * uy, t = std::min(std::max(s, 0.0), len);
        const double ex = px - ux * t, ey = py - uy * t, off = std::sqrt(ex * ex + ey * ey);
        const double z = a.z + t / len * (double(b.z) - a.z);
        const bool level = std::fabs(z - p.z) <= kLevelSame;
        LineSpot& best = level ? on : other;
        bool& any = level ? anyOn : anyOther;
        if (any && off >= best.off) continue;
        const bool first = i == 0 && s <= 0, last = i + 2 == n && s >= len;
        best = {l.at[i] + (first || last ? s : t), off, first, last, level};
        any = true;
    }
    if (anyOn && !(anyOther && on.off > other.off + kLevelNear)) {
        on.stacked = anyOther && other.off < on.off;
        return on;
    }
    return other;
}

// Whether an arrow whose nearest point on this tick's line is one of the line's two ends shows that the route changed.
// Such an arrow is never moved: the end segments extended are not the road (on a bend they are its tangent). At the
// last point: when the arrow lies more than kArrowOffRoute from it, unless the line stops short of the route's end. At
// the first, the game has trimmed the line past the arrow, which lies between the car and that point (the car may be in
// another lane) and goes when passed; unless it lies further from that point than the car does (lead), by more than
// kArrowOffRoute: then the car has turned off the route or round, and the new line starts at the car.
inline bool offRoute(const LineSpot& s, bool whole, double lead) {
    return s.first ? s.off > lead + kArrowOffRoute : whole && s.off > kArrowOffRoute;
}

struct LinePoint {
    V3 pos;  // z: the route's
    V3 dir;  // flat, unit length
};

// A point between a and b, the share t of the way from a.
inline V3 between(V3 a, V3 b, double t) {
    return {float(a.x + t * (double(b.x) - a.x)), float(a.y + t * (double(b.y) - a.y)), float(a.z + t * (double(b.z) - a.z))};
}

// The point d metres along the line (clamped to it) and the direction of the segment it lies on: at a point between
// two segments, the one that starts there.
inline LinePoint pointAlong(const RouteLine& l, double d) {
    size_t i = 0;
    while (i + 2 < l.pts.size() && l.at[i + 1] <= d) ++i;
    const V3 a = l.pts[i], b = l.pts[i + 1];
    const double dx = double(b.x) - a.x, dy = double(b.y) - a.y, len = l.at[i + 1] - l.at[i];
    return {between(a, b, std::min(std::max((d - l.at[i]) / len, 0.0), 1.0)), {float(dx / len), float(dy / len), 0.f}};
}

// The game's route is a chain of straight pieces, 14 m apart on a highway and closer in a junction, and an arrow points
// along the piece it lies on, so a turn showed as sharp steps. The arrows and the hints lie on a smoothed copy of it
// instead, which everything that holds them against a line works on as it would on the route: an arrow's place and its
// direction follow one curve. The copy is the route on a straight. A 45 degree step is turned over 16 m and cut by about
// a metre; a single 90 degree corner by one and a half (2.1 m from the corner point), its pieces turning 12.7 degrees
// from one to the next at most; a bend of 100 m radius by 8 cm.
constexpr float kSmoothStep = 1.f;  // the smoothed line's points lie this far apart along the route
constexpr int kSmoothHalf = 8;      // each is a weighted mean of the route this many steps either way (8 m)

// The most points smoothLine makes of a line, or of a part of one, `length` metres long: one every kSmoothStep, and the
// last. Its work takes 2 kSmoothHalf more at most.
constexpr size_t smoothPoints(double length) { return size_t(length / kSmoothStep) + 2; }

// The smoothed copy of raw between lo and hi metres along it (all of it unless they say otherwise), into out, whose `at`
// is its own path length, and which is whole when raw is and it reaches raw's end. work takes raw's points every
// kSmoothStep from lo both ways, as far as kSmoothHalf steps before lo and beyond the first one past hi, and raw's last
// point where they reach it; each of the part becomes the mean of those kSmoothHalf steps either way with the weights
// m + 1 - |j| (a tent), m shrinking towards raw's two ends, so that raw's first and last points, where the part reaches
// them, stay exactly where they are. x, y and z alike. A hi between two of them is put between their means. A point
// depends only on the route within kSmoothHalf steps of it, so a part cut from a longer route is smoothed as the whole
// route is, wherever its ends fall: its points are the whole's own where lo is a whole number of steps along raw, and
// lie within a few centimetres of the whole's line elsewhere. Within kSmoothHalf steps of raw's first point, though, a
// part that starts between two steps is tapered from the first point of its work (lo's fraction of a step along raw)
// rather than from raw's first point, some 10 cm off at a corner there. Fewer than two raw points: out is empty.
// Allocates nothing once out holds smoothPoints(hi - lo) and work 2 kSmoothHalf more.
inline void smoothLine(const RouteLine& raw, RouteLine& out, std::vector<V3>& work, double lo = 0,
                       double hi = std::numeric_limits<double>::infinity()) {
    lineClear(out);
    work.clear();
    const size_t n = raw.pts.size();
    if (n < 2) return;
    const double len = lineLength(raw), step = kSmoothStep;
    lo = std::min(std::max(lo, 0.0), len);
    hi = std::min(std::max(hi, lo), len);
    const int back = int(std::min(double(kSmoothHalf), std::floor(lo / step)));  // work's points before lo
    const double from = lo - back * step;
    const int most = back + int(std::floor((hi - lo) / step)) + 1 + kSmoothHalf;  // the last of work's points wanted
    bool toEnd = false;  // work's last point is raw's (one within kLineRepeat of it gives way to it)
    size_t seg = 0;
    for (int k = 0; k <= most && !toEnd; ++k) {
        const double s = from + k * step;
        toEnd = s >= len - kLineRepeat;
        if (toEnd) {
            work.push_back(raw.pts.back());
            continue;
        }
        while (seg + 2 < n && raw.at[seg + 1] <= s) ++seg;
        work.push_back(between(raw.pts[seg], raw.pts[seg + 1], (s - raw.at[seg]) / (raw.at[seg + 1] - raw.at[seg])));
    }
    const int last = int(work.size()) - 1;
    auto along = [&](int i) { return toEnd && i == last ? len : from + i * step; };
    auto mean = [&](int i) {
        const int m = std::min({kSmoothHalf, i, last - i});
        double x = 0, y = 0, z = 0;
        for (int j = -m; j <= m; ++j) {
            const double w = m + 1 - std::abs(j);
            x += w * work[size_t(i + j)].x;
            y += w * work[size_t(i + j)].y;
            z += w * work[size_t(i + j)].z;
        }
        const double all = double(m + 1) * (m + 1);
        return V3{float(x / all), float(y / all), float(z / all)};
    };
    int i = back;
    for (; i < last && along(i) < hi; ++i) lineAdd(out, mean(i));
    // i: the first of work's points at hi or past it, and the part's last point there, or at hi between it and the one
    // before. That point stays the last even where the one before lies within kLineRepeat of it (the route turning back
    // on itself there): that one gives way.
    const V3 end = along(i) > hi && i > back ? between(mean(i - 1), mean(i), (hi - along(i - 1)) / (along(i) - along(i - 1))) : mean(i);
    while (out.pts.size() > 1 && flatDist(out.pts.back(), end) <= kLineRepeat) {
        out.pts.pop_back();
        out.at.pop_back();
    }
    lineAdd(out, end);
    out.whole = raw.whole && hi >= len;
}

// ---- lane steps -----------------------------------------------------------------------------------------------------
// The game's own route sometimes steps from one lane to the next part-way along (after a lane change it may move only
// the near 60 to 140 m of its line, and at some fixed places too): a whole lane within a few metres of road. Arrows on
// it would follow it, three arrows across, which reads as a line broken apart. Where the line steps a lane sideways
// between two stretches of straight road that run the same way, the step is eased into a lead across, over kStepEase
// where the road runs straight that long, before the line is smoothed (lineAhead).
constexpr float kStepWithin = 20.f;    // a lane step takes this much road at most
constexpr float kStepBase = 16.f;      // the road before and after it is judged over this length
constexpr float kStepTurn = 6.f;       // degrees: the road before and after runs the same way within this
constexpr float kStepStraight = 12.f;  // degrees: a piece of straight road lies within this of the way it runs
constexpr float kStepSideLeast = 2.5f, kStepSideMost = 5.5f;  // a lane, as the nudge judges a jump (kJumpLeast,
                                                              // kJumpMost)
constexpr float kStepSteep = 0.2f;      // sideways per metre of road: a lane change the road itself makes is gentler
constexpr float kStepEase = 40.f;       // a lane step is led across over this much road where it runs straight
constexpr float kStepEaseLeast = 24.f;  // ...and not at all where less than this is straight: the smoothing alone
                                        // spreads a step over 16 m
constexpr float kStepEvery = 2.f;       // the eased stretch's points lie this far apart
constexpr int kStepsMost = 8;           // lane steps in a line at most: the rest are left as they are
// The most points easeSteps adds to a line: an eased stretch's (one every kStepEvery over kStepEase, both ends
// included), for each step.
constexpr size_t kEasedMore = kStepsMost * (size_t(kStepEase / kStepEvery) + 2);

// What easeSteps found in a line: its lane steps, and those of them eased; and of the nearest one whose middle lies at
// or ahead of `me`: how far to the left it steps (negative: to the right), the road it takes, how far ahead its middle
// lies, and the length it is eased over (0: left as found). All 0 with none ahead.
struct Eased {
    int found, eased;
    double side, run, ahead, over;
};

// The line `in` with its lane steps eased, into out (through lineAdd, whole carried); me: the car's place along in.
//
// A lane step is a pair of in's points P[i], P[j] (i < j, path lengths `at`) with a point before the one and after the
// other, where: at[j] - at[i] is kStepWithin or less; the line reaches kStepBase back from P[i], and every piece of it
// in that stretch, wholly or in part, runs within kStepStraight of a, the direction from the line's point kStepBase
// before P[i] to P[i]; the same after P[j], with c, the direction from P[j] to the line's point kStepBase on; a and c
// lie within kStepTurn of each other; and with m their mean (unit length), v = P[j] - P[i], side = m x v (to the left
// positive) and run = m . v: |side| from kStepSideLeast to kStepSideMost, run > 0 and |side| >= kStepSteep run. On
// an arc the chord from P[i] to P[j] runs along the mean of the two ends' directions, so a bend alone has no side.
// Found in order: j rising, for each j the largest i; then the pair is widened while the pair with the point after j,
// or else the one with the point before i (never before the step found before), is one too, stepping the same way and
// further by more than kLineRepeat (a point on along the lane after the step lies as far across but for rounding, and
// must not move the step). The next step's i is at or after this one's j.
//
// A step's middle, mid = (at[i] + at[j]) / 2, is eased over [mid - h, mid + h], h being the least of kStepEase / 2;
// how far the line runs straight before the step, from mid (back from P[i] over whole pieces while each runs within
// kStepStraight of a, never before the line's first point); the same after it (on from P[j] against c); and half the
// way to the middle of the step before, and of the step after. Eased only when 2 h is kStepEaseLeast or more and twice
// the step's own road or more; else it is left as found. In the stretch a point every kStepEvery from mid - h to
// mid + h, both ends included: in's own point s along it, moved to the left of m by side (ease - f), ease being the
// smoothstep of (s - (mid - h)) / 2 h and f the share of the step the line has made there (0 up to P[i], 1 from P[j]
// on, between them how far across it lies). So before the step the line leaves its lane early, after it the line
// arrives late, and at both ends of the stretch it is in's own. Heights are in's own; in's points outside the
// stretches are kept as they are. Fewer than two points: out is empty.
//
// The base points are found by walking over the pieces next to P[i] and P[j], not from the line's first point.
// Allocates nothing once out holds in's points and kEasedMore more.
inline Eased easeSteps(const RouteLine& in, double me, RouteLine& out) {
    Eased e{};
    lineClear(out);
    out.whole = in.whole;
    const size_t n = in.pts.size();
    if (n < 2) return e;
    const std::vector<V3>& p = in.pts;
    const std::vector<double>& at = in.at;
    const double straight = std::cos(double(kStepStraight) * kDegToRad), turn = std::cos(double(kStepTurn) * kDegToRad);
    // Whether piece k (from p[k] to p[k + 1]) runs within kStepStraight of the unit direction (x, y).
    auto runs = [&](size_t k, double x, double y) {
        return (double(p[k + 1].x) - p[k].x) * x + (double(p[k + 1].y) - p[k].y) * y >= straight * (at[k + 1] - at[k]);
    };
    // The unit direction (x, y) between p[i] and the point `to` metres along the line, on piece k: from that point to
    // p[i], or from p[i] to it (`on`). False where the two are one.
    auto toward = [&](size_t i, size_t k, double to, bool on, double& x, double& y) {
        const double t = (to - at[k]) / (at[k + 1] - at[k]);
        const double bx = p[k].x + t * (double(p[k + 1].x) - p[k].x), by = p[k].y + t * (double(p[k + 1].y) - p[k].y);
        const double dx = on ? bx - p[i].x : p[i].x - bx, dy = on ? by - p[i].y : p[i].y - by;
        const double len = std::sqrt(dx * dx + dy * dy);
        x = dx / len;
        y = dy / len;
        return len > 0;
    };
    // a, the road kStepBase before p[i], and c, the road kStepBase after p[j]: false where the line does not reach
    // that far, or does not run straight there.
    auto before = [&](size_t i, double& x, double& y) {
        const double to = at[i] - kStepBase;
        if (to < 0) return false;
        size_t k = i;
        while (at[k] > to) --k;  // the piece that holds the point kStepBase back
        if (!toward(i, k, to, false, x, y)) return false;
        for (; k < i; ++k)
            if (!runs(k, x, y)) return false;
        return true;
    };
    auto after = [&](size_t j, double& x, double& y) {
        const double to = at[j] + kStepBase;
        if (to > at[n - 1]) return false;
        size_t k = j;
        while (at[k + 1] < to) ++k;  // the piece that holds the point kStepBase on
        if (!toward(j, k, to, true, x, y)) return false;
        for (size_t q = j; q <= k; ++q)
            if (!runs(q, x, y)) return false;
        return true;
    };
    struct Step {
        size_t i, j;
        double ax, ay, cx, cy, mx, my, side, run, mid, h;
    };
    // Whether p[i], p[j] is a lane step, c being the road after p[j]; s takes it.
    auto judge = [&](size_t i, size_t j, double cx, double cy, Step& s) {
        const double road = at[j] - at[i];
        if (road > kStepWithin) return false;
        const double vx = double(p[j].x) - p[i].x, vy = double(p[j].y) - p[i].y;
        // m lies within kStepTurn / 2 of c, so side lies within |v| times that angle (radians) of the side by c, and
        // |v| is road at most: a pair whose side by c is too far from a lane's width that way is none, whatever the
        // road before it.
        const double byC = std::fabs(cx * vy - cy * vx), slack = road * double(kStepTurn) * kDegToRad / 2.0;
        if (byC + slack < kStepSideLeast || byC - slack > kStepSideMost) return false;
        double ax = 0, ay = 0;
        if (!before(i, ax, ay) || ax * cx + ay * cy < turn) return false;
        const double len = std::sqrt((ax + cx) * (ax + cx) + (ay + cy) * (ay + cy)), mx = (ax + cx) / len,
                     my = (ay + cy) / len;
        const double side = mx * vy - my * vx, run = mx * vx + my * vy, wide = std::fabs(side);
        if (wide < kStepSideLeast || wide > kStepSideMost || !(run > 0) || wide < kStepSteep * run) return false;
        s = {i, j, ax, ay, cx, cy, mx, my, side, run, (at[i] + at[j]) / 2.0, 0.0};
        return true;
    };
    // A wider pair stepping the same way, and further.
    auto wider = [](const Step& w, const Step& s) {
        return w.side * s.side > 0 && std::fabs(w.side) > std::fabs(s.side) + kLineRepeat;
    };
    Step steps[kStepsMost];
    int found = 0;
    size_t from = 1;  // the first i a step may take: the step before's j
    for (size_t j = 2; j + 1 < n && found < kStepsMost; ++j) {
        double cx = 0, cy = 0;
        if (!after(j, cx, cy)) continue;
        Step s{};
        bool hit = false;
        for (size_t i = j - 1; i >= from && !hit && at[j] - at[i] <= kStepWithin; --i) hit = judge(i, j, cx, cy, s);
        if (!hit) continue;
        for (Step w{};;) {
            double nx = 0, ny = 0;
            if (s.j + 2 < n && after(s.j + 1, nx, ny) && judge(s.i, s.j + 1, nx, ny, w) && wider(w, s)) {
                s = w;
            } else if (s.i > from && judge(s.i - 1, s.j, s.cx, s.cy, w) && wider(w, s)) {
                s = w;
            } else {
                break;
            }
        }
        steps[found++] = s;
        from = j = s.j;
    }
    const double half = kStepEase / 2.0;
    for (int k = 0; k < found; ++k) {
        Step& s = steps[k];
        size_t q = s.i;  // the straight road before, then after; no further than half from mid is needed
        while (q > 0 && at[q] > s.mid - half && runs(q - 1, s.ax, s.ay)) --q;
        double h = std::min(half, s.mid - at[q]);
        q = s.j;
        while (q + 1 < n && at[q] < s.mid + half && runs(q, s.cx, s.cy)) ++q;
        h = std::min(h, at[q] - s.mid);
        if (k > 0) h = std::min(h, (s.mid - steps[k - 1].mid) / 2.0);
        if (k + 1 < found) h = std::min(h, (steps[k + 1].mid - s.mid) / 2.0);
        s.h = 2.0 * h >= kStepEaseLeast && h >= at[s.j] - at[s.i] ? h : 0.0;
    }
    size_t next = 0;  // in's first point not yet taken
    for (int k = 0; k < found; ++k) {
        const Step& s = steps[k];
        if (!(s.h > 0)) continue;
        ++e.eased;
        const double lo = s.mid - s.h, hi = s.mid + s.h;
        for (; next < n && at[next] < lo; ++next) lineAdd(out, p[next]);
        size_t seg = next > 0 ? next - 1 : 0;  // the piece the stretch's point lies on, as pointAlong finds it
        for (int q = 0;; ++q) {
            const double d = std::min(lo + q * double(kStepEvery), hi);
            while (seg + 2 < n && at[seg + 1] <= d) ++seg;
            const double t = std::min(std::max((d - at[seg]) / (at[seg + 1] - at[seg]), 0.0), 1.0);
            const V3 b = between(p[seg], p[seg + 1], t);
            const double across = s.mx * (double(b.y) - p[s.i].y) - s.my * (double(b.x) - p[s.i].x);
            const double f = d <= at[s.i] ? 0.0 : d >= at[s.j] ? 1.0 : std::min(std::max(across / s.side, 0.0), 1.0);
            const double u = (d - lo) / (hi - lo), shift = s.side * (u * u * (3.0 - 2.0 * u) - f);
            lineAdd(out, V3{float(b.x - s.my * shift), float(b.y + s.mx * shift), b.z});
            if (d >= hi) break;
        }
        while (next < n && at[next] <= hi) ++next;
    }
    for (; next < n; ++next) lineAdd(out, p[next]);
    e.found = found;
    for (int k = 0; k < found; ++k) {
        const Step& s = steps[k];
        if (s.mid < me) continue;
        e.side = s.side;
        e.run = s.run;
        e.ahead = s.mid - me;
        e.over = 2.0 * s.h;
        break;
    }
    return e;
}

// How far behind the car keepBehind keeps the route: a lane step's eased stretch beyond the step's middle, the step's
// own road and the road before it that easeSteps judges.
constexpr double kStepBehind = kStepEase / 2 + kStepWithin + kStepBase;  // 56 m
static_assert(kStepBehind >= kSmoothHalf * double(kSmoothStep), "keepBehind keeps what the smoothing needs too");

// The route behind the game's first point that the line ahead still needs. The game trims the route's first points as
// the car drives them. Smoothed without them, the line within kSmoothHalf steps of its new first point, where lie the
// arrows the car is coming up to, would change by as much as the smoothing cut a bend there by (a metre and a half and
// 45 degrees at a sharp corner), and those arrows would slide or be given up. And a lane step's points must stay until
// the car has left its eased stretch (easeSteps): without them the half of the stretch still ahead of the car would
// fall back to the step as found, under the arrows nearest the car. So the points the game dropped stay in front of
// the line it holds now, back to the last one kStepBehind or more behind the car, which is more than the smoothing
// needs (kArrowReadMax of them at most), and every arrow out, all of them ahead of the car, keeps the route around it.
// was: the line this made at the last tick; now: this tick's, as read. Only when the game has trimmed its route, now's
// first two points being two consecutive points of was's (or its first was's last); else the route was laid again,
// and nothing is kept.
inline void keepBehind(const RouteLine& was, const RouteLine& now, V3 car, RouteLine& out) {
    lineClear(out);
    out.whole = now.whole;
    const size_t n = was.pts.size();
    auto same = [](V3 a, V3 b) { return a.x == b.x && a.y == b.y && a.z == b.z; };
    auto goesOn = [&](size_t k) { return same(was.pts[k], now.pts[0]) && (k + 1 == n || same(was.pts[k + 1], now.pts[1])); };
    size_t k = n >= 2 && now.pts.size() >= 2 ? 0 : n;  // now's first point in was
    while (k < n && !goesOn(k)) ++k;
    if (k < n) {
        const double back = project(was, car).along - kStepBehind;
        size_t j = k;
        while (j > 0 && k - j < size_t(kArrowReadMax) && was.at[j] > back) --j;
        for (size_t i = j; i < k; ++i) lineAdd(out, was.pts[i]);
    }
    for (const V3& p : now.pts) lineAdd(out, p);
}

// The longest piece of the game's route seen in the routes read while the plugin was made: the route the smoothing
// needs, back to the last point kSmoothHalf steps or more behind the car, lies within that and one such piece behind
// it, and the line the arrows lie on begins no further back than that. keepBehind keeps more, for the lane steps,
// which the smoothing does not read.
constexpr float kRoutePieceMost = 28.f;
constexpr double kLineBehind = kSmoothHalf * double(kSmoothStep) + kRoutePieceMost;
// The most points of the line the arrows lie on: from kLineBehind behind the car to the longest reach and
// kArrowReadBeyond beyond it.
constexpr size_t kAheadPoints = smoothPoints(kLineBehind + kArrowReachMost + kArrowReadBeyond);

// The line the arrows lie on, made each tick: the route as read (now), with what keepBehind keeps of the one before (was:
// kept at the last tick; kept: this tick's, which stays as read, for keepBehind matches its points), its lane steps
// eased (easeSteps, into eased), smoothed (smoothLine) from kLineBehind behind the car, or the last kLineBehind of it
// when the car is beyond its end, to reach and kArrowReadBeyond beyond the car or the line's first point, whichever is
// further along. Returns what easeSteps found, measured along kept.
inline Eased lineAhead(const RouteLine& was, const RouteLine& now, V3 car, float reach, RouteLine& kept,
                       RouteLine& eased, RouteLine& out, std::vector<V3>& work) {
    keepBehind(was, now, car, kept);
    const Eased e = easeSteps(kept, kept.pts.size() >= 2 ? project(kept, car).along : 0.0, eased);
    const double me = eased.pts.size() >= 2 ? project(eased, car).along : 0.0;
    smoothLine(eased, out, work, std::min(me, lineLength(eased)) - kLineBehind,
               std::max(me, 0.0) + reach + kArrowReadBeyond);
    return e;
}

// ---- Lead Me Back ---------------------------------------------------------------------------------------------------
// The game moves its route to the car's lane a second or two after the car has changed lanes, and holds it in another
// lane where an exit comes up. With the Lane Changes row's Lead Me Back the arrows lie on a nudge line instead: the
// line ahead bent towards the car over the stretch nearest it. At the car it lies beside the route by the nudge's
// amount, which is never more than the car's own distance from the route less kNudgeFrom, and from there it leads back
// onto the route: the first few arrows start in front of the car and lead it onto the route, and every arrow beyond
// that stretch lies on the route. Nothing counts lanes or guesses a lane's width, and the amount changes continuously
// as the car moves. The nudge watch says how much, and over what stretch.
constexpr float kNudgeFrom = 1.f;  // the car nearer than this to the route: no nudge (it wanders that much in its lane)
// The most the line is bent aside: with the car kNudgeFrom + kNudgeMost (6 m, a lane and a half) from the route, from
// where the nudge falls away, to none with the car kNudgeGone from the route: it is on another road.
constexpr float kNudgeMost = 5.f, kNudgeGone = 8.f;
constexpr double kNudgeLeast = 0.01;  // metres: a nudge less than this is none, so that none is exact
// The line lies aside by the whole amount up to kNudgeFull ahead of the car (where the first arrow can lie), and leads
// back onto the route over kNudgeFor seconds of driving, within kNudgeBackLeast to kNudgeBackMost metres.
constexpr float kNudgeFull = kArrowFirst;
constexpr double kNudgeFor = 1.5;
constexpr float kNudgeBackLeast = 15.f, kNudgeBackMost = 40.f;
// The route turning less than kNudgeBendFree degrees over kNudgeBendOver metres of it, anywhere in the stretch: the
// whole nudge; more than kNudgeBend: none; between: in proportion.
constexpr float kNudgeBendOver = 10.f;
constexpr float kNudgeBendFree = 9.f, kNudgeBend = 12.f;
// The car driving within 15 degrees of the route's direction: the whole nudge; beyond 30: none (cosines); between: in
// proportion.
constexpr float kNudgeAlongFull = 0.966f, kNudgeAlongNone = 0.866f;
constexpr float kNudgeMoving = 2.f;            // metres a second: slower, which way the car drives is not known
constexpr double kNudgeSpeedTau = 0.5;         // seconds: the car's speed is smoothed over this
constexpr double kNudgeTickSpeedMost = 100.0;  // metres a second: a tick's speed counts as this much at most
constexpr float kJumpLeast = 2.5f, kJumpMost = 5.5f;  // the game's route moving sideways at the car by this much in one
                                                      // tick has jumped to another lane
static_assert(kStepSideLeast == kJumpLeast && kStepSideMost == kJumpMost, "a lane step is a lane as a jump is");

// What the nudge watch keeps from one tick to the next. A new one (when < 0) knows nothing yet.
struct NudgeWatch {
    V3 at;              // the car at the last tick,
    double when = -1;   // ...the time then (-1: a new watch),
    double speed = 0;   // ...its speed, smoothed over kNudgeSpeedTau,
    double side = 0;    // ...and how far to the left of the route it was (sideOf)
    double along = 1;   // the share of the nudge the car's direction leaves (kept while it is too slow to say)
    double bend = 1;    // ...and the share the route's turning ahead leaves: for the log
};

// The nudge, this tick: what nudgeLine bends the route by.
struct Nudge {
    double off;     // metres to the left the line lies beside the route at the car (negative: to the right); 0: none
    double full;    // the line lies aside by all of off up to this far ahead of the car along the route,
    double back;    // ...and is on the route again from this far ahead of it
    double jumped;  // the game's route jumped sideways at the car in this tick: this far to the left (negative: to the
                    // right); 0: it did not
};

// How far to the left of the line p lies (negative: to the right), square to the line at the point nearest to p, and
// that point's distance along the line and the line's direction there. Before the first point and beyond the last, to
// the end segment extended (the game trims the line's head to the car, so the car is often at or before the first
// point). Needs two points or more.
inline double sideOf(const RouteLine& l, V3 p, double* along, V3* dir) {
    const LineSpot s = project(l, p);
    const LinePoint q = pointAlong(l, s.along);
    if (along) *along = s.along;
    if (dir) *dir = q.dir;
    const double left = double(q.dir.x) * (double(p.y) - q.pos.y) - double(q.dir.y) * (double(p.x) - q.pos.x);
    if (s.first || s.last) return left;  // square to the end segment extended
    return left < 0 ? -s.off : s.off;    // at a corner's outside the nearest point is the corner itself
}

// The mean of two directions shorter than this (they point all but opposite ways) has no direction of its own.
constexpr double kTurnLeast = 0.001;

// The largest angle, in degrees, between the line's directions at two points `over` apart along it, both between from
// and to (within the line): the first taken every kSmoothStep from `from`, and the last pair ending at `to`, so that the
// angle grows smoothly as `to` moves on into a turn. The line's direction turns evenly from each piece's own, at the
// piece's middle, to the next one's, so that the angle has no step where a point passes from one piece to the next (at
// a smoothed corner one piece turns 5 degrees from the one before, more than the nudge's bend share takes to fall from
// all to none). 0 when that stretch is shorter than `over`, or not a number (the loop below would never end).
inline double turnWithin(const RouteLine& l, double from, double to, float over) {
    const size_t n = l.pts.size();
    from = std::max(from, 0.0);
    to = std::min(to, lineLength(l));
    if (n < 2 || !(to - from >= over)) return 0;
    size_t i = 0, j = 0;  // the pieces whose middles the two points last passed (or the first), found as they move on
    auto piece = [&](size_t k, double& x, double& y) {
        const double len = l.at[k + 1] - l.at[k];
        x = (double(l.pts[k + 1].x) - l.pts[k].x) / len;
        y = (double(l.pts[k + 1].y) - l.pts[k].y) / len;
    };
    auto middle = [&](size_t k) { return (l.at[k] + l.at[k + 1]) / 2.0; };
    auto dirAt = [&](size_t& k, double s) {
        while (k + 2 < n && middle(k + 1) <= s) ++k;
        double x = 0, y = 0;
        piece(k, x, y);
        if (k + 2 < n && s > middle(k)) {  // between this piece's middle and the next one's
            double x1 = 0, y1 = 0;
            piece(k + 1, x1, y1);
            const double u = (s - middle(k)) / (middle(k + 1) - middle(k)), mx = x + u * (x1 - x), my = y + u * (y1 - y);
            const double len = std::sqrt(mx * mx + my * my);
            if (len > kTurnLeast) {  // two pieces that point all but opposite ways: the first one's
                x = mx / len;
                y = my / len;
            }
        }
        return V3{float(x), float(y), 0.f};
    };
    double least = 1;  // the least cosine between the two directions
    for (double s = from;; s += kSmoothStep) {
        const double first = std::min(s, to - over);
        const V3 a = dirAt(i, first), b = dirAt(j, first + over);
        least = std::min(least, double(a.x) * b.x + double(a.y) * b.y);
        if (first >= to - over) break;
    }
    return std::acos(std::min(std::max(least, -1.0), 1.0)) * 180.0 / 3.14159265358979323846;
}

// What the car's distance from the route, a metres, leaves of the nudge: how far aside the line may be bent at most (a
// less kNudgeFrom, kNudgeMost at most), and the share of that left as the nudge falls away from kNudgeFrom + kNudgeMost
// to none at kNudgeGone. nudgeStep multiplies them by the bend's share and the direction's, and the plugin's log takes
// them to say why a nudge ended.
inline double nudgeAside(double a) { return std::min(std::max(a - kNudgeFrom, 0.0), double(kNudgeMost)); }
inline double nudgeGone(double a) {
    return std::min(std::max((kNudgeGone - a) / (kNudgeGone - (kNudgeFrom + kNudgeMost)), 0.0), 1.0);
}

// The nudge watch, once a tick while the arrows are wanted, with Lead Me Back and a route (the line ahead) of two
// points or more: how far the line the arrows lie on is bent aside at the car, and over what stretch (Nudge). The
// amount is the car's distance from the route less kNudgeFrom, kNudgeMost at most, falling away from kNudgeFrom +
// kNudgeMost to none at kNudgeGone, times the share the route's turning ahead leaves (a car cuts a junction's corner:
// that is not a lane change) and the share the car's direction leaves (a car that crosses the route, or drives against
// it, is not changing lanes along it), each share in proportion between its two limits: so it changes continuously as
// the car moves, is never more than the car's distance less kNudgeFrom, and is on the car's side. Which way the car
// drives is known only while it moves: standing or slow, the share it last left is kept. The stretch leads back over
// kNudgeFor seconds at the car's speed. The game's route jumping sideways at the car is reported (jumped). A new watch
// takes the car, the time and the side: no nudge, no jump.
inline Nudge nudgeStep(NudgeWatch& w, const RouteLine& route, V3 car, double now) {
    Nudge n{0, kNudgeFull, double(kNudgeFull) + kNudgeBackLeast, 0};
    if (route.pts.size() < 2) return n;
    double me = 0;  // the car's place along the route
    V3 dir{};
    const double side = sideOf(route, car, &me, &dir);
    if (w.when < 0) {  // a new watch
        w = NudgeWatch{};
        w.at = car;
        w.when = now;
        w.side = side;
        return n;
    }
    const double dt = now - w.when, mx = double(car.x) - w.at.x, my = double(car.y) - w.at.y, moved = std::sqrt(mx * mx + my * my);
    if (dt > 0) w.speed += (std::min(moved / dt, kNudgeTickSpeedMost) - w.speed) * (1.0 - std::exp(-dt / kNudgeSpeedTau));
    // The route jumped: the car's side of it changed by a lane, less what the car itself moved to the left.
    const double jump = w.side + (double(dir.x) * my - double(dir.y) * mx) - side;
    if (std::fabs(jump) >= kJumpLeast && std::fabs(jump) <= kJumpMost) n.jumped = jump;
    n.back = n.full + std::min(std::max(kNudgeFor * w.speed, double(kNudgeBackLeast)), double(kNudgeBackMost));
    const double turn = turnWithin(route, me, me + n.back, kNudgeBendOver);
    w.bend = std::min(std::max((kNudgeBend - turn) / (kNudgeBend - kNudgeBendFree), 0.0), 1.0);
    // Which way the car drives is known only when this tick's movement is that fast too: a car that has just stopped
    // still has a smoothed speed.
    if (w.speed >= kNudgeMoving && dt > 0 && moved / dt >= kNudgeMoving) {
        const double cosine = (double(dir.x) * mx + double(dir.y) * my) / moved;
        w.along = std::min(std::max((cosine - kNudgeAlongNone) / (kNudgeAlongFull - kNudgeAlongNone), 0.0), 1.0);
    }
    const double a = std::fabs(side), amount = nudgeAside(a) * nudgeGone(a) * w.bend * w.along;
    n.off = amount < kNudgeLeast ? 0.0 : std::copysign(amount, side);
    w.at = car;
    w.when = now;
    w.side = side;
    return n;
}

// The smoothstep u²(3 - 2u) falls at most this many times as steeply as a straight line from 1 to 0 would (at its
// middle).
constexpr double kSmoothstepSteepest = 1.5;
// With kNudgeMost over the shortest lead back the nudge line's direction differs from the route's by atan(1.5 * 5 / 15),
// 26.6 degrees, at most: within kSlideTurn, so that an arrow on it is never far for its bend alone.
constexpr double kNudgeSlopeMost = kSmoothstepSteepest * kNudgeMost / kNudgeBackLeast;
static_assert(kNudgeSlopeMost * kNudgeSlopeMost <= 1.0 / (double(kSlideTurn) * kSlideTurn) - 1.0,
              "the nudge line turns less than kSlideTurn from the route");

// The nudge line: each point of the route moved to its left by n.off times w, w being 1 up to n.full ahead of the car's
// place along the route (me), falling to 0 at n.back as a smoothstep (so that the line's direction has no corner), and
// 0 beyond, where the point is the route's own. A point's left is square to the direction from the point before it to
// the point after it (at an end: its one segment). Through lineAdd, whole carried. Allocates nothing once out holds the
// route's points.
inline void nudgeLine(const RouteLine& route, double me, const Nudge& n, RouteLine& out) {
    lineClear(out);
    const size_t count = route.pts.size();
    for (size_t i = 0; i < count; ++i) {
        const V3 a = route.pts[i > 0 ? i - 1 : 0], b = route.pts[i + 1 < count ? i + 1 : count - 1], p = route.pts[i];
        const double dx = double(b.x) - a.x, dy = double(b.y) - a.y, len = std::sqrt(dx * dx + dy * dy);
        const double ahead = route.at[i] - me, u = (ahead - n.full) / (n.back - n.full);
        const double w = ahead <= n.full ? 1.0 : ahead >= n.back ? 0.0 : 1.0 - u * u * (3.0 - 2.0 * u);
        const double left = len > 0 ? n.off * w / len : 0.0;
        lineAdd(out, V3{float(p.x - dy * left), float(p.y + dx * left), p.z});
    }
    out.whole = route.whole;
}

// How the arrows go to their places when the line they lie on moves (a lane change, the game laying its route again
// along the same road): not all at once, but as a domino that starts at the arrow nearest the car and runs away from
// it along the line, each arrow starting its slide when the domino's front reaches it. The front is measured from the
// car, so over the ground it runs at the car's speed and its own: it always pulls away.
struct SlideRule {
    double wait;   // seconds an arrow must have been off its place before it may start
    double speed;  // metres a second the domino's front runs ahead of the car; 0: no domino, every arrow starts at once
    double tau;    // the slide's time constant (kSlideTau's role)
};
constexpr SlideRule kSlideDomino{0.0, 200.0, kSlideTau};  // Lead Me Back, Quick Shift: 200 m of arrows in a second
constexpr SlideRule kSlideCalm{2.0, 30.0, 0.4};           // Slow Shift: a route that returns within 2 s moves nothing
constexpr SlideRule kSlideAtOnce{0.0, 0.0, kSlideTau};    // the hints
constexpr float kSlideTidy = 0.3f;  // while a domino runs, an arrow it has passed that is further than this from its
                                    // place slides too,
// ...unless it lies within this of the line's first point: there the smoothed line itself moves when its head does
// (after the game lays its route again nothing is kept behind the car, and the line's head is where the nearest arrows
// are).
constexpr double kSlideTidyFrom = kSmoothHalf * double(kSmoothStep) + 1.0;
constexpr float kAimAgain = 0.3f;  // a sliding arrow whose place has moved further than this from where its slide was
                                   // aimed is aimed again

struct PlacedArrow {
    V3 pos, dir;   // its place and the route's direction there; a slide changes them
    int prop;      // the caller's handle for the chevron that shows it
    int step;      // the fade step it shows
    bool sliding;    // on its way to its place on a route that moved
    double left;     // leaving arrows only: when it was given up,
    double fadeFor;  // ...and the seconds its fade out takes
    double offSince = -1;  // since when it has been further than kSlideFrom from its place without sliding; -1 while not
    V3 offAt{};            // ...and where that place lay then: once it lies further than kSlideFrom from there, the
                           // route has moved on, and the arrow is off anew (its wait starts again)
    bool reached = false;  // off, and the domino's front has come to it, but its aim was refused: it starts once it is
                           // aimed, and pulls the front back no more
    LinePoint aimed{};     // the place its slide was last aimed at (Props::aim)
    double speed = 0;      // while it slides: its speed as its last step ended, metres a second (0 while it does not)
    double laid = -std::numeric_limits<double>::infinity();  // when it was laid (long ago: it shows fully)
    int byFront = kFadeSteps;  // the arrows' only: the step the car's front, near it, gives it (fadeArrows)
};

// The point `left` metres to the left of p (negative: to the right), square to its direction, at its height and
// pointing as it does.
inline LinePoint besideLine(const LinePoint& p, double left) {
    return {{float(p.pos.x - left * p.dir.y), float(p.pos.y + left * p.dir.x), p.pos.z}, p.dir};
}

// How far to the left of the line (negative: to the right) the line's last arrow waits off its place, as holdArrows
// left it in this tick: it does not slide, it is off since some time (offSince; never one nearest one of the line's
// ends, nor one that has started), and it lies more than kSlideFrom to one side. 0: it does not wait so. along:
// its place along the line (as project gives it), whether it waits or not.
inline double waitsBeside(const PlacedArrow& last, const RouteLine& line, double* along) {
    const double left = sideOf(line, last.pos, along, nullptr);
    return !last.sliding && last.offSince >= 0 && std::fabs(left) > kSlideFrom ? left : 0.0;
}

// A car in the air: the game may hand another route for a moment as the car jumps (one starting far away), and the
// car's place on the route is not where it will land. While it is in the air, for kAirMost at most, a route that is
// elsewhere or gone is waited out (holdArrows, lineGone).
constexpr double kAirMost = 3.0;  // seconds in the air after which a route that is elsewhere is believed all the same
struct Air { double since = -1; };   // since when the car is in the air (-1: it is not)
// Whether the car is in the air and has been for kAirMost at most.
inline bool airStep(Air& a, bool inAir, double now) {
    if (!inAir) { a.since = -1; return false; }
    if (a.since < 0) a.since = now;
    return now - a.since <= kAirMost;
}

// What the arrows keep from one tick to the next.
struct ArrowRun {
    std::vector<PlacedArrow> arrows;   // on the route, in route order, nearest first
    std::vector<PlacedArrow> leaving;  // given up: fading out, then taken away
    double farSince = -1;              // since when the route is not where the arrows are, or away (-1: it is there);
                                       // in the air the wait starts anew in every tick
    double farFrom = -1;               // ...and since when it is so, the waits in the air included (-1: it is there)
    double last = -1;                  // the time of the last step (-1: none yet)
    // How far ahead of the car's place along the line the domino's front has come; infinite while none runs.
    double domino = std::numeric_limits<double>::infinity();
};

// How far the car's origin is short of the plane of an arrow at p, along the direction it points.
inline double aheadOf(const LinePoint& p, V3 car) {
    return (double(p.pos.x) - car.x) * p.dir.x + (double(p.pos.y) - car.y) * p.dir.y;
}
// The same for an arrow laid, along the direction it was laid in.
inline double aheadOf(const PlacedArrow& a, V3 car) { return aheadOf(LinePoint{a.pos, a.dir}, car); }

// ahead: how far the car's front is short of where the arrow goes. kFadeSteps from kArrowFade and more, falling with the
// distance, 0 there and past it.
inline int fadeStep(double ahead) {
    return int(std::ceil(std::min(std::max(ahead / kArrowFade, 0.0), 1.0) * kFadeSteps));
}
// The strength an arrow at that step shows: 0 at step 0, 1 fully shown.
inline float fadeShare(int step) { return float(step) / float(kFadeSteps); }
// The most a chevron laid `age` seconds ago shows: rising evenly to kFadeSteps over kFadeIn, and kFadeSteps from then
// on. Never 0, which is gone: a chevron shows from the tick it is laid in.
inline int inStep(double age) {
    if (!(age < kFadeIn)) return kFadeSteps;
    return std::max(1, int(std::ceil(std::max(age, 0.0) / kFadeIn * kFadeSteps)));
}

// Why the first far arrow of a tick is far (holdArrows): it lies further than kSlideMost from its place; the line there
// points more than 30 degrees away from it (kSlideTurn); its place lies on another level of the line; or it lies
// nearest one of the line's ends, and the end rule said it is far (AtEnd::Far).
enum class Far { None, Distance, Turn, Level, End };
// Why arrows were given up in a tick (holdArrows, for the log): the far tail, which goes once the line has been
// elsewhere for kRouteSettle, and the arrows given up alone, at once. One nearest one of the line's ends that the end
// rule gives up alone (AtEnd::GiveUp, the hints' rule; the arrows' never does) is counted in Held::gaveUp only.
struct GivenUp {
    Far reason = Far::None;  // why the first far arrow of the tick is far (None: there is none),
    double farBy = 0;        // ...how far it lies from its place (flat, metres),
    double farAhead = 0;     // ...and how far ahead of the car it lies, along the line
    int tail = 0;            // the far tail's arrows given up in this tick, from that one on
    int landed = 0;          // arrows given up alone: one that would land on the arrow before it (kSlideApart),
    int unmoved = 0;         // ...and one whose chevron the props object could not move
};

struct ArrowTick {
    int passed, distant, placed;  // arrows the car passed, arrows left far behind, arrows laid
    int hidden;                   // every arrow taken off the road: those two kinds, and the leaving ones that ended
    int sliding;                  // arrows on their way to their place on the route after this tick
    int off;                      // arrows further than kSlideFrom from their place in this tick, waiting or sliding (Held)
    double offFrom, offTo;        // ...how far ahead of the car along the line the nearest and the farthest of them lie,
    double offMost;               // ...and the furthest one of them is from its place
    int gaveUp;                   // arrows given up this tick: they fade out over kCrossFade, then go
    int trimmed;                  // arrows given up at the far end, their place more than a spacing beyond the reach
                                  // (not in gaveUp, nor in given: the route did not change)
    bool noRoute;                 // fewer than two route points
    bool starved;                 // a place went unfilled: the props object could not lay an arrow there
    int beside;                   // arrows of `placed` laid beside the line, in line with its last arrow, which waits
                                  // off its place,
    double besideLeft;            // ...and how far to the left of the line (negative: to the right); 0 with none
    int refilled;                 // arrows of `placed` laid before the first one: the car backed up
    bool stacked;                 // the line passes over or under the car: its place is taken on its own level
    bool otherLevel;              // the first far arrow's place lies on another level of the line (Held),
    double levelBy;               // ...this much above the arrow (negative: below)
    GivenUp given;                // why arrows were given up, and the first far arrow is far (Held)
    double rodeOut;               // a wait for the route that ended in this tick with the arrows kept (the route is
                                  // back), having lasted longer than kRouteSettle (the car was in the air): how long it
                                  // lasted; else 0 (Held)
};

// The props object carries out what is decided: hide(handle) takes an arrow off the road and frees its handle,
// fade(handle, step) changes how much of it shows, aim(handle, LinePoint) finds what the arrow will lie on where it is
// about to slide to, or returns false when it cannot in this tick, move(handle, LinePoint, share) lays it at a new place
// and direction, share being the share of the way that was left which this step closes (1 in the step that arrives), or
// returns false when it cannot, place(LinePoint, &handle) lays an arrow there, or returns false when it cannot.

// Both lists taken off the road at once, and the run as new: for every way off, and when the game has lost chevrons.
template <class Props>
int recycleArrows(ArrowRun& run, Props& props) {
    for (const PlacedArrow& a : run.arrows) props.hide(a.prop);
    for (const PlacedArrow& a : run.leaving) props.hide(a.prop);
    const int n = int(run.arrows.size() + run.leaving.size());
    run.arrows.clear();
    run.leaving.clear();
    run.farSince = run.farFrom = run.last = -1;
    run.domino = std::numeric_limits<double>::infinity();
    return n;
}

// An arrow off the route's list and onto the leaving one, from `now`, to fade out over fadeFor.
inline void giveUp(ArrowRun& run, PlacedArrow a, double now, double fadeFor = kCrossFade) {
    a.left = now;
    a.fadeFor = fadeFor;
    run.leaving.push_back(a);
}

// Every arrow on the route given up at once: for a new spacing or size, to fade out while new ones are laid, and over
// kIdleFade while the arrows are not wanted. With them goes the domino that ran over them.
inline void giveUpAll(ArrowRun& run, double now, double fadeFor = kCrossFade) {
    for (const PlacedArrow& a : run.arrows) giveUp(run, a, now, fadeFor);
    run.arrows.clear();
    run.domino = std::numeric_limits<double>::infinity();
}

// The line the arrows lie on has moved under them, but perhaps by less than kSlideFrom at each (Lead Me Back: the
// game's route jumping a lane to the car, whose nudge had bent the arrows nearest it most of the way there; or the nudge
// ending, which leaves the arrows of its stretch where its line lay, or a little behind it by their slides' lag, held
// closely no more), so that the step that held them against it found none off, and started no domino: one starts at
// the car, unless one runs, and in the steps that follow takes along every arrow it passes that lies more than
// kSlideTidy from its place (holdArrows). With none such, it ends in the next step.
inline void startDomino(ArrowRun& run) {
    if (std::isinf(run.domino)) run.domino = 0;
}

inline double flatDot(V3 a, V3 b) { return double(a.x) * b.x + double(a.y) * b.y; }

// Fading over the kArrowFade before the car's origin comes within nose of the arrow's plane, from the front: the first
// arrow that the front's rule shows fully, and showed fully before, ends that rule, every one after it being taken to
// be further on. Round a bend that comes back towards the car one may not be: it keeps the step the rule last gave it
// (byFront) until the rule reaches it again, which keeps the arrows round a hairpin shown though the car's origin has
// crossed their planes. Each arrow shows the lesser of that step and what its fade in allows (inStep), at the time
// `now`; the rule keeps its own step apart from the one shown, so that arrows fading in do not stretch it over the
// whole line. The props object is told a step only when it changes.
template <class Props>
void fadeArrows(std::vector<PlacedArrow>& arrows, V3 car, double nose, double now, Props& props) {
    bool front = true;  // still among the arrows the car's front is near
    for (PlacedArrow& a : arrows) {
        if (front) {
            const int nearFront = fadeStep(aheadOf(a, car) - nose);  // not `near`: windows.h makes that a macro
            front = !(nearFront == a.byFront && nearFront == kFadeSteps);
            a.byFront = nearFront;
        }
        const int step = std::min(a.byFront, inStep(now - a.laid));
        if (step != a.step) props.fade(a.prop, step);
        a.step = step;
    }
}

// One step of an arrow's slide to q, d metres away (flat), dt seconds after the step before. It eases in and out: the
// step covers what its speed, rising by kSlideGain a second at most from the speed it had as its last step ended (from
// rest when it did not slide), covers in dt, but no more than the share 1 - e^(-dt / tau) of the way that is left, and
// no less than what kSlideLeast covers in dt. The easing in's step takes half the rise its speed makes in dt (the speed
// rising evenly over it), so that the slide's course is the same at any frame rate. z goes by the same share of the
// way, and its direction turns by it, kept flat. Within kOnLine of q it takes it exactly, and the slide ends, its speed
// 0; else its speed is the easing in's as the step ends, or the easing out's (what is left, over tau), kSlideLeast at
// least. The arrow takes its new place only once the props object has moved its chevron there, told the share this step
// closes (1 in the step that arrives); false when it could not, and the arrow is then as it was, where its chevron
// still is.
template <class Props>
bool slideArrow(PlacedArrow& a, const LinePoint& q, double d, double dt, double tau, Props& props) {
    if (!(dt > 0)) {  // no time has passed: nothing moves
        a.sliding = true;
        return true;
    }
    PlacedArrow b = a;
    const double v0 = a.sliding ? a.speed : 0.0;            // from rest, unless it slides already
    const double ease = d * (1.0 - std::exp(-dt / tau));    // the easing out
    const double gain = (v0 + kSlideGain * dt / 2) * dt;    // the easing in
    const double step = std::max(std::min(ease, gain), kSlideLeast * dt);
    const double f = d > kOnLine ? std::min(1.0, step / d) : 1.0;
    b.sliding = (1.0 - f) * d > kOnLine;
    b.speed = !b.sliding  ? 0.0
              : gain < ease ? v0 + kSlideGain * dt
                            : std::max((1.0 - f) * d / tau, double(kSlideLeast));
    if (!b.sliding) {
        b.pos = q.pos;
        b.dir = q.dir;
    } else {
        b.pos = {float(a.pos.x + f * (double(q.pos.x) - a.pos.x)), float(a.pos.y + f * (double(q.pos.y) - a.pos.y)),
                 float(a.pos.z + f * (double(q.pos.z) - a.pos.z))};
        const double x = a.dir.x + f * (double(q.dir.x) - a.dir.x), y = a.dir.y + f * (double(q.dir.y) - a.dir.y);
        const double len = std::sqrt(x * x + y * y);  // kSlideTurn keeps the two directions well apart from opposite
        b.dir = {float(x / len), float(y / len), 0.f};
    }
    const bool same = b.pos.x == a.pos.x && b.pos.y == a.pos.y && b.pos.z == a.pos.z && b.dir.x == a.dir.x && b.dir.y == a.dir.y;
    if (!same && !props.move(a.prop, LinePoint{b.pos, b.dir}, b.sliding ? f : 1.0)) return false;
    a = b;
    return true;
}

// The time since the run's last step, at most kStepMost (0 for its first step), and now its last.
inline double stepGap(ArrowRun& run, double now) {
    const double dt = run.last < 0 ? 0.0 : std::min(std::max(now - run.last, 0.0), kStepMost);
    run.last = now;
    return dt;
}

// The leaving arrows: each shows the lesser of the step its own rule gives it (shown) and what is left of its fade
// (fadeFor), and goes at 0. Returns how many went.
template <class Props, class Shown>
int fadeLeaving(ArrowRun& run, double now, Shown shown, Props& props) {
    int hidden = 0;
    size_t n = 0;
    for (PlacedArrow& a : run.leaving) {
        const double share = std::min(std::max(1.0 - (now - a.left) / a.fadeFor, 0.0), 1.0);
        const int step = std::min(shown(a), int(std::ceil(share * kFadeSteps)));
        if (step == 0) {
            props.hide(a.prop);
            ++hidden;
            continue;
        }
        if (step != a.step) props.fade(a.prop, step);
        a.step = step;
        run.leaving[n++] = a;
    }
    run.leaving.erase(run.leaving.begin() + std::ptrdiff_t(n), run.leaving.end());
    return hidden;
}

// No line to hold the arrows against: from farSince on, which stays set while there is none, and once that has lasted
// kRouteSettle, every arrow is given up. Until then nothing is. While airborne (airStep) the wait starts anew in every
// tick, so that the arrows go only once there has been no line for kRouteSettle after the car is down again (or
// kAirMost is over). Returns how many were given up.
inline int lineGone(ArrowRun& run, bool airborne, double now) {
    if (run.farSince < 0) run.farSince = run.farFrom = now;
    if (airborne) run.farSince = now;
    if (now - run.farSince < kRouteSettle) return 0;
    const int n = int(run.arrows.size());
    giveUpAll(run, now);
    return n;
}

// What becomes of an arrow whose nearest point on the line it is held against is one of the line's ends: it stays where
// it is, it is far (it and every arrow after it), or it alone is given up at once.
enum class AtEnd { Stay, Far, GiveUp };

struct Held {
    int gaveUp;             // arrows given up
    int off;                // arrows further than kSlideFrom from their place, waiting or sliding,
    double offFrom, offTo;  // ...how far ahead of the car the nearest and the farthest of them lie,
    double offMost;         // ...and the furthest one of them is from its place
    bool otherLevel;        // the first far arrow's place lies on another level of the line,
    double levelBy;         // ...this much above the arrow (negative: below)
    GivenUp given;          // why arrows were given up (of gaveUp), and the first far arrow is far
    double rodeOut;         // a wait for the line that ended with the arrows kept, if it lasted longer than
                            // kRouteSettle: how long it lasted; else 0
};

// The arrows held against a line, in their order along it, me being the car's place along it: an arrow lies its place's
// `along` less me ahead of the car. One between the line's ends that lies within kSlideFrom of its place there (the
// line's point nearest to it) stays as it is. One further off is off (since offSince, anew when its place moves on by
// more than kSlideFrom): once that has lasted rule.wait it is due, and it slides to its place when the domino's front
// reaches it, so that a route that moves over a lane or two takes the arrows across, one after another from the car
// outwards, rather than laying them again. The front moves on rule.speed * dt first; a due arrow nearer than it pulls
// it back to itself and that much beyond (only the first due arrow can), which starts a domino at the nearest arrow the
// route moved; the front is kept while an arrow slides, or a due one or one it takes along waits, and is infinite
// otherwise. With rule.speed 0 there is no domino: every due arrow starts at once. While a domino runs, it takes along
// an arrow it has passed that lies more than kSlideTidy from its place, and more than kSlideTidyFrom along the line
// (one that is all but on its place after the route jumped to the car whose nudge had bent it most of the way there, or
// one of the nudge's stretch as the nudge ends; startDomino starts a domino for such arrows when none is off). An arrow
// starts only once props.aim has found what it will lie on where it slides to; refused, it waits as it was and tries
// again in the next tick, and pulls the front back no more. A sliding arrow whose place has moved more than kAimAgain
// from where it was aimed is aimed again; refused, it slides on towards where it was aimed, and tries again in the next
// tick. Aimed again at a place further than kSlideFrom from the one before (its place leapt), it starts its slide anew
// from rest (PlacedArrow::speed). One whose place is too far, or where the line points another way, is far, whether it
// waits or slides: it and every arrow after it are the far tail, untouched, and go once the line has been elsewhere for
// kRouteSettle (farSince), so that a route the game recalculates for a moment changes nothing. So is one between the
// line's ends when the line has no point on its level near it (project): it is never moved to a storey above or below,
// nor kept there as on its place (otherLevel and levelBy say where that place lies). While airborne (airStep) the far
// tail's wait starts anew in every tick, so that it goes only once the line has stayed elsewhere for kRouteSettle after
// the car is down again (or kAirMost is over); a wait that ends with the line back and arrows kept, having lasted
// longer than kRouteSettle (since farFrom), is said in rodeOut. One that would land on the arrow before it,
// or whose chevron the props object cannot move, is given up at once as it starts or slides, rather than left where the
// route was. One nearest one of the line's ends is never moved there (the end segments extended are not the road):
// atEnd(LineSpot) says what becomes of it. A kept, waiting or sliding arrow is copied down to `kept`; the first far one
// ends the judging. Arrows laid at the far end while the line's last arrow waits off its place are laid in line with
// it, and wait as it does (stepArrows), so that the domino takes them across in their turn.
// tight: the stretch ahead of the car, along the line, whose arrows are held closely (0: none), where the line moves all
// the time rather than in a jump (Lead Me Back's). An arrow there, and more than kSlideTidyFrom along the line (nearer
// its first point the smoothed line itself moves), is near: it is off once it lies further than kOnLine from its place,
// and is then due at once, whatever the rule's wait, and starts at once, whatever the domino's front, which it neither
// pulls back nor keeps running while it waits or slides. So it follows its place closely, by the slide's own law: onto
// it whenever it lies more than kOnLine away while the place moves slower than kSlideLeast, and in every tick, about
// the place's speed times tau behind it, while it moves faster. It is aimed only once its place has moved more than
// kAimAgain from where it was last aimed, not at every start. The far rule, landing on the arrow before it and the ends
// are as for every arrow, and so are the counts in Held, which are of the arrows further than kSlideFrom from their
// place.
template <class Props, class EndRule>
Held holdArrows(ArrowRun& run, const RouteLine& line, double me, const SlideRule& rule, double tight, float spacing, double dt,
                bool airborne, double now, EndRule atEnd, Props& props) {
    constexpr double kNone = std::numeric_limits<double>::infinity();
    Held h{0, 0, kNone, -kNone, 0.0, false, 0.0, {}, 0.0};
    std::vector<PlacedArrow>& arrows = run.arrows;
    const bool domino = rule.speed > 0;
    const bool tidying = domino && run.domino < kNone;  // a domino runs since an earlier tick
    double front = run.domino + rule.speed * dt;        // infinite while none runs
    bool runsOn = false;                                // an arrow that is not near slides, or a due one or one the
                                                        // domino takes along has not started
    double prevAlong = -kNone;
    auto farIs = [&](Far why, double by, double ahead) {  // the first far arrow: why, how far off its place and ahead
        h.given.reason = why;
        h.given.farBy = by;
        h.given.farAhead = ahead;
    };
    size_t kept = 0, i = 0;
    for (; i < arrows.size(); ++i) {
        PlacedArrow& a = arrows[i];
        const LineSpot s = project(line, a.pos);
        if (!s.level && !s.first && !s.last) {  // its place lies on another level: far
            h.otherLevel = true;
            h.levelBy = double(pointAlong(line, s.along).pos.z) - a.pos.z;
            farIs(Far::Level, s.off, s.along - me);
            break;
        }
        if (s.first || s.last) {
            const AtEnd end = atEnd(s);
            if (end == AtEnd::Far) {
                farIs(Far::End, s.off, s.along - me);
                break;
            }
            if (end == AtEnd::GiveUp) {
                giveUp(run, a, now);
                ++h.gaveUp;
                continue;
            }
            // Never moved at an end: one whose slide an end overtakes stops where it is, and one off waits no more.
            a.sliding = a.reached = false;
            a.speed = 0;
            a.offSince = -1;
        } else {
            const LinePoint q = pointAlong(line, s.along);
            const double d = flatDist(a.pos, q.pos), ahead = s.along - me;
            const bool closely = tight > 0 && ahead <= tight && s.along > kSlideTidyFrom;  // near: held closely
            const bool off = !a.sliding && d > (closely ? kOnLine : kSlideFrom);
            const bool along = flatDot(q.dir, a.dir) >= kSlideTurn;
            if ((off || a.sliding) && (d > kSlideMost || !along)) {
                farIs(d > kSlideMost ? Far::Distance : Far::Turn, d, ahead);
                break;
            }
            if (!off) a.reached = false;
            if (!off && !a.sliding) a.offSince = -1;
            if (off && (a.offSince < 0 || flatDist(q.pos, a.offAt) > kSlideFrom)) {
                a.offSince = now;
                a.offAt = q.pos;
                a.reached = false;
            }
            const bool due = off && (closely || now - a.offSince >= rule.wait);
            if (due && domino && !a.reached && !closely) front = std::min(front, ahead + rule.speed * dt);
            // Never a near arrow: one that is not off lies within kOnLine of its place, well within kSlideTidy.
            const bool tidy = tidying && !off && !a.sliding && along && d > kSlideTidy && s.along > kSlideTidyFrom;
            const bool starts = (due && (!domino || closely || ahead <= front)) || (tidy && ahead <= front);
            bool waits = due || tidy;  // due, or one the domino takes along, and not started
            if (starts || a.sliding) {
                // Given up alone, at once: it would land on the arrow before it, or its chevron could not be moved.
                if (s.along < prevAlong + kSlideApart * spacing) {
                    giveUp(run, a, now);
                    ++h.gaveUp;
                    ++h.given.landed;
                    continue;
                }
                // A near arrow is aimed only once its place has moved more than kAimAgain from where it was last aimed
                // (one never aimed was aimed at the origin), as a sliding one is: it starts again every tick it is off.
                const bool need = (starts && !closely) || flatDist(q.pos, a.aimed.pos) > kAimAgain;
                const bool aimed = need && props.aim(a.prop, q);
                if (aimed) {
                    // A place that leapt (the game's route jumping to the car while it followed the nudge, or back
                    // while it still slid) starts the slide anew from rest.
                    if (a.sliding && flatDist(q.pos, a.aimed.pos) > kSlideFrom) a.speed = 0;
                    a.aimed = q;
                }
                if (starts && need && !aimed) {
                    a.reached = due && !closely;
                } else {
                    a.offSince = -1;
                    a.reached = waits = false;
                    const LinePoint to = need && !aimed ? a.aimed : q;
                    if (!slideArrow(a, to, flatDist(a.pos, to.pos), dt, rule.tau, props)) {
                        giveUp(run, a, now);
                        ++h.gaveUp;
                        ++h.given.unmoved;
                        continue;
                    }
                    // Where it was aimed, but its place is not: it slides on, to be aimed again in the next tick.
                    if (!a.sliding && flatDist(a.pos, q.pos) > kOnLine) a.sliding = true;
                }
            }
            if (d > kSlideFrom) {
                ++h.off;
                h.offFrom = std::min(h.offFrom, ahead);
                h.offTo = std::max(h.offTo, ahead);
                h.offMost = std::max(h.offMost, d);
            }
            runsOn = runsOn || (!closely && (a.sliding || waits));
        }
        prevAlong = s.along;
        arrows[kept++] = a;
    }
    run.domino = domino && runsOn ? front : kNone;
    arrows.erase(arrows.begin() + std::ptrdiff_t(kept), arrows.begin() + std::ptrdiff_t(i));
    if (kept == arrows.size()) {
        // Arrows left: kept. None (given up for no line, or all passed): nothing to say.
        if (run.farSince >= 0 && !arrows.empty() && now - run.farFrom > kRouteSettle) h.rodeOut = now - run.farFrom;
        run.farSince = run.farFrom = -1;
        return h;
    }
    if (run.farSince < 0) run.farSince = run.farFrom = now;
    if (airborne) run.farSince = now;
    if (now - run.farSince >= kRouteSettle) {
        for (size_t k = kept; k < arrows.size(); ++k) giveUp(run, arrows[k], now);
        h.given.tail = int(arrows.size() - kept);
        h.gaveUp += h.given.tail;
        arrows.erase(arrows.begin() + std::ptrdiff_t(kept), arrows.end());
        run.farSince = run.farFrom = -1;
    }
    return h;
}

// One tick at the time `now`, in seconds. line: this tick's route; empty when there is none. car: its origin. spacing:
// metres along the route between neighbours. reach: how far ahead of the car along the route an arrow is laid at most
// (one more than a spacing beyond it goes). nose: how far ahead of the car's origin an arrow is gone (goneAt).
// airborne: the car is in the air (airStep): a route that is elsewhere or gone is waited out until it is down again
// (holdArrows, lineGone); arrows given up alone, passed or left far behind go as on the ground.
//
// The arrows on the route are held against this tick's line, nearest first (holdArrows): a lane change moves the line
// of arrows across rather than laying it again, and arrows the route left go once it has been elsewhere for
// kRouteSettle, as every arrow does after that long with no route, so that a route the game recalculates for a moment
// changes nothing. An arrow that goes that way is given up: it fades out over kCrossFade while new ones are laid on the
// new route. At the line's ends, one is far when offRoute says that the route changed. rule: how the arrows go to their
// places when the line moves (SlideRule). tight: the stretch ahead of the car whose arrows are held closely (holdArrows;
// 0: none).
template <class Props>
ArrowTick stepArrows(ArrowRun& run, const RouteLine& line, const SlideRule& rule, double tight, V3 car, float spacing,
                     float reach, double nose, bool airborne, double now, Props& props) {
    ArrowTick r{};
    const double dt = stepGap(run, now);
    // A leaving arrow never shows more than it did: one given up while it fades in fades out from what it showed.
    auto leavingShows = [&](const PlacedArrow& a) { return std::min(a.step, fadeStep(aheadOf(a, car) - nose)); };
    r.hidden = fadeLeaving(run, now, leavingShows, props);
    // Passed: the car's origin has come within nose of the arrow's plane. From the front of the order only, so arrows
    // further on, round a bend that comes back towards the car, stay.
    std::vector<PlacedArrow>& arrows = run.arrows;
    size_t n = 0;
    while (n < arrows.size() && aheadOf(arrows[n], car) - nose <= 0) props.hide(arrows[n++].prop);
    arrows.erase(arrows.begin(), arrows.begin() + std::ptrdiff_t(n));
    r.passed = int(n);
    // Left far behind, anywhere in the order: the car has gone elsewhere, and they are out of sight.
    n = 0;
    for (size_t i = 0; i < arrows.size(); ++i) {
        if (flatDist(arrows[i].pos, car) <= kArrowFar) {
            arrows[n++] = arrows[i];
            continue;
        }
        props.hide(arrows[i].prop);
        ++r.distant;
    }
    arrows.erase(arrows.begin() + std::ptrdiff_t(n), arrows.end());
    r.hidden += r.passed + r.distant;
    auto sliding = [&] { return int(std::count_if(arrows.begin(), arrows.end(), [](const PlacedArrow& a) { return a.sliding; })); };
    if (line.pts.size() < 2) {
        r.noRoute = true;
        r.gaveUp = lineGone(run, airborne, now);
        fadeArrows(arrows, car, nose, now, props);
        r.sliding = sliding();
        return r;
    }
    const double lead = flatDist(car, line.pts[0]);
    const LineSpot me = project(line, car);
    const Held h = holdArrows(run, line, me.along, rule, tight, spacing, dt, airborne, now,
                              [&](const LineSpot& s) { return offRoute(s, line.whole, lead) ? AtEnd::Far : AtEnd::Stay; }, props);
    r.gaveUp = h.gaveUp;
    r.off = h.off;
    r.offFrom = h.offFrom;
    r.offTo = h.offTo;
    r.offMost = h.offMost;
    r.stacked = me.stacked;
    r.otherLevel = h.otherLevel;
    r.levelBy = h.levelBy;
    r.given = h.given;
    r.rodeOut = h.rodeOut;
    // The line's ends follow the car, while no far tail waits in the way. The far end comes back with a car that backs
    // up: the last arrow is given up once its place lies more than a spacing beyond the reach. Placing lays up to the
    // reach, so the spacing between the two keeps an arrow from being laid and taken in turn; driving forward or
    // standing, nothing is taken, but for the few laid while the car was over ground that rises ahead (its place then
    // lies up to kLevelNear on: project), which go when it is down again.
    if (run.farSince < 0) {
        while (!arrows.empty() && project(line, arrows.back().pos).along > me.along + reach + spacing) {
            giveUp(run, arrows.back(), now);
            arrows.pop_back();
            ++r.trimmed;
        }
        // The near end, which lays before the far end, as it is what the driver looks at (the two share kArrowPlaceMax
        // a tick): arrows are laid before the first one, on the line a whole spacing apart, down to where a fresh line
        // would start, kArrowFirst ahead of the car's origin both along the line and by the arrow's plane; the first
        // place short of that ends it (no gaps). The car's front takes an arrow whose plane comes within the nose,
        // which is half a metre or more short of kArrowFirst, so one laid here is not taken in the next tick, and a car
        // rocking at the edge does not lay and take one in turn. Driving forward the first arrow lies at most the nose
        // and a spacing ahead: none is laid here.
        if (!arrows.empty()) {
            const double from = std::max(me.along + kArrowFirst, 0.0);
            double at = project(line, arrows.front().pos).along - spacing;
            for (; r.placed < kArrowPlaceMax && at >= from; at -= spacing) {
                const LinePoint p = pointAlong(line, at);
                if (aheadOf(p, car) < kArrowFirst) break;
                int prop = -1;
                if (!props.place(p, &prop)) {
                    r.starved = true;
                    break;
                }
                arrows.insert(arrows.begin(), PlacedArrow{p.pos, p.dir, prop, kFadeSteps, false, 0.0, 0.0});
                arrows.front().laid = now;
                // Not shown fully by the front's rule before (fadeArrows), so that the rule does not end at it but
                // goes on to the arrows after it, which it may have dimmed while they were the nearest.
                arrows.front().byFront = 0;
                ++r.placed;
                ++r.refilled;
            }
        }
        // The far end's placing: beyond the farthest arrow, or from kArrowFirst ahead of the car's origin when there is
        // none, up to the reach or the line's end; never before the line's first point, nor where the far rule would
        // take the arrow again at once.
        // The line's last arrow waits beside the line (a lane change: the domino has not come to it, or the rule's wait
        // is not over): a new one is laid in line with it, as far to that side of its own place, and waits as it does,
        // off since the same time, so that it is due when that one is and the domino takes it across in its turn. So
        // no arrow appears on the new route beside the end of a line that still lies where the route was.
        double lastAlong = 0;
        const double left = arrows.empty() ? 0.0 : waitsBeside(arrows.back(), line, &lastAlong);
        const double since = arrows.empty() ? -1.0 : arrows.back().offSince;
        double at = arrows.empty() ? me.along + kArrowFirst : lastAlong + spacing;
        at = std::max(at, 0.0);
        const double end = std::min(me.along + reach, lineLength(line));
        for (; r.placed < kArrowPlaceMax && at <= end; at += spacing) {
            const LinePoint p = pointAlong(line, at);
            if (flatDist(p.pos, car) > kArrowFar) break;
            const LinePoint to = left != 0 ? besideLine(p, left) : p;
            int prop = -1;
            if (!props.place(to, &prop)) {
                r.starved = true;
                break;
            }
            arrows.push_back({to.pos, to.dir, prop, kFadeSteps, false, 0.0, 0.0});
            arrows.back().laid = now;
            if (left != 0) {
                arrows.back().offSince = since;
                arrows.back().offAt = p.pos;
                ++r.beside;
                r.besideLeft = left;
            }
            ++r.placed;
        }
    }
    // After placing, so that an arrow laid shows its step from the tick it is laid in.
    fadeArrows(arrows, car, nose, now, props);
    r.sliding = sliding();
    return r;
}

// ---- which of the game's routes the arrows follow -----------------------------------------------------------------------
// The game keeps each route in a slot of its own: slot 0 holds the route to the player's waypoint, slot 1 the route to a
// mission's objective, and in a race slot 1 holds the race's whole course and slot 2 the way from the car to the next
// checkpoint. The plugin says which slots hold a route it may follow (one the game plans from the car); of those the
// arrows follow the waypoint's first, as the player's own choice, then the others from the highest slot down, as the
// game's own lookup of its top route goes. The game empties a slot for a moment each time it plans that route anew, so
// the arrows go over to a slot that comes later in that order only once the one they follow has held no route for
// kSlotFallAfter; one that comes earlier takes over at once.
constexpr int kRouteSlots = 4;                         // the game's route slots
constexpr int kSlotOrder[kRouteSlots] = {0, 3, 2, 1};  // the order they are preferred in
constexpr double kSlotFallAfter = 2.0;                 // seconds
constexpr float kSlotNear = 50.f;  // a route other than the waypoint's is followed only when its first point lies this
                                   // near the car (flat, metres): a race's whole course starts at its start line

inline int slotRank(int k) { return k == 0 ? 0 : kRouteSlots - k; }  // a slot's place in kSlotOrder

struct SlotChoice {
    int followed = -1;  // the slot the arrows follow (-1: none since the start)
    double held = -1;   // when it last held a route they may follow
};

// The slot to follow at the time `now`, `usable` holding a bit for each slot (1 << k) that holds a route the arrows may
// follow: the first of those in kSlotOrder when it comes no later than the one followed, or when that one has held none
// for kSlotFallAfter; else, and while none is usable, the one followed (slot 0 when none has been yet), which then has no
// route to follow. A clock lower than the one the followed slot last held a route at counts as it holding one now, so
// that a clock that starts again lower cannot keep the arrows from another slot for good.
inline int routeSlot(SlotChoice& c, unsigned usable, double now) {
    int best = -1;
    for (int k : kSlotOrder)
        if (usable >> k & 1u) {
            best = k;
            break;
        }
    if (best < 0) return std::max(c.followed, 0);
    if (c.held > now) c.held = now;
    if (c.followed < 0 || slotRank(best) <= slotRank(c.followed) || now - c.held >= kSlotFallAfter) {
        c.followed = best;
        c.held = now;
    }
    return c.followed;
}

// ---- when the arrows are not wanted -------------------------------------------------------------------------------------
// The rows Only In A Vehicle and Fade When Stopped say when the arrows are not wanted: on foot, or once what they follow
// has stood still for the Fade When Stopped row's seconds (`after`; 0: never). Then the plugin gives every arrow and
// hint up at once, to fade out over kIdleFade (a calm fade, not kCrossFade's swap), and steps both runs with nothing to
// lie on, so nothing is laid until they are wanted again.
constexpr double kIdleFade = 1.0;  // seconds an arrow given up because the arrows are not wanted takes to fade out
// The Fade When Stopped row's range: seconds of standing still after which the arrows are not wanted.
constexpr int kIdleAfterDefault = 10, kIdleAfterLeast = 2, kIdleAfterMost = 30;
constexpr float kIdleRoom = 1.5f;  // staying this near (flat, metres) where the standing began is standing still: a car
                                   // rocking on its springs stands still, one creeping on in a queue does not

// The watch for standing still.
struct Idle {
    V3 at;              // where the standing began
    double since = -1;  // when it began (-1: no watch yet)
    bool idle = false;  // it has lasted `after` (idleStep)
};

// One step of the watch at the time `now`, what the arrows follow being at pos: whether it has stood still for `after`
// seconds (never with `after` 0 or less). A move further than kIdleRoom from where the standing began ends it at once,
// and a new watch starts there, as one does at the first step. The plugin runs no step while the game is paused, and
// starts a new watch after a pause.
inline bool idleStep(Idle& w, V3 pos, double now, double after) {
    if (w.since < 0 || flatDist(pos, w.at) > kIdleRoom) w = Idle{pos, now, false};
    w.idle = after > 0 && now - w.since >= after;
    return w.idle;
}

// A stretch in which the plugin's step did not run: no tick came (the game held up, or not drawing), or the step
// returned early (no player, no route read). The watches' clocks are stale after it: the first step after it moves them
// on by it, as a pause does tick by tick, and starts a new watch for standing still, so that the stretch is neither
// standing still nor time the wave ran.
constexpr double kGapMost = 1.0;  // seconds: a longer time since the step last ran through, or was paused, is a gap
// The gap before a step at `now`, `last` being when the step last ran through or was paused (negative: never): the
// time since then when that is more than kGapMost, else 0.
inline double gapBefore(double last, double now) { return last >= 0 && now - last > kGapMost ? now - last : 0.0; }

// ---- hints: dimmer arrows where a later part of the route passes near the car -------------------------------------------
// When a later part of the route, beyond the arrows ahead, passes near the car (the other side of a divided road that the
// route comes back on), that stretch gets chevrons of its own: hints, dimmer than the arrows, pointing the way the route
// runs there, showing more the nearer they are. They are a second ArrowRun, held against the stretch as the arrows are
// against their line. How near: `within`, metres, which the caller hands in (the Route Preview row's): a hint
// shows at its fullest within it, falling to nothing kNearBand beyond it, and there is none beyond that.
constexpr int kNearWithinDefault = 60, kNearWithinLeast = 20, kNearWithinMost = 150;  // the row's range, whole metres
constexpr float kNearBand = 20.f;    // metres beyond `within` over which a hint falls to nothing
constexpr float kNearDim = 0.5f;     // a hint's strength at its fullest, as a share of an arrow's
constexpr float kNearClear = 3.f;    // no hint this close to the line ahead: there the arrows already are
constexpr int kNearMost = 26;        // hints at most (with kArrowMost: every chevron record there is)
constexpr int kNearPlaceMax = 2;     // hints laid in one tick at most
constexpr int kNearPoints = 64;      // route points in a stretch at most
constexpr double kNearScan = 0.2;    // seconds between two looks along the whole route
constexpr float kNearKeep = 5.f;     // the stretch the hints lie on stays theirs unless another part of the route comes
                                     // this much nearer the car: the route's points lie up to 28 m apart, so the
                                     // distance to the nearest of them rises and falls by a few metres as the car drives

// The points of a route that lineAdd would keep, in order, each handed to f(point, path length lineAdd would give it,
// its number among those kept) until f returns false.
template <class F>
void walkRoute(const std::vector<V3>& route, F f) {
    double at = 0;
    const V3* last = nullptr;
    int k = 0;
    for (const V3& p : route) {
        if (last) {
            const double d = flatDist(*last, p);
            if (d <= kLineRepeat) continue;
            at += d;
        }
        last = &p;
        if (!f(p, at, k++)) return;
    }
}

// The part of the route, further along it than `from`, that passes nearest the car: the point nearest the car of those
// further along than from, grown both ways in turn over neighbours that are further along than from and within the
// hints' reach of the car too (within + kNearBand), kNearPoints in all at most, and one more point at each end so that
// it reaches beyond that distance. At the low end that point is the route's point at from (on the segment that crosses
// it) when it lies at or before from: the line ahead owns everything up to there. False, and out empty, when no point
// further along than from lies within that reach, or the stretch has fewer than two points. along: where on the route
// its point nearest the car lies. was: the stretch the last look found, which the hints lie on (not out): a point
// within the reach that lies on it (within kArrowOffRoute) counts kNearKeep nearer than it is, so that two parts of the
// route about as near as each other do not take turns, each turn giving every hint up. start: where on the route its
// first point lies (the route's path length there, as lineAdd gives it), so that it can be smoothed as part of the
// route (smoothLine). A point more than kLevelSame above or below the car is not near it, however near it lies flat: so
// no stretch is found on a storey above or below, and a stretch ends where the route climbs out of the car's level. On
// a grade steeper than about 3 % a stretch is shorter than the reach each way for it; accepted.
inline bool nearStretch(const std::vector<V3>& route, V3 car, double from, float within, RouteLine& out,
                        double* along = nullptr, const RouteLine* was = nullptr, double* start = nullptr) {
    const double reach = double(within + kNearBand);
    lineClear(out);
    auto kept = [&](V3 p) { return was && was->pts.size() >= 2 && project(*was, p).off <= kArrowOffRoute; };
    auto level = [&](V3 p) { return std::fabs(double(p.z) - car.z) <= kLevelSame; };  // on the car's level
    int best = -1;
    double bestKey = std::numeric_limits<double>::infinity(), bestOff = bestKey, bestAt = 0;
    walkRoute(route, [&](V3 p, double at, int k) {
        const double off = flatDist(p, car);
        if (!(at > from) || !level(p) || off - kNearKeep >= bestKey) return true;  // not nearer, even counted as kept
        const double key = off <= reach && kept(p) ? off - kNearKeep : off;
        if (key < bestKey) {
            best = k;
            bestKey = key;
            bestOff = off;
            bestAt = at;
        }
        return true;
    });
    if (best < 0 || bestOff > reach) return false;
    // The neighbours that could belong to it: the unbroken runs of them just before it and just after it.
    auto inside = [&](V3 p, double at) { return at > from && flatDist(p, car) <= reach && level(p); };
    int before = 0, after = 0;
    walkRoute(route, [&](V3 p, double at, int k) {
        if (k < best) {
            before = inside(p, at) ? before + 1 : 0;
            return true;
        }
        if (k == best) return true;
        if (!inside(p, at)) return false;
        ++after;
        return true;
    });
    int lo = 0, hi = 0;  // taken before and after it, one each way in turn, leaving room for the two ends
    while (lo + hi + 1 < kNearPoints - 2 && (lo < before || hi < after)) {
        if (lo < before) ++lo;
        if (hi < after && lo + hi + 1 < kNearPoints - 2) ++hi;
    }
    const int first = best - lo - 1, last = best + hi + 1;
    bool cut = false;  // the low end's point lies at or before from: the point at from takes its place
    V3 low{};
    double lowAt = 0, startAt = 0;
    walkRoute(route, [&](V3 p, double at, int k) {
        if (k < first) return true;
        if (k == first && at <= from) {
            cut = true;
            low = p;
            lowAt = at;
            return true;
        }
        if (cut) {  // as pointAlong works it out
            lineAdd(out, between(low, p, (from - lowAt) / (at - lowAt)));
            startAt = from;
            cut = false;
        } else if (out.pts.empty()) {
            startAt = at;
        }
        lineAdd(out, p);
        return k < last;
    });
    if (out.pts.size() < 2) {
        lineClear(out);
        return false;
    }
    if (along) *along = bestAt;
    if (start) *start = startAt;
    return true;
}

// The step a hint shows at this distance from the car: kNearDim of an arrow's full step within `within`, falling to 0
// at within + kNearBand and beyond.
inline int nearStep(double dist, float within) {
    const double share = std::min(std::max((double(within + kNearBand) - dist) / kNearBand, 0.0), 1.0);
    return int(std::ceil(kNearDim * share * kFadeSteps));
}

// How far along the route the hints' part of it begins (nearStretch's from), with the car `me` along the line ahead:
// where the arrows end, at the reach, but never nearer than within + kNearBand. Up to there the route's own way on lies
// within that of the car wherever the road runs straight, and hints there would only carry the arrows on, dimmer.
inline double nearFrom(double me, float reach, float within) {
    return me + std::max(double(reach), double(within + kNearBand));
}

// The hints' spacing, metres along their stretch: the arrows' (`spacing`), or as near it as kNearMost hints can cover
// the hints' range at. A straight stretch through the range is at most 2 (within + kNearBand) long, so kNearMost hints
// at that gap reach both of its ends, and the run does not end while it still shows.
inline float nearSpacing(float spacing, float within) {
    return std::max(spacing, 2.f * (within + kNearBand) / float(kNearMost - 1));
}

// Whether p lies beside the line ahead where the arrows are: within kNearClear of it, on its level, between aheadFrom
// (the car's place along it) and aheadTo (where the arrows end), not off one of its ends. The line goes on behind the
// car (keepBehind keeps the route there for the smoothing), and no arrow lies there.
inline bool besideAhead(const RouteLine& ahead, double aheadFrom, double aheadTo, V3 p) {
    if (ahead.pts.size() < 2) return false;
    const LineSpot s = project(ahead, p);
    return s.level && !s.first && !s.last && s.along >= aheadFrom && s.along <= aheadTo && s.off <= kNearClear;
}

struct NearTick {
    int placed;    // hints laid
    int hidden;    // hints taken off the road: out of range, and leaving ones that ended
    int gaveUp;    // hints given up: they fade out over kCrossFade, then go
    bool starved;  // a place went unfilled: the props object could not lay a hint there
};

// One tick of the hints at the time `now`, with the same props object as the arrows'. stretch: the part of the route
// they lie on (nearStretch); empty when there is none. ahead: the line the arrows lie on, possibly empty, and aheadTo how
// far along it they reach; they lie from the car's place along it on. car: its origin. within: how near (nearStep).
// spacing: metres along the stretch between neighbours (nearSpacing).
//
// A hint shows nearStep of its distance from the car (less while it fades in: inStep), and goes as soon as that step of
// its distance is 0: hints are never passed, and kArrowFar does not apply to them. They are held against the stretch as
// the arrows are against their line (holdArrows), except at its ends: one beyond either end by more than kArrowOffRoute
// is given up alone, at once (the stretch moved on, or the line ahead reached it), as is one beside the line ahead,
// where the arrows are. With no stretch for kRouteSettle every hint is given up. New ones are laid while no far tail
// waits, kNearPlaceMax a tick and kNearMost in all at most: with none out, first at the stretch's point nearest the
// car; then, in the same tick too, a spacing before the first and after the last, on the stretch, where they would show
// and not beside the line ahead; so the list stays in route order.
template <class Props>
NearTick stepNear(ArrowRun& run, const RouteLine& stretch, const RouteLine& ahead, double aheadTo, V3 car, float within,
                  float spacing, double now, Props& props) {
    NearTick r{};
    const double dt = stepGap(run, now);
    auto shown = [&](const PlacedArrow& a) { return nearStep(flatDist(a.pos, car), within); };
    // A leaving hint never shows more than it did: the step of its distance rises as the car comes nearer.
    r.hidden = fadeLeaving(run, now, [&](const PlacedArrow& a) { return std::min(a.step, shown(a)); }, props);
    // Every hint shows the step of its distance, or less while it fades in (inStep); done last, after placing, so that
    // a new hint shows its step from the tick it is laid in.
    std::vector<PlacedArrow>& hints = run.arrows;
    auto show = [&] {
        for (PlacedArrow& a : hints) {
            const int step = std::min(shown(a), inStep(now - a.laid));
            if (step != a.step) props.fade(a.prop, step);
            a.step = step;
        }
    };
    // Out of range: it already shows nothing.
    size_t n = 0;
    for (size_t i = 0; i < hints.size(); ++i) {
        if (shown(hints[i]) > 0) {
            hints[n++] = hints[i];
            continue;
        }
        props.hide(hints[i].prop);
        ++r.hidden;
    }
    hints.erase(hints.begin() + std::ptrdiff_t(n), hints.end());
    if (stretch.pts.size() < 2) {
        r.gaveUp = lineGone(run, false, now);
        show();
        return r;
    }
    r.gaveUp = holdArrows(run, stretch, project(stretch, car).along, kSlideAtOnce, 0.0, spacing, dt, false, now,
                          [](const LineSpot& s) { return s.off <= kArrowOffRoute ? AtEnd::Stay : AtEnd::GiveUp; }, props).gaveUp;
    // Beside the line ahead: the arrows have reached it.
    const double aheadFrom = ahead.pts.size() >= 2 ? project(ahead, car).along : 0.0;
    n = 0;
    for (size_t i = 0; i < hints.size(); ++i) {
        if (!besideAhead(ahead, aheadFrom, aheadTo, hints[i].pos)) {
            hints[n++] = hints[i];
            continue;
        }
        giveUp(run, hints[i], now);
        ++r.gaveUp;
    }
    hints.erase(hints.begin() + std::ptrdiff_t(n), hints.end());
    // Placing, while no far tail waits in the way. A place off the stretch, one where the hint would not show and one
    // beside the line ahead are no places for one.
    if (run.farSince < 0) {
        const double len = lineLength(stretch);
        auto lay = [&](double at, bool front) {
            if (r.starved || r.placed >= kNearPlaceMax || int(hints.size()) >= kNearMost || at < 0 || at > len) return;
            const LinePoint p = pointAlong(stretch, at);
            if (nearStep(flatDist(p.pos, car), within) < 1 || besideAhead(ahead, aheadFrom, aheadTo, p.pos)) return;
            int prop = -1;
            if (!props.place(p, &prop)) {
                r.starved = true;
                return;
            }
            PlacedArrow& a = *hints.insert(front ? hints.begin() : hints.end(),
                                           PlacedArrow{p.pos, p.dir, prop, kFadeSteps, false, 0.0, 0.0});
            a.laid = now;
            ++r.placed;
        };
        if (hints.empty()) lay(std::min(std::max(project(stretch, car).along, 0.0), len), false);
        if (!hints.empty()) lay(project(stretch, hints.front().pos).along - spacing, true);
        if (!hints.empty()) lay(project(stretch, hints.back().pos).along + spacing, false);
    }
    show();
    return r;
}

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

// The ground at height z with that normal, for an arrow pointing along dir (flat, unit length). Level when the normal
// is no road's.
inline Ground groundFrom(float z, V3 normal, V3 dir) {
    if (!roadNormal(normal)) return {z, 0.f, 0.f};
    const double nx = normal.x, ny = normal.y;
    return {z, float(-(nx * dir.x + ny * dir.y) / normal.z), float(-(nx * dir.y - ny * dir.x) / normal.z)};
}

// The ground for an arrow where the probe found no road, and none under its run's arrows either (groundBorrowed):
// level, kNoGroundLift over the route's height there. A chevron that far up cannot be told from one on the road at the
// distance where the road is not there yet, and one in the road cannot be seen.
inline Ground groundLifted(float routeZ) { return {routeZ + kNoGroundLift, 0.f, 0.f}; }

// The ground share of the way from a to b, in its height and in both slopes; b itself from share 1 on.
inline Ground groundToward(Ground a, Ground b, double share) {
    if (share >= 1.0) return b;
    auto mix = [share](float from, float to) { return float(from + share * (double(to) - from)); };
    return {mix(a.z, b.z), mix(a.along, b.along), mix(a.across, b.across)};
}

// An arrow laid where the probe found no road takes its ground from the arrows of its run under which the probe found
// it, until the probe finds its own: the road's height less the route's differs less between neighbours than along the
// whole road, and the road's slope under one arrow is near that under the next.
constexpr float kBorrowLift = 0.02f;   // a borrowed ground lies this far over what the neighbours say
constexpr float kBorrowAgain = 0.01f;  // a chevron on a borrowed ground is laid anew only when what it would borrow now
                                       // differs by more than this from what it lies on, in metres of height or in
                                       // either slope

// An arrow of a run as borrowing needs it: its place and direction, the ground it lies on less the route's height there
// (a chevron record's `lies`), and whether a probe found that ground.
struct GroundAt {
    V3 pos, dir;
    Ground lies;
    bool found;
};

// g, the slopes of a plane as an arrow pointing along `from` has them, as one pointing along `to` has them (both flat,
// unit length); z as it is. The plane's gradient on the map is along * from + across * right(from), right(d) being
// (d.y, -d.x) as in groundFrom; the slopes for `to` are its dot products with `to` and with right(to).
inline Ground groundTurned(Ground g, V3 from, V3 to) {
    const double gx = double(g.along) * from.x + double(g.across) * from.y;
    const double gy = double(g.along) * from.y - double(g.across) * from.x;
    return {g.z, float(gx * to.x + gy * to.y), float(gx * to.y - gy * to.x)};
}

// The ground, less the route's height, for an arrow at p pointing along dir under which no road was found, borrowed
// from the n arrows of its run in `run` under which it was (`found`; any other is skipped, the arrow itself among them
// if it is in the list). Of those, the two nearest p by flat distance, d1 <= d2: each one's ground turned to dir
// (groundTurned), and the two mixed in height and in both slopes, the nearer weighing d2 / (d1 + d2) and the other d1 /
// (d1 + d2) (the nearer alone when both lie at p); one alone: its ground turned to dir; either way kBorrowLift higher.
// None: level and kNoGroundLift over the route, as groundLifted lays it. The list's order matters only between entries
// that lie equally far from p (a hint may join its list at either end). Allocates nothing.
inline Ground groundBorrowed(V3 p, V3 dir, const GroundAt* run, size_t n) {
    const GroundAt* nearest[2] = {nullptr, nullptr};
    double d[2] = {0, 0};
    for (size_t i = 0; i < n; ++i) {
        if (!run[i].found) continue;
        const double di = flatDist(p, run[i].pos);
        if (!nearest[0] || di < d[0]) {
            nearest[1] = nearest[0];
            d[1] = d[0];
            nearest[0] = &run[i];
            d[0] = di;
        } else if (!nearest[1] || di < d[1]) {
            nearest[1] = &run[i];
            d[1] = di;
        }
    }
    if (!nearest[0]) return {kNoGroundLift, 0.f, 0.f};
    Ground g = groundTurned(nearest[0]->lies, nearest[0]->dir, dir);
    if (nearest[1]) {
        const double sum = d[0] + d[1];
        g = groundToward(g, groundTurned(nearest[1]->lies, nearest[1]->dir, dir), sum > 0 ? d[0] / sum : 0.0);
    }
    g.z += kBorrowLift;
    return g;
}

// Whether a differs from b by more than `by` in its height or in either slope.
inline bool groundDiffers(Ground a, Ground b, float by) {
    return std::fabs(a.z - b.z) > by || std::fabs(a.along - b.along) > by || std::fabs(a.across - b.across) > by;
}

// The game's race chevron, as the route arrows show it. Handed no rotation of its own, it points along the request's x
// and its thin side is the request's y. Its size is one number, the Size row's.
constexpr float kChevronSizeDefault = 2.f;                        // the row's default (the race gives its rows 3)
constexpr float kChevronSizeLeast = 1.f, kChevronSizeMost = 5.f;  // the row's range
constexpr float kChevronHalfThick = 0.043f;  // half the chevron's thin side at size 1
constexpr float kChevronHalfLong = 0.225f;   // half its length the way it points, at size 1
constexpr int kChevronTiltMost = 80;         // degrees: the Tilt row's most; 0, its least and its default, is flat on the road
// A fresh line of arrows starts half a metre or more beyond where the longest car believed in takes the largest arrow
// away, so that its first arrow is not taken away in the tick after it is laid by a car that moves less than that in a
// tick (30 m/s at 60 frames a second).
static_assert(kArrowFirst - (kNoseMost + kChevronHalfLong * kChevronSizeMost) >= 0.5f, "the first arrow is laid beyond the car's front");

// How far ahead of the car's origin, with its front that far ahead, an arrow of that size is gone (stepArrows' nose):
// the front and half the chevron's length, so that it is gone as the front reaches its near end.
inline double goneAt(float front, float size) { return double(front) + double(kChevronHalfLong) * size; }

struct ChevronPose {
    V3 at;       // the model's middle
    V3 x, y, z;  // where its own x (the way it points), y (its thin side) and z point: unit length, x cross y = z
};

// ---- the Line style (local, not upstream) -----------------------------------------------------------------------------
// The game draws a chevron whose transform's axes are longer or shorter than 1 stretched by as much (seen on
// 2026-12-20). The Line lays the arrows as ever, one a spacing apart, but draws each as a piece from its place to the
// next arrow's (linePiece): stretched along that chord and narrowed to the line's width; its tilt is 0. A piece laid
// along its own direction, centred on its place, ran straight on past a bend by up to half its length and crossed the
// next (screenshot of 2026-12-20, at twice the spacing); along the chord the pieces meet at the arrows' places.
// A chevron's rear is a notch about a third of its length deep, and its front a point (screenshot of 2026-12-20, at
// 1.15 of the spacing: thin forked strokes with gaps): only the stretch from the notch's apex to the point is solid
// across its middle. So a piece is that much longer than its chord and set back by half the notch, so that its solid
// stretch covers the chord and kChordCover more, half of it into each neighbour.
constexpr double kLineWidthLeast = 0.05, kLineWidthMost = 0.60, kLineWidthDefault = 0.15;  // metres (doubles: the row steps on them exactly)
constexpr float kChevronWide = 0.7f;    // the chevron's width at size 1 (README: about 1.4 m at size 2)
constexpr float kChevronNotch = 1.f / 3.f;  // the rear notch's depth as a share of the chevron's length
constexpr float kChordCover = 1.1f;     // the solid stretch of a piece as a share of its chord
constexpr double kChordMost = 2.5;      // spacings: a next arrow further off than this is not joined (a gap in the run)
constexpr double kChordLeast = 0.2;     // metres: nor one closer than this (no direction to take)
constexpr int kLineSwellDefault = 150, kLineSwellMost = 10000;  // the Swell row: percent the pulse widens a piece by
constexpr double kLineSwellShare = 0.35;  // ... over this share of the wave's period after its pulse, easing back
// A piece's chevron length for a chord of `chord` metres.
inline float pieceLength(double chord) { return float(chord) * kChordCover / (1.f - kChevronNotch); }
// The piece the arrow at p (pointing along dir) draws: to the next arrow's place q along the chord between them, or,
// with no next one (or one not to be joined: kChordMost, kChordLeast), a spacing on along its own direction. Its
// middle (z: half way between the two places' heights), its direction (flat, unit length) and its chevron's length.
struct LinePiece {
    V3 at{}, dir{};
    float length = -1.f;  // -1: none worked out
};
inline LinePiece linePiece(V3 p, V3 dir, const V3* q, int spacing) {
    V3 to{p.x + dir.x * float(spacing), p.y + dir.y * float(spacing), p.z};
    double dx = double(to.x) - p.x, dy = double(to.y) - p.y;
    if (q) {
        const double qx = double(q->x) - p.x, qy = double(q->y) - p.y, d = std::sqrt(qx * qx + qy * qy);
        if (d >= kChordLeast && d <= kChordMost * spacing) {
            to = *q;
            dx = qx;
            dy = qy;
        }
    }
    const double chord = std::sqrt(dx * dx + dy * dy);
    LinePiece r;
    r.dir = {float(dx / chord), float(dy / chord), 0.f};
    r.length = pieceLength(chord);
    const double back = double(kChevronNotch) * r.length / 2;  // the solid stretch's middle lies this far ahead of the chevron's
    r.at = {float((double(p.x) + to.x) / 2 - r.dir.x * back), float((double(p.y) + to.y) / 2 - r.dir.y * back),
            float((double(p.z) + to.z) / 2)};
    return r;
}
// What the chevron's x (its length) and z (its width) are multiplied by: 1 and 1 for arrows. length: the piece's
// (pieceLength); gain: the pulse's width (lineSwell, shockSwell), 1 without one.
struct LineScale { float along = 1.f, across = 1.f; };
inline LineScale lineScale(bool line, float size, float length, float width, float gain) {
    if (!line || !(size > 0.f)) return {};
    return {length / (2.f * kChevronHalfLong * size), width * gain / (kChevronWide * size)};
}

// A chevron on the road at p, pointing along dir (flat, unit length), on that ground. The road is taken as the plane
// through the ground's height under p with its slopes, at most kArrowSlopeMax the way the chevron points and
// kArrowRollMax across it. Flat (tilt 0), the chevron's x follows the first, its z (its width, to the right) the second,
// and its y is square to the road. Tilted, it leans back about its width by that many degrees, its tip up. Its middle
// is over p, as high as puts its lowest edge (its underside when flat, its rear edge when tilted) kArrowClear over the
// road.
inline ChevronPose chevronPose(V3 p, V3 dir, Ground g, float size, float tiltDeg) {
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
    const double below = (double(kChevronHalfLong) * sa + double(kChevronHalfThick) * ca) * size;
    const double mid = g.z + kArrowClear + below / l;
    return {{p.x, p.y, float(mid)},
            {float(x[0]), float(x[1]), float(x[2])},
            {float(y[0]), float(y[1]), float(y[2])},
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
// The race's wave along a row: icon i pulses once a period, `step` seconds after icon i - 1. This is how many pulses it
// is due by time t (the game's own sum, read from its code: floor((t - step * i) / period), and -1 before its time).
constexpr double kPulseStep = 0.1, kPulsePeriod = 1.0;  // read from a live row
inline int pulseCount(double t, int i, double step = kPulseStep, double period = kPulsePeriod) {
    const double x = t - step * i;
    return x < 0 ? -1 : int(std::floor(x / period));
}
constexpr int kPulseWave = 10;  // the race's arrows from one wave front to the next: kPulsePeriod / kPulseStep

// The route arrows' wave has the race's kPulseWave arrows from one front to the next with Steady and Follows Speed.
// With Follows Music, while its beat holds (beatHeld), it has its own: kMusicWaveLength from one front to the next
// whatever the spacing, musicWave arrows, the nearest whole number of spacings to it and never fewer than the race's.
constexpr int kMusicWaveLength = 100;  // metres
constexpr int musicWave(int spacing) { return std::max((2 * kMusicWaveLength + spacing) / (2 * spacing), kPulseWave); }
// A chevron's place in the wave is kept modulo kPhaseRing, which every wave's arrows divide (the race's, and
// Follows Music's at every spacing): so a place taken modulo any wave's arrows (wavePulses) runs on unbroken where the
// ring wraps, and a run's places need not be given anew when the wave's length changes.
constexpr int kPhaseRing = [] {
    int ring = kPulseWave;
    for (int s = kArrowSpacingLeast; s <= kArrowSpacingMost; ++s) ring = std::lcm(ring, musicWave(s));
    return ring;
}();
static_assert([] {
    for (int s = kArrowSpacingLeast; s <= kArrowSpacingMost; ++s)
        if (kPhaseRing % musicWave(s) != 0) return false;
    return kPhaseRing % kPulseWave == 0;
}(), "every wave's arrows divide the ring of places");

// A chevron whose place in the wave is not known yet (fillPhases).
constexpr int kNoPhase = -1;
// The places in the wave (0 to kPhaseRing - 1) of a run laid in route order, phase[0] to phase[n - 1], so that the wave
// runs along it the way the route runs: each that is kNoPhase takes the place after the one before it, or, before the
// first that is known, the place before the one after it (modulo kPhaseRing); with none known the first takes place 0.
// Places that are known are never changed.
inline void fillPhases(int* phase, int n) {
    int first = 0;
    while (first < n && phase[first] == kNoPhase) ++first;
    if (first == n) {
        if (n == 0) return;
        phase[0] = 0;
        first = 0;
    }
    for (int i = first - 1; i >= 0; --i) phase[i] = (phase[i + 1] + kPhaseRing - 1) % kPhaseRing;
    for (int i = first + 1; i < n; ++i)
        if (phase[i] == kNoPhase) phase[i] = (phase[i - 1] + 1) % kPhaseRing;
}

// The time from one arrow's pulse to the next's in a wave of `arrows` from one front to the next (kPulseStep in the
// race's), and how many pulses an arrow of place `phase` in that wave is due by the wave's clock: pulseCount's, with
// the place taken modulo the wave's arrows. With kPulseWave arrows that is the race's wave.
inline double pulseStep(int arrows) { return kPulsePeriod / arrows; }
inline int wavePulses(double clock, int phase, int arrows) {
    return pulseCount(clock, phase % arrows, pulseStep(arrows));
}
// The Line's width a piece of place `phase` has from the wave as its clock stands: 1 + percent/100 as its pulse comes,
// easing back to 1 (a square fall) over kLineSwellShare of the period, then 1 until its next pulse. It pulses where
// wavePulses counts one: at clock step * (phase mod arrows), modulo the period.
inline float lineSwell(double clock, int phase, int arrows, int percent) {
    if (phase < 0 || arrows <= 0 || percent <= 0) return 1.f;
    double since = std::fmod(clock - pulseStep(arrows) * (phase % arrows), kPulsePeriod);
    if (since < 0) since += kPulsePeriod;
    const double left = 1.0 - since / (kLineSwellShare * kPulsePeriod);
    return left > 0 ? float(1.0 + percent / 100.0 * left * left) : 1.f;
}

// The route arrows' wave has a clock of its own, which wavePulses is asked with, and `step`, the time it takes from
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

// ---- the music as it sounds (local) -----------------------------------------------------------------------------------
// The game's beat (Beat, below) is that of the game's own track for the station. A station that plays other music (the
// Custom Radio plugin's own songs) keeps the beat of the track it stands in for: 121.5 a minute all through two songs of
// other tempos (log of 2026-12-20). So the Line follows what can be heard instead: the sound the game puts out, taken
// back (route_probe.cpp: WASAPI loopback of the default output), its bass band, and its onsets: a kick or a bass note
// that rises well above the last half second's level. Each onset sends a swell out along the line from the car
// (shockSwell), and Beat Colours steps on onsets.
struct Biquad {
    double b0 = 1, b1 = 0, b2 = 0, a1 = 0, a2 = 0, z1 = 0, z2 = 0;
    double run(double x) {
        const double y = b0 * x + z1;
        z1 = b1 * x - a1 * y + z2;
        z2 = b2 * x - a2 * y;
        return y;
    }
};
// RBJ's low-pass and high-pass at f Hz, Q 1/sqrt(2), for a rate of `rate` samples a second.
inline Biquad biquad(double f, double rate, bool high) {
    const double w = 2.0 * 3.14159265358979323846 * f / rate, c = std::cos(w), alpha = std::sin(w) / std::sqrt(2.0);
    const double a0 = 1 + alpha, k = high ? (1 + c) / 2 : (1 - c) / 2;
    Biquad q;
    q.b0 = k / a0;
    q.b1 = (high ? -(1 + c) : 1 - c) / a0;
    q.b2 = k / a0;
    q.a1 = -2 * c / a0;
    q.a2 = (1 - alpha) / a0;
    return q;
}
constexpr double kEarLow = 40, kEarHigh = 150;  // Hz: the bass band, where kicks and bass notes are
constexpr double kEarHop = 0.005;               // seconds of sound per energy reading
constexpr double kEarFastTau = 0.015, kEarSlowTau = 0.5, kEarPeakTau = 6.0;  // seconds: the three levels' memories
constexpr double kEarQuietShare = 0.04;         // an onset rises above this share of the loudest of late (peak)
constexpr double kEarSilence = 1e-7;            // ...and above this mean square at all (full scale is 1)
constexpr double kEarGap = 0.18;                // seconds: the least time from one onset to the next
constexpr double kEarRise = 1.1;                // ...and the fast level rises by this factor in its hop: a sound that
                                                // holds (a tone the slow level has yet to catch up with) is no onset
constexpr int kEarSensitivityLeast = 25, kEarSensitivityMost = 200, kEarSensitivityDefault = 100;  // percent
// The fast level over the slow one an onset needs: 1.8 at 100 %, 1.4 at 200 %, 4.2 at 25 %.
inline double earThreshold(int sensitivity) {
    return 1.0 + 0.8 * 100.0 / std::max(sensitivity, kEarSensitivityLeast);
}
// The music's tone, for Beat Colours on the music heard: how much treble there is against bass (the level above
// kToneHigh Hz over that below kToneLow Hz, in decades, each smoothed over kToneTau), placed within the range it has
// spanned of late (each end easing back towards it over kToneRangeTau): 0 the darkest of late, 1 the brightest. With a
// range under kToneRangeLeast (a steady sound, the start) it is 0.5.
constexpr double kToneLow = 250, kToneHigh = 2500;  // Hz
constexpr double kToneTau = 0.75;                   // seconds
constexpr double kToneRangeTau = 20.0;              // seconds
constexpr double kToneRangeLeast = 0.3;             // decades
struct Onset {
    double at = -1e9;    // when it sounded, on the tick's clock
    float strength = 0;  // 0.4 to 1: how far it rose above the threshold
    float tone = 0.5f;   // 0 to 1: the music's tone as it sounded (above)
    float loud = 1.f;    // kLoudLeast to kLoudMost: how loud its bass hit was against those of late (below)
};
// How loud an onset's bass hit is: the bass band's level a kLoudAfter after the onset (the hit's body), against the
// mean of the hits of late (each new hit weighs kLoudWeight), as amplitudes (the square root of the levels' ratio),
// within kLoudLeast to kLoudMost. The first hit is 1. A louder kick swells the Line wider, a softer one less.
constexpr double kLoudAfter = 0.03;              // seconds
constexpr double kLoudWeight = 0.15;
constexpr float kLoudLeast = 0.5f, kLoudMost = 2.0f;
constexpr int kEarOnsets = 16;  // the last onsets kept: more than a swell takes to run out the longest line
struct Ear {
    double rate = 0;  // samples a second (0: not started)
    Biquad high, low;
    Biquad toneLow, toneHigh;  // the tone's bands: below kToneLow, above kToneHigh
    int hop = 1, inHop = 0;
    double sum = 0, fast = 0, slow = 0, peak = 0, before = 0;
    double lowSum = 0, highSum = 0, lowLevel = 0, highLevel = 0;  // the tone's bands: this hop's sums, their levels
    double toneLeast = 0, toneMost = 0;                            // the range of the tone's decades of late
    bool toneSeen = false;                                         // the range holds a reading
    double loudMean = 0;                                           // the hits' levels of late (0: none yet)
    double loudPeak = 0;                                           // the level since the latest onset, to kLoudAfter
    bool loudOpen = false;                                         // the latest onset's level is still being taken
    double last = -1e9;    // the last onset's time
    Onset onsets[kEarOnsets];
    unsigned count = 0;    // onsets since the start (onsets[count % kEarOnsets] is the next written)
};
inline void earStart(Ear& e, double rate) {
    e = Ear{};
    e.rate = rate;
    e.high = biquad(kEarLow, rate, true);
    e.low = biquad(kEarHigh, rate, false);
    e.toneLow = biquad(kToneLow, rate, false);
    e.toneHigh = biquad(kToneHigh, rate, true);
    e.hop = std::max(1, int(std::lround(kEarHop * rate)));
}
// The latest onset's loudness, once its level has been taken (Onset::loud).
inline void earLoudClose(Ear& e) {
    e.loudOpen = false;
    Onset& o = e.onsets[(e.count + kEarOnsets - 1) % kEarOnsets];
    if (!(e.loudPeak > 0)) return;
    if (!(e.loudMean > 0)) e.loudMean = e.loudPeak;
    o.loud = float(std::min(std::max(std::sqrt(e.loudPeak / e.loudMean), double(kLoudLeast)), double(kLoudMost)));
    e.loudMean += kLoudWeight * (e.loudPeak - e.loudMean);
}
// n samples (one channel, full scale 1), the first of which sounded at t0; sensitivity: the Sensitivity row's percent.
inline void earFeed(Ear& e, const float* x, size_t n, double t0, int sensitivity) {
    if (!(e.rate > 0)) return;
    const double dt = double(e.hop) / e.rate;
    const double af = 1 - std::exp(-dt / kEarFastTau), as = 1 - std::exp(-dt / kEarSlowTau);
    const double ap = std::exp(-dt / kEarPeakTau), threshold = earThreshold(sensitivity);
    const double atone = 1 - std::exp(-dt / kToneTau), ar = 1 - std::exp(-dt / kToneRangeTau);
    for (size_t i = 0; i < n; ++i) {
        const double v = e.low.run(e.high.run(double(x[i])));
        e.sum += v * v;
        const double lo = e.toneLow.run(double(x[i])), hi = e.toneHigh.run(double(x[i]));
        e.lowSum += lo * lo;
        e.highSum += hi * hi;
        if (++e.inHop < e.hop) continue;
        const double energy = e.sum / e.hop, at = t0 + double(i + 1) / e.rate;
        e.sum = 0;
        e.inHop = 0;
        e.lowLevel += atone * (e.lowSum / e.hop - e.lowLevel);
        e.highLevel += atone * (e.highSum / e.hop - e.highLevel);
        e.lowSum = e.highSum = 0;
        float tone = 0.5f;
        if (e.lowLevel + e.highLevel > kEarSilence) {
            const double d = std::log10((e.highLevel + kEarSilence) / (e.lowLevel + kEarSilence));
            if (!e.toneSeen) {
                e.toneLeast = e.toneMost = d;
                e.toneSeen = true;
            }
            e.toneLeast = std::min(d, e.toneLeast + ar * (d - e.toneLeast));
            e.toneMost = std::max(d, e.toneMost + ar * (d - e.toneMost));
            const double range = e.toneMost - e.toneLeast;
            if (range >= kToneRangeLeast) tone = float((d - e.toneLeast) / range);
        }
        e.before = e.fast;
        e.fast += af * (energy - e.fast);
        e.peak = std::max(e.fast, e.peak * ap);
        const double ratio = e.fast / std::max(e.slow, kEarSilence);
        if (ratio > threshold && e.fast > kEarRise * e.before && e.fast > kEarSilence && e.fast > kEarQuietShare * e.peak &&
            at - e.last >= kEarGap) {
            e.last = at;
            const float strength = float(std::min(1.0, 0.4 + 0.6 * std::log2(ratio / threshold)));
            if (e.loudOpen) earLoudClose(e);
            e.onsets[e.count++ % kEarOnsets] = {at, strength, tone, 1.f};
            e.loudOpen = true;
            e.loudPeak = e.fast;
        } else if (e.loudOpen) {
            e.loudPeak = std::max(e.loudPeak, e.fast);
            if (at - e.last >= kLoudAfter) earLoudClose(e);
        }
        e.slow += as * (e.fast - e.slow);
    }
}
// The Line's width a piece `dist` metres from the car has at `now`: each onset's swell runs out along the line at
// kShockSpeed and widens a piece by its strength times percent/100 as it comes, easing back (a square fall) over
// kShockFade; the strongest swell on a piece counts.
constexpr double kShockSpeed = 200.0;  // metres a second
constexpr double kShockFade = 0.3;     // seconds
// The time of the latest onset whose swell has come to a piece `dist` metres from the car by `now` and is not over
// there (kShockFade), or -1e9: the piece pulses once for each (the wave of light, and Beat Colours' Sweep, go with it).
inline double shockReached(const Ear& e, double now, double dist) {
    double t = -1e9;
    for (const Onset& o : e.onsets) {
        const double x = now - o.at - dist / kShockSpeed;
        if (x >= 0 && x < kShockFade && o.at > t) t = o.at;
    }
    return t;
}
inline float shockSwell(const Ear& e, double now, double dist, int percent) {
    if (percent <= 0) return 1.f;
    double g = 0;
    for (const Onset& o : e.onsets) {
        const double x = now - o.at - dist / kShockSpeed;
        if (x < 0 || x >= kShockFade) continue;
        const double l = 1 - x / kShockFade;
        g = std::max(g, double(o.strength) * o.loud * l * l);
    }
    return float(1.0 + percent / 100.0 * g);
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
// the clock passes `step` * i (modulo the period; i taken modulo the wave's arrows, wavePulses), so the place at the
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
// keeps its own wave until kBeatHold has passed without a sound beat, and only then takes the race's (waveArrows), so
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
// The arrows from one wave front to the next: Follows Music's own while its beat holds, else the race's.
inline int waveArrows(bool held, int spacing) { return held ? musicWave(spacing) : kPulseWave; }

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
