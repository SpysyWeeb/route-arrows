// The car on the line: the car's own movement in a tick, its smoothed speed, its place on a line, and the news that this place
// stepped or was found again.
//
// A line, as this file sees it, is its samples. Before the first and beyond the last it runs straight on, so a station can be
// less than the first one's.
#pragma once

#include "line_road.h"

namespace line {

constexpr double kSpeedTau = 0.25;    // s: the speed goes through two smoothings of this, one after the other
constexpr double kSpeedMost = 100.0;  // m/s: a speed over this counts as this; no car is faster
constexpr double kGap = 0.5;          // s without a tick that had a car
constexpr double kLeap = 50.0;        // m in one tick, and faster than kSpeedMost: the car was set down elsewhere
constexpr double kRun = 4.0;          // the station runs at most this many times as far as the car, or the route under it, has moved
constexpr double kFarFoot = 30.0;     // m: a foot farther along the line than this is not run after: the place has stepped
constexpr double kStands = planted(kStepsAtOnce) ? 1e-6 : 0.5;  // s for which a step has to stand before the line believes it
constexpr double kStuck = 10.0;       // m: the game's first point lies this far beyond the car's station: it is looked for anew
constexpr double kShortOf = 20.0;     // m: ...and is taken where it lies this far short of that point at most
constexpr double kKeep = 16.0;        // m aside: a place farther from the line is not taken for the car's
constexpr double kNearer = 5.0;       // m by which a place found so has to be nearer than the one the car had
constexpr double kAlike = 3.0;        // m: places no farther aside than the nearest one and this count as alike
constexpr double kHeadOf = 60.0;      // m: on a new line the car is looked for in the first ones
constexpr double kCutAside = 3.0;     // m aside, and more: the car may be cutting a corner short...
constexpr double kCut = 60.0;         // ...of so many metres of road at most...
constexpr double kCutTurn = 75.0;     // ...in which the road turns by more degrees than this: round a gentler bend the chain runs evenly...
constexpr double kCutNear = 13.0;     // ...and is taken for behind it from so near on: the chain holds it there

// The car on one line: the point `side` metres to the left of the line at `station` is the car as the line believes in it
struct Place {
    double station, side;
    double lag;        // metres the car really is ahead of that point, along the line. 0 in all but few ticks
    double waits;      // seconds for which a step of the place has stood
    P2 direction;      // the line's unit direction there
    bool level;        // the car is on the line's level there
    uint32_t serial;   // two places are the same one when their numbers are. 0: of a place that OnLine did not make
};

// ---- the car's own movement ---------------------------------------------------------------------------------------------
struct Motion {
    P3 at;
    double clock;      // the game's own, not capped
    double once;       // the speed after one smoothing
    double speed;
    bool airborne;
    double dt;
    P2 by;             // the way since the last tick that had a car
    double way;
    bool gap, leapt;   // that was 0.5 s ago or more; the car was set down elsewhere
    bool ticked, known;  // `at` and `clock`; `once`

    // A tick without a car is not told: the next one that has a car counts the whole way since the last
    void tick(const Moment& now, double time) {
        const P3 last = ticked ? at : now.at;
        const double passed = time - (ticked ? clock : time);
        at = now.at;
        clock = time;
        airborne = now.airborne;
        dt = now.dt;
        ticked = true;
        by = {at.x - last.x, at.y - last.y};
        way = std::hypot(by.x, by.y);
        gap = passed >= kGap;
        leapt = way > kLeap && way > kSpeedMost * passed;
        if (passed > 0 && !gap && !leapt) {
            const double v = std::min(way / passed, kSpeedMost), t = passed / kSpeedTau;
            if (!known) speed = once = v;
            known = true;
            const double left = std::exp(-t);  // (exact for a tick of any length)
            speed = v + (speed - v + (once - v) * t) * left;
            once = v + (once - v) * left;
        }
    }
};

// ---- the foot: the place of the line to which the car lies square --------------------------------------------------------
// the unit direction at sample i, from the sample before it to the one after it
inline P2 wayAt(const Spine& l, int i) {
    const P3 &a = l.q[std::max(i - 1, 0)], &b = l.q[std::min(i + 1, l.n - 1)];
    double d = std::hypot(b.x - a.x, b.y - a.y);
    if (d == 0) d = 1e-9;
    return {(b.x - a.x) / d, (b.y - a.y) / d};
}

// metres by which the car lies ahead of sample i, along the line
inline double ahead(const Spine& l, int i, const P3& at) {
    const P2 d = wayAt(l, i);
    return (at.x - l.q[i].x) * d.x + (at.y - l.q[i].y) * d.y;
}

// The same for the place that lies the share u of the way from sample i to the next one, as a + b u + c u^2. The direction goes over
// evenly from one sample's to the next one's, so that `side` does not jump at a corner
struct Curve {
    double a, b, c;

    // the first u, 1 at most, at which it falls to 0, for a > 0
    double falls() const {
        const double m = std::sqrt(std::max(b * b - 4 * a * c, 0.0)) - b;
        return m > 0 ? std::min(2 * a / m, 1.0) : 1.0;
    }
};
inline Curve aheadOf(const Spine& l, int i, const P3& at) {
    const P3 &p = l.q[i], &o = l.q[i + 1];
    const P2 d = wayAt(l, i), e = wayAt(l, i + 1);
    const double vx = o.x - p.x, vy = o.y - p.y, ex = e.x - d.x, ey = e.y - d.y, rx = at.x - p.x, ry = at.y - p.y;
    return {rx * d.x + ry * d.y, rx * ex + ry * ey - vx * d.x - vy * d.y, -(vx * ex + vy * ey)};
}

// The station of the foot that is reached from `station` by going to where the line comes nearer. Another stretch that lies nearer
// still is never crossed over to: which stretch the car is on is not asked of distances
inline double footFrom(const Spine& l, double station, const P3& at) {
    const int last = l.n - 1;
    const double s = clamp(station - l.lo, 0.0, last);
    int i = std::min(static_cast<int>(s), last - 1);
    const double u = s - i;
    Curve k = aheadOf(l, i, at);
    const double here = k.a + k.b * u + k.c * u * u;
    if (here > 0) {
        if (k.a + k.b + k.c <= 0) {
            const Curve rest = {here, (k.b + 2 * k.c * u) * (1 - u), k.c * ((1 - u) * (1 - u))};
            return l.lo + i + u + (1 - u) * rest.falls();
        }
        while (i + 1 < last) {
            ++i;
            if (ahead(l, i + 1, at) <= 0) return l.lo + i + aheadOf(l, i, at).falls();
        }
        return l.lo + last + ahead(l, last, at);
    }
    while (k.a <= 0 && i > 0) k = aheadOf(l, --i, at);
    return l.lo + (k.a > 0 ? i + k.falls() : k.a);
}

// Tells f the stations of all feet from station lo to station hi: the inner ones in their order, then the one before the first sample,
// then the one beyond the last
template <class F>
void feet(const Spine& l, const P3& at, double lo, double hi, F&& f) {
    const auto tell = [&](double s) {
        if (lo <= s && s <= hi) f(s);
    };
    const int last = l.n - 1, from = static_cast<int>(clamp(lo - l.lo, 0.0, last)), to = static_cast<int>(std::ceil(clamp(hi - l.lo, 0.0, last)));
    const double first = ahead(l, from, at);
    double here = first;
    for (int i = from; i < to; ++i) {
        const double next = ahead(l, i + 1, at);
        if (here > 0 && next <= 0) tell(l.lo + i + aheadOf(l, i, at).falls());
        here = next;
    }
    if (from == 0 && first <= 0) tell(l.lo + first);
    if (to == last && here > 0) tell(l.lo + last + here);
}

// the car's place, measured square to the line at this station
inline Place seenFrom(const Spine& l, double station, const P3& at, double waits = 0.0) {
    const double k = station - l.lo;
    const int i = std::min(std::max(floored(k), 0), l.n - 2);
    const double u = clamp(k - i, 0.0, 1.0), beyond = k - i - u;  // metres before the first sample (under 0) or beyond the last
    const P3 &a = l.q[i], &b = l.q[i + 1];
    const P2 d = wayAt(l, i), e = wayAt(l, i + 1);
    double dx = d.x + u * (e.x - d.x), dy = d.y + u * (e.y - d.y), m = std::hypot(dx, dy);
    if (m == 0) m = 1e-9;
    dx /= m;
    dy /= m;
    const double rx = at.x - a.x - u * (b.x - a.x) - beyond * dx, ry = at.y - a.y - u * (b.y - a.y) - beyond * dy;
    const double route = a.z + u * (b.z - a.z);
    return {station, dx * ry - dy * rx, dx * rx + dy * ry, waits, {dx, dy}, onThisLevel(at.z, route), 0};
}

// ---- the search ----------------------------------------------------------------------------------------------------------
// The station goes to the car's foot on the same stretch, by kRun times `way` at most. way: metres by which the car, or the route under
// it, has moved; by: the car's part of it. After a foot over kFarFoot metres along the line it does not run: it goes on by the car's own
// way alone, and `stepped` is true
inline Place nearer(const Spine& l, const Place& place, const P3& at, double way, const P2& by, bool& stepped) {
    const double toGo = footFrom(l, place.station, at) - place.station;
    stepped = std::fabs(toGo) > kFarFoot + way;
    const double run = stepped ? by.x * place.direction.x + by.y * place.direction.y : clamp(toGo, -kRun * way, kRun * way);
    return seenFrom(l, place.station + run, at, place.waits);
}

// Of the feet from station lo to station hi: on the car's level before off it, then the nearest; of those as near, the one next to the
// station wanted. False: there is none
inline bool best(const Spine& l, const P3& at, double lo, double hi, double wanted, Place& out) {
    double least[2];  // aside: of all, of those on the level
    int n[2] = {0, 0};
    feet(l, at, lo, hi, [&](double s) {
        const Place p = seenFrom(l, s, at);
        for (int k = 0; k <= int(p.level); ++k) least[k] = n[k]++ ? std::min(least[k], std::fabs(p.side)) : std::fabs(p.side);
    });
    if (!n[0]) return false;
    const bool level = n[1] != 0;
    bool any = false;
    feet(l, at, lo, hi, [&](double s) {
        const Place p = seenFrom(l, s, at);
        if ((level && !p.level) || std::fabs(p.side) > least[level] + kAlike) return;
        if (!any || std::fabs(p.station - wanted) < std::fabs(out.station - wanted)) out = p;
        any = true;
    });
    return true;
}

constexpr double kAnywhere = std::numeric_limits<double>::infinity();

// the car on the whole line: the place to which it would have driven, of those that lie about as near as the nearest
inline Place found(const Spine& l, const Place& place, const Motion& motion) {
    Place out = place;
    best(l, motion.at, -kAnywhere, kAnywhere, place.station + motion.way, out);  // (there always is a foot)
    return out;
}

// The car on a line on which it had `place` in the last tick. `waits` counts how long its foot has been over kFarFoot metres away. A car that
// was set down elsewhere, or drove over kFarFoot metres in a gap, is looked for on the whole line. It writes nothing: the law asks it for
// every older line it still shows
inline Place follow(const Spine& l, const Place& place, const Motion& motion) {
    if (motion.leapt || (motion.gap && motion.way > kFarFoot)) return found(l, place, motion);
    bool stepped;
    Place out = nearer(l, place, motion.at, motion.way, motion.by, stepped);
    out.waits = stepped ? place.waits + motion.dt : 0.0;
    return out;
}

// The car on a line that has just begun. The game's list begins at the car, so a road that comes past again is no question
inline Place first(const Spine& l, const P3& at) {
    Place out;
    if (!best(l, at, -kAnywhere, l.lo + kHeadOf, l.lo, out) || !(std::fabs(out.side) <= kKeep)) best(l, at, -kAnywhere, kAnywhere, l.lo, out);
    return out;
}

// the car's own way in this tick: metres along the line
inline double own(const Place& place, const Motion& motion) { return motion.by.x * place.direction.x + motion.by.y * place.direction.y; }

// The car has driven over the inside of a corner: its bumper is nearer to a road behind the corner, and goes along there, than to the road
// before it. The car lies square to both. -> out: its place behind the corner
inline bool cut(const Spine& l, const Place& place, const Moment& now, Place& out) {
    const double m = std::hypot(now.heading.x, now.heading.y), front = place.station + now.nose;
    if (std::fabs(place.side) < kCutAside || m == 0) return false;
    const P2 way = {now.heading.x / m, now.heading.y / m};
    const P3 bumper = {now.at.x + now.nose * way.x, now.at.y + now.nose * way.y, now.at.z};
    double least = std::fabs(seenFrom(l, footFrom(l, front, bumper), bumper).side);
    Place nearest;
    bool any = false;
    feet(l, bumper, front, std::min(place.station + kCut, double(l.hi())), [&](double s) {
        const Place p = seenFrom(l, s, bumper);
        if (!p.level || !(std::fabs(p.side) < least) || way.x * p.direction.x + way.y * p.direction.y <= 0) return;
        least = std::fabs(p.side);
        nearest = p;
        any = true;
    });
    if (!any) return false;
    any = false;
    feet(l, now.at, nearest.station - 2 * now.nose, nearest.station + now.nose, [&](double s) {
        if (s <= front || (any && std::fabs(s - nearest.station) >= std::fabs(out.station - nearest.station))) return;
        out = seenFrom(l, s, now.at);
        any = true;
    });
    return any && out.level && std::fabs(out.side) <= kCutNear && std::fabs(turn(place.direction, out.direction)) > kCutTurn;
}

// the car on the newest line, kept from tick to tick
struct OnLine {
    const Motion* motion;
    Place place;
    Place was;          // this tick's place without this tick's news. The line as it was goes on from it, by follow()
    bool wasTracked;    // not this piece's: the law's `onRoad.tracked` at the end of the last tick, for the Route keeper. Only a car
                        // that was found again loses it here, at once
    uint32_t made;      // places so far

    void start(const Motion* m) {
        motion = m;
        wasTracked = false;
        made = 0;
        place = was = Place{};
    }
    Place numbered(Place p) {
        p.serial = ++made;
        return p;
    }

    // a new line. station: the car's, when the line has taken over the ruler of the one before it; else null
    void begin(const Spine& l, const P3& at, const double* station) {
        place = was = numbered(station ? seenFrom(l, footFrom(l, *station, at), at) : first(l, at));
        wasTracked = false;
    }

    // A read has laid the line anew. The ruler was carried over, so the station is still the same place of the road; it runs by what
    // the route has moved there
    void moved(const Spine& l, const P3& at) {
        const Place p = seenFrom(l, place.station, at);
        bool stepped;
        place = numbered(nearer(l, place, at, std::hypot(p.side - place.side, p.lag - place.lag), {0, 0}, stepped));
    }

    // Once a tick, after the motion's and before the read is judged. begins: the station of the game's first point. waits: a read of another
    // road is held out. -> foundAgain, stepped or nothing
    What step(const Spine& l, double begins, bool waits, const Moment& now) {
        const Place last = place;
        place = was = numbered(follow(l, last, *motion));
        What what = What::nothing;
        Place p;
        if (motion->leapt || (motion->gap && std::fabs(place.station - last.station) > kRun * motion->way + 2)) {  // (no way it could drive)
            what = What::foundAgain;
            was = last;
        } else if (begins - place.station > kStuck && !waits && beyond(l, begins, p)) {
            what = What::foundAgain;
            place = numbered(p);
        }
        if (what == What::nothing && place.waits >= kStands - 1e-9) {
            what = What::stepped;
            place = numbered(found(l, place, *motion));
        }
        if (what == What::nothing && cut(l, place, now, p)) {
            what = What::foundAgain;
            place = numbered(p);
        }
        if (what == What::foundAgain) wasTracked = false;
        return what;
    }

    // The game's own list says that the car has left the stretch behind its first point. The place there is taken when the car is on it, and
    // nearer it than the nearest place the line really has where the car was; else false: the car drives the wrong way before the line
    bool beyond(const Spine& l, double begins, Place& p) const {
        if (!best(l, motion->at, std::max(begins - kShortOf, double(l.lo)), l.hi(), begins, p)) return false;
        const Place here = seenFrom(l, clamp(place.station, l.lo, l.hi()), motion->at);
        return std::fabs(p.side) <= kKeep && (p.level || motion->airborne) && std::fabs(p.side) + kNearer < std::hypot(here.side, here.lag);
    }
};

}  // namespace line
