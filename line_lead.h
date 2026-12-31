// The lead: is the car hooked to this line (Track), and the chain from its bumper to one whole line (Lead). The law has one for each line it
// still shows.
//
//     THE CHAIN is the shortest line from the bumper to a place of the route ahead, its END, between two walls: the route itself, and the
//     car's own way beside it. So it never goes over to the route's other side and never farther in than the car; between the two it is
//     straight; where the route bends round it, it lies on the route. Its end is rounded (kEndRound), and beyond that nothing hangs on the
//     car.
//
//     station   metres on the line's own ruler; `front`: the one square to the car's bumper
//     hook      where the chain begins: at the bumper, but within a metre of the route nearer to the route (kCalm)
//     apart     how far aside of the route that is
//     length    metres of road from the front to the chain's end
#pragma once

#include "line_car.h"

namespace line {

constexpr double kTrackNear = 5.5, kTrackAngle = 30.0, kTrackFor = 1.0;  // the Route keeper's: this near the line, m; heading within this
                                                                         // of it; for so long, s
constexpr double kTrackBad = 1.0;                                   // ...and not across it, or off its level, for longer than this, s
constexpr double kSlowAngle = 60.0, kSlowAt = 10.0, kFastAt = 20.0;  // "across", once tracked: over 60 degrees at 10 m/s, over
                                                                     // kTrackAngle at 20 m/s
constexpr double kHookNear = 9.0, kHookAngle = 45.0, kHookFor = 0.3;  // the chain's: it is hooked on so near the line, whoever goes along it
constexpr double kHookKeep = 14.0;     // ...and stays on up to here, m, whichever way the car points
constexpr double kCalm = planted(kCalmer) ? 1.4 : 0.7;  // m: a car so far beside the route has the chain half way to it; one that weaves within
                                                        // half a metre moves next to nothing
constexpr double kChainLeast = 12.0, kChainTime = 1.1, kChainWay = 3.0;  // the chain's length: m, s of the car's speed, and m for each metre
                                                                         // that the hook lies apart
constexpr double kChainMost = 160.0;   // m: it is never longer, however fast the car goes
constexpr double kMargin = 10.0, kShorter = 0.5;  // m: it ends so far before a decision point; but it is never made shorter for one than this
                                                  // share of its length
constexpr double kGrows = 0.5;         // ...and behind the point it grows so many metres for each that the car drives
constexpr double kTight = 0.6;         // of a bend's radius: farther in the chain does not go round it, nor does it begin there
constexpr double kEndRound = 0.2;      // the share of its length over which its end is rounded, to both sides
constexpr int kSquare = 4;             // steps to the station that is square to the bumper
constexpr int kGateEvery = 2;          // m: the road is looked at every such station
constexpr double kTurnAhead = 200.0;   // m: a decision point counts this far ahead of the front
constexpr double kDueLeast = 0.30;     // s: a line that has to be on the route in a hurry still takes this long
constexpr double kArc = 0.25;          // of shape()
constexpr double kParted = 1.5;        // m from one sample to the next, and more: the road steps aside there, from the old one to the new one, while a new
                                       // tail waits

// ---- is the car on this line ----------------------------------------------------------------------------------------------
// The law asks it twice of the newest line: for the chain, and for the Route keeper, where the car vouches for a wide move of its road
struct Held {               // how the car is held to the line
    double within, angle, time;  // taken up: so near, so straight, for so long
    double keep;            // kept: as near as that, m
    bool across;            // ...and lost when it stands across the line. (Not a chain once hooked on: in a slide it is needed most)
};
constexpr Held kRoads = {kTrackNear, kTrackAngle, kTrackFor, kKeep, true}, kHook = {kHookNear, kHookAngle, kHookFor, kHookKeep, false};

struct Track {
    Held held;
    bool tracked;
    double good, bad;

    void start(const Held& itsOwn) {
        held = itsOwn;
        lose();
    }

    void lose() {
        tracked = false;
        good = bad = 0.0;
    }

    // The line has just begun, or the car was found elsewhere on it, and near the car it comes up anew: a chain that was on stays on, if the car goes
    // along there; else tick() may take it up at once. (Later the arrows would come up a second time)
    void again(const Moment& now, const Place& place) {
        const bool heads = now.heading.x != 0 || now.heading.y != 0;
        tracked = tracked && heads && std::fabs(turn(now.heading, place.direction)) <= 90 && place.level;
        good = held.time;
        bad = 0.0;
    }

    // place: the car on the line. speed: the smoothed one
    void tick(const Moment& now, const Place& place, double speed) {
        const bool heads = now.heading.x != 0 || now.heading.y != 0;  // ((0, 0): not known)
        const double angle = heads ? std::fabs(turn(now.heading, place.direction)) : 0.0;
        if (std::fabs(place.side) > held.keep) {  // (in the air too)
            lose();
        } else if (now.airborne) {
            return;
        } else if (!tracked) {
            const bool on = std::fabs(place.side) <= held.within && place.level && heads && angle <= held.angle;
            good = on ? good + now.dt : 0.0;
            tracked = good >= held.time - 1e-9;
            bad = 0.0;
        } else {
            const double u = clamp((kFastAt - speed) / (kFastAt - kSlowAt), 0.0, 1.0);
            const bool along = !held.across || !heads || angle <= kTrackAngle + (kSlowAngle - kTrackAngle) * u;
            bad = place.level && along ? 0.0 : bad + now.dt;
            if (bad > kTrackBad) lose();
        }
    }
};

// ---- the chain --------------------------------------------------------------------------------------------------------------
struct Room { bool known; double m; };  // metres to the next decision point ahead; not known: none within kTurnAhead

// a bend: 1 to 0 as u goes from 0 to 1, two arcs with a straight between them
inline double shape(double u) {
    constexpr double kSteep = 1 / (1 - kArc);
    if (u <= 0) return 1.0;
    if (u >= 1) return 0.0;
    if (u < kArc) return 1 - kSteep * u * u / (2 * kArc);
    if (u > 1 - kArc) return kSteep * ((1 - u) * (1 - u)) / (2 * kArc);
    return 1 - kSteep * (u - kArc / 2);
}

// Seconds from now in which every change has to be paid at every station up to the decision point `room` metres ahead: the car's front is
// then kMargin before it
inline double due(double room, double speed) { return std::max((room - kMargin) / std::max(speed, 0.1), kDueLeast); }

// from the car's front, at station `front`, to the next decision point
inline Room toPoint(const Turns& turns, double front) {
    Room out = {false, 0.0};
    for (const Turn& t : turns) {
        const double m = t.s - front;
        if (0 <= m && m <= kTurnAhead && (!out.known || m < out.m)) out = {true, m};
    }
    return out;
}

// ---- places on one whole line ---------------------------------------------------------------------------------------------
struct Lies { P3 at; P2 way; };
// The direction at sample i for the chain, which lies square to it: wayAt()'s; but where the road steps aside right behind it, by the samples before
// it alone. Else an arrow beside the route would swing aside with the step, and back in the tick in which the new tail closes it
inline P2 leadWayAt(const Spine& l, int i) {
    const bool ends = !planted(kLeadSwings) && 0 < i && i + 1 < l.n && dist(l.q[i], l.q[i + 1]) >= kParted;
    return wayAt(ends ? Spine{l.q, l.lo, i + 1, l.final} : l, i);
}
// the place at station s and the direction there, which turns evenly from sample to sample. way: the direction at a sample
inline Lies lies(const Spine& l, double s, P2 (*way)(const Spine&, int) = wayAt) {
    const double k = s - l.lo;
    const int i = std::min(std::max(floored(k), 0), l.n - 2);
    const double u = k - i, v = clamp(u, 0.0, 1.0);
    const P3 &a = l.q[i], &b = l.q[i + 1];
    const P2 d = way(l, i);
    if (u == 0) return {a, d};
    const P2 e = way(l, i + 1);
    const double x = d.x + v * (e.x - d.x), y = d.y + v * (e.y - d.y);
    double m = std::hypot(x, y);
    if (m == 0) m = 1e-9;
    return {{a.x + u * (b.x - a.x), a.y + u * (b.y - a.y), a.z + v * (b.z - a.z)}, {x / m, y / m}};
}

// Radians a metre at station s, a bend to the left positive: the mean over 3 m to both sides
inline double bendAt(const Spine& l, double s) { return turn(lies(l, s - 3, leadWayAt).way, lies(l, s + 3, leadWayAt).way) * (kPi / 180.0) / 6; }

struct Link { double s; P2 at; };           // a place of the chain, and the station it is square to
struct Gate { double s; P2 road, wall; };   // the chain goes through between the two; both places of the last gate are its end
constexpr int kGatesMost = int(kChainMost) / kGateEvery + 2;
using Gates = List<Gate, kGatesMost>;
using Links = List<Link, kGatesMost + 1>;

// The corners of the shortest way from the hook through all gates. A funnel from the last corner on: each gate makes it narrower, and where one
// side comes over the other, that is the next corner (Lee and Preparata). sign: 1, the wall is to the left of the route
inline void taut(const Link& hook, const Gates& gates, double sign, Links& out) {
    const auto over = [&](const Link& a, const Link& b, const Link& c) {  // above 0: c lies to the wall's side of the way from a to b
        return sign * ((b.at.x - a.at.x) * (c.at.y - a.at.y) - (b.at.y - a.at.y) * (c.at.x - a.at.x));
    };
    struct Side { int gate; Link link; } road = {}, wall = {};  // of the funnel
    bool open = false;
    out.n = 0;
    out.add(hook);
    for (int i = 0; i < gates.n;) {
        const Link corner = out[out.n - 1];
        const Side r = {i, {gates[i].s, gates[i].road}}, w = {i, {gates[i].s, gates[i].wall}};
        const Side* turns = nullptr;
        if (!open) {
            road = r;
            wall = w;
        } else {
            if (over(corner, road.link, r.link) >= 0) {
                if (over(corner, wall.link, r.link) > 0) turns = &wall;
                road = r;
            }
            if (!turns && over(corner, wall.link, w.link) <= 0) {
                if (over(corner, road.link, w.link) < 0) turns = &road;
                wall = w;
            }
        }
        open = !turns;
        i = (turns ? turns->gate : i) + 1;
        if (turns) out.add(turns->link);
    }
    const Gate& end = gates[gates.n - 1];
    if (out[out.n - 1].s < end.s) out.add({end.s, end.road});
}

// ---- the chain of one line --------------------------------------------------------------------------------------------------
struct Lead {
    Links chain;       // the hook, where it passes each gate, its end; none: this line has no chain
    Spine spine;       // the line's own road
    double front, length, apart;
    int sign;          // 1: it lies to the left of the route, -1: to the right

    void start() {
        chain.n = 0;
        spine = {};
        front = length = apart = 0.0;
        sign = 1;
    }

    // Once a tick, with the car as it is now. shown: the line's. place: the car on it. on: this line has a chain
    void settle(const Shown& shown, const Place& place, const Moment& now, double speed, bool on) {
        start();
        spine = shown.spine();
        // the bumper swings out as the car turns away from the road; of one that stands across it or points back it does not (it would whip round with it)
        const P2 a = lies(spine, place.station, leadWayAt).way, h = now.heading;
        const double way = std::hypot(h.x, h.y), unit = way > 0 ? way : 1.0;
        const double swing = now.nose * (a.x * h.y - a.y * h.x) / unit * std::max((a.x * h.x + a.y * h.y) / unit, 0.0);
        const P2 bumper = {now.at.x + now.nose * a.x - swing * a.y, now.at.y + now.nose * a.y + swing * a.x};
        front = place.station + now.nose;
        const double less = std::max(1 - place.side * bendAt(spine, front), 0.5);
        for (int n = 0; n < kSquare; ++n) {  // (in a bend that is not yet square to it)
            const Lies l = lies(spine, front, leadWayAt);
            front += ((bumper.x - l.at.x) * l.way.x + (bumper.y - l.at.y) * l.way.y) / less;
        }
        const Lies l = lies(spine, front, leadWayAt);
        const double ox = bumper.x - l.at.x, oy = bumper.y - l.at.y, off = std::hypot(ox, oy);
        apart = off * off / (off * off + kCalm * kCalm) * off;
        sign = l.way.x * oy - l.way.y * ox > 0 ? 1 : -1;
        length = reaches(shown.turns, speed, on ? apart : std::min(apart, kHookKeep));  // (without a chain it says where the row begins, however far
                                                                                        // off the car is)
        if (!on || off < 1e-3) return;

        const double by = wall(front) / off, end = front + length;
        const P2 hook = {l.at.x + by * ox, l.at.y + by * oy};
        Gates gates;
        gates.n = 0;
        for (int n = 1; n <= int(kChainMost) / kGateEvery; ++n) {
            const double s = kGateEvery * (std::floor(front / kGateEvery) + n);
            if (s >= end) break;
            const Lies g = lies(spine, s, leadWayAt);
            const double w = sign * wall(s);
            gates.add({s, {g.at.x, g.at.y}, {g.at.x - w * g.way.y, g.at.y + w * g.way.x}});
        }
        const P3 last = spine.at(end);
        gates.add({end, {last.x, last.y}, {last.x, last.y}});
        Links links;
        taut({front, hook}, gates, sign, links);
        chain.add(links[0]);
        for (int n = 0, i = 1; n < gates.n - 1; ++n) {  // where the chain passes each gate
            const Gate& g = gates[n];
            while (links[i].s < g.s) ++i;
            const P2 p = links[i - 1].at, q = links[i].at, d = {g.wall.x - g.road.x, g.wall.y - g.road.y};
            const double before = (p.x - g.road.x) * d.y - (p.y - g.road.y) * d.x, after = (q.x - g.road.x) * d.y - (q.y - g.road.y) * d.x;
            const double u = before != after ? clamp(before / (before - after), 0.0, 1.0) : 1.0;
            chain.add({g.s, {p.x + u * (q.x - p.x), p.y + u * (q.y - p.y)}});
        }
        chain.add(links[links.n - 1]);
    }

    // The chain's length: by the speed and by how far aside it begins, `way`. Before a decision point it ends, and behind one it grows again. The least of
    // the limits, smoothly: a little under it where several are alike
    double reaches(const Turns& turns, double speed, double way) const {
        double whole = kChainLeast + kChainTime * speed;
        whole *= std::pow(1 + std::pow(kChainWay * way / whole, 4), 0.25);
        const double least = kShorter * whole;
        List<double, 2 + kLineTurnsMost> limits;
        limits.n = 0;
        limits.add(whole);
        limits.add(kChainMost);
        for (const Turn& t : turns) {
            const double r = t.s - front;
            if (!(-4 * whole < r && r <= kTurnAhead)) continue;  // (below, both softly: else the arrows would set off at once)
            limits.add(r >= 0 ? least * std::pow(1 + std::pow(std::max(r - kMargin, 0.0) / least, 8), 1.0 / 8)
                              : least + kGrows * (std::hypot(r, kMargin) - kMargin));
        }
        const double most = *std::min_element(limits.begin(), limits.end());
        double sum = 0.0;
        for (const double v : limits) sum += std::pow(v / most, -8);
        return most * std::pow(sum, -1.0 / 8);
    }

    // metres from the route to the chain's other wall at station s: as far as the hook, but not round a tight bend's middle
    double wall(double s) const { return apart * std::pow(1 + std::pow(std::max(sign * bendAt(spine, s), 0.0) * apart / kTight, 4), -0.25); }

    // the station from which on no arrow hangs on the car
    double over() const { return front + length * (1 + kEndRound); }
    // the station at which the row begins while the car is not hooked on: there, but kMargin before a decision point at the latest
    double away(const Turns& turns) const {
        const Room room = toPoint(turns, front);
        return room.known ? std::min(over(), front + room.m - kMargin) : over();
    }

    // metres to the left of the route at which the chain passes station s, which is not before the front
    double off(double s) const {
        if (s >= front + length) return 0.0;
        const int i = std::min(std::max(floored(s / kGateEvery) - floored(front / kGateEvery), 0), chain.n - 2);
        const Link &a = chain[i], &b = chain[i + 1];
        const double u = (s - a.s) / std::max(b.s - a.s, 1e-9);
        const Lies l = lies(spine, s, leadWayAt);
        return l.way.x * (a.at.y + u * (b.at.y - a.at.y) - l.at.y) - l.way.y * (a.at.x + u * (b.at.x - a.at.x) - l.at.x);
    }

    // metres to the left of the route at which the arrow of station s lies. The end is rounded: a mean over the chain around s, which stays
    // between the walls as they are at s. Behind the bumper it goes on beside the route as at the hook, between
    // them too
    double aside(double s) const {
        if (!chain.n) return 0.0;
        const double most = wall(s);
        s = std::max(s, front);
        const double w = std::min(kEndRound * length, s - front);
        if (s - w >= front + length) return 0.0;
        constexpr int kShares[] = {1, 2, 3, 4, 3, 2, 1};
        double sum = 0.0;
        for (int k = -3; k <= 3; ++k) sum += kShares[k + 3] * off(s + w * k / 3);
        return sign * clamp(sign * sum / 16, 0.0, most);
    }
};

}  // namespace line
