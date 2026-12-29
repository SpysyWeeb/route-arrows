// The lead: is the car on this line (`tracked`), how far the near arrows of one whole line lie over toward the car, and over how much
// road the line bends there. The law has one for each line it still shows.
//
//     x         metres ahead of the car's front along the line
//     side      how far the car lies beside the line, at the car's own station
//     share     of the lead, 0 to 1: the head of the line lies share x lane(s) beside the line, between it and the car's path
//     lane(s)   how far the car's path lies beside the line at station s: side + S(car) - S(s), where S(s) is how far the line has gone
//               sideways by its own lane steps up to s; so the lead is measured where the arrow lies and not where the car is
//     length    of the bend: it starts at the front, where the line lies aside by all of the lead, and is on the route
//               `length` ahead of it
//     room      metres from the front to the next decision point ahead
#pragma once

#include "line_car.h"

namespace line {

constexpr double kTrackNear = 5.5, kTrackAngle = 30.0, kTrackFor = 1.0;  // tracked is set: this near the line, m; heading within
                                                                         // this of it; for so long, s
constexpr double kTrackKeep = 9.0, kTrackBad = 1.0;  // ...kept: this near, m (two lanes and a little); not across it or off its level for longer
                                                     // than this, s
constexpr double kSlowAngle = 60.0, kSlowAt = 10.0, kFastAt = 20.0;  // "across", once tracked: over 60 degrees at 10 m/s, over
                                                                     // kTrackAngle at 20 m/s
constexpr double kKneeFrom = 1.0, kKneeTo = planted(kKneeTo4) ? 4.0 : 3.0;  // m: no lead up to the one, the car's own offset from the other on
constexpr double kPlay = 0.6;                         // m of play in the knee: a car that weaves beside the route moves the head less
constexpr double kLeadMost = 5.0;                     // m: the lead stays under this however far aside the car is (1.25 x this where the route goes
                                                      // away ahead): more is a long bend, and arrows that rush over it
constexpr double kBendLeast = 12.0, kBendTime = 1.1, kBendMost = 90.0;  // m, s, m: the bend's length by the speed alone; the most
constexpr double kArc = 0.25;                         // the share of the bend's length that each of its two arcs takes
constexpr double kChain = 4.5;                        // m of bend for each metre of height
constexpr int kHeights = 4;
constexpr double kHeightsAt[kHeights] = {0.0, 30.0, 60.0, 90.0};  // m ahead of the front where the bend's height is taken
constexpr double kJoin = 16;                          // the power that joins the limits of the bend
constexpr double kMargin = 10.0;                      // m: the bend is over this far before a decision point
constexpr double kCloseK = 8.0, kCloseT = 0.4;        // the lead is let go over 8 x lead + 0.4 s x speed before the point
constexpr double kOpenM = 8.0, kOpenT = 1.0;          // ...and taken up again over 8 m + 1.0 s x speed after it
constexpr double kTurnAhead = 200.0, kTurnBehind = 100.0;  // m: a decision point counts this far ahead of the front, and behind it
constexpr double kDueLeast = 0.30;                    // s: a line that has to be on the route in a hurry still takes this long
constexpr double kLaneMore = 0.25;                    // where the route goes away from the car ahead of it, the lead reaches 1.25 x side
                                                      // at the most
constexpr double kTight = 0.5, kTightOver = 10.0;     // the lead takes this share of a bend's radius on its inside; a curve counts over
                                                      // this many m
constexpr double kCurveStep = 2;                      // m, whole ones: the curve is asked at every such station

// ---- is the car on this line ----------------------------------------------------------------------------------------------
// The law asks it twice of the newest line: for the lead, as far aside as kTrackKeep, and for the Route keeper, farther: there the car vouches for a
// wide move of its road
struct Track {
    double keep;  // kept: as near as that, m
    bool tracked;
    double good, bad;

    void start(double itsKeep) {
        keep = itsKeep;
        lose();
    }

    void lose() {
        tracked = false;
        good = bad = 0.0;
    }

    // place: the car on the line. speed: the smoothed one
    void tick(const Moment& now, const Place& place, double speed) {
        const bool heads = now.heading.x != 0 || now.heading.y != 0;  // ((0, 0): not known)
        const double angle = heads ? std::fabs(turn(now.heading, place.direction)) : 0.0;
        if (std::fabs(place.side) > keep) {  // (in the air too)
            lose();
        } else if (now.airborne) {
            return;
        } else if (!tracked) {
            const bool on = std::fabs(place.side) <= kTrackNear && place.level && heads && angle <= kTrackAngle;
            good = on ? good + now.dt : 0.0;
            tracked = good >= kTrackFor - 1e-9;
            bad = 0.0;
        } else {
            const double u = clamp((kFastAt - speed) / (kFastAt - kSlowAt), 0.0, 1.0);
            const bool along = !heads || angle <= kTrackAngle + (kSlowAngle - kTrackAngle) * u;
            bad = place.level && along ? 0.0 : bad + now.dt;
            if (bad > kTrackBad) lose();
        }
    }
};

// ---- how far, and over how much road --------------------------------------------------------------------------------------
// the largest of the values, smoothly: a little over it where several are alike
template <int n>
double pnorm(const double (&values)[n], double power) {
    const double most = *std::max_element(values, values + n);
    if (!(most > 0)) return 0.0;
    double sum = 0.0;
    for (const double v : values) sum += std::pow(v / most, power);
    return most * std::pow(sum, 1 / power);
}

// the bend: 1 to 0 as u goes from 0 to 1, two arcs with a straight between them
inline double shape(double u) {
    constexpr double kSteep = 1 / (1 - kArc);
    if (u <= 0) return 1.0;
    if (u >= 1) return 0.0;
    if (u < kArc) return 1 - kSteep * u * u / (2 * kArc);
    if (u > 1 - kArc) return kSteep * ((1 - u) * (1 - u)) / (2 * kArc);
    return 1 - kSteep * (u - kArc / 2);
}

struct Room { bool known; double m; };  // metres to the next decision point ahead; not known: none within kTurnAhead

// The bend's length: by the speed, and long enough for its height. A decision point shortens it, but never so far that the line breaks:
// what is still being paid near the point is paid in time by due()
inline double bend(double height, double speed, const Room& room) {
    const double whole = kChain * height;
    double b = pnorm({kBendLeast + kBendTime * speed, whole}, 4);
    const auto least = [](double x, double y) { return std::pow(std::pow(x, -kJoin) + std::pow(y, -kJoin), -1 / kJoin); };
    if (room.known) b = least(b, std::max(room.m - kMargin, 0.5));
    b = pnorm({b, whole}, kJoin);  // always, or the bend would step where a point comes into the 200 m
    return least(b, kBendMost);
}

// How far the whole lead goes at a place where the car's lane lies `lane` beside the line: all of it where the line comes over to the car
// or stays, so that no arrow lies beyond the car's lane; where it goes away from the car softly less, 1.25 x side at most
inline double reachOf(double side, double lane) {
    const double a = std::fabs(side), r = std::fabs(lane);
    if (a == 0) return 0.0;
    if (r <= a) return lane;
    const double q = (r - a) / (kLaneMore * a);
    return std::copysign(a * (1 + kLaneMore * q / (1 + q)), lane);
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

// S(s): how far a line with these lane steps has gone to the left by them, up to station s
using LaneSteps = List<LaneStep, kStepsMost>;
inline double goneAside(const LaneSteps& steps, double s) {
    double out = 0.0;
    for (const LaneStep& t : steps) out += t.side * E((s - t.begin) / (t.end - t.begin));
    return out;
}

// The curvature that counts on the car's side of the road (side 1: to the left): a power mean over kTightOver metres of road, with the
// bend's own weight ahead of the front and fading behind it. It is asked at the road's own stations: the car passes them evenly, where
// places that go along with it would step from sample to sample
inline double innerCurve(const Spine& spine, double front, double side, double speed) {
    const double length = kBendLeast + kBendTime * speed;
    double total = 0.0;
    for (double s = kCurveStep * std::ceil((front - kTightOver) / kCurveStep); s < front + length; s += kCurveStep) {
        const double k = side * curvature(spine, s), x = s - front;
        if (k > 0) total += std::pow(k * (x < 0 ? E(1 + x / kTightOver) : shape(x / length)), 4) * kCurveStep / kTightOver;
    }
    return std::pow(total, 0.25);
}

// ---- the lead of one line ---------------------------------------------------------------------------------------------------
struct Lead {
    double used, at;     // the play: how much of it is taken up (kPlay: the car last went away from the line, 0: it last came nearer);
                         // the distance from the line at which it was last stepped
    bool stepped;        // `at` is known
    bool still;          // the car was let go: share, side and steps stay as they are
    double share, length;
    Room room;
    double side, here, front;  // here: S(car)
    LaneSteps steps;     // the line's

    void start() {
        used = kPlay;
        at = share = side = here = front = 0.0;
        stepped = still = false;
        length = kBendLeast;
        room = {};
        steps.n = 0;
    }

    // The lead of the line that takes this one's place: the play goes on, set down where the car is on the new line
    Lead anew(double itsSide) const {
        Lead out;
        out.start();
        out.used = used;
        out.at = std::fabs(itsSide);
        out.stepped = true;
        return out;
    }

    // The distance the knee is asked for. A car going away from the line is asked for its own; one that comes back for up to kPlay more, so
    // that it is let go later than it was taken up. It hangs on the car's way only, not on the length of a tick
    double play(double a) {
        if (stepped && a != at) {
            const bool out = a > at;
            double r = out ? used / kPlay : 1 - used / kPlay;
            r = std::tanh(std::atanh(clamp(r, 0.0, 1 - 1e-9)) + std::fabs(a - at) / kPlay);
            used = kPlay * (out ? r : 1 - r);
        }
        at = a;
        stepped = true;
        return a - used + kPlay;
    }

    // Once a tick, with the car as it is now. shown: the line's. place: the car on it. on: this line has a lead
    void settle(const Shown& shown, const Place& place, double nose, double speed, bool on) {
        front = place.station + nose;
        room = toPoint(shown.turns, front);
        if (!still) {
            side = place.side;
            steps = shown.steps;
            here = goneAside(steps, place.station);
            const double a = std::fabs(side), asked = play(a);
            share = on ? E((asked - kKneeFrom) / (kKneeTo - kKneeFrom)) : 0.0;
            if (share > 0) {  // the most; the inside of a tight place; the decision points
                share *= std::pow(1 + std::pow(a / kLeadMost, 8), -0.125);  // (soft: a lane of 4.1 m is led by 4.0, two of 8.3 m by 5.0)
                const double c = innerCurve(shown.spine(), front, std::copysign(1.0, side), speed);
                share *= std::pow(1 + std::pow(share * a * c / kTight, 4), -0.25);
                if (room.known) {
                    const double r = room.m - kMargin, most = pnorm({a, std::fabs(reachOf(side, lane(front)))}, 8);
                    share *= r > 0 ? E(r / (kCloseK * share * most + kCloseT * speed)) : 0.0;
                }
                double past = std::numeric_limits<double>::infinity();
                for (const Turn& t : shown.turns)
                    if (0 < front - t.s && front - t.s <= kTurnBehind) past = std::min(past, front - t.s);
                share *= E(past / (kOpenM + kOpenT * speed));  // (none behind: all of it)
            }
        }
        if (share > 0) {
            double heights[kHeights];
            for (int i = 0; i < kHeights; ++i) heights[i] = std::fabs(share * reachOf(side, lane(front + kHeightsAt[i])));
            length = bend(pnorm(heights, kJoin), speed, room);
        }
    }

    double lane(double s) const { return side + here - goneAside(steps, s); }

    // metres to the left of the line at which this lead has station s
    double aside(double s) const {
        const double x = s - front;
        if (share <= 0 || x >= length) return 0.0;
        return shape(x / length) * share * reachOf(side, lane(s));
    }
};

}  // namespace line
