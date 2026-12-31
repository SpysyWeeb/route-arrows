// The walls beside the road: where the game's route runs along one, the arrows lie farther in, as far as it takes for them to be clear of it.
// It is laid over what the law says, for near arrows only, and no other piece knows of it: the law, the chain and the tripwire go by the
// line without it.
//
//     spot      a place on the line every kSpotEvery metres of road. Up to kFeltAhead ahead of the car it is felt there to both sides how near a
//               wall is: once, and again when the line lies or points otherwise there
//     push      how far a spot wants the line farther to the left, so that kFree lies between the arrow's side and the wall. 0 where the arrow
//               is clear
//     goal      how far the line shall lie to the left at a spot: of all pushes the farthest, each fading over kSpreads of road, to the left and
//               to the right by themselves; but never nearer to the spot's own walls than they allow, and midway where there is no room. So the
//               line bends gently, and stays one line
//     is        ...and how far it does by now: it is eased in, and fades out over the last kSpreads ahead of what was felt
#pragma once

#include "line_law.h"

namespace line {

// How far it is from the place p of the line, `way` its direction, to a wall on the left and on the right, kFeels where there is none so
// near. False: it cannot be told now
using WallPort = bool (*)(const P3& p, const P2& way, double* left, double* right);

constexpr double kSpotEvery = 5.0, kFeltAhead = 80.0, kSpreads = 25.0, kFeltBehind = kSpreads + kSpotEvery;  // m
constexpr int kSpots = int((kFeltAhead + kSpreads + kFeltBehind) / kSpotEvery) + 2, kReach = int(kSpreads / kSpotEvery);
constexpr double kFeels = 4.0;       // m: so far to each side
constexpr double kFree = 0.3;        // m between an arrow's side and a wall
constexpr double kAsideMost = 2.0;   // m: farther the line does not go
constexpr double kFeelAgain = 0.3;   // m: a spot is felt again when the line, or what is kFeels beside it, has moved so far there
constexpr double kFeelWait = 0.5;    // s until it is tried again where it could not be told
constexpr double kAsideTau = 0.4;    // s: what is left of the way to the goal falls to 1/e in this

struct Walls {
    struct Spot {
        int32_t n;           // it lies at station n x kSpotEvery
        bool used, felt;     // felt: left and right are known
        Lies lies;           // the line there when it was felt last, and when that was
        double when;
        double left, right;  // m to the walls
        double is;
    };
    Spot spots[kSpots];
    double from;             // the car's station

    void start() {
        for (Spot& s : spots) s.used = false;
    }
    static int slot(int n) { return ((n % kSpots) + kSpots) % kSpots; }
    double is(int n) const {
        const Spot& s = spots[slot(n)];
        return s.used && s.n == n ? s.is * E((from + kFeltAhead + kSpreads - n * kSpotEvery) / kSpreads) : 0.0;
    }

    // what a spot's walls allow: at least and at most so far to the left
    struct Room {
        double least, most;
        double nearest(double to) const { return clamp(to, least, most); }
    };
    static Room room(const Spot& s, double size) {
        if (!s.felt) return {-kAsideMost, kAsideMost};
        const double need = size / 2 + kFree, least = need - s.right, most = s.left - need, mid = (least + most) / 2;
        return {clamp(least > most ? mid : least, -kAsideMost, kAsideMost), clamp(least > most ? mid : most, -kAsideMost, kAsideMost)};
    }

    // station: the car's. size: the arrows'. One spot is felt in a tick, the nearest that is due. feel null, or on water: what there is goes back
    void tick(const Moment& now, const Law& law, double station, double size, WallPort feel) {
        const int first = int(std::floor((station - kFeltBehind) / kSpotEvery)),
                  last = int(std::floor((station + kFeltAhead + kSpreads) / kSpotEvery));
        const bool on = feel && !law.wet;
        from = station;
        bool may = on;
        for (int n = first; n <= last; ++n) {
            Spot& s = spots[slot(n)];
            if (!s.used || s.n != n) s = {n, true, false, {}, -kFeelWait, 0.0, 0.0, 0.0};
            const double at = n * kSpotEvery;
            if (!may || at < station || at > station + kFeltAhead) continue;
            const Lies lies = law.pose(at);
            const auto moved = [&] { return dist(lies.at, s.lies.at) + kFeels * dist(lies.way, s.lies.way) + std::fabs(lies.at.z - s.lies.at.z); };
            if (s.felt ? moved() <= kFeelAgain : now.t - s.when < kFeelWait) continue;
            s.felt = feel(lies.at, lies.way, &s.left, &s.right);
            s.lies = lies;
            s.when = now.t;
            may = false;
        }
        const double eased = 1 - std::exp(-now.dt / kAsideTau);
        for (int n = first; n <= last; ++n) {
            double left = 0.0, right = 0.0;
            for (int k = std::max(first, n - kReach); on && k <= std::min(last, n + kReach); ++k) {
                const double push = room(spots[slot(k)], size).nearest(0.0) * E(1 - std::abs(n - k) * kSpotEvery / kSpreads);
                left = std::max(left, push);
                right = std::min(right, push);
            }
            Spot& s = spots[slot(n)];
            s.is += ((on ? room(s, size).nearest(left + right) : 0.0) - s.is) * eased;
        }
    }

    // how the line through the spots goes at b, between a and c: level on a hill and in a dip, and never so steep that it went beyond the spots
    static double goes(double a, double b, double c) {
        const double u = b - a, v = c - b;
        return u * v > 0 ? std::copysign(std::min(std::fabs(u + v) / 2, 3 * std::min(std::fabs(u), std::fabs(v))), u) : 0.0;
    }
    // metres that an arrow at station s lies farther to the left than the law says
    double aside(double s) const {
        const double x = s / kSpotEvery;
        const int n = int(std::floor(x));
        const double u = x - n, b = is(n), c = is(n + 1), at = goes(is(n - 1), b, c), to = goes(b, c, is(n + 2));
        return b + u * (at + u * (3 * (c - b) - 2 * at - to + u * (2 * (b - c) + at + to)));
    }

    // where the arrow at station s lies, and which way it points. law: what the law says
    Lies lay(double s, const Lies& law) const {
        const double by = aside(s), turns = aside(s + 0.5) - aside(s - 0.5), n = std::hypot(1.0, turns);
        const P2 w = law.way;
        return {{law.at.x - w.y * by, law.at.y + w.x * by, law.at.z}, {(w.x - w.y * turns) / n, (w.y + w.x * turns) / n}};
    }
};

}  // namespace line
