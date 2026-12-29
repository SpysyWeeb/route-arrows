// The hints (the row Route Preview): dimmer arrows on a later part of the route that passes near the car, as the other side of a divided road
// that the route comes back on.
//
//     a look       every kLookEvery s along the whole route: the part of it beyond where the arrows end that comes nearest to the car, on its level
//     a hint       is fixed on the road. It never slides: when the route is not under it any more it fades, and new ones come where the route is
//     the grid     the hints lie a gap apart, counted from the oldest one that is out, so that a new look moves none of them
//     strength     half an arrow's within the row's distance, falling to nothing kBand beyond it
//     the arrows   come first: no hint is made while an arrow waits, none lies beside their line, and where the icons are short the hints go
//
// The engine's own tick knows nothing of them: Hints::tick() comes behind it, and has icons of its own.
#pragma once

#include "line_core.h"

namespace line {

constexpr int kWholeMost = 2559;                        // points of a route at most
constexpr int kHintsMost = 26, kHintRecords = 32;       // hints that stay; with those that fade
constexpr double kBand = 20.0, kDim = 0.5;              // m beyond the row's distance; a hint's strength, of an arrow's
constexpr double kLookEvery = 0.2, kLookKept = 2.0;     // s; what a look found stays so long while the route cannot be read
constexpr double kLookStep = 2.0;                       // m between two samples of the route
constexpr int kLookMost = 512, kLookEdge = 4;           // samples kept; those beyond each end, for the smoothing alone
constexpr double kSameLevel = 2.0, kStillLevel = 3.0;   // m over or under the car: a new part of the route; one that has hints
constexpr double kStays = 5.0;                          // another part of the route has to come so much nearer, m
constexpr double kUnder = 2.0;                          // m: a hint this near to the route is on it
constexpr double kClear = 3.0;                          // m: no hint so near to the arrows' line
constexpr int kLaid = 2;                                // hints made in a tick at most

struct WholeRoute {                  // the whole route, as it was read
    bool ok;
    int32_t n;
    P3 points[kWholeMost];
};

struct Hint {
    uint32_t id;                // 0: the record is free
    bool leaves;
    double left;
    double path;                // m along the whole route, as the last look has it
    double station;             // on the ruler of the arrows' line, for its place in the wave
    double off;                 // m from the car
    P3 point;
    P2 way;
    int32_t step, showed, pulses;
};

struct Hints {
    Hint hints[kHintRecords];
    uint32_t ids;
    double within, gap;         // as they were laid; within 0: the row is Off
    double due, seen;           // when the next look is; when the last one had a route
    bool open;                  // a place may be without its hint
    int32_t waveArrows;         // the wave that the counts belong to
    double waveGap;
    Heights heights;
    Drawer drawer;
    // the part of the route that the last look found: sample i lies at `first` + i x kLookStep along the route
    bool there;
    int32_t n;
    double first, best;         // best: along the route, the nearest one to the car
    double me, station;         // the car then: along the route, and on the ruler of the arrows' line
    P3 q[kLookMost];

    void start() {
        for (Hint& h : hints) h.id = 0;
        ids = 0;
        within = gap = due = seen = waveGap = 0.0;
        open = there = false;
        n = waveArrows = 0;
        heights.start();
        drawer.start();
    }

    // Is the whole route wanted in this tick? Behind the engine's tick
    bool looks(const State& s, const Inputs& in) const {
        return s.keeper.there && in.rows[s.keeper.line.kind].hintsWithin > 0 && !s.now.airborne && !s.wanted.hidden(s.now.t) && s.now.t >= due;
    }

    // Behind each tick of the engine that was not held. route: read when looks() said so, else null
    template <class Icons>
    void tick(const State& s, const Inputs& in, const WholeRoute* route, GroundPort ground, Icons& icons) {
        const Moment& now = s.now;
        const Rows& rows = in.rows[s.keeper.there ? s.keeper.line.kind : 0];
        const double is = s.keeper.there ? std::max(rows.hintsWithin, 0.0) : 0.0;
        const double apart = std::max(rows.spacing, 2 * (is + kBand) / (kHintsMost - 1));
        if (is != within || apart != gap) {
            for (Hint& h : hints) leave(h, now.t);
            within = is;
            gap = apart;
            there = false;
            due = now.t;
        }
        if (route && within > 0) {
            due = now.t + kLookEvery;
            if (route->ok) {
                seen = now.t;
                look(*route, now.at, in.reach);
                station = s.on.place.station;
                settle(s, in, now.t);
                open = there;
            }
        }
        if (there && now.t - seen > kLookKept) {
            there = false;
            for (Hint& h : hints) leave(h, now.t);
        }
        for (Hint& h : hints) {
            if (!h.id) continue;
            if (reached(s, h.point)) leave(h, now.t);
            h.off = dist(h.point, now.at);
            h.step = h.leaves ? std::min(h.showed, steps(1 - (now.t - h.left) / kArrowFade)) : strength(h.off);
            if (!h.step) h.id = 0;
        }
        giveWay(s, in);
        if (there && open && !s.roster.waiting && !s.drawer.refused && !drawer.refused && !s.wanted.hidden(now.t)) lay(s, in);
        lie(s, ground);
        draw(s, rows, icons);
    }

    // ---- the look ---------------------------------------------------------------------------------------------------------------
    // The route's places every kLookStep m from `from` on, in turn: f(number, place, whether it can lie within `most` of p). Until f says false
    template <class F>
    static void walk(const WholeRoute& route, double from, const P3& p, double most, F&& f) {
        double at = 0;  // of a, along the route
        int i = 0;
        for (int k = 1, a = 0; k < route.n; ++k) {
            const P3 &u = route.points[a], &v = route.points[k];
            const double d = dist(u, v);
            if (d <= 0.05) continue;
            const bool maybe = std::min(dist(u, p), dist(v, p)) <= most + d;
            for (; from + i * kLookStep <= at + d; ++i) {
                const double x = (from + i * kLookStep - at) / d;
                if (!f(i, P3{u.x + x * (v.x - u.x), u.y + x * (v.y - u.y), u.z + x * (v.z - u.z)}, maybe)) return;
            }
            at += d;
            a = k;
        }
    }

    void look(const WholeRoute& route, const P3& car, double reach) {
        // The car along the route. The game takes off what the car has passed, so of two places as near the earlier one is meant
        double key = std::numeric_limits<double>::infinity();
        me = 0;
        walk(route, 0, car, 0, [&](int i, const P3& p, bool) {
            const double is = dist(p, car) + 0.05 * i * kLookStep;
            if (is < key) {
                key = is;
                me = i * kLookStep;
            }
            return i * kLookStep < 300;
        });
        const double most = within + kBand, from = me + std::max(reach, most);
        // the unbroken run of places near the car that has the nearest one
        int lo = 0, hi = -1, at = 0, began = -1;
        bool mine = false;
        key = std::numeric_limits<double>::infinity();
        walk(route, from, car, most, [&](int i, const P3& p, bool maybe) {
            const double off = maybe ? dist(p, car) : most + 1, up = std::fabs(p.z - car.z);
            const bool held = off <= most && up <= kStillLevel && isHeld(p);
            if (off > most || up > (held ? kStillLevel : kSameLevel)) {
                began = -1;
                mine = false;
                return true;
            }
            if (began < 0) began = i;
            if (off - (held ? kStays : 0) < key) {
                key = off - (held ? kStays : 0);
                at = i;
                lo = began;
                mine = true;
            }
            if (mine) hi = i;
            return true;
        });
        there = hi >= 0;
        if (!there) return;
        const int half = kLookMost / 2 - kLookEdge - 1;
        lo = std::max(lo, at - half);
        hi = std::min(hi, at + half);
        const int begin = std::max(lo - kLookEdge, 0);
        n = 0;
        walk(route, from, car, most, [&](int i, const P3& p, bool) {
            if (i >= begin) q[n++] = p;
            return i < hi + kLookEdge;
        });
        first = from + begin * kLookStep;
        best = from + at * kLookStep;
        there = n >= 2;
    }

    // does a hint that is out lie here, on the same road?
    bool isHeld(const P3& p) const {
        for (const Hint& h : hints) {
            if (!h.id || h.leaves) continue;
            const double x = p.x - h.point.x, y = p.y - h.point.y;
            if (std::fabs(x * h.way.x + y * h.way.y) <= gap / 2 + kUnder && std::fabs(x * h.way.y - y * h.way.x) <= kUnder && std::fabs(h.point.z - p.z) <= kStillLevel) return true;
        }
        return false;
    }

    P3 raw(double u) const {
        const int i = std::min(std::max(floored(u), 0), n - 2);
        const double x = clamp(u - i, 0, 1);
        return {q[i].x + x * (q[i + 1].x - q[i].x), q[i].y + x * (q[i + 1].y - q[i].y), q[i].z + x * (q[i + 1].z - q[i].z)};
    }
    // the place so far along the route, its corners rounded, and the way the route runs there
    Lies place(double path) const {
        const double u = (path - first) / kLookStep, half = clamp(std::min(u, n - 1 - u), 0, kLookEdge);
        P3 sum = {};
        for (int j = -4; j <= 4; ++j) {
            const P3 p = raw(u + j * half / 4);
            const double w = (5 - std::abs(j)) / 25.0;
            sum = {sum.x + w * p.x, sum.y + w * p.y, sum.z + w * p.z};
        }
        const double by = std::max(half / 2, 0.5);
        const P3 a = raw(u - by), b = raw(u + by);
        const double d = std::max(dist(a, b), 1e-9);
        return {sum, {(b.x - a.x) / d, (b.y - a.y) / d}};
    }

    // ---- the hints on it --------------------------------------------------------------------------------------------------------
    // Behind a look: which of them still lie on the route
    void settle(const State& s, const Inputs& in, double t) {
        for (Hint& h : hints) {
            if (!h.id || h.leaves) continue;
            double least = std::numeric_limits<double>::infinity();
            for (int i = 0; there && i + 1 < n; ++i) {
                const double dx = q[i + 1].x - q[i].x, dy = q[i + 1].y - q[i].y;
                const double x = clamp(((h.point.x - q[i].x) * dx + (h.point.y - q[i].y) * dy) / std::max(dx * dx + dy * dy, 1e-9), 0, 1);
                const double d = std::hypot(h.point.x - q[i].x - x * dx, h.point.y - q[i].y - x * dy);
                if (d < least && std::fabs(h.point.z - q[i].z) <= kStillLevel) {
                    least = d;
                    h.path = first + (i + x) * kLookStep;
                }
            }
            if (least > kUnder || beside(s, in, h.point)) leave(h, t);
        }
    }
    // Is this place beside the arrows' line, between the car and where the arrows end?
    static bool beside(const State& s, const Inputs& in, const P3& p) {
        const Shown& line = s.pool[s.keeper.line.shown];
        const double car = s.on.place.station;
        for (int i = std::max(floored(car) - line.lo, 0); i < line.n && line.lo + i <= car + in.reach; ++i)
            if (dist(line.q[i], p) <= kClear && std::fabs(line.q[i].z - p.z) <= kSameLevel) return true;
        return false;
    }
    // has the row of arrows come as far as this place?
    static bool reached(const State& s, const P3& p) {
        for (const int i : s.roster.order)
            if (const Arrow& a = s.roster.arrows[i]; !a.leaves && dist(a.point, p) <= kClear && std::fabs(a.point.z - p.z) <= kSameLevel) return true;
        return false;
    }
    static void leave(Hint& h, double t) {
        if (!h.id || h.leaves) return;
        h.leaves = true;
        h.left = t;
        h.showed = h.step;
    }
    int strength(double off) const { return steps(kDim * clamp((within + kBand - off) / kBand, 0, 1)); }

    // the arrows need the icons: the farthest hints go at once
    void giveWay(const State& s, const Inputs& in) {
        int over = s.roster.order.n - (kIcons - kSpare - in.icons);
        for (const Hint& h : hints) over += h.id != 0;
        for (; over > 0; --over) {
            Hint* last = nullptr;
            for (Hint& h : hints)
                if (h.id && (!last || h.off > last->off)) last = &h;
            if (!last) return;
            last->id = 0;
        }
    }

    void lay(const State& s, const Inputs& in) {
        const Hint* oldest = nullptr;
        int out = 0, used = s.roster.order.n;
        for (const Hint& h : hints) {
            if (!h.id) continue;
            ++used;
            if (h.leaves) continue;
            ++out;
            if (!oldest || h.id < oldest->id) oldest = &h;
        }
        const double from = oldest ? oldest->path : best, last = first + (n - 1) * kLookStep;
        for (int made = 0; made < kLaid; ++made, ++out, ++used) {
            Hint next = {};
            for (int k = ceiled((first - from) / gap); from + k * gap <= last; ++k) {
                const double path = from + k * gap;
                bool full = false;
                for (const Hint& h : hints) full = full || (h.id && !h.leaves && std::fabs(h.path - path) < 0.6 * gap);
                if (full) continue;
                const Lies l = place(path);
                const double off = dist(l.at, s.now.at);
                if (!strength(off) || (next.step && off >= next.off) || beside(s, in, l.at)) continue;
                next.path = path;
                next.off = off;
                next.point = l.at;
                next.way = l.way;
                next.step = strength(off);
            }
            open = next.step != 0;
            if (!open || out >= kHintsMost || used >= kIcons - kSpare - in.icons) return;
            Hint* to = std::find_if(hints, hints + kHintRecords, [](const Hint& h) { return !h.id; });
            if (to == hints + kHintRecords) return;
            next.id = ++ids;
            next.station = station + next.path - me;
            next.pulses = s.wave.pulsesAt(next.station);
            *to = next;
        }
    }

    // what each of them lies on
    void lie(const State& s, GroundPort ground) {
        auto& wants = heights.wants;
        wants.n = 0;
        for (int i = 0; i < kHintRecords; ++i) {
            const Hint& h = hints[i];
            if (!h.id || h.leaves) continue;
            if (heights.records[i].id != h.id) heights.records[i].start(h.id);
            int k = wants.n++;
            for (; k && wants[k - 1].station > h.off; --k) wants[k] = wants[k - 1];
            wants[k] = {i, h.off, h.point, h.point, h.way};
        }
        if (s.wanted.hidden(s.now.t)) return;
        heights.probes = s.heights.probes;  // (one allowance for both)
        static constexpr List<Stretch, kSeasMost> none = {};
        heights.settle(s.now, none, ground);
    }

    template <class Icons>
    void draw(const State& s, const Rows& rows, Icons& icons) {
        const bool another = s.wave.arrows != waveArrows || s.wave.gap != waveGap;
        waveArrows = s.wave.arrows;
        waveGap = s.wave.gap;
        drawer.arrows.n = 0;
        for (int i = 0; i < kHintRecords; ++i) {
            Hint& h = hints[i];
            if (!h.id) continue;
            const int is = s.wave.pulsesAt(h.station);
            const bool pulse = !another && is > h.pulses && !h.leaves && rows.pulse != kPulseOff;
            h.pulses = is;
            const Height& on = heights.records[i];
            drawer.arrows.add({i, h.id, h.off, h.leaves, pulse, h.step,
                               {{h.point.x, h.point.y, on.shows.z}, h.way, on.shows.along, on.shows.across, rows.size, rows.tilt, rows.thickness}});
        }
        drawer.tick(s.now.t, s.wanted.presence(s.now.t), 1.0 - rows.transparency / 100.0, icons);
    }
};

}  // namespace line
