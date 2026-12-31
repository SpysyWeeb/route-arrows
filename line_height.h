// The heights: which road an arrow lies on, and one line for the sea.
// Nothing outside this file asks for a height but through shown().
//
// What an arrow lies on hangs on the arrow, as today, not on the station: a new arrow has to ask anew.
//
//     a point's z  the route's height there
//     slopes       gx, gy: metres the ground rises for each metre east and north
//     over         a height less the route's height at the same arrow
//
//     asking       kProbesMost in a tick, the nearest arrow first; always where the arrow is going, which is where it lies when it is at
//                  rest. An arrow is due when it was never asked, when the place it goes to has moved over kAimAgain from where it was last
//                  asked, and else by today's rules
//     travel       the ground where it goes is known: its height runs straight from what it lay on when the answer came to that ground, by
//                  its place on the way. So sideways and in height are one movement
//     carried      until then, and between two asks of an arrow that follows the car, it goes on over the plane it was last found on, no
//                  steeper than kCarry
//     borrowed     no probe has found the road: the height over the route that its two nearest neighbours have
//     eased        a height is written at once only where the arrow is made. All else that changes it is owed, and eased off
//     the sea      on a stretch the Route keeper calls sea an arrow lies kOverWater over the still surface, level. No probe, and it lends
//                  nothing. Where the route rises out of it, a ground under the still surface is the sea's bed: nothing is found
#pragma once

#include "line_walls.h"

namespace line {

// Tells the highest ground at or under the height `top`, and how much it rises a metre east and north. False: none was found
using GroundPort = bool (*)(double x, double y, double top, double* z, double* gx, double* gy);

constexpr int kProbesMost = planted(kNoProbeCap) ? 800 : 8;   // in a tick, all arrows together
constexpr double kAbove = 2.0, kWithin = 3.0;                 // m: a probe starts so far over the route; what it finds counts so near the
                                                              // route's height
constexpr double kAimAgain = 0.3;                             // m: an arrow is due again when its place has moved so far
constexpr double kTrustWithin = 100.0, kCheckLast = 30.0;     // m from the car: a ground found within the one is near, and asked once more
                                                              // within the other
constexpr double kAgain = 0.5, kAgainWithin = 250.0;          // s between two asks where nothing or only a far ground was found; m: only so
                                                              // near the car
constexpr double kFarAgree = 0.25;                            // m: a far ground lends only when it is so near to what the near ones say
constexpr double kLift = 0.2;                                 // m over the route: where there is nothing to borrow
constexpr double kBorrowLift = 0.02, kBorrowAgain = 0.01, kBorrowEvery = 0.25;  // m over what is borrowed; m of change that counts; s
                                                              // between two looks
constexpr double kOwedTau = 0.08, kOwedLeast = 0.005;         // s: what is owed falls to 1/e in this; m: so little is dropped
constexpr double kCarry = 0.5;                                // the steepest slope a height is carried on
constexpr double kOnPlace = 0.002;                            // m: an arrow so near to where it goes is there
constexpr double kStill = 0.30, kOverWater = 0.40;            // m: the sea's still surface, 0.20 under its routes; an arrow lies so far over it
constexpr double kAsFar = planted(kLastBitLends) ? 0.0 : 1e-6;  // m: two that lend are equally far when they differ by no more

enum Rung : int32_t { kFarOff, kCloseBy, kChecked };          // how far a ground that was found is believed

struct Sloped { double z, gx, gy; };           // a height, or one over the route, and its slopes
struct Ground { double x, y, z, gx, gy; };     // the road round one place, a plane
struct OnGround {                              // what an arrow shows
    double z, along, across;                   // its height; how much the ground rises a metre the arrow's way, and to its right
    int32_t trust;                             // 0 borrowed or carried, 1 far, 2 near, 3 checked or the sea
};

// the height of this ground at the place p, and its slopes
inline Sloped plane(const Ground& g, const P3& p) {
    const double by = g.gx * (p.x - g.x) + g.gy * (p.y - g.y), most = kCarry * std::hypot(p.x - g.x, p.y - g.y);
    return {g.z + clamp(by, -most, most), g.gx, g.gy};
}

struct Height {               // what one arrow lies on
    uint32_t id;              // the arrow's; the record is made anew when the id is new, not when its place in the table is. 0: none
    bool hasOwn, hasTo, isNew, asked;
    Ground own, to;           // the ground under it, and the one found where it is going
    Sloped lent;              // over the route, borrowed: what it lies on while `own` is not known
    Sloped owed;              // still to be eased off
    P3 askedAt;               // where a probe was last made for it, and when
    double at;
    bool wanting;             // that probe found nothing
    int32_t rung;             // of the ground found last
    bool lends, sea;          // others may borrow it; it is the sea's surface
    OnGround shows;

    void start(uint32_t arrow) {
        *this = {};
        id = arrow;
        isNew = wanting = true;
    }

    // at its place p, with nothing owed
    Sloped goal(const P3& p) const {
        if (!hasOwn) return {p.z + lent.z, lent.gx, lent.gy};
        if (!hasTo) return plane(own, p);
        const Ground &a = own, &b = to;  // straight from the one to the other; beside that way by their slopes
        const double vx = b.x - a.x, vy = b.y - a.y;
        const double u = clamp(((p.x - a.x) * vx + (p.y - a.y) * vy) / std::max(vx * vx + vy * vy, 1e-9), 0.0, 1.0);
        const auto between = [u](double m, double n) { return m + u * (n - m); };
        return plane({between(a.x, b.x), between(a.y, b.y), between(a.z, b.z), between(a.gx, b.gx), between(a.gy, b.gy)}, p);
    }
    // Another ground, and nothing moves by it: the difference to `was`, the goal before, is owed
    void owe(const Sloped& was, const P3& p) {
        const Sloped is = goal(p);
        owed = {owed.z + was.z - is.z, owed.gx + was.gx - is.gx, owed.gy + was.gy - is.gy};
    }
    void rest(const Ground& ground, const P3& p) {
        const Sloped was = goal(p);
        own = ground;
        hasOwn = true;
        hasTo = false;
        owe(was, p);
    }
    void borrow(const Sloped& over, const P3& p) {
        const Sloped was = goal(p);
        lent = over;
        owe(was, p);
    }
};

struct Heights {
    Height records[kRecordsMost];  // beside the arrows' records
    double look;                   // when the next look at what is borrowed is due
    int32_t probes;                // made in this tick; tick() of line_core.h sets it back

    // this tick's
    struct Want {                  // an arrow of the line; goes: the place it is on its way to
        int32_t i;
        double station;
        P3 point, goes;
        P2 way;
    };
    struct Lender { P3 at; Sloped over; bool lends, trusted; };
    List<Want, kRecordsMost> wants;  // the nearest first
    Lender lenders[kRecordsMost];    // beside `wants`

    void start() {
        for (Height& h : records) h.id = 0;
        look = 0.0;
        probes = 0;
    }

    // what the arrow in the i-th record shows: one that the last tick() did not have shows the route's own height
    OnGround shown(int i, const Arrow& a) const { return records[i].id == a.id ? records[i].shows : OnGround{a.point.z, 0.0, 0.0, 0}; }

    // behind the places of the arrows. law: with a line
    void tick(const Moment& now, const Roster& roster, const Law& law, GroundPort probe) {
        collect(roster, law);
        settle(now, (*law.pool)[law.lines[law.lines.n - 1].shown].seas, probe);
    }

    // what lies at the places in `wants`. seas: those of their line
    void settle(const Moment& now, const List<Stretch, kSeasMost>& seas, GroundPort probe) {
        for (int n = 0; n < wants.n; ++n) lenders[n] = lender(wants[n]);
        for (int n = 0; n < wants.n; ++n) {
            bool onSea = false;
            for (const Stretch& w : seas) onSea = onSea || (w.from <= wants[n].station && wants[n].station <= w.to);
            ask(n, now, onSea, probe);
        }
        if (now.t >= look) {
            look = now.t + kBorrowEvery;
            for (const Want& w : wants) {
                Height& h = records[w.i];
                if (h.hasOwn) continue;
                const Sloped over = borrowed(w.point, false);
                if (std::max({std::fabs(over.z - h.lent.z), std::fabs(over.gx - h.lent.gx), std::fabs(over.gy - h.lent.gy)}) > kBorrowAgain)
                    h.borrow(over, w.point);
            }
        }
        for (const Want& w : wants) show(w, now.dt);
    }

    // the arrows on the line, the nearest first
    void collect(const Roster& roster, const Law& law) {
        const Whole& newest = law.lines[law.lines.n - 1];
        wants.n = 0;
        for (const int i : roster.order) {
            const Arrow& a = roster.arrows[i];
            if (a.leaves) {
                records[i].id = 0;
                continue;
            }
            if (records[i].id != a.id) records[i].start(a.id);
            int n = wants.n++;
            for (; n && wants[n - 1].station > a.station; --n) wants[n] = wants[n - 1];
            P3 goes = law.changes.n ? newest.at(*law.pool, a.station) : a.point;
            goes.x += a.laid.x - a.point.x;  // (what the walls add is the same there)
            goes.y += a.laid.y - a.point.y;
            wants[n] = {i, a.station, a.laid, goes, a.aims};
        }
    }

    void ask(int n, const Moment& now, bool onSea, GroundPort probe) {
        const Want& w = wants[n];
        Height& h = records[w.i];
        const bool isNew = h.isNew;
        if (isNew) h.lent = borrowed(w.point, false);
        h.isNew = false;
        if (h.hasTo && dist(w.point, w.goes) <= kOnPlace) h.rest(dist(h.to, w.point) < dist(h.own, w.point) ? h.to : h.own, w.point);
        const double away = dist(w.goes, now.at);
        if (!isDue(h, w.goes, onSea, away, now.t) || (!onSea && probes == kProbesMost)) return;
        const bool moved = !h.asked || dist(w.goes, h.askedAt) > kAimAgain;
        Ground found;
        if (ground(w.goes, onSea, probe, found)) {
            if (dist(w.point, w.goes) <= kAimAgain) {
                h.rest(found, w.point);
                if (isNew) h.owed = {};  // (made, and laid straight on it)
            } else {                     // from what it lies on here to that: nothing changes in this tick
                const Sloped here = h.goal(w.point);
                h.own = {w.point.x, w.point.y, here.z, here.gx, here.gy};
                h.to = found;
                h.hasOwn = h.hasTo = true;
            }
            h.wanting = false;
            h.sea = onSea;
            h.rung = onSea ? kChecked : rung(away);
            h.lends = !onSea && mayLend(found.z - w.goes.z, away, w.goes);
            lenders[n] = lender(w);
        } else if (moved || h.sea) {
            h.wanting = true;
            h.lends = h.sea = false;
        } else if (h.rung == kCloseBy && away <= kCheckLast) {
            h.rung = kChecked;           // (the last look counts, whatever it finds)
        }
        h.asked = true;
        h.askedAt = w.goes;
        h.at = now.t;
    }

    static bool isDue(const Height& h, const P3& goes, bool onSea, double away, double t) {
        if (!h.asked || onSea != h.sea) return true;
        if (onSea) return false;  // (level everywhere)
        if (dist(goes, h.askedAt) > kAimAgain) return true;
        if (h.wanting || h.rung == kFarOff) return away <= kAgainWithin && t - h.at >= kAgain - 1e-9;
        return h.rung == kCloseBy && away <= kCheckLast;
    }

    // what is found at the place p. False: nothing
    bool ground(const P3& p, bool onSea, GroundPort probe, Ground& out) {
        out = {p.x, p.y, kStill + kOverWater, 0.0, 0.0};
        if (onSea) return true;
        ++probes;
        const bool hit = probe(p.x, p.y, p.z + kAbove, &out.z, &out.gx, &out.gy);
        const bool bed = out.z < kStill && kStill <= p.z;  // (under the water, and the route is not: beside a shore)
        return hit && std::fabs(out.z - p.z) <= kWithin && !bed;
    }

    static int32_t rung(double away) { return away <= kCheckLast ? kChecked : away <= kTrustWithin ? kCloseBy : kFarOff; }

    // What the ground at p is said to be over the route, by the two nearest that lend; of two equally far the first in the row. trusted: only
    // those of a near ground. any: there was one
    Sloped borrowed(const P3& p, bool trusted, bool* any = nullptr) const {
        const Lender *a = nullptr, *b = nullptr;
        double da = 0, db = 0;
        for (int n = 0; n < wants.n; ++n) {
            const Lender& l = lenders[n];
            if (!l.lends || (trusted && !l.trusted)) continue;
            const double d = dist(p, l.at);
            if (!a || d < da - kAsFar) {
                b = a;
                db = da;
                a = &l;
                da = d;
            } else if (!b || d < db - kAsFar) {
                b = &l;
                db = d;
            }
        }
        if (any) *any = a;
        if (!a) return {kLift, 0.0, 0.0};
        const double u = b && da + db > 0 ? da / (da + db) : 0.0;
        if (!b) b = a;
        return {a->over.z + u * (b->over.z - a->over.z) + kBorrowLift, a->over.gx + u * (b->over.gx - a->over.gx),
                a->over.gy + u * (b->over.gy - a->over.gy)};
    }

    // a ground found so far over the route: may others borrow it?
    bool mayLend(double over, double away, const P3& p) const {
        bool any;
        const Sloped say = borrowed(p, true, &any);
        return rung(away) >= kCloseBy || !any || std::fabs(over - say.z) <= kFarAgree;
    }

    Lender lender(const Want& w) const {
        const Height& h = records[w.i];
        if (!h.lends) return {w.point, {}, false, false};
        const Sloped g = h.goal(w.point);
        return {w.point, {g.z - w.point.z, g.gx, g.gy}, true, h.rung >= kCloseBy};
    }

    void show(const Want& w, double dt) {
        Height& h = records[w.i];
        const double left = std::exp(-dt / kOwedTau);
        h.owed = {h.owed.z * left, h.owed.gx * left, h.owed.gy * left};
        if (std::max({std::fabs(h.owed.z), std::fabs(h.owed.gx), std::fabs(h.owed.gy)}) <= kOwedLeast) h.owed = {};
        const Sloped g = h.goal(w.point);
        const double gx = g.gx + h.owed.gx, gy = g.gy + h.owed.gy;
        h.shows = {g.z + h.owed.z, gx * w.way.x + gy * w.way.y, gx * w.way.y - gy * w.way.x, h.wanting ? 0 : h.rung + 1};
    }
};

}  // namespace line
