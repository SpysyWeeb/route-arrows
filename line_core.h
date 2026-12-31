// The arrow engine: one function, tick(), that knows nothing of the game: numbers in, arrows out.
//
//     static line::State state;                       // zeros; the caller keeps it, and Outputs with it
//     if (!line::start(state, out, icons)) ...        // not started: the icons cannot be moved in this session
//     line::tick(state, in, out, ground, icons);      // once a tick, a held one too
//     line::watch(state, out);                        // behind it, in a test build: did the line break?
//     line::stop(state, icons);                       // every icon goes
#pragma once

#include "line_draw.h"
#include "line_wanted.h"
#include "line_wave.h"

namespace line {

// ---- in -----------------------------------------------------------------------------------------------------------------
constexpr int kRouteKinds = 3;   // the waypoint's route, a mission's, a race's
struct Inputs {
    double now;                  // the game's clock
    bool runs;                   // false: the game is paused, or the step did not get as far as the route
    bool hasCar;
    bool touched;                // a row was set since the last tick that was not held
    bool resumed;                // the last tick was held, or this one comes after a gap
    Car car;
    Slot slots[kSlots];
    Route route;                 // the read of the slot asked for: Outputs.slot of the last tick
    Rows rows[kRouteKinds];
    double reach;                // Draw Distance as it is in effect, metres
    int32_t icons;               // those the game itself holds
    Beat beat;                   // of the music
};

// ---- out ------------------------------------------------------------------------------------------------------------------
struct ArrowNow {                // an arrow as it is now
    uint32_t id, line;
    int32_t gen, k;
    bool leaves;
    int32_t step, showed;        // its strength; the one it had when it left
    P3 point;                    // its z is the route's
    P2 way;
    OnGround on;                 // its height and how it lies
};
struct Booked {                  // a change that was booked in this tick
    bool there;
    double from, way, pay;       // the station where its front began; the largest way, m; the seconds each arrow takes
    bool moved;                  // a move of the route, not a step of the chain alone
};
// A held tick sets only `held`, `full`, the news and `booked`; all else is still that of the tick before, the counts of a tick too.
struct Outputs {
    bool held;                   // no car in this tick, and nothing has moved
    bool there;                  // there is a line
    double t;                    // the engine clock
    double station, side, lag;   // the car on the line
    double speed;                // the smoothed one
    double show;                 // how much of the line the Route keeper shows
    double presence;             // how much of it is shown
    bool hidden;                 // it is not, and is not on its way back
    Why why;                     // why it is hidden or goes
    double apart;                // m: how far beside the line the chain is hooked to the car, 0: it is not
    bool tracked, level, hurries, wet, waits;
    int32_t lane, lo, hi, gen, lines, changes;
    int32_t made, waiting;       // arrows made in this tick; places that have none yet
    int32_t probes;              // made in this tick
    int32_t creates, removes, icons;      // icons made and taken away in this tick; icons that are out
    double waveClock, waveLead;           // the wave: its clock; its place at the passing point
    int32_t waveArrows;                   // ...and the arrows from one front to the next
    List<ArrowNow, kRecordsMost> arrows;  // in the order they were made
    int32_t slot;                // the one to read in the next tick, kNoSlot: none
    NewsList news;               // the Route keeper's
    Booked booked;
    uint16_t full;               // the tables that filled, a bit each by enum Table
};

#if LINE_TRIP
// ---- the tripwire's memory ----------------------------------------------------------------------------------------------------
enum class Bound : uint8_t { none, tick, across, steep, outside, inside, many };  // what watch() looks at
struct Trip {
    Bound bound;             // none: the line holds
    int32_t k;               // the arrow's number in the row
    double ahead, value;     // m from the car's front to it; what it came to
};
struct Tripwire {
    struct Was { uint32_t id; double station; P3 point; };
    Law before;              // the law as the last tick left it
    Was last[kRecordsMost];  // the arrows on the line then, beside their records
    double end;              // ...and the last station of the known road
    bool fills;              // places wait for their arrows, since:
    double since;
    double from, to;         // ...and between these two stations a place has an arrow now if it had one then
    bool wet;                // on water, or a change that was booked there is still being paid
    bool spoke;              // ...last at:
    double at;

    void start(Pool* pool) {
        before.start(pool);
        spoke = false;
        drop();
    }
    void drop() {
        before.drop();
        for (Was& a : last) a.id = 0;
        end = 0.0;
        fills = wet = false;
    }
};
#endif

// ---- the State --------------------------------------------------------------------------------------------------------------
// One object, all zeros until start(). It stays where it is: the pieces and the pool point into it.
struct State {
    Moment now;  // the last tick's that was not held
    Tables tables;
    Pool pool;
    Work work;
    Intake intake;
    Motion motion;
    OnLine on;
    Keeper<OnLine> keeper;
    Bends bends;
    Wanted wanted;
    Law law;
    Roster roster;
    Walls walls;
    Heights heights;
    Wave wave;
    Drawer drawer;
#if LINE_TRIP
    Tripwire trip;
#endif
};

// Sets counts, flags and numbers; it does not clear the pool. False: the icons cannot be moved in this session, and tick() is not to be called
template <class Icons>
bool start(State& s, Outputs& out, Icons& icons) {
    s.tables = {};
    s.pool.start(&s.tables);
    s.intake = {};
    s.motion = {};
    s.on.start(&s.motion);
    s.keeper.start(&s.pool, &s.work, &s.tables, &s.on);
    s.bends.begin();
    s.wanted.start();
    s.law.start(&s.pool);
    s.roster.start(&s.tables);
    s.walls.start();
    s.heights.start();
    s.wave.start();
    s.drawer.start();
#if LINE_TRIP
    s.trip.start(&s.pool);
#endif
    out = {};
    out.hi = -1;
    out.slot = kNoSlot;
    return icons.start();
}

// The bends, the row of arrows, the lines in use, the places and the wave. more: so many metres beyond the reach the road is looked at
inline void lay(State& s, const Moment& now, const Inputs& in, double more, GroundPort ground, WallPort feel) {
    const Line& line = s.keeper.line;
    const Rows& rows = in.rows[line.kind];
    const double station = s.on.place.station;
    for (const News& n : s.keeper.news) {
        if (n.what == What::first || n.what == What::replaced) {
            s.law.begin(line.shown, s.on.place);
            s.roster.anew(line.id);
            s.bends.anew(station + kBendStart);
            s.walls.start();
        } else if (n.what == What::newTail) {
            s.roster.tail(n.sx);
            s.bends.tail(n.sx);
        }
    }
    const Shown& shown = s.pool[line.shown];
    s.bends.tick(now.t, rows, shown, station, in.reach + more);
    s.roster.tick(now, s.bends, station, s.law.gap, shown.lo, std::min(station + in.reach, double(shown.final)), shown.final, in.icons, s.drawer.refused);
    s.law.tick(now, line.shown, s.on, s.keeper.news, rows.lead, rows.lane, in.reach, s.roster.row);
    s.on.wasTracked = s.law.onRoad.tracked;
    if (s.law.fades > -kNoLimit) s.roster.anew(s.law.fades, now.t);
    for (const int i : s.roster.order) {
        Arrow& a = s.roster.arrows[i];
        if (a.leaves) continue;
        const Lies pose = s.law.pose(a.station);
        a.point = planted(kBareBirths) && a.born == now.t ? shown.spine().at(a.station) : pose.at;
        a.way = pose.way;
    }
    s.walls.tick(now, s.law, station, rows.size, feel);
    for (const int i : s.roster.order) {
        Arrow& a = s.roster.arrows[i];
        if (a.leaves) continue;
        const Lies lies = s.walls.lay(a.station, {a.point, a.way});
        a.laid = lies.at;
        a.aims = lies.way;
    }
    if (!s.wanted.hidden(now.t)) s.heights.tick(now, s.roster, s.law, ground);
    s.wave.tick(now, station, rows, s.bends, in.beat);
}

// The strength that is shown, and the icons
template <class Icons>
void draw(State& s, const Moment& now, const Rows& rows, Icons& icons) {
    s.drawer.arrows.n = 0;
    for (const int i : s.roster.order) {
        const Arrow& a = s.roster.arrows[i];
        const OnGround on = s.heights.shown(i, a);
        const bool due = !a.leaves && s.wave.due(i, a);
        s.drawer.arrows.add({i, a.id, a.station, a.leaves, due && rows.pulse != kPulseOff, a.step,
                             {{a.laid.x, a.laid.y, on.z}, a.aims, on.along, on.across, rows.size, rows.tilt, rows.thickness}});
    }
    s.drawer.tick(now.t, s.wanted.presence(now.t), 1.0 - rows.transparency / 100.0, icons);
}

// what the tick has come to
inline void show(const State& s, const Moment& now, Outputs& out) {
    const Law& law = s.law;
    out.t = now.t;
    out.there = law.there;
    const Place p = law.there ? s.on.place : Place{};
    out.station = p.station;
    out.side = p.side;
    out.lag = p.lag;
    out.level = p.level;
    out.speed = s.motion.speed;
    out.show = s.keeper.show;
    out.presence = s.wanted.presence(now.t);
    out.hidden = s.wanted.hidden(now.t);
    out.why = s.wanted.why;
    out.slot = s.keeper.slot;
    out.news = s.keeper.news;
    out.apart = law.there ? law.lines[law.lines.n - 1].lead.apart : 0.0;
    out.tracked = law.track.tracked;
    out.hurries = law.hurries.n;
    out.wet = law.wet;
    out.waits = law.waits;
    out.lane = law.lane;
    out.lines = law.lines.n;
    out.changes = law.changes.n;
    if (law.booked) {
        const Change& c = law.changes[law.changes.n - 1];
        out.booked = {true, c.pieces[0].o, c.way, c.pay, c.moved};
    }
    const Roster& r = s.roster;
    if (r.laid) {
        out.lo = r.row.lo;
        out.hi = r.row.hi;
    }
    out.gen = r.gen;
    out.made = r.made;
    out.waiting = r.waiting;
    out.probes = s.heights.probes;
    out.creates = s.drawer.creates;
    out.removes = s.drawer.removes;
    out.icons = s.drawer.icons;
    out.waveClock = s.wave.clock;
    out.waveLead = s.wave.lead;
    out.waveArrows = s.wave.arrows;
    out.arrows.n = 0;
    for (const int i : r.order) {
        const Arrow& a = r.arrows[i];
        out.arrows.add({a.id, a.line, a.gen, a.k, a.leaves, a.step, a.showed, a.laid, a.aims, s.heights.shown(i, a)});
    }
}

// feel: null where the game cannot tell of walls; then the arrows lie as the law says
template <class Icons>
void tick(State& s, const Inputs& in, Outputs& out, GroundPort ground, Icons& icons, WallPort feel = nullptr) {
    Moment now;
    s.tables.full = 0;
    out.news.n = 0;
    out.booked.there = false;
    out.held = !s.intake.tick(in.now, in.runs, in.hasCar ? &in.car : nullptr, now);
    if (!out.held) {
        s.motion.tick(now, in.now);
        s.now = now;
        bool wanted[kRouteKinds];
        for (int k = 0; k < kRouteKinds; ++k) wanted[k] = in.rows[k].arrows;
        const int slot = std::max(in.route.slot, 0);  // (kNoSlot: nothing was read, and nothing begins)
        const double more = farther(in.rows[s.keeper.there ? s.keeper.line.kind : kindOf(slot, in.slots[slot].kind)]);
        s.keeper.tick(now, in.route, in.slots, wanted, in.reach + more);
        const Rows& rows = in.rows[s.keeper.there ? s.keeper.line.kind : 0];
        s.wanted.tick(now, stateOf(s.keeper), rows, in.resumed, s.wanted.isNew(s.keeper), in.touched);
        s.heights.probes = 0;
        if (s.keeper.there) {
            lay(s, now, in, more, ground, feel);
        } else {
            s.law.drop();
            s.roster.drop();
        }
        draw(s, now, rows, icons);
        show(s, now, out);
    }
    out.full = s.tables.full;
}

// Every icon goes: the plugin stops, or the engine is started anew
template <class Icons>
void stop(State& s, Icons& icons) { s.drawer.stop(icons); }

#if LINE_TRIP
// ---- the tripwire ---------------------------------------------------------------------------------------------------------------
// Behind every tick(): does what is shown hold what the design promises? It works out much of the tick once more, so it is in no public
// build. What it finds it says once in kTripEvery seconds at most.
//     tick      an arrow moved in the tick of a change by more than the change leaves it: the law is run once more from the last tick, at the
//               same time and with the same car, but without the news, save that the car was found again. (Where road was put before a line in
//               use, atJoint() takes off what that turns. Not on the chain where only one of the two lets the car go: there they lie still)
//     across    two neighbours lie apart across their two directions, by the metre of road, more than the bare roads in use do there, and more than
//               one bend from the one direction to the other explains. (Neighbours: they lie as far apart as two arrows of a straight, or less. It
//               is not asked behind the bumper of a car that the chain is hooked to: they are on their way out beside it. Nor, with gaps on
//               purpose, where they lie over kTripApart apart, or a road in use turns by over kTripCorner between the two: there two points and a
//               mean direction say nothing)
//     steep     they stand steeper than on every whole line in use
//     outside   an arrow lies beside all of the lines in use
//     inside    an arrow was made between two that were there, or given up between the car and the row's end, without a new road,
//               or a car taken up or let go. (One beyond the end of the known road goes when that road gets longer; and with gaps on purpose one
//               may be made where the bends say something else than before: beyond a new tail, or in road that was put before the first point)
//     many      too many arrows made, or probes, in a tick
constexpr double kTripTick = 0.02, kTripOutside = 0.10;                                       // m
constexpr double kTripAcross = 0.22;                                                          // m a metre
constexpr double kTripSteep = 0.15, kTripSteepSea = 0.30;                                     // m a metre
constexpr double kTripApart = 30.0;                                                           // m, the widest Spacing
constexpr double kTripCorner = 45.0;                                                          // degrees
constexpr int kTripMade = 4, kTripProbes = 12;
constexpr double kTripEvery = 30.0;                                                           // s

// how far b lies from a across the mean of their directions, by the metre
inline double across(const Lies& a, const Lies& b, double metres) {
    const double x = a.way.x + b.way.x, y = a.way.y + b.way.y;
    return std::fabs(x * (b.at.y - a.at.y) - y * (b.at.x - a.at.x)) / std::hypot(x, y) / metres;
}

// When road is put before the first station of a line in use (beside()), the direction there comes from both sides from then on and no longer
// from one, and what the chain has aside there turns with it. That is no break, and it is once. -> m that an arrow at station s may have moved
// by it: only less than a metre beyond such a station, and only in the tick in which the road was put there. was: the law without the news
inline double atJoint(const Pool& pool, const Law& was, const Law& is, double s) {
    double out = 0.0;
    for (const Whole& old : was.lines)
        for (const Whole& now : is.lines) {
            const Spine a = pool[old.shown].spine(), b = pool[now.shown].spine();
            if (old.own == now.own && b.lo < a.lo && a.lo <= s && s < a.lo + 1)
                out = std::max(out, std::fabs(turn(lies(a, s, leadWayAt).way, lies(b, s, leadWayAt).way) * (kPi / 180.0) * now.lead.aside(s)));
        }
    return out;  // (the most of the lines: what is shown is a mean of them)
}

inline Trip watch(State& s, const Outputs& out) {
    Tripwire& w = s.trip;
    if (out.held) return {};
    if (!out.there) {
        w.drop();
        return {};
    }
    const Law& law = s.law;
    const Roster& roster = s.roster;
    const Bends& bends = s.bends;
    const Moment& now = s.keeper.now;
    const NewsList& news = s.keeper.news;
    const Shown& shown = s.pool[s.keeper.line.shown];
    const double front = s.on.place.station + now.nose, spacing = roster.row.spacing;
    const News* const tail = news.find(What::newTail);
    const double sx = tail ? tail->sx : std::numeric_limits<double>::infinity();  // (beyond it lies another road)
    const double known = shown.final > w.end ? w.end : std::numeric_limits<double>::infinity();
    const bool fresh = news.find(What::first) || news.find(What::replaced) || bends.changed;
    w.wet = law.wet || (w.wet && law.changes.n);

    Trip worst = {};                                             // of the first bound that is broken
    const auto say = [&](Bound bound, double value, double limit, int k) {
        if (value <= limit || (worst.bound != Bound::none && !(worst.bound == bound && value > worst.value))) return;  // (a value that is no number speaks)
        worst = {bound, k, k * spacing - front, value};
    };
    const auto wasThere = [&](int i) { return w.last[i].id == roster.arrows[i].id && !roster.arrows[i].leaves; };

    // the tick of a change
    const bool changed = law.booked || s.on.place.serial != s.on.was.serial || tail || news.find(What::sameRoad) || news.find(What::turns);
    if (changed && !fresh && w.before.there) {
        OnLine on = s.on;
        on.place = on.was;
        NewsList none;
        none.n = 0;
        if (news.find(What::foundAgain)) none.tell(What::foundAgain);  // (the older lines do not follow the car through its leap)
        w.before.tick(now, w.before.seen, on, none, w.before.lead, w.before.lane, law.reach, law.row, true);
        const double still = w.before.still != law.still ? std::max(w.before.over(), law.over()) : -kNoLimit;
        for (const int i : roster.order) {
            const Arrow& a = roster.arrows[i];
            if (!wasThere(i) || a.station > sx || a.station <= std::max(w.before.fades, still)) continue;
            const double by = std::min(dist(a.point, w.before.at(a.station)), dist(a.point, w.last[i].point));  // (one that stands still has not stepped)
            say(Bound::tick, by - atJoint(s.pool, w.before, law, a.station), kTripTick, a.k);
        }
    }

    // each arrow, and the one before it
    struct Beside {                       // an arrow, and the lines in use at its station
        const Arrow* arrow;
        double side, sides[kLinesMost];   // to the left of the newest road
        Lies bare[kLinesMost];            // the roads themselves
    };
    const double steepMost = w.wet ? kTripSteepSea : kTripSteep;
    const Arrow* row[kPlacesMost] = {};
    for (const int i : roster.order)
        if (const Arrow& a = roster.arrows[i]; !a.leaves) row[a.k - roster.row.lo] = &a;
    double bumper = -std::numeric_limits<double>::infinity();
    for (const Whole& l : law.lines)
        if (l.lead.chain.n) bumper = std::max(bumper, l.lead.front);
    Beside pair[2];
    Beside *last = &pair[0], *here = &pair[1];
    last->arrow = nullptr;
    for (const Arrow* arrow : row) {
        if (!arrow) continue;
        const Arrow& a = *arrow;
        here->arrow = arrow;
        const Lies road = lies(shown.spine(), a.station);
        const auto sideOf = [&](const P3& p) { return road.way.x * (p.y - road.at.y) - road.way.y * (p.x - road.at.x); };
        here->side = sideOf(a.point);
        for (int n = 0; n < law.lines.n; ++n) {
            here->sides[n] = sideOf(law.lines[n].at(s.pool, a.station));
            here->bare[n] = lies(s.pool[law.lines[n].shown].spine(), a.station);
        }
        const auto span = [&](int count, auto&& of) {        // how far of(-1) lies outside the others
            double lo = of(0), hi = lo;
            for (int n = 1; n < count; ++n) {
                lo = std::min(lo, of(n));
                hi = std::max(hi, of(n));
            }
            return std::max(of(-1) - hi, lo - of(-1));
        };
        say(Bound::outside, span(law.lines.n, [&](int n) { return n < 0 ? here->side : here->sides[n]; }), kTripOutside, a.k);
        if (last->arrow && a.k - last->arrow->k <= bends.every) {
            const double metres = a.station - last->arrow->station;
            double corner = 0.0, turns = 0.0;                // the road's own; degrees
            for (int n = 0; n < law.lines.n; ++n) {
                corner = std::max(corner, across(last->bare[n], here->bare[n], metres));
                turns = std::max(turns, std::fabs(turn(last->bare[n].way, here->bare[n].way)));
            }
            const double bend = std::sin(std::fabs(turn(last->arrow->way, a.way)) * kPi / 360) * dist(last->arrow->point, a.point) / metres;
            if (last->arrow->station >= bumper && metres <= kTripApart && (turns <= kTripCorner || (bends.every == 1 && !bends.turnsOnly)))
                say(Bound::across, across({last->arrow->point, last->arrow->way}, {a.point, a.way}, metres) - std::max(corner, bend), kTripAcross, a.k);
            const auto slope = [&](int n) { return (n < 0 ? here->side - last->side : here->sides[n] - last->sides[n]) / metres; };
            say(Bound::steep, span(law.lines.n, slope), steepMost, a.k);
        }
        std::swap(last, here);
    }

    // Arrows come and go at the ends of the row. What was made since the row was last whole counts as made at once
    if ((roster.made || roster.waiting) && !w.fills) {
        w.fills = true;
        w.since = now.t;
        w.from = bends.from;
        w.to = bends.to;
    }
    w.from = std::max(w.from, bends.from);
    w.to = std::min(w.to, bends.to);
    double nearest = std::numeric_limits<double>::infinity(), farthest = -nearest;
    for (const int i : roster.order)
        if (const Arrow& a = roster.arrows[i]; wasThere(i) && !(w.fills && a.born >= w.since)) {
            nearest = std::min(nearest, a.station);
            farthest = std::max(farthest, a.station);
        }
    for (const int i : roster.order)
        if (const Arrow& a = roster.arrows[i];
            !a.leaves && !wasThere(i) && std::max(nearest, w.from) < a.station && a.station < farthest && a.station <= w.to)
            say(Bound::inside, 1, 0, a.k);
    if (!roster.waiting) w.fills = false;
    for (int i = 0; i < kRecordsMost; ++i)
        if (const double at = w.last[i].station; w.last[i].id && !wasThere(i) && !fresh && std::max({roster.begins, double(shown.lo), law.fades}) < at &&
                                                 at <= std::min({sx, known, roster.row.hi * spacing}))
            say(Bound::inside, 1, 0, static_cast<int>(std::lround(at / spacing)));
    say(Bound::many, roster.made, kTripMade, 0);
    say(Bound::many, s.heights.probes, kTripProbes, 0);

    w.before = law;
    w.end = shown.final;
    for (int i = 0; i < kRecordsMost; ++i) {
        const Arrow& a = roster.arrows[i];
        w.last[i] = {a.id && !a.leaves ? a.id : 0, a.station, a.point};
    }
    if (worst.bound == Bound::none || (w.spoke && now.t - w.at < kTripEvery)) return {};
    w.spoke = true;
    w.at = now.t;
    return worst;
}
#endif

}  // namespace line
