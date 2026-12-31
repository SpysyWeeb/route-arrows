// Sideways law A in the world: where station s of the line lies now. Every change turns the line that is shown into a new whole line,
// along a front that starts at the car.
//
// A whole line is the route as it lay after a change, and the chain on it (line_lead.h) with the car where it is now:
//
//     shown_0(s, t) = line_0(s, t)
//     shown_n(s, t) = shown_(n-1)(s, t) + share_n(s, t) x ( line_n(s, t) - shown_(n-1)(s, t) )     for the changes still being paid
//     share_n(s, t) = E( (clock(t) - a_n(s)) / d_n(s) )     a_n(s): when the front reaches s
//                                                           d_n(s) = pay_n + together x (land_n - a_n(s))
//
// All of these are places in the world, so what is shown is a mean of whole lines: nothing is thrown outside them. land_n is when the
// front reaches the farthest place that the change moves: with together = 1 all arrows arrive at once, with 0 each in its own time.
//
//     clock     the changes' own, seconds, which runs ahead of the engine clock before a decision point
//     z         the route's
#pragma once

#include "line_lead.h"
#include "line_roster.h"

namespace line {

// How a change moves over, one line for each kind. An arrow is on its way for `pay` s and kPayAMetre more for each metre of the largest way that
// one has to go, `most` s at the most. The front runs `ahead` m/s ahead of the car at least, and so fast that it is at the end of the reach after
// `cross` s. With `late` there are two: one creeps out at `creep` m/s ahead of the car, the fast one follows it `late` s later and passes it, and
// all arrows arrive together
struct Movement { double pay, most, ahead, cross, creep, late; };
constexpr double kNoLimit = std::numeric_limits<double>::infinity();
constexpr Movement kMovements[] = {    // a move of the route, by the row Lane Changes
    {0.50, kNoLimit, 300.0, kNoLimit, 0.0, 0.0},  // Wave: one arrow after another, from the car to the far end
    {0.60, kNoLimit, 200.0, 0.80, 120.0, 0.25},   // Smooth
    {0.30, kNoLimit, 300.0, 0.30, 0.0, 0.0},      // Quick
};
constexpr Movement kOnWater = {0.60, 1.00, 200.0, 1.00, 0.0, 0.0};       // a move there, whatever the row says: the game lays a boat's route
                                                                         // anew every 1 to 2 s
constexpr Movement kLeadStep = {0.30, kNoLimit, 200.0, 1.00, 0.0, 0.0};  // the chain alone: its end stepped, or it came on or went off less
                                                                         // than kOverAtOnce aside
constexpr double kPayAMetre = 0.05;    // s
constexpr double kWaveSlope = 0.20;    // the steepest a front may stand along the road, metres sideways a metre
constexpr double kKeepAhead = 2.0 / 3; // a front that is less than this share of its lead ahead of the car runs faster from here on
constexpr double kBackWithin = 0.6, kBackShare = 0.4, kBackTime = 0.3;  // a move of the route undone within this time, s, to within this
                                       // share of it, is taken back: what has moved of it returns in the last, s
constexpr double kNothing = 0.01;      // m: a change under this everywhere in the reach is no event
constexpr double kHurryLeast = 0.05;   // s: a line that would be this late before a decision point hurries
constexpr int kNarrow = 100;           // m beyond a line's end: a bend there may be too tight for the way beside it (line_lead.h's kTight)
constexpr double kOverAtOnce = 1.0;    // m: the chain comes on, or goes off, farther aside than this only while no arrow lies on it
constexpr double kOpens = 0.4;         // s in which the row's beginning goes from the car to the chain's end, or back

// The line `own` as far as it holds: from its first station up to station `known`. Before and beyond that it runs beside the line `after` at
// the distance, along and across, that the two have there. Its lane steps, seas and decision points stay its own. car: its station. When there
// is nothing to add it is `own` itself.
inline Ref beside(Pool& pool, Ref own, double known, Ref after, double car) {
    const Shown &mine = pool[own], &other = pool[after];
    const Spine a = mine.spine(), b = other.spine();
    const int first = a.lo, last = std::min(floored(known), a.hi());
    const bool before = b.lo < first && first < b.hi(), beyond = std::max(first, int(b.lo)) < last && last < b.hi();
    if (!before && !beyond) return own;

    struct Apart { double on, left, up; };                 // from b to a at a station of both: along b, to its left, over it
    const auto apart = [&](int s, int i) {                 // i: along b from its i-th sample to the next
        const P3 &p = a.q[s - a.lo], &q = b.q[s - b.lo], &from = b.q[i], &to = b.q[i + 1];
        double m = dist(from, to);
        if (m == 0) m = 1e-9;
        const double dx = (to.x - from.x) / m, dy = (to.y - from.y) / m;
        return Apart{dx * (p.x - q.x) + dy * (p.y - q.y), dx * (p.y - q.y) - dy * (p.x - q.x), p.z - q.z};
    };
    const auto moved = [&](int s, const Apart& by) {
        const P3& p = b.q[s - b.lo];
        const P2 d = wayAt(b, s - b.lo);
        return P3{p.x + by.on * d.x - by.left * d.y, p.y + by.on * d.y + by.left * d.x, p.z + by.up};
    };
    const Apart head = before ? apart(first, first - b.lo) : Apart{};
    const Apart tail = beyond ? apart(last, last - b.lo - 1) : Apart{};  // (by the way up to `last`: beyond it the two may part)

    int lo = before ? b.lo : a.lo, hi = beyond ? b.hi() : a.hi();
    window(lo, hi, &car);
    // Its own next sample stays, where it is one of the same road: with it the direction at `last`, and so where the chain lies there
    const bool next = beyond && lo <= last && last < a.hi() && dist(a.q[last - a.lo], a.q[last + 1 - a.lo]) < kParted;
    const Ref ref = pool.take();
    Shown& out = pool[ref];
    for (int s = lo; s <= hi; ++s)
        out.q[s - lo] = s < first ? moved(s, head) : !beyond || s <= last + int(next) ? a.q[s - a.lo] : moved(s, tail);
    out.lo = lo;
    out.n = hi - lo + 1;
    out.final = std::min(int(beyond ? b.final : a.final), hi);
    out.steps = mine.steps;
    out.seas = mine.seas;
    out.turns = mine.turns;
    pool.tables->use(kSamplesTable, out.n);
    return ref;
}

struct Whole {        // one whole line
    Ref own;          // the line the Route keeper gave: the chain keeps to it
    Ref shown;        // the same carried on: what it has once shown stays, and at both ends new road is added beside the line after it
    double known;     // the last station up to which `shown` holds: its last final one, or a fork
    Place place;      // the car on it
    bool leads;       // the car is hooked to it
    Lead lead;

    P3 at(const Pool& pool, double s) const {
        const Lies l = lies(pool[shown].spine(), s, leadWayAt);
        const double by = lead.aside(s);
        return {l.at.x - by * l.way.y, l.at.y + by * l.way.x, l.at.z};
    }
};

// The line cannot go over to `to`: beyond its end it would run beside it round the inside of a bend too tight for that. Beside a narrow U-turn
// the way out would lie on the way back
inline bool narrow(const Pool& pool, const Whole& line, Ref to) {
    const Spine a = pool[line.shown].spine(), b = pool[to].spine();
    const int last = floored(line.known);
    if (!(std::max(a.lo, b.lo) < last && last < std::min(a.hi() + 1, b.hi()))) return false;
    const P3 &p = a.q[last - a.lo], &q = b.q[last - b.lo];
    const P2 d = b.dir(last - 0.5);
    const double left = d.x * (p.y - q.y) - d.y * (p.x - q.x);
    for (int s = last + 1; s <= std::min(last + kNarrow, b.hi()); ++s)
        if (left * bendAt(b, s) > kTight) return true;
    return false;
}

// ---- a change being paid --------------------------------------------------------------------------------------------------
struct Change {       // what is shown turns into the line after this change
    struct Piece { double t, o, c; };    // of the front: from time t at station o at c metres a second
    List<Piece, kPiecesMost> pieces;     // the first to come counts; a new one each time the front is made faster
    double last;      // with two fronts: when the fast one meets the end of the reach. No station is reached later than that
    double ahead;     // m/s it was to run ahead of the car
    double pay;       // s that each arrow takes at least
    double together;  // 1: all arrive when the last one does, 0: each takes `pay` and no more
    double land;      // when the front reaches the last place that moves
    double way;       // m, the largest way an arrow has to go
    bool moved;       // a move of the route, not a step of the chain alone
    bool taken;       // it was taken back, at `back`
    double back;

    double reaches(double s) const {
        double out = last;
        for (const Piece& p : pieces) out = std::min(out, p.t + std::max(0.0, s - p.o) / p.c);
        return out;
    }
    // From where it has come to: the least of the pieces is right, and nobody hears it later than before. A front that has all its pieces
    // stays as fast as it is
    void quicken(double clock, double c) {
        double o = -std::numeric_limits<double>::infinity();
        for (const Piece& p : pieces) o = std::max(o, p.o + (clock - p.t) * p.c);
        pieces.add({clock, o, c});
    }
    // when station s has paid all of it
    double paidAt(double s) const {
        const double a = reaches(s);
        return a + pay + together * std::max(0.0, land - a);
    }
    double share(double s, double clock) const {
        const double a = reaches(s), d = pay + together * std::max(0.0, land - a), u = ((taken ? back : clock) - a) / d;
        if (!taken) return E(u);
        const double v = (clock - back) / kBackTime;  // it runs back from the share and the speed it had
        if (v >= 1) return 0.0;
        const double rate = 0 < u && u < 1 ? 30 * u * u * (1 - u) * (1 - u) / d : 0.0;
        return std::min(1.0, E(u) * (1 - E(v)) + rate * kBackTime * (v - 6 * v * v * v + 8 * v * v * v * v - 3 * v * v * v * v * v));
    }
};

// ---- the law --------------------------------------------------------------------------------------------------------------
struct Law {          // of one line of the Route keeper: another road is another law
    struct Hurry { double at, over, by; };  // the changes' clock runs ahead: from when, over how long, by how much

    Pool* pool;
    bool there;       // there is a line
    bool begins;      // ...and nothing of it was shown yet
    List<Whole, kLinesMost> lines;       // those still in use, the oldest first. A place that is given up names no line any more
    List<Change, kChangesMost> changes;  // changes[i] turns what lines[0..i] show into lines[i + 1]
    List<Hurry, kHurriesMost> hurries;
    double gained;    // s by which the hurries that are over have set the clock ahead
    bool waits;       // the line is to be another one and that is not booked: behind a tick only while the table of changes is full, or `still`
    bool booked;      // a change was booked in this tick: the last one
    double fades;     // the car was found again in this tick, or no arrow can go over to the new road: up to this station all fade and come up
                      // anew (Roster::anew); else -infinity
    double gap;       // the row begins so many metres beyond the passing point: 0 while the line is led, or not to be led at all. While the car
                      // is not hooked on it begins where the chain would end
    bool still;       // the chain is to go off, but arrows lie on it: until they are gone it stays as it was
    double t;
    bool lead;        // the row Lead Me Back: is the line led to the car
    int32_t lane;     // the row Lane Changes: how it moves over when the route does
    Track track;      // is the car on the line: for the chain,
    Track onRoad;     // ...and for the Route keeper, where it vouches for a wide move of its road
    bool wet;         // the car is on the sea: no lead, and no way back to a lane
    Ref seen;         // the Route keeper's line of the last tick

    // this tick's
    Moment car;
    double speed, reach;
    Row row;          // where the arrows are

    void start(Pool* p) {
        pool = p;
        drop();
        pool->name(seen);
        for (Whole& l : lines.at) {
            pool->name(l.own);
            pool->name(l.shown);
        }
    }
    // no line: none of the pool is named
    void drop() {
        there = begins = waits = booked = lead = wet = still = false;
        lines.n = changes.n = hurries.n = lane = 0;
        gained = t = gap = 0.0;
        fades = -kNoLimit;
        track.start(kHook);
        onRoad.start(kRoads);
        seen = kNone;
        for (Whole& l : lines.at) l.own = l.shown = kNone;
    }
    // another road. The chain may stay on: see Track::again()
    void begin(Ref line, const Place& place) {
        const Track was = track;
        drop();
        track = was;
        there = begins = true;
        seen = line;
        Lead none;
        none.start();
        lines.add({line, line, double((*pool)[line].final), place, false, none});
    }

    // -- the changes' clock
    double clock() const { return clockAt(t); }
    double clockAt(double when) const {
        double out = when + gained;
        for (const Hurry& h : hurries) out += h.by * (1 - shape((when - h.at) / h.over));
        return out;
    }

    // -- a tick: the news, the lines in use, the chain of each
    // line: the Route keeper's. on: the car on it. news: the tick's. itsLead, itsLane: the rows Lead Me Back and Lane Changes. itsRow: where the
    // arrows are. again: the tripwire runs the last tick's law once more, and `tracked` stays as it was
    void tick(const Moment& now, Ref line, const OnLine& on, const NewsList& news, bool itsLead, int32_t itsLane, double itsReach, const Row& itsRow,
              bool again = false) {
        t = now.t;
        car = now;
        speed = on.motion->speed;
        lead = itsLead;
        lane = itsLane;
        reach = itsReach;
        row = itsRow;
        booked = false;
        fades = -kNoLimit;
        const Shown& shown = (*pool)[line];
        const double station = on.place.station;
        const bool found = news.find(What::foundAgain);
        const News* const tail = news.find(What::newTail);
        follow(on, found);
        const bool fresh = line != seen;
        seen = line;

        // is the car on the line, and led
        if (begins || found) {
            track.again(now, on.place);
            onRoad.lose();
        }
        if (!again)
            for (Track* const of : {&track, &onRoad}) of->tick(now, on.place, speed);
        const double at = clamp(station, shown.lo, shown.spine().hi());  // (a boat just before the first sample is on that sea too)
        wet = false;
        for (const Stretch& w : shown.seas) wet = wet || (w.from <= at && at <= w.to);
        const bool led = lead && !now.onFoot && !wet, anew = begins;
        const bool wanted = led && track.tracked && (begins || found || !still);
        bool leads = wanted;
        still = false;

        // what the line is to be
        if (tail)
            for (Whole& l : lines) l.known = std::min(l.known, tail->sx);
        bool tight = false;
        for (const Whole& l : lines) tight = tight || (fresh && narrow(*pool, l, line));
        if (tight) {  // no arrow goes over: all fade where they lie, and come up anew
            for (const Whole& l : lines) fades = std::max(fades, l.known);
            giveUp(0, changes.n, 0);
            lines[0] = {line, line, double(shown.final), on.place, leads, {}};
        } else if (fresh) {
            carryOn(line, station);
        }
        if (begins) {
            lines[lines.n - 1].leads = leads;
        } else if (found && fades == -kNoLimit) {
            foundAgain(leads, station);
        } else if (leads != lines[lines.n - 1].leads) {
            leads = overTo(leads);
        }
        begins = false;
        const Whole& newest = lines[lines.n - 1];
        waits = waits || fresh || leads != newest.leads || on.place.serial != newest.place.serial;
        settle(planted(kTurnUnbooked));
        if (waits && !still) {
            Whole next = {line, line, double(shown.final), on.place, leads, {}};
            next.lead.settle(shown, next.place, now, speed, leads);
            if (differ(next, newest) < kNothing || (planted(kLeadUnbooked) && apart(next, newest) < kNothing)) {
                // taken over as it is, whatever is still being paid
                lines[lines.n - 1] = next;
                waits = false;
            } else if (changes.n < kChangesMost || planted(kOldestThrown)) {  // (else it waits until one is paid)
                book(next);
                waits = false;
                carryOn(line, station);
            }
        }
        const bool comes = own(on.place, *on.motion) > 0 && !wet;  // (a car that goes away from a decision point does not come to it)
        hurry(comes ? toPoint(shown.turns, station + now.nose) : Room{});
        goOn(station);
        beginRow(led && !wanted, leads != wanted, anew);
    }

    // each line's chain, on its own road: a bend or a decision point that came with a new tail is the next line's
    void settle(bool onTheNewest = false) {
        if (still) return;
        for (Whole& l : lines) l.lead.settle((*pool)[onTheNewest ? seen : l.own], l.place, car, speed, l.leads);
    }

    // The car was found again at `station`. The arrows on the chain do not go over there: they fade where they lie, and others come up where it lies
    // from now on
    void foundAgain(bool leads, double station) {
        chainsEnd(fades);  // (as the last tick showed it)
        for (Whole& l : lines) {
            const Spine spine = (*pool)[l.shown].spine();
            l.leads = leads;
            l.place = seenFrom(spine, footFrom(spine, station, car.at), car.at);
        }
        settle();
        chainsEnd(fades);
    }
    void chainsEnd(double& most) const {
        for (const Whole& l : lines)
            if (l.lead.chain.n) most = std::max(most, l.lead.over());
    }

    // The chain is to come on, or to go off -> whether the line is led in this tick. While no arrow lies on it nobody sees that; near the line it is a
    // change as any other; else it waits for beginRow(), and one that is to go off lies still until then
    bool overTo(bool leads) {
        if (leads) settle();
        double apart = 0.0;
        for (const Whole& l : lines) apart = std::max(apart, l.lead.apart);
        if (row.last >= row.lo && row.lo * row.spacing < over()) {
            if (apart <= kOverAtOnce) return leads;
            still = !leads;
            return lines[lines.n - 1].leads;
        }
        for (Whole& l : lines) l.leads = leads;
        return leads;
    }
    // the station from which on no arrow hangs on the car, whichever line it goes by
    double over() const {
        double out = -kNoLimit;
        for (const Whole& l : lines) out = std::max(out, l.lead.over());
        return out;
    }

    // Where the row begins in the next tick. away: the car is not hooked on. switches: the chain is to come on or go off: at its end. anew: nothing of
    // the line was shown yet: it is there at once
    void beginRow(bool away, bool switches, bool anew) {
        const Whole& newest = lines[lines.n - 1];
        const double passing = newest.place.station + car.goneAt, ends = over();
        const double due = std::max((switches ? ends : away ? newest.lead.away((*pool)[newest.own].turns) : passing) - passing, 0.0);
        const double most = anew || fades > -kNoLimit ? kNoLimit : std::max(ends - passing, gap) * car.dt / kOpens;
        gap += clamp(due - gap, -most, most);
        if (anew && gap > 0) fades = passing + gap;  // (what was made in this tick nearer than that nobody has seen)
    }

    // the car on every line in use, without this tick's news
    void follow(const OnLine& on, bool found) {
        for (int i = 0; i < lines.n; ++i) {
            Whole& l = lines[i];
            if (i == lines.n - 1 && !waits) {
                l.place = on.was;  // (the Route keeper's own line, as the last tick left it)
            } else if (!found) {   // (a car found elsewhere leaves the old lines' bends where they are)
                const bool early = l.place.station < (*pool)[l.own].lo;  // (before its first station the car goes on beside its straight extension)
                l.place = line::follow((*pool)[early ? l.own : l.shown].spine(), l.place, *on.motion);
            }
        }
    }

    // The lines before the Route keeper's run beside the one after them where they have no road of their own
    void carryOn(Ref line, double station) {
        Ref after = line;
        for (int i = lines.n; i-- > 0;) {
            Whole& l = lines[i];
            if (l.own != line) {
                l.shown = beside(*pool, planted(kFirstCopyAgain) ? l.own : l.shown, l.known, after, station);
                l.known = std::max(l.known, double((*pool)[l.shown].final));
            }
            after = l.shown;
        }
    }

    // the most that the two lie apart at an arrow
    double differ(const Whole& a, const Whole& b) const {
        return row.most([&](double s) { return dist(a.at(*pool, s), b.at(*pool, s)); });
    }

    // -- booking
    // the most that the two roads lie apart at an arrow, without their leads
    double apart(const Whole& a, const Whole& b) const {
        const Spine x = (*pool)[a.shown].spine(), y = (*pool)[b.shown].spine();
        return row.most([&](double s) { return dist(x.at(s), y.at(s)); });
    }

    // Nothing moves in this tick: when the front starts every station has paid 0
    void book(const Whole& next) {
        if (planted(kOldestThrown) && changes.n == kChangesMost) giveUp(0, 1, 0);
        const Whole& newest = lines[lines.n - 1];
        const double now = clock();
        const bool moved = apart(next, newest) >= kNothing;
        const Whole* toward = &newest;  // what each arrow was on its way to
        if (moved && changes.n && now - changes[changes.n - 1].pieces[0].t <= kBackWithin + 1e-6) {
            const Whole& was = lines[lines.n - 2];
            const double by = apart(newest, was);
            if (by >= kNothing && apart(next, was) <= kBackShare * by) {  // the move before is undone: it is taken back
                changes[changes.n - 1].taken = true;
                changes[changes.n - 1].back = now;
                toward = &was;
            }
        }
        const double way = row.most([&](double s) {
            const P3 p = next.at(*pool, s);
            return std::max(dist(p, this->at(s)), dist(p, toward->at(*pool, s)));
        });
        const Movement& m = !moved ? kLeadStep : wet ? kOnWater : kMovements[lane];
        const double front = next.lead.front, end = next.place.station + reach;
        const double ahead = std::max(m.ahead, reach / (m.cross - m.late));
        const double c = ahead + speed, crossed = m.late + (end - front) / ahead;
        Change e = {};
        e.last = std::numeric_limits<double>::infinity();
        e.ahead = ahead;
        if (m.late > 0) {  // all of it moves as one: what comes into view later does not begin later
            e.pieces.add({now, front, m.creep + speed});
            e.pieces.add({now + m.late, front + m.late * speed, c});
            e.last = now + crossed;
        } else {
            e.pieces.add({now, front, c});
        }
        if (planted(kToldToAll) && changes.n) {
            e.pieces.n = 0;
            e.pieces.add({now, front, 1e9});
        }
        e.pay = std::max(std::min(m.pay + kPayAMetre * way, m.most), 1.875 * way / (c * kWaveSlope));  // (long enough that the front stands no steeper)
        e.together = m.late > 0 ? 1 : 0;
        e.way = way;
        e.moved = moved;
        // There the front meets the end of the reach, which rides with the car, or the road's
        const double meets = std::min(end + speed * crossed, double((*pool)[next.own].spine().hi()));
        const double last = row.last * row.spacing;
        const auto moves = [&](double s) { return dist(next.at(*pool, s), newest.at(*pool, s)) >= kNothing; };
        int more = static_cast<int>(meets - last), k = row.last;  // the farthest place that moves: an arrow's, or one of the whole metres beyond
        while (more > 0 && !moves(last + more)) --more;
        while (more <= 0 && k > row.lo && !moves(k * row.spacing)) --k;
        e.land = e.reaches(more > 0 ? last + more : k * row.spacing);
        lines.add(next);
        changes.add(e);
        booked = true;
    }

    // The line has to be on the route before the car comes to a decision point: the changes' clock runs ahead, on the shape of a front, so far
    // that all is paid in time. When the table is full it is asked again in the next tick
    void hurry(const Room& room) {
        while (hurries.n && t > hurries[0].at + hurries[0].over) {
            gained += hurries[0].by;
            hurries.cut(0);
        }
        if (!room.known || !changes.n) return;
        const double over = due(room.m, speed), point = lines[lines.n - 1].lead.front + room.m;
        double paid = 0.0;
        for (const Change& e : changes)
            if (!e.taken) paid = std::max(paid, e.paidAt(point));
        const double late = paid - clockAt(t + over);
        if (late > kHurryLeast) hurries.add({t, over, late});
        pool->tables->use(kHurriesTable, hurries.n);
    }

    // The car gains on a front: it runs faster from here on. A change that is paid everywhere makes the lines before it needless
    void goOn(double station) {
        const double now = clock(), beyond = station + reach + 2 * row.spacing;
        pool->tables->use(kChangesTable, changes.n);
        for (Change& e : changes) {
            if (e.pieces[e.pieces.n - 1].c < speed + kKeepAhead * e.ahead) e.quicken(now, speed + e.ahead);
            pool->tables->use(kPiecesTable, e.pieces.n);
        }
        for (int i = changes.n; i-- > 0;) {
            const Change& e = changes[i];
            if (e.taken || !(now >= std::max(e.reaches(beyond), e.land) + e.pay)) continue;
            giveUp(0, i + 1, 0);
            break;
        }
        for (int i = changes.n; i-- > 0;)
            if (changes[i].taken && now >= changes[i].back + kBackTime) giveUp(i, 1, i + 1);
    }
    // takes out `many` changes from the i-th on, and as many lines from the k-th on
    void giveUp(int i, int many, int k) {
        changes.cut(i, many);
        lines.cut(k, many);
        for (int n = lines.n; n < lines.n + many; ++n) lines[n].own = lines[n].shown = kNone;
    }

    // -- the places
    // the place of station s now
    P3 at(double s) const {
        const Whole& newest = lines[lines.n - 1];
        if (planted(kFirst40AtOnce) && s - newest.place.station < 40) return newest.at(*pool, s);
        const double now = clock();
        double shares[kChangesMost];
        int n = 0;
        for (int i = 0; i < changes.n; ++i) {
            shares[i] = changes[i].share(s, now);
            if (shares[i] >= 1 && !planted(kSharesAdded)) n = i + 1;  // a change that is paid here hides the lines before it
        }
        P3 p = lines[n].at(*pool, s);
        for (int i = n; i < changes.n; ++i) {
            const double u = shares[i];
            if (!(u > 0)) continue;
            const P3 q = lines[i + 1].at(*pool, s), from = planted(kSharesAdded) ? lines[i].at(*pool, s) : p;
            p = {p.x + u * (q.x - from.x), p.y + u * (q.y - from.y), p.z + u * (q.z - from.z)};
        }
        return p;
    }
    // the place of station s and the unit direction of the shown line there, from half a metre either side
    Lies pose(double s) const {
        const P3 a = at(s - 0.5), b = at(s + 0.5);
        double m = dist(a, b);
        if (m == 0) m = 1e-9;
        return {at(s), {(b.x - a.x) / m, (b.y - a.y) / m}};
    }
};

}  // namespace line
