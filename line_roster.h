// Placement: which stations have an arrow, which arrows come and go, and which leaving arrow gives its record to a new one. It owns
// the records; it makes no icon and knows no road.
//
//     station   metres on the line's ruler. A new line goes on with the ruler of the one before it, so an old arrow's station still says
//               how far along the way it lies
//     k         an arrow's number in the row: it lies at station k x spacing. Not every place has an arrow: line_bends.h says which
//     step      an arrow's strength in kSteps steps, 0: not seen
//
//     ends      the row goes from the first k beyond the passing point (the front and half an arrow; the law may let it begin farther) to the
//               last one within the reach and on known road; with a memory of kNearBack at the near end and of kFarKeep arrows at the far one.
//               An arrow that this keeps beyond the end of the known road leaves when that road gets longer, for it does not go on where the
//               arrow lies
//     changes   another line, a new tail beyond sx and other values of Spacing, Wider On Straights and Only At Turns are a new generation each:
//               an arrow of an older one leaves
//     asked     only a place without an arrow is asked whether it has one. An arrow that is out stays until it passes, or a change takes it: what
//               a new tail takes away beyond sx leaves no hole before it
//     leaving   it stops where it lies and fades there from the strength it showed
//     a record  a new arrow takes a free one; else that of the farthest leaving arrow, if that one lies farther from the car than the new
//               place; else it waits
//     making    kCreates in a tick at most, the nearest place first. After the game refused an icon none in the next tick
#pragma once

#include "line_bends.h"

namespace line {

constexpr int kIcons = 128, kSpare = 32;                   // icons the game's table holds, and those left to the game
constexpr int kLineMost = 67;                              // arrows on the line at most
constexpr int kCreates = 4;                                // arrows made in a tick at most
constexpr double kArrowRise = 0.3, kArrowFade = 0.3;       // s: a new arrow rises, a leaving one fades
constexpr int kSteps = 15;                                 // ...in so many steps
constexpr double kFadeAhead = 8.0;                         // m: an arrow fades over the last ones before the passing point
constexpr double kNearBack = 0.5;                          // m beyond the passing point from which on an arrow is made again
constexpr int kFarKeep = 1;                                // arrows that may stay beyond the far end
constexpr int kGameLow = 8;                                // icons the game has free: under this, arrows that leave go at once

struct Arrow {
    uint32_t id, line;        // id: never used again; 0: the record is free
    int32_t gen, k;
    double station, born;
    bool leaves;              // it was given up, at `left`: it stops where it lies and fades there
    double left;
    P3 point;                 // by the law; its z is the route's
    P2 way;
    int32_t step, showed;     // its strength; the one it had when it left
    P3 laid;                  // where it lies and which way it points: by the law, and clear of a wall beside the road (line_walls.h)
    P2 aims;
};

struct Row {                  // the places of the row, from station lo x spacing on
    int32_t lo, hi, last;     // hi: the last one that may have an arrow. last: the last one of the row's road, on which the law works
    double spacing;

    // the largest f(station) of them all, for an f that is never under 0; 0 when there are none
    template <class F>
    double most(F&& f) const {
        double out = 0.0;
        for (int k = lo; k <= last; ++k) out = std::max(out, f(k * spacing));
        return out;
    }
};

inline int steps(double share) { return share <= 0 ? 0 : share >= 1 ? kSteps : ceiled(kSteps * share - 1e-9); }

struct Roster {
    struct Gen { double from; int32_t gen; };  // beyond this station
    Tables* tables;
    Arrow arrows[kRecordsMost];                // the records
    List<int32_t, kRecordsMost> order;         // those in use, in the order they were made
    List<Gen, kGensMost> gens;
    uint32_t ids, line;                        // ids: the last one given
    int32_t gen;
    int32_t made, waiting;                     // arrows made in this tick; places that have none yet
    bool laid;                                 // the row's ends are known
    double known;                              // the last station of the known road, once the row is laid
    double begins;                             // the station from which on the row has arrows
    Row row;

    void start(Tables* t) {
        tables = t;
        ids = line = 0;
        gen = waiting = 0;
        begins = 0.0;
        laid = false;
        gens.n = 0;
        drop();
    }
    // no line: no arrow
    void drop() {
        order.n = made = 0;
        for (Arrow& a : arrows) a.id = 0;
    }

    // the whole row is laid again: another line, or other rows of the menu
    void anew(uint32_t itsLine) {
        line = itsLine;
        laid = false;
        gens.n = 0;
        gens.add({-std::numeric_limits<double>::infinity(), ++gen});
    }

    // what lies beyond station sx is another road
    void tail(double sx) {
        if (planted(kTailTakesAll)) sx = -std::numeric_limits<double>::infinity();
        while (gens.n && gens[gens.n - 1].from >= sx) --gens.n;
        if (gens.n == kGensMost) join();
        gens.add({sx, ++gen});
    }
    // At t: what lies up to that station fades where it lies, and comes up anew. What was made in this tick nobody has seen yet
    void anew(double upto, double t) {
        if (gens.n == kGensMost && gens[1].from > upto) join();  // (else there would be one more than the table holds)
        const Gen on = {upto, genAt(upto + 1e-6)};
        const List<Gen, kGensMost> were = gens;
        gens.n = 0;
        gens.add({-std::numeric_limits<double>::infinity(), ++gen});
        gens.add(on);
        for (const Gen& g : were)
            if (g.from > upto) gens.add(g);
        int n = 0;
        for (const int i : order) {
            Arrow& a = arrows[i];
            if (!a.leaves && a.station <= upto) {
                if (a.born == t) {
                    a.id = 0;
                    continue;
                }
                a.leaves = true;
                a.left = t;
                a.showed = a.step;
            }
            order[n++] = i;
        }
        order.n = n;
    }
    // the two oldest generations become one
    void forget() {
        gens.cut(0);
        gens[0].from = -std::numeric_limits<double>::infinity();
    }
    // ...and the arrows of the oldest go with it, or they would leave right before the car
    void join() {
        for (Arrow& a : arrows)
            if (a.gen == gens[0].gen) a.gen = gens[1].gen;
        forget();
    }
    int32_t genAt(double station) const {
        int i = gens.n - 1;
        while (i && !(station > gens[i].from)) --i;
        return gens[i].gen;
    }

    // Is it an arrow of the road as it is now? `old`: what lies beyond this station is on another one
    bool stands(const Arrow& a, double old) const { return !a.leaves && a.line == line && a.gen == genAt(a.station) && a.station <= old; }

    // now: the Moment. bends: which places have an arrow. station: the car's. gap: m from the passing point to where the row begins. first, last:
    // the stations that may have one. end: the last one of the known road. game: the icons the game itself holds. refused: it had none to spare in
    // the last tick
    void tick(const Moment& now, const Bends& bends, double station, double gap, double first, double last, double end, int game, bool refused) {
        made = waiting = 0;
        if (bends.changed) anew(line);
        const double spacing = row.spacing = bends.gap;
        double old = std::numeric_limits<double>::infinity();
        if (laid && end > known && !planted(kStaysBeyond)) {  // the road goes on from there: what lay beyond was on none
            old = known;
            row.hi = std::min(row.hi, floored(end / spacing + 1e-9));
        }
        known = end;
        begins = station + now.goneAt + gap;
        const int allowed = std::max(std::min(kIcons - kSpare - game, kRecordsMost), 0);
        bool wants[kPlacesMost] = {};
        ends(begins, first, last, std::min(kLineMost, allowed), bends, old, wants);
        tables->use(kGensTable, gens.n);
        while (gens.n > 1 && gens[1].from < row.lo * spacing) forget();  // a fork that the row has passed

        // What is not on the row any more leaves; what has faded, or has passed under the car, gives its record back
        const bool low = kIcons - game - order.n < kGameLow;
        bool have[kPlacesMost] = {};
        int n = 0;
        for (const int i : order) {
            Arrow& a = arrows[i];
            if (!a.leaves && !(stands(a, old) && row.lo <= a.k && a.k <= row.hi)) {
                a.leaves = true;
                a.left = now.t;
                a.showed = low ? 0 : a.step;
            }
            a.step = strength(a, now);
            if (!a.leaves) have[a.k - row.lo] = true;
            if (!a.leaves || a.step) order[n++] = i;
            else a.id = 0;
        }
        order.n = n;

        // The places without an arrow, the nearest first
        int free = allowed - order.n, most = refused || free < 0 ? 0 : kCreates;
        for (int n = row.lo; n <= row.hi; ++n) {
            const int k = planted(kFarthestFirst) ? row.lo + row.hi - n : n;
            if (have[k - row.lo] || !wants[k - row.lo]) continue;
            const double s = k * spacing;
            if (made < most && (free-- > 0 || takeLeaving(station, s - station))) {
                make(now, k, s);
            } else {
                most = 0;  // (nor is there a record for one beyond it)
                ++waiting;
            }
        }
        tables->use(kRecordsTable, order.n);
    }

    // most: arrows on the line. wants: which places from row.lo on have an arrow, those that stand among them, is put there
    void ends(double passing, double first, double last, int most, const Bends& bends, double old, bool (&wants)[kPlacesMost]) {
        const double d = row.spacing;
        if (!laid || row.lo * d <= passing) row.lo = floored(passing / d) + 1;
        else if ((row.lo - 1) * d >= passing + kNearBack) row.lo = ceiled((passing + kNearBack) / d);
        row.lo = std::max(row.lo, ceiled(first / d - 1e-9));
        if (planted(kCutAtTheCar) && laid) row.lo = std::max(row.lo, row.hi - most + 1);
        double sure = bends.sure;  // (it falls with a new tail of which little is known: what stands holds the row's end)
        for (const int i : order)
            if (const Arrow& a = arrows[i]; stands(a, old)) {
                sure = std::max(sure, a.station);
                if (row.lo <= a.k && a.k < row.lo + kPlacesMost) wants[a.k - row.lo] = true;
            }
        const int reach = floored(std::min(last, sure) / d + 1e-9);
        int n = 0;                 // the places up to the last one for which an arrow is left
        for (int left = most; row.lo + n <= reach + kFarKeep && left > 0 && n < kPlacesMost; ++n) {
            wants[n] = wants[n] || bends.has(row.lo + n);
            left -= wants[n];
        }
        const int count = row.lo + n - 1;
        if (!laid || row.hi < std::min(reach, count)) row.hi = std::min(reach, count);  // (the memory is for the distance, not for the count)
        row.hi = std::max(std::min(row.hi, count), row.lo - 1);
        row.last = std::max(row.hi, std::min(floored(last / d + 1e-9), row.lo + most - 1));
        laid = true;
    }

    // Frees the record of the farthest leaving arrow, if it lies farther than `away` metres from the car
    bool takeLeaving(double station, double away) {
        int which = -1;
        double farthest = away;
        for (int n = 0; n < order.n; ++n) {
            const Arrow& a = arrows[order[n]];
            const double d = std::fabs(a.station - station);
            if (!a.leaves || !(which < 0 ? d > farthest : d >= farthest)) continue;  // (of two as far the one made last)
            which = n;
            farthest = d;
        }
        if (which < 0) return false;
        arrows[order[which]].id = 0;
        order.cut(which);
        return true;
    }

    void make(const Moment& now, int k, double station) {
        int i = 0;
        while (arrows[i].id) ++i;  // (there is one: fewer than kRecordsMost are in use)
        Arrow& a = arrows[i];
        a = {};
        a.id = ++ids;
        a.line = line;
        a.gen = genAt(station);
        a.k = k;
        a.station = station;
        a.born = now.t;
        a.step = strength(a, now);
        order.add(i);
        ++made;
    }

    // in steps: the least of the ramps
    int strength(const Arrow& a, const Moment& now) const {
        if (!a.leaves) {
            const double place = (a.station - begins) / kFadeAhead, rise = std::max((now.t - a.born) / kArrowRise, 1.0 / kSteps);
            if (planted(kProductOfRamps)) return steps(clamp(place, 0.0, 1.0) * std::min(rise, 1.0));
            return std::min(steps(place), steps(rise));
        }
        const double ahead = (a.point.x - now.at.x) * a.way.x + (a.point.y - now.at.y) * a.way.y - now.goneAt;  // along its own direction
        return std::min({int(a.showed), steps(ahead / kFadeAhead), steps(1 - (now.t - a.left) / kArrowFade)});
    }
};

}  // namespace line
