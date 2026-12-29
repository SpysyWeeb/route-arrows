// Bends: which places of the row have an arrow. It serves the rows Wider On Straights and Only At Turns; with both at Off every place has one.
//
// Places are numbered along the ruler, place k at station k x Spacing: so where an arrow stands never depends on the road's bends. They only
// say whether a place HAS an arrow. For that the line's bends are found once, from near to far, on samples that no read can change any more,
// and kept on the ruler: a move of the route, a lane step or a longer read asks nothing again. Only news of another road does (another line; a
// new tail, beyond sx). An arrow that is out does not ask again at all: line_roster.h
//
//     rate      degrees a metre: how much the road turns from kBendHalf before a station to kBendHalf after it, by the metre. To the left positive
//     a bend    the road from the first to the last station where the rate is kBendRate or more to one side, with gaps up to kBendGap. Its angle
//               is what the road turns from the one to the other, metre by metre, at its largest: a whole roundabout has 360, and none is lost
//     a curve   a bend of kCurve degrees or more. With Wider On Straights every place has an arrow from kCurveBy before it to kCurveBy after it,
//               elsewhere every n-th place, n being the row
//     a turn    a bend of kCorner degrees or more. With Only At Turns there are arrows from kTurnBefore before it to kTurnAfter after it, on the
//               first kBendStart metres of a new line (they say that there is a route and where it sets out), and where only kTurnHole or less
//               is free between two of these
//     decided   a place is judged only when nothing that comes can change the answer: no bend still goes on that could make it one of a turn's.
//               The row ends there. Where the route itself ends every place is judged: there may be none beyond to wait for
//     the rows  other values lay the whole row of a line anew: at most every kRowsEvery, or a key that is held would leave no arrow time to
//               rise. A line that begins takes them as they are, and does not begin that wait
#pragma once

#include "line_road.h"
#include "line_wanted.h"

namespace line {

constexpr int kBendHalf = 10;             // m
constexpr double kBendRate = 0.2;         // degrees a metre: a radius of 286 m. A motorway's bend, 45 degrees in 800 m, has 0.06; a town corner 1 to 5
constexpr int kBendGap = 25;              // m
constexpr double kCurve = 25.0;           // degrees. A step of three lanes in the route goes 24 there and back
constexpr int kCurveBy = 10;              // m
constexpr double kCorner = 41.0;          // degrees: a corner of 45 is found to have 42 to 45, one of 40 never over 40.5
constexpr int kTurnBefore = 60, kTurnAfter = 30, kTurnHole = 30;  // m
constexpr double kBendStart = 60.0;       // m
constexpr double kBendFarther = 150.0;    // m: with one of the two rows on the route is read, and a changed read judged, so much farther: a long bend is
                                          // then known for what it is before its first arrow is due
constexpr int kBendsMost = 64;            // when so many are held the look goes on after the car has passed one
constexpr double kRowsEvery = 0.3;        // s
constexpr int kPlacesMost = 208;          // places of a row: 600 m of the least gap, 3 m, and the ends
static_assert(kBendGap <= kTurnAfter, "or what is decided could be taken back");

// metres of the route that are read, and judged, beyond what the rest of the engine needs
inline double farther(const Rows& rows) { return rows.wider || rows.turnsOnly ? kBendFarther : 0.0; }

struct Bend {
    int32_t begin, end;       // stations
    bool left;                // it turns to the left
    double turned, angle;     // degrees from begin to end, to the left positive; the largest that this came to
};

struct Found {                // a look along the road, and how far it has come
    List<Bend, kBendsMost> all;  // the nearest first
    bool looked;              // it has begun; then:
    int32_t next;             // the first station not looked at yet
    double between;           // degrees that the road has turned since the last bend

    void begin() {
        all.n = 0;
        looked = false;
        between = 0.0;
    }
    // goes on along the road to station `to`, while there are fewer than `most` bends
    void look(const Spine& spine, int to, int most) {
        if (to < next) return;
        constexpr int kRing = 2 * kBendHalf;
        double step[kRing];  // what the road turns in each of the metres round the station. (So a road that doubles back has its 180 degrees once)
        int at = next - kBendHalf;
        P2 way = spine.dir(at);
        const auto metre = [&] {
            const P2 was = way;
            way = spine.dir(++at);
            return turn(was, way);
        };
        for (int i = 0; i < kRing - 1; ++i) step[i] = metre();
        for (int oldest = 0; next <= to; ++next, oldest = (oldest + 1) % kRing) {
            step[(oldest + kRing - 1) % kRing] = metre();
            double rate = 0.0;
            for (int i = 0; i < kRing; ++i) rate += step[(oldest + i) % kRing];
            rate /= kRing;
            const double here = step[(oldest + kBendHalf) % kRing];
            if (std::fabs(rate) < kBendRate) {
                between += here;
                continue;
            }
            const bool left = rate > 0;
            if (!(all.n && next - all[all.n - 1].end <= kBendGap && all[all.n - 1].left == left)) {
                if (all.n >= most) break;
                all.add({next, next, left, 0.0, 0.0});
                between = 0.0;
            }
            Bend& b = all[all.n - 1];
            b.end = next;
            b.turned += between + here;
            b.angle = std::max(b.angle, left ? b.turned : -b.turned);
            between = 0.0;
        }
    }
};

struct Bends {
    double spacing;           // the rows as they are in effect
    int32_t wider;
    bool turnsOnly;
    bool asked, begins;       // the rows are known; a line begins in this tick
    bool changed;             // ...they became others in this tick
    double gap;               // m from place to place
    int32_t every;            // on a straight each so many-th place has an arrow
    Found road;
    int32_t lo;               // it was looked at from here on
    double since, start;      // when a row changed last; the last station of a new line's first metres
    double decided, sure;     // up to there the answers hold, whatever comes; up to there there may be arrows
    double from, to;          // an answer between these two stations is the one of the tick before

    void begin() {
        asked = changed = false;
        anew(-std::numeric_limits<double>::infinity());
    }

    // Nothing is known of the road. first: the last station of a new line's first metres, or -infinity: the same line, but the rows are others
    void anew(double first) {
        road.begin();
        start = first;
        begins = first > -std::numeric_limits<double>::infinity();
        decided = since = from = to = -std::numeric_limits<double>::infinity();
    }

    // what lies beyond sx is another road: it is looked at again, from the first station whose rate reaches there
    void tail(double sx) {
        if (!road.looked) return;
        List<Bend, kBendsMost>& all = road.all;
        road.next = std::min(road.next, std::max(floored(sx) - kBendHalf, lo));
        while (all.n && all[all.n - 1].end >= road.next) road.next = std::min(road.next, all[--all.n].begin);
        if (all.n && road.next - all[all.n - 1].end <= kBendGap) road.next = all[all.n - 1].end + 1;
        road.between = 0.0;
        decided = std::min(decided, settled());
    }

    // t: the engine clock. rows: the menu's of this kind of route. shown: the line. station: the car's. sight: metres
    void tick(double t, const Rows& rows, const Shown& shown, double station, double sight) {
        changed = false;
        if ((!asked || rows.spacing != spacing || rows.wider != wider || rows.turnsOnly != turnsOnly) && t - since >= kRowsEvery) {
            if (!begins) {
                anew(-std::numeric_limits<double>::infinity());
                since = t;
            }
            changed = asked;
            asked = true;
            gap = spacing = rows.spacing;
            wider = rows.wider;
            turnsOnly = rows.turnsOnly;
            every = std::max(wider, 1);
        }
        begins = false;
        if (every == 1 && !turnsOnly) {
            sure = to = std::numeric_limits<double>::infinity();
            from = -to;
            return;
        }
        from = -std::numeric_limits<double>::infinity();
        to = decided;
        const Spine spine = shown.spine();
        if (!road.looked) {
            road.looked = true;
            road.next = spine.lo;
        } else if (spine.lo < lo) {
            before(spine);
        }
        lo = spine.lo;
        while (road.all.n && road.all[0].end + kTurnAfter < lo) road.all.cut(0);
        const bool ends = spine.final == spine.hi();
        road.look(spine, std::min(ends ? spine.final : spine.final - kBendHalf - 1, floored(station + sight + kBeyond)), kBendsMost);
        decided = settled();
        sure = ends && road.next > spine.final ? std::numeric_limits<double>::infinity() : decided;
    }

    // Road was put before the first point: that road is looked at, and again the first metres of what was known, for nothing was known before
    // them; if the first bend lies there, to its end: all of it may be one
    void before(const Spine& spine) {
        List<Bend, kBendsMost>& all = road.all;
        const bool some = all.n, there = some && all[0].begin - lo <= 2 * kBendGap;
        const int until = there ? all[0].end : some ? lo + kBendGap : road.next - 1;
        Found piece;
        piece.begin();
        piece.next = spine.lo;
        piece.look(spine, until, kBendsMost - all.n);
        if (there && piece.all.n) {
            Bend& last = piece.all[piece.all.n - 1];
            last.angle = std::max(last.angle, all[0].angle);
            all.cut(0);
        }
        if (!some) road.between = piece.between;
        for (const Bend& b : all) piece.all.add(b);
        all = piece.all;
        from = until + kTurnAfter + kTurnHole;
        to = decided;
    }

    // up to where it is certain which places have an arrow
    double settled() const {
        const double curves = every > 1 ? by(kCurve, kCurveBy, kCurveBy) : std::numeric_limits<double>::infinity();
        double turns = by(kCorner, kTurnBefore + kTurnHole, kTurnAfter);
        if (turns >= start - kBendStart) turns = std::max(turns, start);  // (else a turn may still come before a new line's first metres)
        return turnsOnly ? std::min(curves, turns) : curves;
    }
    // up to where it is certain which places lie at a bend of `least` degrees: one that may still go on may become one
    double by(double least, int ahead, int behind) const {
        const Bend* const last = road.all.n ? road.all.end() - 1 : nullptr;
        int out = (last && road.next - 1 - last->end <= kBendGap ? last->begin : road.next) - 1 - ahead;
        for (const Bend& b : road.all)
            if (b.angle >= least) out = std::max(out, b.end + behind);
        return out;
    }

    // place k has an arrow
    bool has(int k) const {
        const double s = k * gap;
        return (!turnsOnly || atTurn(s)) && (k % every == 0 || inCurve(s));
    }
    bool inCurve(double s) const {
        for (const Bend& b : road.all)
            if (b.angle >= kCurve && b.begin - kCurveBy <= s && s <= b.end + kCurveBy) return true;
        return false;
    }
    // station s lies at a turn, on a new line's first metres, or in a hole between two of these
    bool atTurn(double s) const {
        // where the last of these before s ends, and where the next begins: both are s when it lies in one
        double before = -std::numeric_limits<double>::infinity(), after = -before;
        const auto lit = [&](double from, double last) {
            if (from <= s) before = std::max(before, std::min(last, s));
            if (last >= s) after = std::min(after, std::max(from, s));
        };
        lit(start - kBendStart, start);
        for (const Bend& b : road.all)
            if (b.angle >= kCorner) lit(b.begin - kTurnBefore, b.end + kTurnAfter);
        return after - before <= kTurnHole;
    }
};

}  // namespace line
