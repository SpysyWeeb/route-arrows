// The road the arrows lie on: the engine clock and the car of the tick; a route's points with stations, its lane steps made
// ramps, its samples; the walk that tells whether a changed route is the same road; the decision points; the choice of the
// slot; and the Route keeper, which makes of all that one line with a lasting ruler and the news of what changed on it.
//
// Units and signs, everywhere in the core
//     places      metres in the game's world; the z of a route is the route's height
//     station     metres on the line's own ruler, rising along the way. The samples of a line lie on whole stations
//     side, e     metres to the LEFT of a line, right is negative
//     angles      degrees, to the left positive
//     times       seconds of the engine clock
//
// Nothing here allocates, throws, prints or reads a clock. What lives from tick to tick has no initial values of its own: the
// State is all zeros until start(), so that it takes no room in the file.
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>

#ifndef LINE_TRIP
#define LINE_TRIP 0  // 1: a test build, with the tripwire, whose copy of the last tick's law needs a larger pool
#endif
#ifndef LINE_MISTAKE
#define LINE_MISTAKE 0  // a Mistake: a build with one planted, to see that the tests find it
#endif

namespace line {

// ---- the planted mistakes: none is in a build that does not ask for one ------------------------------------------------
enum Mistake {
    kSound,
    // the records find these
    kWideOf8, kStepsAtOnce, kKneeTo4, kLeadUnbooked, kToldToAll, kFarthestFirst, kProductOfRamps, kRouteUntold, kNoProbeCap,
    // the tripwire finds these, and kLeadUnbooked
    kTurnUnbooked, kFirst40AtOnce, kOldestThrown, kBareBirths, kSharesAdded, kFirstCopyAgain, kCutAtTheCar, kTailTakesAll,
    // the first and the last the tripwire, the second the records, the third both
    kStaysBeyond, kLastBitLends, kAnyRead, kLeadSwings,
    kMistakes
};
constexpr bool planted(Mistake m) { return LINE_MISTAKE == m; }

// ---- the numbers ----------------------------------------------------------------------------------------------------
// the clock and the car
constexpr double kDtMost = 0.1;  // s: the most that one tick adds to the engine clock
constexpr double kMoves = 2.0;   // m/s: from here on the way driven stands in for a forward vector that is missing

// the samples
constexpr double kRepeat = 0.05;            // points nearer each other are one point; a new station rises by at least this
constexpr int kBehind = 120, kFinal = 110;  // m of line kept behind the car; a sample is final when the route is known so far on
constexpr int kAstern = 40;                 // m behind the car: the news tell what moved from here on
constexpr double kBeyond = 150;             // m: the line is held, and a changed read judged, to the reach and this much more
constexpr int kMost = 2048;                 // samples a line holds; of a longer road it holds the stretch round the car
constexpr int kSmooth = 8;                  // m: half the width of the smoothing

// a lane step in the route itself, and its ramp
constexpr double kRunMost = 24.0, kRunWide = 36.0;  // m: the longest step of one lane, of three
constexpr double kBase = 16.0;                      // m of road looked at before a step and after it
constexpr double kSideLeast = 2.5;                  // m sideways: the least step
constexpr double kSteepLeast = 0.2;                 // m sideways a metre
constexpr double kTurn = 6.0, kTurnOff = 8.0, kBendOff = 10.0, kPieceOff = 12.0;  // degrees
constexpr double kRampLeast = 40.0, kRampPer = 7.25;  // m; m of road for each metre sideways

// the walk and the verdict
constexpr double kStep = 5.0, kHeadLeast = 9.0, kHeadMost = 40.0;  // m: from look to look; the first look, at least and at most
constexpr double kRound = 15.0;  // m: a foot on the old line is looked for so far to both sides of where it is wanted
constexpr int kFails = 3;        // looks one after the other that are not the same road: there it ends
constexpr double kAngle = 20.0;  // degrees between two roads that are one
constexpr double kLevelUp = 1.5, kLevelDown = 2.0;                 // m over, m under
constexpr double kCarOver = 1.27;                                  // m: how high the car's own point rides over its route
constexpr double kLane = 5.5, kWide = planted(kWideOf8) ? 8.0 : 13.5, kWideSea = 30.0;  // m aside, the most: one lane, three lanes, on the sea
constexpr double kShort = 3.0;  // m the car may still be short of a route over one lane away
constexpr double kGrow = 0.03, kGrowSlow = 0.01, kGrowLong = 80.0, kGrowAdd = 5.5;  // m a metre, m a metre, m, m: roads that part
constexpr double kSea = 0.5, kSeaOff = 0.01;  // m: the height of the sea's route points, and how exact it is
constexpr double kRatio = 0.4;     // a new point's station rises by at least this share of the route's metres, at most 1 / this
constexpr double kHeadCar = 60.0;  // m: the car is looked for in a read's first metres only, and so far before them
constexpr double kWitness = 1.5;   // m: a wide step is a lane step when the old line lies beside it like a road without one
constexpr double kKnown = 15.0;    // m: a lane step or a decision point this near an old one is that one
constexpr double kFelt = 0.01;     // m: a change of the samples under this is no event
constexpr double kLoop = 1.5, kAgree = 20.0;  // road put before the old first point is a loop when it is longer than this many
                                              // times the straight way from the car to that point, and so many metres

// times, s, and what they hang on
constexpr double kWait = 0.3, kHold = 1.5, kHoldAir = 3.0;      // another road's read is held out this long
constexpr double kTailAtOnceM = 10.0, kTailAtOnceS = 1.5;       // ...a new tail not, where the next decision point is nearer
constexpr double kCoast = 2.0, kCoastAir = 3.0, kSleep = 10.0;  // the road is not seen: until the line falls; in the air; forgotten
constexpr double kArrive = 30.0, kArriveWait = 0.5;  // m to go along the line; how long the slot must stay empty there
constexpr double kFall = 1.0, kFallArrived = 0.3, kRise = 0.3;  // how long the line falls, falls at its end, rises
constexpr double kCarOff = 16.0, kCarBefore = 50.0;  // m aside, m before its first point: a route "explains" the car

// decision points
constexpr int kTurnsMost = 64, kStraightOn = 0, kRouteEnd = 7;  // entries of the game's list; two of its codes
constexpr double kNearTurn = 30.0;  // m before the front: an entry that goes then is as good as passed
constexpr int kBendOver = 10, kSwingOver = 80;         // without a list: over so many metres
constexpr double kBendDeg = 9.0, kSwingDeg = 8.0;      // ...it turns by more than so many degrees

// the slots
constexpr int kSlots = 4, kSlotOrder[kSlots] = {0, 3, 2, 1};  // which goes first
constexpr double kSlotNear = 50.0;                            // m from the car to the first point
constexpr int kNoSlot = -1;

constexpr double kPi = 3.14159265358979323846;

// ---- the tables -----------------------------------------------------------------------------------------------------
// Every table has a fixed size. One that is as good as full sets its bit in the tick's Outputs; what it does then stands with
// the code that fills it. The names stand here for all of the core.
enum Table : uint8_t {
    kReadTable, kPointsTable, kSamplesTable, kPoolTable, kStepsTable, kWidesTable, kSeasTable, kTurnsTable, kListTable,
    kLooksTable, kChangesTable, kPiecesTable, kHurriesTable, kGensTable, kNewsTable, kRecordsTable, kTables
};
constexpr int kReadMost = 768;     // points of a read
constexpr int kPointsMost = 1024;  // points of a line, a Road, a tail
constexpr int kShownMost = LINE_TRIP ? 56 : 40;                   // lines in the pool
constexpr int kStepsMost = 32, kWidesMost = 16, kSeasMost = 32;   // of a line
constexpr int kLineTurnsMost = 96;                                // decision points of a line
constexpr int kLooksMost = 192, kNewsMost = 16;                   // looks: every 5 m to 600 m of reach, 150 m farther (line_bends.h) and kBeyond
constexpr int kChangesMost = 12, kLinesMost = kChangesMost + 1, kPiecesMost = 12;
constexpr int kHurriesMost = 128;  // a car that speeds up towards a decision point books one nearly every tick
constexpr int kGensMost = 16, kRecordsMost = 96;
constexpr int kTableSize[kTables] = {
    kReadMost, kPointsMost, kMost, kShownMost - 1, kStepsMost, kWidesMost, kSeasMost, kLineTurnsMost, kTurnsMost,
    kLooksMost, kChangesMost, kPiecesMost, kHurriesMost, kGensMost, kNewsMost, kRecordsMost};
static_assert(kTables <= 16, "a bit a table");

struct Tables {
    int32_t most[kTables];  // the most each one ever held
    uint16_t full;          // those that filled in this tick, a bit each

    void use(Table t, int n) {
        most[t] = std::max(most[t], int32_t(n));
        if (n >= kTableSize[t]) full = uint16_t(full | 1u << t);
    }
};

// A table in its order. add: false, and nothing done, when it is full.
template <class T, int kSize>
struct List {
    int32_t n;
    T at[kSize];

    bool add(const T& t) {
        if (n == kSize) return false;
        at[n++] = t;
        return true;
    }
    // takes out `many` from the i-th on
    void cut(int i, int many = 1) {
        for (int k = i; k + many < n; ++k) at[k] = at[k + many];
        n -= many;
    }
    T* begin() { return at; }
    T* end() { return at + n; }
    const T* begin() const { return at; }
    const T* end() const { return at + n; }
    T& operator[](int i) { return at[i]; }
    const T& operator[](int i) const { return at[i]; }
};

// ---- places and directions --------------------------------------------------------------------------------------------
struct P2 { double x, y; };
struct P3 { double x, y, z; };
struct Stationed { P3 p; double s; };  // a point with its station

inline bool operator==(const P3& a, const P3& b) { return a.x == b.x && a.y == b.y && a.z == b.z; }

inline double clamp(double v, double lo, double hi) { return std::min(std::max(v, lo), hi); }
// The whole station at or before v, and at or after it. The game may give any place for the car: farther off than an int counts, it is that far
inline int floored(double v) { return static_cast<int>(std::floor(clamp(v, -1e9, 1e9))); }
inline int ceiled(double v) { return static_cast<int>(std::ceil(clamp(v, -1e9, 1e9))); }

// the one easing
inline double E(double u) {
    u = clamp(u, 0.0, 1.0);
    return u * u * u * (10 - 15 * u + 6 * u * u);
}

template <class A, class B>
double dist(const A& a, const B& b) { return std::hypot(a.x - b.x, a.y - b.y); }

// degrees from direction a to direction b
inline double turn(const P2& a, const P2& b) {
    return std::atan2(a.x * b.y - a.y * b.x, a.x * b.x + a.y * b.y) * (180.0 / kPi);
}

inline P2 turned(const P2& d, double deg) {
    const double c = std::cos(deg * (kPi / 180.0)), s = std::sin(deg * (kPi / 180.0));
    return {d.x * c - d.y * s, d.x * s + d.y * c};
}

// Cuts the stations lo to hi to those that a line holds: all of them, or kMost from kBehind behind the car on. car: its
// station; null: the road begins at it.
inline void window(int& lo, int& hi, const double* car) {
    if (hi - lo < kMost) return;
    if (car) lo = std::min(std::max(lo, floored(*car) - kBehind), hi - 1);
    hi = std::min(hi, lo + kMost - 1);
}

// ---- what the game gives, as the pieces here take it ------------------------------------------------------------------
struct Car {
    P3 at;            // the car's own point, which rides about 1.27 m over the route's height
    bool aims;        // the game gave a forward vector
    P2 forward;
    bool airborne, onFoot;
    double nose;      // metres from the car's own point to its front
    double goneAt;    // the front and half an arrow: a place this far ahead of the car's point or less is passed
};
struct Slot {
    int32_t count;    // points in the slot, 0: no route
    int32_t kind;     // how the game plans it, 3: through points, a race
    P3 first;
};
struct Entry { int32_t point, type, code, side; };  // of the game's turn list; point counts from the slot's first one, 0
struct Route {
    int32_t slot;     // the slot the read came from
    bool ok;          // false: the read failed, or the count changed while it was read
    bool whole;       // every point of the slot was read
    int32_t count;    // the points the slot holds, of which `points` are the first n. 0: the slot holds no route
    bool ends;        // `end` is known
    P3 end;           // the slot's last point, read apart
    int32_t n, turns;
    P3 points[kReadMost];
    Entry list[kTurnsMost];
};

// ---- the Intake: the engine clock and the car of the tick --------------------------------------------------------------
struct Moment {
    double t, dt;     // the engine clock; what this tick added to it
    P3 at;
    P2 heading;       // (0, 0) while none is known
    bool airborne, onFoot;
    double nose, goneAt;
};

// Every value of the car is a number. The one place that asks.
inline bool isACar(const Car& c) {
    for (const double v : {c.at.x, c.at.y, c.at.z, c.nose, c.goneAt})
        if (!std::isfinite(v)) return false;
    return !c.aims || (std::isfinite(c.forward.x) && std::isfinite(c.forward.y));
}

struct Intake {
    double t, before;  // `before`: the last tick's time, a held one's too
    bool ticked, placed;
    P3 at;
    P2 heading;

    // now: the game's time. car: null when there is none. False: no car in this tick. Then nothing is judged and nothing
    // moves, as in a pause: the clock stands, and no piece is called.
    bool tick(double now, bool runs, const Car* car, Moment& m) {
        const double last = before;
        const bool first = !ticked;
        before = now;
        ticked = true;
        if (!runs || !car || !isACar(*car)) return false;
        const double dt = first ? 0.0 : clamp(now - last, 0.0, kDtMost);
        t += dt;
        const double moved = placed ? dist(car->at, at) : 0.0;
        if (car->aims && std::hypot(car->forward.x, car->forward.y) > 0.01)
            heading = car->forward;
        else if (placed && dt > 0 && moved / dt >= kMoves)
            heading = {car->at.x - at.x, car->at.y - at.y};
        at = car->at;
        placed = true;
        m = {t, dt, at, heading, car->airborne, car->onFoot, car->nose, car->goneAt};
        return true;
    }
};

// ---- the samples of a line ----------------------------------------------------------------------------------------------
// One sample at each whole station from lo on, two at least. final: the last one that no longer read can still change. The
// samples lie in the pool; this only looks at them.
struct Spine {
    const P3* q;
    int32_t lo, n, final;

    int hi() const { return lo + n - 1; }
    // the number of the sample at or before station s, never the last one
    int under(double s) const { return std::min(std::max(floored(s) - lo, 0), n - 2); }
    // the place at station s; beyond the two ends the line is carried straight on, level
    P3 at(double s) const {
        const int i = under(s);
        const double u = s - lo - i;
        const P3 &a = q[i], &b = q[i + 1];
        return {a.x + u * (b.x - a.x), a.y + u * (b.y - a.y), a.z + clamp(u, 0, 1) * (b.z - a.z)};
    }
    // the unit direction at station s: from the sample before it to the one after
    P2 dir(double s) const {
        const int i = under(s);
        const P3 &a = q[i], &b = q[i + 1];
        double d = std::hypot(b.x - a.x, b.y - a.y);
        if (d == 0) d = 1e-9;
        return {(b.x - a.x) / d, (b.y - a.y) / d};
    }
    // the stretch from station `from` to station `to`
    Spine clip(double from, double to) const {
        const int a = std::max(floored(from), int(lo)), b = std::min(floored(to), hi());
        if (a >= b) return *this;
        return {q + (a - lo), a, b - a + 1, std::min(int(final), b)};
    }
    // the station from `from` to `to` that lies nearest to p
    double foot(const P3& p, double from, double to) const {
        const int i0 = under(from), i1 = std::max(under(to), i0);
        double best = 0, station = 0;
        for (int i = i0; i <= i1; ++i) {
            const P3 &a = q[i], &b = q[i + 1];
            const double ux = b.x - a.x, uy = b.y - a.y, m = ux * ux + uy * uy;
            double t = m > 0 ? ((p.x - a.x) * ux + (p.y - a.y) * uy) / m : 0.0;
            if (!(i == 0 && t < 0) && !(i == n - 2 && t > 1)) t = clamp(t, 0.0, 1.0);  // (at the ends it goes straight on)
            t = clamp(t, from - lo - i, to - lo - i);
            const double d = std::hypot(p.x - a.x - ux * t, p.y - a.y - uy * t);
            if (i == i0 || d < best - 1e-12) {
                best = d;
                station = lo + i + t;
            }
        }
        return station;
    }
    // p on this line, looked for from station `from` to `to`
    struct Found { double s, side, over; };  // its station, metres to the left, metres over the route
    Found place(const P3& p, double from, double to) const {
        const double s = foot(p, from, to);
        const P3 o = at(s);
        const P2 d = dir(s);
        return {s, d.x * (p.y - o.y) - d.y * (p.x - o.x), p.z - o.z};
    }
};

// The car is on the level of a route that is routeZ high there: 1.5 m over and 2.0 m under the height at which a car rides on
// that road. The sea has one level only.
inline bool onThisLevel(double carZ, double routeZ) {
    const double over = carZ - kCarOver - routeZ;
    return (-kLevelDown <= over && over <= kLevelUp) || std::fabs(routeZ - kSea) <= kSeaOff;
}

// radians a metre at station s, a bend to the left positive: the mean over 3 m to both sides
inline double curvature(const Spine& spine, double s) {
    return turn(spine.dir(s - 3), spine.dir(s + 3)) * (kPi / 180.0) / std::max(dist(spine.at(s - 3), spine.at(s + 3)), kRepeat);
}

// ---- a line as it is shown, and the pool of them -----------------------------------------------------------------------
struct LaneStep { double begin, end, side; };  // from station begin to station end the line goes `side` metres to the left:
                                               // side * E((s - begin) / (end - begin)) of it at station s
struct Stretch { double from, to; };           // stations
struct Turn { double s; int32_t code; bool coded; };  // a decision point; coded: false without a turn list
using Turns = List<Turn, kLineTurnsMost>;

// Never changed once somebody has seen it: who needs the old line keeps its slot. While a new tail waits it is the new route
// up to where the ways part and the old one beyond.
struct Shown {
    uint32_t serial;  // of this line, never used again
    int32_t lo, n, final;
    List<LaneStep, kStepsMost> steps;
    List<Stretch, kSeasMost> seas;  // its stretches on the sea
    Turns turns;                    // the passed ones stay
    P3 q[kMost];

    Spine spine() const { return {q, lo, n, final}; }
};

// Names a line of the pool. Two names are the same line when the serial numbers are the same; 0: none.
struct Ref { int32_t slot; uint32_t serial; };
constexpr Ref kNone = {0, 0};
inline bool operator==(const Ref& a, const Ref& b) { return a.serial == b.serial; }
inline bool operator!=(const Ref& a, const Ref& b) { return a.serial != b.serial; }

// A line lives while one of the names that were given to name() names it, and a while longer: the last kMaking made are never
// given away, so that who makes some one after the other need not name them in between.
struct Pool {
    static constexpr int kMaking = 4, kNames = 80;
    static_assert(kShownMost <= 64, "a bit a line");

    Shown shown[kShownMost];
    const Ref* names[kNames];
    int32_t nNames;
    uint32_t serial;  // of the last one made
    Tables* tables;

    void start(Tables* t) {
        tables = t;
        nNames = 0;
        serial = kMaking;
        for (Shown& s : shown) s.serial = 0;
    }
    // r stands where it stands as long as the State does
    void name(const Ref& r) { names[nNames++] = &r; }

    // A line to fill, with a new number. There is always a free one; were there none, the oldest would go, the table's bit
    // is set, and the State has to be started anew.
    Ref take() {
        const uint64_t used = named();
        int slot = -1, oldest = 0, busy = 0;
        for (int i = 0; i < kShownMost; ++i) {
            if (shown[i].serial < shown[oldest].serial) oldest = i;
            if (used >> i & 1 || serial - shown[i].serial < kMaking) ++busy;
            else if (slot < 0) slot = i;
        }
        tables->use(kPoolTable, busy + 1);
        if (slot < 0) slot = oldest;
        shown[slot].serial = ++serial;
        return {slot, serial};
    }
    // the lines that somebody names, a bit each
    uint64_t named() const {
        uint64_t out = 0;
        for (int i = 0; i < nNames; ++i)
            if (*names[i] != kNone) out |= uint64_t(1) << names[i]->slot;
        return out;
    }
    Shown& operator[](Ref r) { return shown[r.slot]; }
    const Shown& operator[](Ref r) const { return shown[r.slot]; }
};

// ---- the road: points with stations, its lane steps made ramps, its samples -------------------------------------------
// the piece of a route from p to q lies on the sea: both ends at the one height all sea routes have
inline bool atSea(const P3& p, const P3& q) {
    return std::fabs(p.z - kSea) <= kSeaOff && std::fabs(q.z - kSea) <= kSeaOff;
}

// the points, each with the metres along them from the first one
inline void lengths(const P3* p, int n, Stationed* out) {
    for (int i = 0; i < n; ++i) out[i] = {p[i], i ? out[i - 1].s + dist(p[i - 1], p[i]) : 0.0};
}

struct Pair { P3 a, b; };  // a pair of points of a route, known again by their values
using Pairs = List<Pair, kWidesMost>;

struct Road {
    struct Step {
        int32_t i, j;       // the points it runs between
        double si, sj, mid; // their stations, and the middle
        double side;        // its metres sideways
        P2 di, dj;          // the road's direction at both
        double length, h;   // of its ramp; half of it, cut at the route's ends
    };
    struct Beside {         // the road before or after a station
        bool there;         // false: its 16 m are not known, or a piece in them runs off their chord
        P2 d;               // its direction
        bool bends;         // `bend` is known
        double bend;        // how far it turns in 16 m more
    };

    int32_t n;
    bool whole, anyWide;    // known to its end; take every step of over one lane for a lane step
    const Pairs* wide;      // the pairs of points known to be a lane step of over one lane
    Stationed at[kPointsMost];
    Beside before[kPointsMost], after[kPointsMost];
    List<Step, kStepsMost> steps;

    double first() const { return at[0].s; }
    double last() const { return at[n - 1].s; }

    // A point nearer than kRepeat to the one before is left out of the Road.
    void lay(const Stationed* p, int count, bool isWhole, const Pairs* itsWide, bool takeWide = false) {
        n = 0;
        whole = isWhole;
        wide = itsWide;
        anyWide = takeWide;
        steps.n = 0;
        for (int i = 0; i < count; ++i)
            if (!n || p[i].s >= at[n - 1].s + kRepeat) at[n++] = p[i];
        if (n > 3) findSteps();
    }

    // the piece under station s, by the number of its first point
    int piece(double s) const {
        const Stationed* it = std::upper_bound(at, at + n, s, [](double v, const Stationed& p) { return v < p.s; });
        return std::max(std::min(int(it - at) - 1, n - 2), 0);
    }
    // the place at station s on the straight pieces between the points
    P3 raw(double s) const {
        if (n < 2) return at[0].p;
        const Stationed &a = at[piece(s)], &b = *(&a + 1);
        const double t = clamp((s - a.s) / (b.s - a.s), 0.0, 1.0);
        return {a.p.x + t * (b.p.x - a.p.x), a.p.y + t * (b.p.y - a.p.y), a.p.z + t * (b.p.z - a.p.z)};
    }
    // the unit direction from station a to station b. False: they are one place
    bool chord(double a, double b, P2& d) const {
        const P3 p = raw(a), q = raw(b);
        const double m = std::hypot(q.x - p.x, q.y - p.y);
        if (!(m > 1e-6)) return false;
        d = {(q.x - p.x) / m, (q.y - p.y) / m};
        return true;
    }

    // the road before (way -1) or after (+1) station s
    Beside beside(double s, int way) const {
        Beside out = {};
        const double beyond = s + way * kBase;
        if (beyond < first() - 1e-6 || beyond > last() + 1e-6) return out;
        const double lo = std::min(s, beyond), hi = std::max(s, beyond);
        if (!chord(lo, hi, out.d)) return out;
        const Stationed* it = std::upper_bound(at, at + n, lo + 1e-6, [](double v, const Stationed& p) { return v < p.s; });
        for (int i = std::max(int(it - at) - 1, 0); i + 1 < n && at[i].s < hi - 1e-6; ++i)
            if (std::fabs(turn(out.d, {at[i + 1].p.x - at[i].p.x, at[i + 1].p.y - at[i].p.y})) > kPieceOff) return out;
        out.there = true;
        const double more = beyond + way * kBase;
        P2 e;
        if (first() <= more && more <= last() && chord(std::min(beyond, more), std::max(beyond, more), e)) {
            out.bends = true;
            out.bend = way < 0 ? turn(e, out.d) : turn(out.d, e);
        }
        return out;
    }

    // is the pair of points i, j a lane step?
    bool judgeStep(int i, int j, const Beside& a, const Beside& b, Step& out) const {
        const double length = at[j].s - at[i].s;
        const P3 &p = at[i].p, &q = at[j].p;
        if (length > kRunWide || !a.there || !b.there || atSea(p, q)) return false;  // (water has no lanes)
        const double bendA = a.bends ? a.bend : b.bends ? b.bend : 0.0, bendB = b.bends ? b.bend : bendA;
        const double wholeTurn = turn(a.d, b.d);
        const bool steady = std::fabs(bendA - bendB) <= kBendOff &&
                            std::fabs(wholeTurn - (bendA + bendB) / 2 * (length + kBase) / kBase) <= kTurnOff;
        if (!steady && std::fabs(wholeTurn) > kTurn) return false;  // neither one bend that goes on, nor the same way as before
        const P2 mean = turned(a.d, wholeTurn / 2), v = {q.x - p.x, q.y - p.y};
        const double side = mean.x * v.y - mean.y * v.x, run = mean.x * v.x + mean.y * v.y;
        if (run <= 0 || !(kSideLeast <= std::fabs(side) && std::fabs(side) <= kWide) || std::fabs(side) < kSteepLeast * run)
            return false;
        if (length > std::max(kRunMost, 3 * std::fabs(side))) return false;  // a long step no steeper than 1 in 3 needs no ramp
        if (std::fabs(side) > kLane && !anyWide && !knownWide(p, q)) return false;  // a bend of the road itself looks the same
        const double per = wholeTurn / (length + kBase);  // degrees a metre
        out = {i, j, at[i].s, at[j].s, (at[i].s + at[j].s) / 2, side, turned(a.d, per * kBase / 2), turned(b.d, -per * kBase / 2),
               std::max(kRampLeast, kRampPer * std::fabs(side)), 0.0};
        return true;
    }
    bool knownWide(const P3& p, const P3& q) const {
        if (wide)
            for (const Pair& w : *wide)
                if (w.a == p && w.b == q) return true;
        return false;
    }

    // The steps in their order along the road. When the table is full the farthest are left out and get no ramp.
    void findSteps() {
        for (int i = 0; i < n; ++i) {
            before[i] = beside(at[i].s, -1);
            after[i] = beside(at[i].s, 1);
        }
        const auto grows = [](const Step& w, const Step& got) {
            return w.side * got.side > 0 && std::fabs(w.side) > std::fabs(got.side) + kRepeat;
        };
        int from = 1;
        for (int j = 2; j < n - 1;) {
            Step got, wider;
            bool found = false;
            if (after[j].there)
                for (int i = j - 1; i >= from && !(at[j].s - at[i].s > kRunWide) && !found; --i)
                    found = judgeStep(i, j, before[i], after[j], got);
            if (!found) {
                ++j;
                continue;
            }
            for (;;) {  // widened while it grows, by the next point after it or before it
                const int a = got.i, b = got.j;
                bool more = b + 1 < n && judgeStep(a, b + 1, before[a], after[b + 1], wider) && grows(wider, got);
                if (!more) more = a > from && judgeStep(a - 1, b, before[a - 1], after[b], wider) && grows(wider, got);
                if (!more) break;
                got = wider;
            }
            from = got.j;
            j = from + 1;
            got.h = std::min(got.length / 2, got.mid - first());
            if (whole) got.h = std::min(got.h, last() - got.mid);
            if (got.h >= (got.sj - got.si) / 2 + 2 && !steps.add(got)) return;
        }
    }

    // the road's own direction at station s, without the step t
    P2 way(const Step& t, double s) const {
        if (t.si <= s && s <= t.sj) return turned(t.di, (s - t.si) / (t.sj - t.si) * turn(t.di, t.dj));
        const bool ahead = s < t.si;
        const P2& own = ahead ? t.di : t.dj;
        const double u = std::min((ahead ? t.si - s : s - t.sj) / kSmooth, 1.0);
        P2 d;
        const bool known = ahead ? chord(std::max(s - kSmooth, first()), std::max(std::min(s + kSmooth, t.si), first() + kRepeat), d)
                                 : chord(std::min(std::max(s - kSmooth, t.sj), last() - kRepeat), std::min(s + kSmooth, last()), d);
        return turned(own, u * turn(own, known ? d : own));
    }

    // the raw route at station s with every lane step near it made a ramp
    P3 point(double s) const {
        P3 out = raw(s);
        double bx = 0, by = 0;
        for (const Step& t : steps) {  // two ramps that meet add up
            if (!(std::fabs(s - t.mid) < t.h)) continue;
            const double paid = E((s - t.mid + t.h) / (2 * t.h));
            const P2 d = way(t, s);
            if (t.si < s && s < t.sj) {  // on the step: the old lane carried on straight to abeam of its end
                const P3 &a = at[t.i].p, &b = at[t.j].p;
                const double u = (s - t.si) / (t.sj - t.si);
                out.x = a.x + u * (b.x + t.dj.y * t.side - a.x);
                out.y = a.y + u * (b.y - t.dj.x * t.side - a.y);
            }
            const double side = t.side * (s < t.sj ? paid : paid - 1);
            bx -= d.y * side;
            by += d.x * side;
        }
        return {out.x + bx, out.y + by, out.z};
    }

    // the station nearest to the place p on the straight pieces between the points
    double abeam(const P3& p) const {
        double best = 0, station = at[0].s;
        for (int i = 0; i + 1 < n; ++i) {
            const P3 &a = at[i].p, &b = at[i + 1].p;
            const double dx = b.x - a.x, dy = b.y - a.y, m = dx * dx + dy * dy;
            const double u = clamp(((p.x - a.x) * dx + (p.y - a.y) * dy) / (m != 0 ? m : 1.0), 0.0, 1.0);
            const double d = std::hypot(p.x - a.x - u * dx, p.y - a.y - u * dy);
            if (i == 0 || d < best) {
                best = d;
                station = at[i].s + u * (at[i + 1].s - at[i].s);
            }
        }
        return station;
    }

    // Its samples: each the mean of the points 8 m to both sides, the near ones counting most. car: as window() has it. made:
    // room for the points, one a whole station
    void sample(Shown& out, const double* car, P3* made) const {
        const double a = first(), b = last();
        const int least = ceiled(a - 1e-9), most = floored(b + 1e-9);  // the whole stations on it
        int lo = least, hi = most;
        window(lo, hi, car);
        if (hi <= lo) {  // under two samples on it: a stub, carried straight on to have two
            lo = floored(a);
            hi = lo + 1;
            P2 d;
            if (!chord(a, b, d)) d = {1.0, 0.0};
            const P3& p = at[0].p;
            for (int s = lo; s <= hi; ++s) out.q[s - lo] = {p.x + d.x * (s - a), p.y + d.y * (s - a), p.z};
        } else {
            const int from = std::max(lo - kSmooth, least), to = std::min(hi + kSmooth, most);
            for (int s = from; s <= to; ++s) made[s - from] = point(s);
            for (int s = lo; s <= hi; ++s) {
                const int m = std::min({kSmooth, static_cast<int>(s - a + 1e-9), static_cast<int>(b - s + 1e-9)});
                double x = 0, y = 0, z = 0;
                for (int j = -m; j <= m; ++j) {
                    const P3& p = made[s + j - from];
                    const int w = m + 1 - std::abs(j);
                    x += w * p.x;
                    y += w * p.y;
                    z += w * p.z;
                }
                const double all = (m + 1) * (m + 1);
                out.q[s - lo] = {x / all, y / all, z / all};
            }
        }
        out.lo = lo;
        out.n = hi - lo + 1;
        out.final = whole ? hi : std::min(hi, floored(b - kFinal));
    }

    // the stretches of road that lie on the sea; when the table is full the farthest are taken for land
    void seas(List<Stretch, kSeasMost>& out) const {
        out.n = 0;
        for (int i = 0; i + 1 < n; ++i) {
            if (!atSea(at[i].p, at[i + 1].p)) continue;
            if (out.n && out[out.n - 1].to == at[i].s) out[out.n - 1].to = at[i + 1].s;
            else if (!out.add({at[i].s, at[i + 1].s})) return;
        }
    }
};
constexpr int kMadeMost = kMost + 2 * kSmooth;

// ---- the class of a read ----------------------------------------------------------------------------------------------
enum class Class : uint8_t { same, runOn, putBefore, changed };
struct Classed { Class what; int k; };  // k: where the read's first point stands among the line's; less than 0: so many points were put before it

inline const P3& placeOf(const P3& p) { return p; }
inline const P3& placeOf(const Stationed& p) { return p.p; }

// the points of a from k on and those of b from i on are the same as far as both go, over two points at least
template <class A>
bool fits(const A* a, int na, int k, const P3* b, int nb, int i, bool isWhole) {
    const int m = std::min(na - k, nb - i);
    if (m < 2 || (isWhole && nb - i < na - k)) return false;
    for (int j = 0; j < m; ++j)
        if (!(placeOf(a[k + j]) == b[i + j])) return false;
    return true;
}

// points: the line's; first: which of them the last read began with; ended: the last is the route's end. A read that stops
// short of the road known, with nothing else new, is the same.
template <class A>
Classed classify(const A* points, int n, int first, bool ended, const P3* read, int m, bool isWhole) {
    for (int k = 0; k < n; ++k)
        if (placeOf(points[k]) == read[0] && fits(points, n, k, read, m, 0, isWhole)) {
            const int more = m - (n - k);
            return {k == first && (more < 0 || (more == 0 && isWhole == ended)) ? Class::same : Class::runOn, k};
        }
    for (int i = 1; i < m; ++i)
        if (read[i] == placeOf(points[first]) && fits(points, n, first, read, m, i, isWhole)) return {Class::putBefore, -i};
    return {Class::changed, 0};
}

// ---- the walk and the verdict on a changed read -----------------------------------------------------------------------
// The steps of over one lane in a changed read that are lane steps: beside them the old line has none, or it has an eased step at
// that very place (had: the middles of its steps). A bend of the road itself is in both routes, and the distance between them does
// not change there. road: the read's, with every wide step taken. old, cs, ss: as in walk().
inline void wideSteps(const Spine& old, const Road& road, double cs, double ss, const List<double, kStepsMost>& had, Pairs& out) {
    out.n = 0;
    for (const Road::Step& t : road.steps) {
        const double a = cs + t.si - ss;
        if (std::fabs(t.side) <= kLane || a - kRound < old.lo || a + kRunWide + 2 * kRound > old.hi()) continue;
        const P3 &p = road.at[t.i].p, &q = road.at[t.j].p;
        const Spine::Found f = old.place(p, a - kRound, a + kRound), g = old.place(q, a - kRound, a + kRunWide + kRound);
        bool eased = false;
        for (const double m : had) eased = eased || std::fabs((f.s + g.s) / 2 - m) <= kKnown;
        if (g.s > f.s && (std::fabs(g.side - f.side - t.side) <= kWitness || eased) && !out.add({p, q})) return;
    }
}

// a step of the walk
struct Look {
    double ahead;             // metres ahead of the car
    double e, angle, height;  // the new route there against the old line: aside, the angle between them, how much higher
    double foot;              // the station of its foot on the old line
    bool sea;
};
using Looks = List<Look, kLooksMost>;

// old: the line's samples. road, fresh: the read's own road and samples, its metres counted from its first point. cs, ss: the car's
// station on the old and on the new one. -> a look every 5 m of the new route from the car outwards, from the first one on that can be judged
inline void walk(const Spine& old, const Road& road, const Spine& fresh, double cs, double ss, Looks& looks) {
    const double firstPiece = road.n > 1 ? road.at[1].s : 0.0;
    double head = std::max(kHeadLeast, firstPiece <= kHeadMost ? firstPiece : 0.0);
    if (fresh.hi() <= head) head = 0.0;
    looks.n = 0;
    double foot = 0;  // of the look before
    for (int i = 0; looks.n < kLooksMost; ++i) {
        const double s = ss + i * kStep;
        if (s > fresh.hi()) break;
        if (s < head) continue;  // the game draws a route's first piece from the car to the road
        const double lo = looks.n ? foot + kRepeat : cs + s - ss - kRound, hi = looks.n ? foot + kRound : cs + s - ss + kRound;
        if (lo >= old.hi()) break;
        if (hi <= old.lo) continue;  // abeam of road the old line does not know
        const P3 p = fresh.at(s);
        const double f = old.foot(p, std::max(lo, double(old.lo)), std::min(hi, double(old.hi())));
        if (f >= old.hi() - 0.01) break;
        if (!looks.n && f <= old.lo + 0.01) continue;
        foot = f;
        const P3 q = old.at(foot);
        const P2 d = old.dir(foot);
        const double left = d.x * (p.y - q.y) - d.y * (p.x - q.x);
        const int k = road.piece(s);
        looks.add({s - ss, std::copysign(dist(p, q), left), std::fabs(turn(d, fresh.dir(s))), p.z - q.z, foot,
                   road.n > 1 && atSea(road.at[k].p, road.at[k + 1].p)});
    }
}

enum class Verdict : uint8_t { other, move, part };
struct Judged { Verdict what; int k; };  // k: the look at which the same road ends

// nearer: the car lies nearer the new route than the old line. side: the car's metres to the left of the old line.
inline Judged verdict(const Looks& looks, bool nearer, bool tracked, double side) {
    const Judged other = {Verdict::other, 0};
    const int n = looks.n;
    if (!n) return other;
    const double e0 = looks[0].e;
    const bool vouch = nearer && tracked && std::fabs(e0) - std::copysign(1.0, e0) * side <= kShort;  // (past the new route: < 0)
    bool run = nearer, wideOf[kFails] = {};  // wideOf: of the last looks, whether the roads lie too far apart there
    int fails = 0, end = n;
    for (int i = 0; i < n; ++i) {
        const Look& k = looks[i];
        run = run && std::fabs(k.e) > kLane && (vouch || k.sea);  // the wide steps that begin at the car, one after the other
        const double most = run ? (k.sea ? kWideSea : kWide) : kLane;
        for (int j = 0; j + 1 < kFails; ++j) wideOf[j] = wideOf[j + 1];
        wideOf[kFails - 1] = std::fabs(k.e) > most;
        const bool same = k.angle <= kAngle && -kLevelDown <= k.height && k.height <= kLevelUp && std::fabs(k.e) <= most;
        fails = same ? 0 : fails + 1;
        if (fails == kFails) {
            end = i + 1 - kFails;
            break;
        }
    }
    if (!end || fails == n) return other;
    const bool tooFar = end < n && wideOf[0];  // it ends because the roads lie too far apart there
    int beganFast = 0, beganSlow = 0;          // where the growth that is running began; the same for a slow one
    for (int i = 1; i <= std::min(end, n - 1); ++i) {
        const double more = std::fabs(looks[i].e) - std::fabs(looks[i - 1].e), ahead = looks[i].ahead - looks[i - 1].ahead;
        if (!(more > kGrowSlow * ahead)) beganSlow = i;
        if (!(more > kGrow * ahead)) beganFast = i;
        const int began = i == end && tooFar ? beganSlow : beganFast;
        if (began == i) continue;
        if (i < end && looks[i].ahead - looks[began].ahead <= kGrowLong &&
            std::fabs(looks[i].e) - std::fabs(looks[began].e) <= kGrowAdd)
            continue;
        if (began) return {Verdict::part, began};
        if (!vouch) return other;
        if (i == end) return {Verdict::part, end};  // the car itself has left the old road along the new one: the arrows go with it
    }
    return end == n ? Judged{Verdict::move, n} : Judged{Verdict::part, end};
}

// ---- the ruler carried over -------------------------------------------------------------------------------------------
// The stations of a changed read of the same road, on the line's ruler: a point the line has too keeps its own, another takes that of
// its foot on the old line. Beyond sx, and beyond the old line's end, they run on by the route's own metres. was: the line's points as
// it is shown. along: the read with its own metres. sx: null when the ways do not part. cs, ss: as in walk().
inline void carry(const Stationed* was, int n, const Spine& old, const Stationed* along, int m, double cs, double ss, const double* sx, Stationed* out) {
    for (int i = 0; i < m; ++i) {
        const P3& q = along[i].p;
        const double step = i ? along[i].s - along[i - 1].s : 0.0, want = i ? out[i - 1].s + step : cs - ss;
        double s = want;
        if (!sx || want <= *sx + kRound) {
            const double most = std::max(kRound, step / 2), lo = std::max(want - kRound, double(old.lo)), hi = std::min(want + kRound, double(old.hi()));
            double off = std::numeric_limits<double>::infinity();
            for (int k = 0; k < n; ++k)
                if (was[k].p == q && std::fabs(was[k].s - want) < std::min(most, off)) {
                    off = std::fabs(was[k].s - want);
                    s = was[k].s;
                }
            if (off == std::numeric_limits<double>::infinity() && lo < old.hi() && hi > old.lo) {
                const double foot = old.foot(q, lo, hi);
                if (old.lo + 0.01 < foot && foot < old.hi() - 0.01) s = foot;
            }
            if (sx && s > *sx) s = want;
        }
        if (i)
            s = std::min(std::max(s, out[i - 1].s + std::max(kRatio * step, step > kRepeat ? kRepeat : 0.0)), out[i - 1].s + step / kRatio);
        out[i] = {q, s};
    }
}

// ---- decision points --------------------------------------------------------------------------------------------------
constexpr int kFoundMost = 2 * kLineTurnsMost;
using FoundTurns = List<Turn, kFoundMost>;

// Is the game's turn list of a slot with `count` points one to trust: its last entry has to be the route's end at its last point, and
// the points of those that count, that is of all but "straight on", must not run back.
inline bool listedTurns(const Route& r) {
    if (r.turns < 1 || r.turns > kTurnsMost || r.list[r.turns - 1].code != kRouteEnd || r.list[r.turns - 1].point != r.count - 1) return false;
    int before = 0;
    for (int i = 0; i < r.turns; ++i) {
        if (r.list[i].code == kStraightOn) continue;
        if (r.list[i].point < before) return false;
        before = r.list[i].point;
    }
    return true;
}

// A route without a turn list: where it begins to turn by over 9 degrees in 10 m, or by over 8 in 80 m. A station is judged once the 80 m
// beyond it are final, so the answer does not change as the line grows. yaw: room for kMost directions
inline void turnsByShape(const Spine& spine, P2* yaw, FoundTurns& out) {
    const int n = spine.final - spine.lo;
    out.n = 0;
    for (int i = 0; i < n; ++i) yaw[i] = spine.dir(spine.lo + i);
    bool bends = true, swings = true;  // (a line that begins inside a turn has no beginning of it)
    for (int i = 0; i + kSwingOver < n; ++i) {
        const bool a = std::fabs(turn(yaw[i], yaw[i + kBendOver])) > kBendDeg, b = std::fabs(turn(yaw[i], yaw[i + kSwingOver])) > kSwingDeg;
        if (((a && !bends) || (b && !swings)) && !out.add({double(spine.lo + i), 0, false})) return;
        bends = a;
        swings = b;
    }
}

template <class Those>
bool knownTurn(const Turn& t, const Those& those) {
    for (const Turn& o : those)
        if (o.coded == t.coded && (!t.coded || o.code == t.code) && std::fabs(o.s - t.s) <= kKnown) return true;
    return false;
}

// The line's decision points after a read. old: those it had, fresh: those of the read, front: the station of the car's front. An entry
// seen first behind the front is the turn just passed, which the game puts under the route's new first point: not a new one. Passed ones
// stay, and so do those less than goneNear metres before the front. least: the line's first station. When there are more than a line
// holds the passed ones go first, then the farthest.
inline void turnsKept(const Turns& old, FoundTurns& fresh, double front, double goneNear, double least, Turns& out) {
    int n = 0;
    for (int i = 0; i < fresh.n; ++i)
        if (fresh[i].s >= front || knownTurn(fresh[i], old)) fresh[n++] = fresh[i];
    fresh.n = n;
    List<Turn, kLineTurnsMost + kFoundMost> all;
    all.n = 0;
    for (const Turn& t : old)
        if (t.s < front + goneNear && !knownTurn(t, fresh)) all.add(t);
    for (const Turn& t : fresh) all.add(t);
    for (int i = 1; i < all.n; ++i) {  // in their order, the old before the new where they are equal
        const Turn t = all[i];
        int j = i;
        for (; j && all[j - 1].s > t.s; --j) all[j] = all[j - 1];
        all[j] = t;
    }
    int from = 0;
    while (from < all.n && (all[from].s < least || (all.n - from > kLineTurnsMost && all[from].s < front))) ++from;
    out.n = 0;
    for (int i = from; i < all.n && out.add(all[i]); ++i) {}
}

// ---- the slot to read -------------------------------------------------------------------------------------------------
// the kind of route a slot holds: 0 the waypoint's, 1 a mission's, 2 a race's
inline int kindOf(int slot, int how) { return slot == 0 ? 0 : how == 3 ? 2 : slot == 1 ? 1 : 0; }

// The slot to read in the next tick. followed: kNoSlot when there is none. wanted: per kind, whether its arrows are on. done: the
// followed slot is not waited for any more
inline int chooseSlot(int followed, const Slot* slots, const bool* wanted, const P3& car, bool done) {
    for (const int k : kSlotOrder) {
        const Slot& s = slots[k];
        if (k == followed && !done) return followed;  // (none that goes before it can be read)
        if (s.count >= 2 && wanted[kindOf(k, s.kind)] && (k == 0 || dist(s.first, car) <= kSlotNear)) return k;
    }
    return followed;
}

// ---- the car on a read of another road ----------------------------------------------------------------------------------
// the car on a read's own samples: looked for in its first 60 m, or on its straight extension up to 60 m before them
inline Spine::Found onRead(const Spine& spine, const P3& at) {
    return spine.place(at, spine.lo - kHeadCar, std::min(spine.lo + kHeadCar, double(spine.hi())));
}

// ---- the news -----------------------------------------------------------------------------------------------------------
// The last three are the law's own
enum class What : uint8_t {
    first, stepped, sameRoad, newTail, replaced, foundAgain, anotherRoad, loop, turns, kindChanged, empty, back, falls, asleep, forgotten,
    takenUp, letGo, changeBooked, nothing
};
struct News {
    What what;
    bool parts;    // sameRoad, newTail: a new tail waits, or takes over, beyond sx
    double sx;
    bool event;    // sameRoad: a sample moved by 1 cm or more
    double most;   // sameRoad: the most a sample moved
    bool asleep;   // back: out of its sleep
};
struct NewsList : List<News, kNewsMost> {
    void tell(What what) { add({what, false, 0, false, 0, false}); }  // (every source tells once a tick, so there is room)
    // the last one of a name, or null
    const News* find(What what) const {
        for (int i = n; i-- > 0;)
            if (at[i].what == what) return &at[i];
        return nullptr;
    }
};

// ---- the line -----------------------------------------------------------------------------------------------------------
// One road with one ruler, for as long as the car follows it
struct Line {
    uint32_t id;              // never used again
    int32_t slot, kind;       // the slot its last own read came from; 0 a waypoint's route, 1 a mission's, 2 a race's
    Ref shown;
    bool whole;               // the route is known to its end
    bool ends;
    P3 end;                   // the route's last point as the game has it
    int32_t n, first;         // the points, those behind the game's first one too; which one that is
    Stationed at[kPointsMost];
    List<double, kStepsMost> mids;  // the middles of its lane steps
    Pairs wide;
    bool listed;              // the decision points come from the game's list
    int32_t count, turns;     // the point count and the turn list they were last made from
    Entry list[kTurnsMost];

    // a new tail waits: beyond station sx the way goes on otherwise
    struct Tail {
        bool on;
        double sx, seen, total;  // how long this one waits; how long one after the other
        Ref whole;               // the whole new line, not yet shown beyond sx
        int32_t n;               // the points of the line as it is shown
        Stationed at[kPointsMost];
    } tail;

    double lastStation() const { return at[n - 1].s; }
};

// What the keeper works with inside a tick. Nothing in it is kept from one to the next.
struct Work {
    Road road, other;
    P3 made[kMadeMost];
    P2 yaw[kMost];
    Looks looks;
    Pairs wide;
    FoundTurns found;
    Stationed along[kReadMost];                // this tick's read, with its own metres
    Stationed carried[kReadMost];              // ...on the line's ruler
    Stationed laid[kPointsMost + kReadMost];   // the points of the line as it is about to be laid
    Stationed beyond[kPointsMost];             // those of the line as it was, beyond where the ways part
};

// The new route up to station sx, the old line beyond. car: its station
inline Ref joined(Pool& pool, Ref fresh, Ref old, double sx, double car) {
    const Shown &a = pool[fresh], &b = pool[old];
    const int k = floored(sx), bHi = b.lo + b.n - 1;
    if (k + 1 < b.lo || k < a.lo || k >= bHi) return fresh;
    const int mine = std::min(k + 1 - a.lo, int(a.n)), theirs = b.n - (k + 1 - b.lo);  // samples of the new one, of the old
    int lo = a.lo, hi = bHi;
    window(lo, hi, &car);
    hi = std::min(hi, a.lo + mine + theirs - 1);
    if (hi <= lo) return fresh;
    const Ref ref = pool.take();
    Shown& out = pool[ref];
    for (int s = lo; s <= hi; ++s) {
        const int i = s - a.lo;
        out.q[s - lo] = i < mine ? a.q[i] : b.q[k + 1 - b.lo + i - mine];
    }
    out.lo = lo;
    out.n = hi - lo + 1;
    out.final = std::min(int(b.final), hi);
    out.steps.n = out.seas.n = out.turns.n = 0;
    for (const LaneStep& t : a.steps)
        if ((t.begin + t.end) / 2 <= sx) out.steps.add(t);
    for (const LaneStep& t : b.steps)
        if ((t.begin + t.end) / 2 > sx) out.steps.add(t);
    for (const Stretch& t : a.seas)
        if (t.from < sx) out.seas.add({t.from, std::min(t.to, sx)});
    for (const Stretch& t : b.seas)
        if (t.to > sx) out.seas.add({std::max(t.from, sx), t.to});
    int over = -kLineTurnsMost;  // so many more than a line holds: the passed ones go first, then the farthest
    for (const Turn& t : a.turns) over += t.s <= sx;
    for (const Turn& t : b.turns) over += t.s > sx;
    const auto add = [&](const Turn& t) {
        if (t.s < car && over > 0) --over;
        else out.turns.add(t);
    };
    for (const Turn& t : a.turns)
        if (t.s <= sx) add(t);
    for (const Turn& t : b.turns)
        if (t.s > sx) add(t);
    return ref;
}

// ---- the Route keeper ----------------------------------------------------------------------------------------------------
// One tick(), then for the others to read: `there` and `line`; the car on it; the news; `show`, how much of the line is shown, which falls
// when its road is not seen; `slot`, the one to read in the next tick. OnLine is the car on the line, line_car.h's.
template <class OnLine>
struct Keeper {
    Pool* pool;
    Work* work;
    Tables* tables;
    OnLine* car;

    bool there;             // there is a line
    Line line;
    uint32_t lines;         // made so far
    NewsList news;          // this tick's
    double show;
    bool asleep;
    int32_t slot;           // kNoSlot: none
    bool blank;             // no route was seen in the last tick
    double landed;          // s since the car was last in the air
    double against;         // how long the line has been contradicted, by one read after the other

    // the time in which the line's own road is not seen
    struct Gap {
        bool on;
        double ran, air;    // on the ground, in the air
        double falls;       // over how long the line falls; 0: it does not
        double until;       // asleep: `ran` when it fell asleep
        bool atEnd;         // the line's end is near
    } gap;

    // a read of another road waits
    struct Held {
        bool on, whole;
        double seen;        // how long this read was seen
        Ref spine;          // its samples, on its own metres
        int32_t n;
        P3 points[kReadMost];
    } held;

    // this tick's
    Moment now;
    double reach;

    void start(Pool* p, Work* w, Tables* t, OnLine* c) {
        pool = p;
        work = w;
        tables = t;
        car = c;
        there = asleep = blank = gap.on = held.on = line.tail.on = false;
        lines = 0;
        news.n = 0;
        show = against = 0.0;
        landed = 99.0;
        slot = kNoSlot;
        line.shown = line.tail.whole = held.spine = kNone;
        pool->name(line.shown);
        pool->name(line.tail.whole);
        pool->name(held.spine);
    }

    Spine spine() const { return (*pool)[line.shown].spine(); }

    // slots: the game's four. wanted: per kind, whether its arrows are on
    void tick(const Moment& moment, const Route& route, const Slot* slots, const bool* wanted, double theReach) {
        now = moment;
        reach = theReach;
        news.n = 0;
        landed = now.airborne ? 0.0 : landed + now.dt;
        if (there) {
            const What what = car->step(spine(), line.at[line.first].s, held.on);
            if (what != What::nothing) news.tell(what);
        }
        tables->use(kReadTable, route.n);
        tables->use(kListTable, route.turns);
        lengths(route.points, route.n, work->along);
        // (one that ends before its first sure sample is no read: a point there made no sense. No line begins on it, and none takes it over)
        const double least = route.whole || planted(kAnyRead) ? kRepeat : kFinal;
        const bool seen = route.ok && route.n >= 2 && work->along[route.n - 1].s >= least;
        if (seen) {
            read(route, kindOf(route.slot, slots[route.slot].kind));
        } else if (there) {
            bool some = false;
            for (int k = 0; k < kSlots; ++k) some = some || slots[k].count >= 2;
            unseen(!route.ok || some);
        }
        blank = !seen;
        Line& l = line;
        if (there && l.tail.on && (l.tail.seen >= kWait - 1e-9 || l.tail.total >= 2 * kWait - 1e-9 || noTime((*pool)[l.tail.whole].turns))) {
            l.shown = l.tail.whole;
            l.tail.whole = kNone;
            l.tail.on = false;
            news.add({What::newTail, true, l.tail.sx, false, 0, false});
        }
        slot = chooseSlot(slot, slots, wanted, now.at, notWaitedFor() || (there && !wanted[l.kind]));
        if (there) note();
    }

    // A new tail does not wait before a decision point that is near: the line has to be back on the route by then, and one body
    bool noTime(const Turns& turns) const {
        const double front = car->place.station + now.nose;
        double least = std::numeric_limits<double>::infinity();
        for (const Turn& t : turns)
            if (t.s >= front) least = std::min(least, t.s - front);
        return least < kTailAtOnceM + kTailAtOnceS * car->motion->speed;
    }

    // another slot's route may be taken
    bool notWaitedFor() const { return asleep || (gap.on && (gap.falls != 0 || (gap.atEnd && gap.ran >= kArriveWait))); }

    void note() {
        const Shown& s = (*pool)[line.shown];
        tables->use(kSamplesTable, s.n);
        tables->use(kStepsTable, s.steps.n);
        tables->use(kSeasTable, s.seas.n);
        tables->use(kTurnsTable, s.turns.n);
        tables->use(kWidesTable, line.wide.n);
        tables->use(kNewsTable, news.n);
    }

    // -- the line's own road is not seen, and seen again
    // aRoute: this tick is no sign that the way is over: the slot cannot be read, or some slot holds a route
    void unseen(bool aRoute) {
        const double toGo = line.lastStation() - car->place.station;
        if (!gap.on) {
            gap = {true, 0, 0, 0, 0, false};
            news.tell(What::empty);
        }
        gap.atEnd = line.whole && toGo <= kArrive;
        if (now.airborne && gap.air < kCoastAir && gap.falls == 0) gap.air += now.dt;
        else gap.ran += now.dt;
        if (asleep) {
            if (gap.ran >= gap.until + kSleep) {
                there = held.on = false;
                line.shown = line.tail.whole = held.spine = kNone;
                news.tell(What::forgotten);
            }
        } else if (gap.falls == 0) {
            const bool arrived = gap.atEnd && !aRoute && gap.ran >= kArriveWait - 1e-9;
            if (arrived || gap.ran > kCoast) {
                gap.falls = arrived ? kFallArrived : kFall;
                news.tell(What::falls);
            }
        } else {
            show = std::max(show - now.dt / gap.falls, 0.0);
            if (show < 1e-9) {
                asleep = true;
                gap.until = gap.ran;
                news.tell(What::asleep);
            }
        }
    }

    // The line's own road is seen: whatever waited is over, and a line that was falling rises from where it stands
    void own(const Route& route, int kind) {
        dropHeld();
        against = 0.0;
        gap.on = asleep = false;
        show = std::min(show + now.dt / kRise, 1.0);
        if (line.kind != kind) news.tell(What::kindChanged);
        of(route, kind);
    }
    void of(const Route& route, int kind) {
        line.slot = route.slot;
        line.kind = kind;
        line.ends = route.ends;
        line.end = route.end;
    }
    void dropHeld() {
        held.on = false;
        held.spine = kNone;
    }

    // -- a read with a route
    void read(const Route& route, int kind) {
        Line& l = line;
        const int m = route.n;
        if (!there) {
            newLine(route, kind, nullptr);
            news.tell(What::first);
            return;
        }
        bool loop = false;
        const Classed c = known(l.at, l.n, l.first, l.whole, route, loop);
        if (gap.on && blank) news.add({What::back, false, 0, false, 0, asleep});
        if (c.what == Class::changed) {
            contradicted(route, kind, loop);
            return;
        }
        if (l.tail.on) {
            l.tail.seen += now.dt;
            l.tail.total += now.dt;
        }
        own(route, kind);
        Stationed* const laid = work->laid;
        if (c.what == Class::same) {
            const Shown& all = (*pool)[l.tail.on ? l.tail.whole : l.shown];
            if (all.spine().hi() < std::min(std::floor(l.lastStation() - kRepeat), car->place.station + reach + kBeyond)) {
                std::copy_n(l.at, l.n, laid);  // the end of the stretch held of a long road is near
                rebuild(route, l.n, l.first, l.whole, nullptr, true);
            } else {
                turnsAlone(route);
            }
            return;
        }
        const Stationed* const along = work->along;
        const int before = std::max(-c.k, 0);                            // the points put before
        const int at = std::max(c.k, before ? int(l.first) : 0);        // which of the line's points the read's `before`-th is
        const int have = l.n - at;
        const int behind = before ? 0 : c.k;
        std::copy_n(l.at, behind, laid);
        for (int i = 0; i < m; ++i) {
            Stationed& to = laid[behind + i];
            to.p = along[i].p;
            if (i < before) to.s = l.at[at].s + along[i].s - along[before].s;
            else if (i - before < have) to.s = l.at[at + i - before].s;
            else to.s = laid[behind + i - 1].s + along[i].s - along[i - 1].s;
        }
        int n = behind + m;
        bool isWhole = route.whole;
        if (!isWhole && have > m - before) {  // a read that ends short of the road known: that road stays
            const int rest = at + m - before;
            std::copy_n(l.at + rest, l.n - rest, laid + n);
            n += l.n - rest;
            isWhole = l.whole;
        }
        rebuild(route, n, behind, isWhole, nullptr, true);
    }

    // classify(), and a loop put before the first point told from road put before it
    template <class A>
    Classed known(const A* points, int n, int first, bool ended, const Route& route, bool& loop) {
        const Classed c = classify(points, n, first, ended, route.points, route.n, route.whole);
        if (c.what != Class::putBefore) return c;
        const double here = onRead((*pool)[ownSamples(route, nullptr)].spine(), now.at).s;
        const double road = work->along[-c.k].s - here, straight = dist(now.at, route.points[-c.k]);
        loop = road > kLoop * straight + kAgree;
        return loop ? Classed{Class::changed, 0} : c;
    }

    // the samples of this tick's read on its own metres. Its road stays in work->road
    Ref ownSamples(const Route& route, const Pairs* wide) {
        work->road.lay(work->along, route.n, route.whole, wide);
        const Ref ref = pool->take();
        work->road.sample((*pool)[ref], nullptr, work->made);
        return ref;
    }

    // A read that is not the line as it was: the one already held out, or a new one to be judged
    void contradicted(const Route& route, int kind, bool loop) {
        if (held.on) {
            bool ofIts = false;
            const Classed c = known(held.points, held.n, 0, held.whole, route, ofIts);
            if (c.what != Class::changed) {
                hold(route, held.seen + now.dt, c.what == Class::same ? held.spine : kNone);
                against += now.dt;
                wait(route, kind);
                return;
            }
        }
        if (loop) news.tell(What::loop);
        judge(route, kind);
    }
    void hold(const Route& route, double seen, Ref samples) {
        held.on = true;
        held.whole = route.whole;
        held.seen = seen;
        held.spine = samples;
        held.n = route.n;
        std::copy_n(route.points, route.n, held.points);
    }

    void judge(const Route& route, int kind) {
        Line& l = line;
        const int m = route.n;
        const double cs = car->place.station;
        Ref samples = ownSamples(route, nullptr);
        const Spine::Found f = onRead((*pool)[samples].spine(), now.at);
        const double ss = f.s;
        const Spine old = spine().clip(cs - kBehind, cs + reach + kBeyond);  // (what the engine holds)
        Pairs& wide = work->wide;
        work->other.lay(work->along, m, route.whole, nullptr, true);
        wideSteps(old, work->other, cs, ss, l.mids, wide);
        tables->use(kWidesTable, wide.n);
        if (wide.n) samples = ownSamples(route, &wide);
        const Spine fresh = (*pool)[samples].spine();
        walk(old, work->road, fresh.clip(fresh.lo, ss + reach + kBeyond), cs, ss, work->looks);
        tables->use(kLooksTable, work->looks.n);
        const bool nearer = std::fabs(f.side) < std::fabs(car->place.side) && (onThisLevel(now.at.z, now.at.z - f.over) || now.airborne);
        const Judged j = verdict(work->looks, nearer, car->wasTracked, car->place.side);
        if (j.what == Verdict::other) {
            against += held.on ? now.dt : 0.0;
            hold(route, 0.0, samples);
            news.tell(What::anotherRoad);
            wait(route, kind);
            return;
        }
        if (l.tail.on) l.tail.total += now.dt;  // another tail while one waits: the old one is contradicted all along
        own(route, kind);
        const bool parts = j.what == Verdict::part;
        const double sx = parts ? work->looks[j.k].foot : 0.0;
        const Stationed* const was = l.tail.on ? l.tail.at : l.at;
        Stationed* const carried = work->carried;
        carry(was, l.tail.on ? l.tail.n : l.n, old, work->along, m, cs, ss, parts ? &sx : nullptr, carried);
        // the old points behind the new first one stay, moved over as the line is at the nearest station that has both
        Stationed* const laid = work->laid;
        int behind = 0;
        for (int i = 0; i < l.n; ++i)
            if (l.at[i].s < carried[0].s - 1.0) laid[behind++] = l.at[i];
        work->road.lay(carried, m, route.whole, nullptr);
        if (behind && work->road.n > 1) {
            const Ref ahead = pool->take();
            work->road.sample((*pool)[ahead], nullptr, work->made);
            const double t = std::min(carried[0].s + kSmooth + 1, carried[m - 1].s);
            const P3 a = spine().at(t), b = (*pool)[ahead].spine().at(t);
            for (int i = 0; i < behind; ++i) {
                laid[i].p.x = laid[i].p.x + b.x - a.x;
                laid[i].p.y = laid[i].p.y + b.y - a.y;
            }
        }
        for (const Pair& w : wide) l.wide.add(w);  // (the farthest that find no place are judged anew)
        if (!parts) {                              // one that waited: this read is the same road to its end
            l.tail.on = false;
            l.tail.whole = kNone;
        }
        std::copy_n(carried, m, laid + behind);
        rebuild(route, behind + m, behind, route.whole, parts ? &sx : nullptr, false);
    }

    // How long another road's read, this tick's, is held out: `seen`, how long this read was seen, and `against`. Both stand still
    // while no route is seen.
    void wait(const Route& route, int kind) {
        const double station = car->place.station, first = line.at[0].s, last = line.lastStation();
        const bool isWhole = line.whole;
        if (gap.on) unseen(true);  // the line's own road is still not seen: what began goes on
        const Ref samples = held.spine != kNone ? held.spine : ownSamples(route, nullptr);
        if (held.on) held.spine = samples;
        const Spine own = (*pool)[samples].spine();
        const Spine::Found f = onRead(own, now.at);
        const auto explains = [&](double side, bool level, double before) {
            return std::fabs(side) <= kCarOff && (level || now.airborne) && before <= kCarBefore;
        };
        const bool byNew = explains(f.side, onThisLevel(now.at.z, now.at.z - f.over), own.lo - f.s);
        const bool byOld = explains(car->place.side, car->place.level, first - station);
        double need = kHold;
        if (asleep || (isWhole && station >= last)) need = 0.0;  // no arrow of the old line lies ahead
        else if (byNew || !byOld) need = kWait;
        else if (now.airborne || landed < kWait) need = kHoldAir;
        if (held.seen >= need - 1e-9 || against >= need + kWait - 1e-9) {
            newLine(route, kind, &station);
            news.tell(What::replaced);
        }
    }

    // -- the line made and made anew
    // station: the car's on the line before, whose ruler goes on; null: there was none
    void newLine(const Route& route, int kind, const double* station) {
        Line& l = line;
        l.id = ++lines;
        l.tail.on = l.listed = false;
        l.tail.whole = kNone;
        l.wide.n = 0;
        const double from = station ? *station - onRead((*pool)[ownSamples(route, nullptr)].spine(), now.at).s : 0.0;
        for (int i = 0; i < route.n; ++i) work->laid[i] = {route.points[i], work->along[i].s + from};
        l.shown = lay(work->laid, route.n, 0, route.whole, station);
        there = true;
        dropHeld();
        against = 0.0;
        gap.on = asleep = false;
        show = 1.0;
        of(route, kind);
        car->begin(spine(), now.at, station);
        Turns none;
        none.n = 0;
        decide((*pool)[l.shown], none, route, false);
    }

    // New points on the ruler -> the line they make, not yet shown, without its decision points. station: the car's, null on a first line
    Ref lay(const Stationed* points, int n, int first, bool isWhole, const double* station) {
        Line& l = line;
        std::copy_n(points, n, l.at);
        l.n = n;
        l.first = first;
        l.whole = isWhole;
        Road& road = work->road;
        road.lay(l.at, n, isWhole, &l.wide);
        const Ref ref = pool->take();
        Shown& out = (*pool)[ref];
        const double abeam = station ? *station : road.abeam(now.at);
        road.sample(out, &abeam, work->made);
        out.steps.n = out.turns.n = l.mids.n = 0;
        for (const Road::Step& t : road.steps) {
            out.steps.add({t.mid - t.h, t.mid + t.h, t.side});
            l.mids.add(t.mid);
        }
        road.seas(out.seas);
        return ref;
    }

    // The first n of work->laid on the old ruler: the line made anew, the car on it, and what moved. first: which of them the read began with.
    // sx: from there on it is a new tail; null: no. unchanged: the road itself is the one it was. When a line has more points than its
    // table holds those behind the car go first, then the far end is cut.
    void rebuild(const Route& route, int n, int first, bool isWhole, const double* sx, bool unchanged) {
        Line& l = line;
        const Stationed* laid = work->laid;
        const double station = car->place.station;
        const Ref old = l.shown;
        int beyond = 0;
        if (sx) {
            const Stationed* const was = l.tail.on ? l.tail.at : l.at;
            for (int i = 0, m = l.tail.on ? l.tail.n : l.n; i < m; ++i)
                if (was[i].s > *sx) work->beyond[beyond++] = was[i];
        }
        int drop = 0;
        while (drop < first && (laid[drop + 1].s < station - kBehind || n - drop > kPointsMost)) ++drop;
        if (n - drop > kPointsMost) {
            n = drop + kPointsMost;
            isWhole = false;
        }
        tables->use(kPointsTable, n - drop);
        int kept = 0;
        for (int i = 0; i < l.wide.n; ++i)
            if (std::any_of(laid + drop, laid + n, [&](const Stationed& p) { return p.p == l.wide[i].a; })) l.wide[kept++] = l.wide[i];
        l.wide.n = kept;
        Ref fresh = lay(laid + drop, n - drop, first - drop, isWhole, &station);
        decide((*pool)[fresh], (*pool)[old].turns, route, unchanged);
        if (sx) {  // (vectors one after the other for 2 x kWait count as one tail)
            if (!l.tail.on) l.tail.total = 0.0;
            l.tail.on = true;
            l.tail.seen = 0.0;
            l.tail.sx = *sx;
            layTail(beyond);
        }
        if (l.tail.on) {
            l.tail.whole = fresh;
            fresh = joined(*pool, fresh, old, l.tail.sx, station);
        }
        l.shown = fresh;
        const Spine a = (*pool)[old].spine(), b = spine();
        const int lo = std::max({int(a.lo), int(b.lo), floored(station) - kAstern}), hi = std::min(int(a.final), b.hi());
        car->moved(b, now.at);  // (road put before the first point is new under a car that drives the wrong way, too)
        double most = 0.0;
        for (int s = lo; s <= hi; ++s) most = std::max(most, dist(a.q[s - a.lo], b.q[s - b.lo]));
        news.add({What::sameRoad, sx != nullptr, sx ? *sx : 0.0, most >= kFelt, most, false});
    }

    // the points of the line as it is shown while the tail waits: its own up to sx, then the first `beyond` of work->beyond
    void layTail(int beyond) {
        Line::Tail& t = line.tail;
        t.n = 0;
        int from = 0, own = 0;
        while (own < line.n && line.at[own].s <= t.sx) ++own;
        while (from < line.first && own - from + beyond > kPointsMost) ++from;
        for (int i = from; i < line.n && t.n < kPointsMost; ++i)
            if (line.at[i].s <= t.sx) t.at[t.n++] = line.at[i];
        for (int i = 0; i < beyond && t.n < kPointsMost; ++i) t.at[t.n++] = work->beyond[i];
        tables->use(kPointsTable, t.n);
    }

    // -- the decision points
    // Those of the line `fresh` after a read that is taken as its own. old: those it had. unchanged: the road itself is the one it was
    void decide(Shown& fresh, const Turns& old, const Route& route, bool unchanged) {
        Line& l = line;
        const double front = car->place.station + now.nose;
        FoundTurns& found = work->found;
        const bool listed = listedTurns(route);
        if (!listed && l.listed && unchanged) {  // the game empties the list up to 1.2 s before the slot at an arrival
            found.n = 0;
            for (const Turn& t : old)
                if (t.s >= front) found.add(t);
        } else if (!listed) {
            turnsByShape(fresh.spine(), work->yaw, found);
            if (l.whole) found.add({l.lastStation(), kRouteEnd, true});
            l.listed = false;
        } else {
            found.n = 0;
            for (int i = 0; i < route.turns; ++i) {
                const Entry& t = route.list[i];
                if (t.code != kStraightOn && l.first + t.point < l.n) found.add({l.at[l.first + t.point].s, t.code, true});
            }
            l.listed = true;
        }
        l.count = route.count;
        l.turns = route.turns;
        std::copy_n(route.list, route.turns, l.list);
        turnsKept(old, found, front, unchanged ? kNearTurn : 0.0, fresh.lo, fresh.turns);
    }

    // the read is the same list of points: has the turn list changed?
    void turnsAlone(const Route& route) {
        Line& l = line;
        if (route.count == l.count && route.turns == l.turns && std::equal(route.list, route.list + route.turns, l.list, sameEntry)) return;
        const Ref all = l.tail.on ? l.tail.whole : l.shown;
        Ref fresh = pool->take();
        const uint32_t serial = fresh.serial;
        (*pool)[fresh] = (*pool)[all];
        (*pool)[fresh].serial = serial;
        decide((*pool)[fresh], (*pool)[all].turns, route, true);
        if (l.tail.on) {
            l.tail.whole = fresh;
            fresh = joined(*pool, fresh, l.shown, l.tail.sx, car->place.station);
        }
        const Turns &a = (*pool)[fresh].turns, &b = (*pool)[l.shown].turns;
        if (a.n == b.n && std::equal(a.begin(), a.end(), b.begin(), sameTurn)) return;
        l.shown = fresh;
        news.tell(What::turns);
    }
    static bool sameEntry(const Entry& a, const Entry& b) { return a.point == b.point && a.type == b.type && a.code == b.code && a.side == b.side; }
    static bool sameTurn(const Turn& a, const Turn& b) { return a.s == b.s && a.coded == b.coded && a.code == b.code; }
};

}  // namespace line
