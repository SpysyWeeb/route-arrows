// Host tests of single pieces of the arrow engine (line_*.h): Wanted, the Drawer and the model of the game's icons, the row of arrows when an
// icon is refused and when the road gets longer, the wave, and tables that fill.
//
//     test_line            runs all
//     test_line W7 D12     runs those
//
// W: Wanted, D: the Drawer and the icons, B: the bends and the rows Wider On Straights and Only At Turns, R: the row, V: the wave,
// L: how the line moves over, T: the tables, H: the hints, P: the tripwire (LINE_TRIP=1).
#include <cstdio>
#include <cstdlib>
#include <map>
#include <string>
#include <vector>

#include "line_hints.h"

using namespace line;

namespace {

int g_checks, g_failed;
const char* g_test = "";

void check(bool ok, const char* what, double is) {
    ++g_checks;
    if (ok) return;
    ++g_failed;
    std::printf("%s: %s: it is %g\n", g_test, what, is);
}
void near(double is, double want, const char* what, double by = 1e-6) { check(std::fabs(is - want) <= by, what, is); }

State g_state;

// ---- Wanted ---------------------------------------------------------------------------------------------------------------------
constexpr int kRate = 60;  // ticks a second

// A drive with Wanted behind the Intake, which says what a held tick is and has the clock. A shown line, in a car that drives, all rows on
struct Tick {
    bool runs = true, resumed = false, onFoot = false, fresh = false, touched = false;
    double x = 0;
    Why line = Why::shown;
    Rows rows = {true, true, 0, 0, true, 0, 2, 200, 0, 5, 0, 10, 0, 1, 0, false};
};
struct Watch {
    int rate;
    std::vector<double> presence;

    // say(t, i, tick) changes what is otherwise in the i-th tick
    template <class Say>
    Watch(double seconds, Say&& say, int itsRate = kRate) : rate(itsRate) {
        Intake intake = {};
        Wanted wanted;
        wanted.start();
        Moment now = {};
        for (int i = 0; i <= std::lround(seconds * rate); ++i) {
            const double t = double(i) / rate;
            Tick d;
            d.x = 10 * t;
            d.fresh = i == 0;
            say(t, i, d);
            Car car = {};
            car.at = {d.x, 0, 0};
            car.onFoot = d.onFoot;
            if (intake.tick(t, d.runs, &car, now)) wanted.tick(now, d.line, d.rows, d.resumed, d.fresh, d.touched);
            presence.push_back(wanted.presence(now.t));
        }
    }
    double at(double t) const { return presence[size_t(std::lround(t * rate))]; }
    double leastFrom(double t) const { return *std::min_element(presence.begin() + std::lround(t * rate), presence.end()); }
};
constexpr double kNan = std::numeric_limits<double>::quiet_NaN(), kTick = 1.0 / kRate;

void w1() {
    const Watch w(5, [](double t, int i, Tick& d) {
        d.fresh = i == kRate;
        if (t < 1) d.line = Why::noLine;
    });
    near(w.at(0.5), 0, "no line");
    near(w.at(1), 0, "the line comes");
    near(w.at(1.15), 0.5, "half way up");
    near(w.at(1.3), 1, "up in 0.3 s");
    near(w.at(5), 1, "it stays");
}
void w2() {
    const Watch w(5, [](double t, int, Tick& d) { d.onFoot = 2 <= t && t < 2.5; });
    near(w.at(2.25), 0.75, "a quarter of the way down");
    near(w.at(2.5), 0.5, "back in the car");
    near(w.at(2.6), 5.0 / 6, "it turned round there");
    near(w.at(2.65), 1, "up again");
}
void w3() {
    const Watch w(6, [](double t, int, Tick& d) {
        d.onFoot = t >= 2;
        d.rows.vehicleOnly = false;
    });
    near(w.leastFrom(1), 1, "on foot without Only In A Vehicle");
}
void w4() {
    const Watch w(5, [](double t, int, Tick& d) {
        d.onFoot = t >= 2;
        d.rows.arrows = t < 2.4;
    });
    near(w.at(2.4), 0.6, "on foot for 0.4 s");
    near(w.at(2.5), 0.6 - 1.0 / 3, "switched off: quicker from there");
    near(w.at(2.6), 0, "gone 0.18 s later");
}
void w5() {
    const Watch w(5, [](double t, int, Tick& d) { d.rows.arrows = !(2 <= t && t < 2.1); });
    near(w.leastFrom(1), 2.0 / 3, "off for 0.1 s");
    near(w.at(2.2), 1, "on again");
}
void w6() {
    const Watch w(20, [](double t, int, Tick& d) { d.x = t < 15 ? 0.5 * std::sin(6 * t) : 0.5 * std::sin(90.0) + 1.6; });  // (it rocks by 1 m)
    near(w.at(9.9), 1, "it stands");
    near(w.at(10.5), 0.5, "10 s are over", 0.02);
    near(w.at(11.1), 0, "hidden");
    near(w.at(14.9), 0, "still hidden");
    near(w.at(15.15), 0.5, "it moved off");
    near(w.at(20), 1, "shown");
}
void standing(bool touched) {
    const Watch w(25, [=](double, int i, Tick& d) {
        d.x = 0;
        (touched ? d.touched : d.fresh) = i == 12 * kRate;
    });
    near(w.at(11.9), 0, "stood too long");
    near(w.at(12.3), 1, "shown at once");
    near(w.at(21.9), 1, "for another 10 s");
    near(w.at(23.1), 0, "hidden again");
}
void w7() { standing(false); }
void w8() { standing(true); }
void w9() {
    const Watch w(19, [](double, int i, Tick& d) {
        d.x = 0;
        d.fresh = i == 0 || i == 10 * kRate;
    });
    near(w.leastFrom(1), 1, "the 10 s end as a new route comes");
}
void w10() {
    const Watch w(4, [](double t, int i, Tick& d) {
        d.onFoot = t >= 2;
        d.fresh = i == 0 || i == 2 * kRate;
    });
    near(w.at(2 + kTick), 1 - kTick, "out of the car as a new route comes");
    near(w.at(3), 0, "hidden");
}
void w11() {
    const Watch w(5, [](double t, int, Tick& d) {
        if (2 <= t && t < 2.5) d.line = Why::coastOver;
    });
    near(w.at(2.25), 0.75, "the coast is over: 1.0 s down");
    near(w.at(2.5), 0.5, "the road is back");
    near(w.at(2.65), 1, "it turned round there");
}
void w12() {
    const Watch w(5, [](double t, int, Tick& d) {
        d.onFoot = t >= 2;
        if (t >= 2.5) d.line = Why::arrived;
    });
    near(w.at(2.5), 0.5, "on foot");
    near(w.at(2.65), 0, "the arrival is quicker");
}
void w13() {
    const Watch a(7, [](double t, int i, Tick& d) {
        d.onFoot = t >= 2;
        d.runs = !(150 <= i && i < 270);
        d.resumed = i == 270;
    });
    near(a.at(2.5 - kTick), 0.5 + kTick, "half way down");
    near(a.at(4), 0.5 + kTick, "a pause holds it");
    near(a.at(4.75), 0.25, "it goes on");
    near(a.at(5.05), 0, "hidden");
    const Watch b(21, [](double, int i, Tick& d) {
        d.x = 0;
        d.runs = !(480 <= i && i < 540);
        d.resumed = i == 540;
    });
    near(b.at(18.9), 1, "the standing starts anew after a pause");
    near(b.at(20.1), 0, "and ends 10 s later");
}
void w14() {
    for (const bool kept : {true, false}) {  // the Intake of the plugin keeps "touched" until a tick that is not held
        const Watch w(14, [=](double, int i, Tick& d) {
            d.touched = i == 120 || (kept && i == 121);
            if (i == 120) d.x = kNan;
        });
        near(w.leastFrom(1), 1, "a row is set in a tick whose car has no place");
    }
}
void w15() {
    for (const int rate : {30, 60, 144}) {
        const Watch w(5, [](double t, int, Tick& d) { d.onFoot = 2 <= t && t < 2.5; }, rate);
        near(w.at(rate == 30 ? 2.2 : 2.25), rate == 30 ? 0.8 : 0.75, "by the clock, not by the ticks");
    }
}
void w16() {
    const Watch w(8, [](double t, int i, Tick& d) {
        d.line = t < 2 || t >= 6 ? Why::shown : t < 3 ? Why::coastOver : Why::asleep;
        d.fresh = i == 0 || i == 6 * kRate;
    });
    near(w.at(3), 0, "it fell");
    near(w.at(5.9), 0, "it sleeps");
    near(w.at(6.15), 0.5, "woken");
    near(w.at(6.3), 1, "shown");
}

// ---- roads, a sample a metre --------------------------------------------------------------------------------------------------------------
struct Piece { double metres, degrees; };  // so many metres straight on; or a bend: its radius, and what it turns, to the left positive
Shown g_roads[2];

// The road along the pieces from station lo on. known: of it so many metres are known, 0: all, to the route's end
const Shown& laid(int which, int lo, const std::vector<Piece>& pieces, int known = 0) {
    Shown& s = g_roads[which];
    s.steps.n = s.seas.n = s.turns.n = 0;
    s.lo = lo;
    s.n = 1;
    P3 p = s.q[0] = {double(lo), 0, 5};
    double way = 0.0;
    for (const Piece& piece : pieces) {
        const double metres = piece.degrees ? std::fabs(piece.degrees) * kPi / 180 * piece.metres : piece.metres;
        const int n = int(std::lround(metres));
        for (int i = 0; i < n && s.n < (known ? known + 1 : kMost); ++i) {
            const double by = piece.degrees * kPi / 180 / n;
            way += by / 2;
            p = {p.x + std::cos(way) * metres / n, p.y + std::sin(way) * metres / n, 5};
            way += by / 2;
            s.q[s.n++] = p;
        }
    }
    s.final = s.lo + s.n - 1 - (known ? kFinal : 0);
    return s;
}

// ---- the Drawer -------------------------------------------------------------------------------------------------------------------
// The bends, the row of arrows, Wanted and the Drawer on a road, a straight one unless it is given another, and a model of the game's icons
struct World {
    State& s = g_state;
    ModelIcons& icons;
    bool runs;
    Rows rows = {true, true, 0, 0, true, 0, 2, 200, 0, 5, 0, 0, 0, 1, 0, false};
    const Shown* road = &laid(0, 900, {{kMost, 0}}, kMost - 1);
    double v;             // m/s
    Moment now = {};
    Outputs out;
    Beat beat = {};
    int calls[ModelIcons::kCalls] = {};  // of the last tick

    explicit World(ModelIcons& game, double reach = 200, double speed = 0) : icons(game), v(speed) {
        rows.reach = reach;
        now.at = {1000, 0, 0};
        now.goneAt = 2;
        runs = start(s, out, icons);
        replace();
        s.wanted.go(1, kShowOver, -1);  // (shown from the first tick on)
    }
    void replace() {
        s.roster.anew(s.roster.line + 1);
        s.bends.anew(now.at.x + kBendStart);
    }
    // the road goes another way beyond sx
    void part(const Shown& other, double sx) {
        road = &other;
        s.roster.tail(sx);
        s.bends.tail(sx);
    }
    void tick(double dt = kTick) {
        int32_t before[ModelIcons::kCalls];
        std::copy(icons.calls, icons.calls + ModelIcons::kCalls, before);
        if (runs) {
            now.t += dt;
            now.at.x += v * dt;
            s.wanted.tick(now, Why::shown, rows, false, false, false);
            s.bends.tick(now.t, rows, *road, now.at.x, rows.reach + farther(rows));
            s.roster.tick(now, s.bends, now.at.x, 0, road->lo, std::min(now.at.x + rows.reach, double(road->final)), road->final, icons.game, s.drawer.refused);
            for (const int i : s.roster.order)
                if (Arrow& a = s.roster.arrows[i]; !a.leaves) {
                    a.point = a.laid = {a.station, 0, 0};
                    a.way = a.aims = {1, 0};
                }
            s.wave.tick(now, now.at.x, rows, s.bends, beat);
            draw(s, now, rows, icons);
        }
        for (int k = 0; k < ModelIcons::kCalls; ++k) calls[k] = icons.calls[k] - before[k];
    }
    void run(double seconds) {
        for (int i = 0; i < std::lround(seconds * kRate); ++i) tick();
    }
    int seen() const {
        int n = 0;
        for (const ModelIcons::Slot& c : icons.slots) n += c.ours && c.strength > 0;
        return n;
    }
    // how much light the first 50 m have, of what they can have
    double near50() const {
        double out = 0;
        for (const ModelIcons::Slot& c : icons.slots)
            if (const double x = c.at.x - now.at.x - now.goneAt; c.ours && 0 < x && x < 50) out += c.strength;
        return out / (50 / rows.spacing);
    }
    int row() const { return s.roster.row.hi - s.roster.row.lo + 1; }
    // the stations of the arrows on the line, the nearest first
    std::vector<int> stations() const {
        std::vector<int> out;
        for (const int i : s.roster.order)
            if (const Arrow& a = s.roster.arrows[i]; !a.leaves) out.push_back(int(a.station));
        std::sort(out.begin(), out.end());
        return out;
    }
};
ModelIcons g_icons;
ModelIcons& freshGame() {
    g_icons.fresh();
    return g_icons;
}

void d1() {
    near(steps(0), 0, "none");
    near(steps(0.001), 1, "a little");
    near(steps(0.5), 8, "half");
    near(steps(1), 15, "all");
}
void d2() {
    const double ahead[] = {0, 0.1, 1, 4, 8};
    const int want[] = {0, 1, 2, 8, 15};
    for (int n = 0; n < 5; ++n) {
        World w(freshGame());
        w.now.at.x = 1100 - w.now.goneAt - 9;  // the first arrow at station 1,105, one at 1,100
        w.run(1);
        w.now.at.x = 1100 - w.now.goneAt - ahead[n];
        w.tick();
        int step = 0;
        for (const int i : w.s.roster.order)
            if (w.s.roster.arrows[i].station == 1100) step = w.s.drawer.drawn[i].step;
        near(step, want[n], "the strength before the passing point");
    }
}
void d4() {
    Wanted w;
    w.start();
    w.go(1, 0.3, 0);
    w.go(0, 1.0, 10);
    near(w.presence(10.25), 0.75, "on its way down");
    w.go(1, 0.3, 10.5);
    near(w.presence(10.5), 0.5, "it turns round");
    near(w.presence(10.575), 0.75, "on its way up");
    near(w.presence(10.65), 1, "up");
}
void d5() {
    World w(freshGame(), 335);
    w.run(1);
    w.replace();
    uint32_t was[kRecordsMost];
    int taken = 0;
    for (int n = 0; n < kRate; ++n) {
        for (int i = 0; i < kRecordsMost; ++i) was[i] = w.s.drawer.drawn[i].id;
        w.tick();
        for (int i = 0; i < kRecordsMost; ++i) {
            const Arrow& a = w.s.roster.arrows[i];
            const Drawer::Drawn& d = w.s.drawer.drawn[i];
            if (!a.id || a.leaves || a.born != w.now.t) continue;
            taken += was[i] != 0;
            check(d.id == a.id && d.step == 1, "a new arrow begins at 1 of 15", d.step);
            near(w.icons.slots[w.icons.icon[i].slot].at.x, a.station, "its icon lies at its own place");
        }
    }
    check(taken > 10, "records are taken over", taken);
    near(w.s.tables.most[kRecordsTable], kRecordsMost, "all records were in use");
}
void d6() {
    Drawer d;
    d.start();
    ModelIcons& game = freshGame();
    game.start();
    d.arrows.n = 0;
    d.arrows.add({0, 1, 10, false, false, kSteps, {{10, 0, 0}, {1, 0}, 0, 0, 2, 0, 1}});
    d.tick(0, 1, 1, game);
    double off = 0;
    for (int n = 1; n <= 100; ++n) {
        d.arrows[0].pose.at.y = 0.0005 * n;
        d.tick(n * kTick, 1, 1, game);
        off = std::max(off, std::fabs(game.slots[0].at.y - 0.0005 * n));
    }
    check(20 <= game.calls[ModelIcons::kWrite] && game.calls[ModelIcons::kWrite] <= 25, "poses sent of an arrow that creeps", game.calls[ModelIcons::kWrite]);
    check(off <= 0.002, "how far off it was", off);
}
void d7() {
    World w(freshGame(), 335);
    w.run(1.5);
    near(w.seen(), 67, "arrows out");
    w.rows.size = 3;
    w.tick();
    near(w.calls[ModelIcons::kWrite], 67, "poses");
    near(w.calls[ModelIcons::kSize], 67, "sizes");
    near(w.calls[ModelIcons::kCreate] + w.calls[ModelIcons::kRemove], 0, "none laid again");
    w.rows.tilt = 10;
    w.tick();
    near(w.calls[ModelIcons::kWrite], 67, "poses, for the tilt");
    near(w.calls[ModelIcons::kSize], 0, "no size, for the tilt");
    for (const ModelIcons::Slot& c : w.icons.slots) check(!c.ours || c.size == 3, "the size that is seen", c.size);
}
void d8() {
    Drawer d;
    d.start();
    ModelIcons& game = freshGame();
    game.start();
    d.arrows.n = 0;
    d.arrows.add({0, 1, 10, false, false, kSteps, {{10, 0, 0}, {1, 0}, 0, 0, 2, 0, 1}});
    d.tick(0, 1, 1, game);
    d.arrows[0].pulse = true;
    d.tick(kTick, 1, 1, game);
    near(game.calls[ModelIcons::kPulse], 1, "a pulse");
    near(game.slots[0].size, 2, "the size behind it");
    d.arrows[0].leaves = true;
    d.tick(2 * kTick, 1, 1, game);
    near(game.calls[ModelIcons::kPulse], 1, "none for an arrow that leaves");
}
void clearGame(ModelIcons& game) {
    for (ModelIcons::Slot& c : game.slots) c.ours = false;
}
void d9() {
    World w(freshGame());
    w.run(2);
    near(w.seen(), 40, "arrows out");
    clearGame(w.icons);
    int ticks = 0;
    for (; !w.calls[ModelIcons::kCreate] && ticks < 2 * kRate; ++ticks) w.tick();
    check(ticks <= kRate + 1, "ticks until it is noticed", ticks);
    near(w.s.drawer.icons, 4, "all others were asked in that tick");
    double last = 0;
    for (int n = 1; n < 10; ++n) {
        double least = 1e9, most = 0;
        for (int i = 0; i < kRecordsMost; ++i)
            if (w.s.drawer.drawn[i].since == w.now.t && w.s.drawer.drawn[i].id) {
                least = std::min(least, w.s.roster.arrows[i].station);
                most = std::max(most, w.s.roster.arrows[i].station);
            }
        check(least > last, "the nearest first", least);
        last = most;
        w.tick();
    }
    near(w.s.drawer.icons, 40, "all made again after 10 ticks");
}
void d10() {
    World w(freshGame());
    w.run(2);
    clearGame(w.icons);
    int most = 0;
    for (int n = 0; n < 2 * kRate; ++n) {
        w.tick();
        most = std::max(most, w.calls[ModelIcons::kCreate]);
    }
    near(most, 4, "creates in a tick");
}
void d11() {
    World w(freshGame());
    w.icons.refuses = 7;
    for (int n = 0; n < 7; ++n) {
        w.tick();
        near(w.calls[ModelIcons::kCreate], 1, "one try in a tick");
        check(w.s.drawer.refused, "it is said", 0);
        near(w.s.roster.order.n, 4, "and no new arrow is laid");
    }
    w.tick();
    near(w.calls[ModelIcons::kCreate], 4, "then four");
    w.run(1);
    near(w.seen(), 40, "all are out");
}
void d12() {
    World w(freshGame(), 335, 20);
    w.icons.game = 64;
    w.run(2);
    near(w.row(), 32, "arrows on the line");
    w.replace();
    double least = 1;
    for (int n = 0; n < 1.5 * kRate; ++n) {
        w.tick();
        least = std::min(least, w.near50());
    }
    check(least >= 0.8, "the light of the first 50 m", least);
}
void d13() {
    World w(freshGame());
    w.run(1);
    w.replace();
    w.run(0.1);
    check(w.seen() > 40, "old and new arrows are lit", w.seen());
    w.icons.unloaded();
    near(w.seen(), 0, "lit after the unload");
    World again(freshGame());  // a stop, from inside the tick
    again.run(1);
    again.replace();
    again.run(0.1);
    stop(again.s, again.icons);
    near(again.icons.used(), 0, "icons after a stop");
}
void d14() {
    World w(freshGame());
    w.run(1);
    w.icons.unloaded();
    near(w.icons.used(), 40, "hidden ones are left");
    World next(w.icons);
    near(next.icons.used(), 0, "the next run takes them away");
}
void d15() {
    freshGame().writable = false;
    World w(g_icons);
    check(!w.runs, "it does not start", w.runs);
    w.run(1);
    near(w.icons.calls[ModelIcons::kCreate], 0, "creates");
}
void d16() {
    World w(freshGame());
    w.run(1);
    const int before = w.icons.calls[ModelIcons::kCreate];
    w.now.onFoot = true;
    w.run(0.5);
    near(w.near50(), 0.5, "half way down", 0.07);
    w.now.onFoot = false;
    w.run(0.5);
    near(w.near50(), 1, "up again", 0.07);
    near(w.icons.calls[ModelIcons::kCreate] - before, 0, "creates");
    w.now.onFoot = true;
    w.run(1.1);
    near(w.icons.used(), 0, "none is out when it is hidden");
}
void d21() {
    const int game[] = {0, 34, 64}, line[] = {67, 62, 32};
    for (int n = 0; n < 3; ++n) {
        World w(freshGame(), 335, 20);
        w.icons.game = game[n];
        w.run(1.5);
        near(w.row(), line[n], "places of the row");
        near(w.seen(), line[n], "arrows out");
        int most = 0;
        for (int r = 0; r < 3; ++r) {
            w.replace();
            for (int k = 0; k < 20; ++k) {
                w.tick();
                most = std::max(most, w.s.roster.order.n);
            }
        }
        check(most <= 96 - game[n], "records in use", most);
    }
}

void d22() {  // Transparency
    World full(freshGame());
    std::vector<double> whole;
    const auto light = [](World& w) {  // up, presence down, up, and at the car
        std::vector<double> out;
        w.v = 10;
        for (int n = 0; n < 2 * kRate; ++n) {
            w.now.onFoot = kRate / 2 < n && n < kRate;
            w.tick();
            for (const ModelIcons::Slot& c : w.icons.slots) out.push_back(c.ours ? c.strength : 0);
        }
        return out;
    };
    whole = light(full);
    World half(freshGame());
    half.rows.transparency = 50;
    const std::vector<double> dim = light(half);
    double off = 0;
    for (size_t i = 0; i < whole.size(); ++i) off = std::max(off, std::fabs(dim[i] - whole[i] / 2));
    near(off, 0, "half as strong at every moment");
    check(*std::max_element(dim.begin(), dim.end()) == 0.5, "never over a half", 0);
    World w(freshGame());
    w.run(1);
    w.rows.transparency = 80;
    w.tick();
    near(w.calls[ModelIcons::kStrength], 40, "one strength an icon");
    near(w.calls[ModelIcons::kWrite] + w.calls[ModelIcons::kSize] + w.calls[ModelIcons::kCreate] + w.calls[ModelIcons::kRemove], 0, "and nothing else");
    w.tick();
    near(w.calls[ModelIcons::kStrength], 0, "once");
    w.rows.transparency = 0;  // a route of another kind takes over
    w.replace();
    double most = 0;
    int leave = 0;
    for (int n = 0; n < kRate / 10; ++n) {
        w.tick();
        for (const int i : w.s.roster.order)
            if (w.s.roster.arrows[i].leaves && w.s.drawer.drawn[i].id) {
                ++leave;
                most = std::max(most, w.icons.slots[w.icons.icon[i].slot].strength);
            }
    }
    check(leave > 0 && most <= 0.2, "an arrow that leaves is no stronger than it was", most);
}
void d23() {  // Thickness
    World w(freshGame());
    w.run(1);
    w.rows.thickness = 2.5;
    w.tick();
    near(w.calls[ModelIcons::kWrite], 40, "one pose an icon");
    near(w.calls[ModelIcons::kSize] + w.calls[ModelIcons::kStrength] + w.calls[ModelIcons::kCreate] + w.calls[ModelIcons::kRemove], 0, "and nothing else");
    w.tick();
    near(w.calls[ModelIcons::kWrite], 0, "once");
}

// ---- the row of arrows, when the game had no icon to spare -----------------------------------------------------------------------
void r1() {
    World w(freshGame());
    Roster& r = w.s.roster;
    const auto tick = [&](bool refused) {
        w.now.t += kTick;
        w.s.bends.tick(w.now.t, w.rows, *w.road, 1000, 200);
        r.tick(w.now, w.s.bends, 1000, 0, 0, 1200, 1e6, 0, refused);
    };
    for (int n = 0; n < 10; ++n) {
        tick(true);
        near(r.made, 0, "nothing is made");
        near(r.waiting, 40, "the places wait");
    }
    for (int n = 0; n < 10; ++n) {
        tick(false);
        near(r.made, 4, "four in a tick");
        double most = 0;
        for (const int i : r.order) most = std::max(most, r.arrows[i].station);
        near(most, 1005 + 5 * (4 * n + 3), "the nearest first");
    }
    near(r.waiting, 0, "none waits");
}

// ---- the row of arrows, when the end of the road comes nearer and goes away again ------------------------------------------------------
void r2() {
    World w(freshGame());
    Roster& r = w.s.roster;
    const auto tick = [&](double end) {
        for (int n = 0; n < kRate; ++n) {
            w.now.t += kTick;
            w.s.bends.tick(w.now.t, w.rows, *w.road, 1000, 200);
            r.tick(w.now, w.s.bends, 1000, 0, 0, std::min(1200.0, end), end, 0, false);
            for (const int i : r.order) r.arrows[i].way = {1, 0};
            if (!n && end > 1100) return;
        }
    };
    const auto last = [&] {  // the one farthest off that does not leave
        const Arrow* out = nullptr;
        for (const int i : r.order)
            if (const Arrow& a = r.arrows[i]; !a.leaves && (!out || a.k > out->k)) out = &a;
        return *out;
    };
    tick(1100);
    near(last().station, 1100, "to the end of the road");
    tick(1097);
    const Arrow kept = last();
    near(kept.station, 1100, "it stays beyond an end that came nearer");
    tick(1098);
    near(last().station, 1095, "the road goes on: what lay beyond its end leaves");
    tick(1101);
    const Arrow next = last();
    check(next.station == 1100 && next.id != kept.id && next.born == w.now.t, "its place has another arrow", next.station);
    near(r.arrows[r.order[0]].id, 1, "the others stay");
}

// ---- the wave ------------------------------------------------------------------------------------------------------------------------------
// When each arrow was due a pulse, by its number in the row
struct Pulses {
    std::map<int, std::vector<double>> at;
    int inTick = 0;       // in the last one
    void take(const World& w) {
        inTick = 0;
        for (const ToDraw& a : w.s.drawer.arrows) {
            if (!a.pulse) continue;
            at[w.s.roster.arrows[a.i].k].push_back(w.now.t);
            ++inTick;
        }
    }
    void run(World& w, double seconds) {
        for (int i = 0; i < std::lround(seconds * kRate); ++i) {
            w.tick();
            take(w);
        }
    }
};
// the beat of a song that began at 0, with the first beat of a bar
Beat beatAt(double t, double bpm) {
    const double beats = t * bpm / 60;
    return {true, (std::floor(beats) + 1 - beats) * 60 / bpm, bpm, int32_t(std::floor(beats)) % 4 + 1};
}
void v1() {  // Steady: a step from one arrow to the next, whatever the car does
    for (const double v : {0.0, 40.0}) {
        World w(freshGame(), 200, v);
        w.rows.pulse = kPulseSteady;
        Pulses p;
        p.run(w, 3);
        near(w.s.wave.clock, w.now.t - kTick, "the clock is the time");  // (it begins with the second tick)
        const int k = w.s.roster.row.lo + 5;
        near(p.at[k + 1].back() - p.at[k].back(), (k + 1) % 10 ? 0.1 : -0.9, "a step from arrow to arrow", kTick);
        near(p.at[k + 10].back(), p.at[k].back(), "ten arrows from front to front");
        near(p.at[k].back() - p.at[k][p.at[k].size() - 2], 1, "once a second", kTick + 1e-9);
    }
}
void v2() {  // Follows Speed: the wave draws away from the car as from one that stands
    World w(freshGame(), 200, 40);
    w.rows.pulse = kPulseSpeed;
    w.run(1);
    const double before = w.s.wave.clock;
    w.run(1);
    near(w.s.wave.clock - before, 1 + 40 * 0.1 / 5, "a second, and a step for each spacing driven", 1e-3);
    w.now.at.x += 500;
    const double there = w.s.wave.clock;
    w.tick();
    check(w.s.wave.clock - there <= kTick * (1 + 100 * 0.1 / 5) + 1e-9, "a car set down elsewhere counts as 100 m/s", w.s.wave.clock - there);
    w.v = 0;
    const double stands = w.s.wave.clock;
    w.run(1);
    near(w.s.wave.clock - stands, 1, "a car that stands", 1e-6);
}
void v3() {  // Follows Music: the front leaves the car on the beat
    World w(freshGame(), 200, 20);
    w.rows.pulse = kPulseMusic;
    double back = 0, last = 0;
    const auto run = [&](double seconds, double bpm) {
        for (int i = 0; i < std::lround(seconds * kRate); ++i) {
            w.beat = bpm ? beatAt(w.now.t + kTick, bpm) : Beat{};
            w.tick();
            back = std::max(back, last - w.s.wave.clock);
            last = w.s.wave.clock;
        }
    };
    run(3, 120);
    near(w.s.wave.arrows, 20, "100 m from front to front");
    const double share = w.s.wave.clock - (w.now.at.x + w.now.goneAt) / 5 / 20;  // of the period, at the passing point
    near(share - std::floor(share), std::fmod(w.now.t, 1.0), "it began on the first or the third beat", 1e-6);
    run(7.5, 0);
    near(w.s.wave.arrows, 20, "the beat is away for a while");
    const double before = w.s.wave.clock;
    run(1, 0);
    near(w.s.wave.arrows, 10, "...for good: the race's wave");
    check(w.s.wave.clock - before > 1.2, "that follows the speed", w.s.wave.clock - before);
    run(4, 90);
    near(w.s.wave.arrows, 20, "it is back");
    near(back, 0, "the clock never runs back");
    w.beat = beatAt(w.now.t + kTick, 90);
    w.beat.bpm = 300;
    const double sound = w.s.wave.clock;
    w.tick();
    near(w.s.wave.clock - sound, kTick * (1 + 20 * 0.05 / 5), "a beat that is none is not gone by", 1e-5);
}
void v4() {  // Off: nothing is sent, and none is owed when it is switched on
    World w(freshGame());
    w.run(2);
    near(w.icons.calls[ModelIcons::kPulse], 0, "pulses sent");
    for (int n = 1; n <= 2; ++n) {
        w.rows.pulse = kPulseSteady;
        int most = 0;
        Pulses p;
        for (int i = 0; i < kRate; ++i) {
            w.tick();
            p.take(w);
            most = std::max(most, p.inTick);
        }
        near(most, 4, "one arrow in ten at a time");
        near(w.icons.calls[ModelIcons::kPulse], n * 40, "each once in a second");
        w.rows.pulse = kPulseOff;
        w.run(1.5);
    }
}
void v5() {  // the place is the number in the row, for the arrow's whole life
    Wave& wave = g_state.wave;
    wave.start();
    for (int k = -40; k < 40; ++k) {  // (behind the ruler's zero too)
        wave.clock = 0.1 * ((k + 40) % 10);
        check(wave.pulses(k) == 0 && (wave.clock -= 0.01, wave.pulses(k) == -1) && (wave.clock += 1.02, wave.pulses(k) == 1), "its place in the wave", k);
    }
    World w(freshGame(), 200, 10);
    w.rows.pulse = kPulseSteady;
    Pulses p;
    for (int n = 0; n < 3; ++n) {  // the row is laid again every 1.3 s: the wave runs on over it
        w.replace();
        p.run(w, 1.3);
    }
    for (int k = 210; k < 240; ++k)
        check(p.at[k].size() >= 2 && std::fabs(std::remainder(p.at[k].back() - kTick - 0.1 * k, 1.0)) <= kTick + 1e-9, "it pulses at its own time", k);
}
void v6() {  // the wave gets another length; an arrow is made
    World w(freshGame(), 200, 20);
    w.rows.pulse = kPulseMusic;
    Pulses p;
    p.run(w, 2);
    for (int n = 0; n < 3; ++n) {
        const int was = w.s.wave.arrows;
        do {
            w.beat = n % 2 ? Beat{} : beatAt(w.now.t + kTick, 100);
            p.run(w, kTick);
        } while (w.s.wave.arrows == was);
        near(p.inTick, 0, "no arrow is owed a pulse by it");
    }
    w.replace();
    p.run(w, kTick);
    near(p.inTick, 0, "nor is one that was just made");
}

// ---- the bends -------------------------------------------------------------------------------------------------------------------------
// the bends of a road, all of it looked at
const Found& found(const Shown& road, int most = kBendsMost) {
    static Found f;
    f.begin();
    f.next = road.lo;
    f.look(road.spine(), road.lo + road.n - 1, most);
    return f;
}
double angleOf(const std::vector<Piece>& pieces) {
    double out = 0;
    for (const Bend& b : found(laid(1, 0, pieces)).all) out = std::max(out, b.angle);
    return out;
}
// the road without what lies before station lo
void cutBefore(Shown& s, int lo) {
    std::copy(s.q + (lo - s.lo), s.q + s.n, s.q);
    s.n -= lo - s.lo;
    s.lo = lo;
}
Rows turnRows(int wider, bool turnsOnly, double spacing = 5) {
    Rows r = {true, true, 0, 0, true, 0, 2, 200, 0, spacing, 0, 0, 0, 1, wider, turnsOnly};
    return r;
}
bool sameBends(const Found& a, const Found& b) {
    return a.all.n == b.all.n && std::equal(a.all.begin(), a.all.end(), b.all.begin(), [](const Bend& p, const Bend& q) {
        return p.begin == q.begin && p.end == q.end && p.left == q.left && std::fabs(p.angle - q.angle) < 1e-9;
    });
}

void b1() {  // an answer that was given stands, however the route is read on
    const std::vector<Piece> town = {{260, 0}, {20, 30}, {31, 0}, {20, 30}, {150, 0}, {12, -90}, {200, 0}, {60, 38}, {120, 0}, {250, -60}, {400, 0}};
    for (const Rows& rows : {turnRows(3, false), turnRows(0, true), turnRows(2, true, 3)}) {
        Bends b;
        b.begin();
        b.anew(kBendStart);
        std::map<int, bool> said;
        double sure = 0;
        for (int n = 0; n < 1100; ++n) {
            Shown& road = g_roads[0];
            laid(0, 0, town, 250 + n + (n * 7) % 40);              // it is read farther, now more and now less
            if (n > 100) cutBefore(road, n / 50 * 50 - 50);        // points behind the car go
            for (int i = 0; i < road.n; ++i) road.q[i].y += 0.01 * (n % 3);
            const double station = n;
            b.tick(n * kTick * 10, rows, road, station, 120);
            for (int k = ceiled(station / b.gap); k * b.gap <= std::min(b.sure, station + 120); ++k) {
                const bool has = b.has(k);
                if (const auto old = said.find(k); old != said.end()) check(old->second == has, "a place changed its mind", k * b.gap);
                said[k] = has;
                sure = k * b.gap;
            }
        }
        check(sure > 1100, "the row came along", sure);
        int with = 0;
        for (const auto& s : said) with += s.second;
        check(with > 20 && with < int(said.size()) - 20, "some places have an arrow and some have none", with);
    }
}
void b2() {  // what is a turn, and what a curve
    for (const double radius : {12.0, 60.0}) {
        check(angleOf({{200, 0}, {radius, 45}, {200, 0}}) >= kCorner, "a corner of 45 is a turn", radius);
        check(angleOf({{200, 0}, {radius, -38}, {200, 0}}) < kCorner, "one of 38 is none", radius);
    }
    const double step = angleOf({{200, 0}, {40, 24}, {10, 0}, {40, -24}, {200, 0}});
    check(step < kCurve, "three lanes to the side are no curve", step);
    check(angleOf({{200, 0}, {15, -45}, {25, 90}, {15, -45}, {200, 0}}) >= kCorner, "a roundabout, straight on, is a turn", 0);
    check(angleOf({{200, 0}, {45, 60}, {45, -60}, {200, 0}}) >= kCorner, "a bend there and back is a turn", 0);
    for (const double radius : {5.0, 20.0}) near(angleOf({{200, 0}, {radius, 360}, {200, 0}}), 360, "a whole circle", 3);
}
void b3() {  // one bend or two
    const auto at = [](const std::vector<Piece>& pieces, int which) { return found(laid(1, 0, pieces)).all[which]; };
    int one = 0, two = 0;
    for (int metres = 20; metres < 60; ++metres) {
        const double bend = 15 * 30 * kPi / 180;
        const Bend first = at({{200, 0}, {15, 30}, {500, 0}}, 0), second = at({{200 + std::round(bend) + metres, 0}, {15, 30}, {400, 0}}, 0);
        const int between = second.begin - first.end;
        const Found& same = found(laid(1, 0, {{200, 0}, {15, 30}, {double(metres), 0}, {15, 30}, {200, 0}}));
        near(same.all.n, between <= kBendGap ? 1 : 2, "bends to the same side", 0);
        check((same.all[0].angle >= kCorner) == (between <= kBendGap), "two of 30 are a turn when they are one", same.all[0].angle);
        one += between == 25;
        two += between == 26;
        near(found(laid(1, 0, {{200, 0}, {15, 30}, {double(metres), 0}, {15, -30}, {200, 0}})).all.n, 2, "to the other side");
    }
    check(one && two, "25 m and 26 m were among them", one + two);
}
void b4() {  // another road beyond sx
    const std::vector<Piece> was = {{150, 0}, {15, 90}, {70, 0}, {40, 90}, {500, 0}}, is = {{150, 0}, {15, 90}, {70, 0}, {40, 45}, {100, 0}, {15,
        -90}, {400, 0}};
    Bends b, fresh;
    for (Bends* p : {&b, &fresh}) {
        p->begin();
        p->anew(kBendStart);
    }
    b.tick(0, turnRows(0, true), laid(0, 0, was), 0, 500);
    b.tail(275);  // in the middle of the second bend
    b.tick(kTick, turnRows(0, true), laid(0, 0, is), 0, 500);
    fresh.tick(0, turnRows(0, true), laid(0, 0, is), 0, 500);
    check(sameBends(b.road, fresh.road) && b.road.all.n == 3, "the bends of the road that is there now", b.road.all.n);
    near(b.decided, fresh.decided, "and what is decided");

    // a junction is left out: what stands before sx stays, on a road that is known to its end and on one of which little is known
    const Shown& straight = laid(1, 900, {{900, 0}});
    for (const int known : {0, 360}) {
        World w(freshGame());
        w.rows = turnRows(0, true);
        w.road = &laid(0, 900, {{270, 0}, {15, 90}, {600, 0}});
        w.replace();
        w.run(1);
        const std::vector<int> all = w.stations();
        check(all.size() == 32 && all[11] == 1060 && all[12] == 1105, "arrows on the first metres, and at the turn", all.size());
        laid(1, 900, {{900, 0}}, known);
        w.part(straight, 1130);
        w.run(1);
        std::vector<int> left = all;
        left.erase(std::upper_bound(left.begin(), left.end(), 1130), left.end());
        check(w.stations() == left, "those before sx, and no other", w.stations().size());
    }
}
void b5() {  // more bends than can be held
    std::vector<Piece> many;
    for (int i = 0; i < 140; ++i) many.push_back({14, i % 2 ? 57.3 : -57.3});  // (14 m each)
    World w(freshGame());
    w.rows = turnRows(6, true, 3);
    w.rows.reach = 600;
    w.road = &laid(0, 900, many);
    w.v = 20;
    w.replace();
    double decided = 0;
    for (int n = 0; n < 20 * kRate; ++n) {
        w.tick();
        if (w.now.at.x > g_roads[0].lo + 150) cutBefore(g_roads[0], g_roads[0].lo + 40);
        const Bends& b = w.s.bends;
        const std::vector<int> out = w.stations();
        check(b.road.all.n <= kBendsMost, "bends", b.road.all.n);
        check(!out.empty() && w.s.roster.row.hi * 3 <= std::max(int(b.decided), out.back()), "the row ends where nothing is decided", b.decided);
        check(b.decided >= decided, "it goes on", b.decided);
        decided = b.decided;
    }
    check(decided > 1900, "as bends are passed", decided);
    Bends b;  // the first point lies nearer, and then farther back
    b.begin();
    b.anew(1300);
    laid(0, 900, many);
    cutBefore(g_roads[0], 1200);
    b.tick(0, w.rows, g_roads[0], 1250, 750);
    near(b.road.all.n, kBendsMost, "as many as can be held");
    b.tick(kTick, w.rows, laid(0, 900, many), 1250, 750);
    near(b.road.all.n, kBendsMost, "no more, with road before them");
    check(b.road.all[0].begin >= 1160, "none of what was put there but the bend that was cut", b.road.all[0].begin);
}
void b6() {  // arrows are counted, not places
    World w(freshGame());
    w.rows = turnRows(6, false, 3);
    w.rows.reach = 600;
    w.replace();
    w.run(1);
    near(w.stations().size(), 33, "arrows on a straight of 600 m");
    near(w.row(), 199, "among so many places");
    w.rows.turnsOnly = true;
    w.road = &laid(0, 900, {{200, 0}, {280, 90}}, 400);  // a bend that still goes on where the road is known to
    w.run(2);
    check(w.stations().empty() && w.row() < 8, "none, and few places, with Only At Turns", w.row());
    near(w.s.roster.row.last, 396, "the law has the row's whole road");

    // arrows that stand where the bends want none any more count too
    const std::vector<Piece> was = {{200, 0}, {100, 90}, {30, -90}, {60, 0}, {30, 90}, {900, 0}};
    World v(freshGame());
    v.rows = turnRows(0, true, 3);
    v.rows.reach = 600;
    v.road = &laid(0, 900, was);
    v.replace();
    v.run(1.5);
    const size_t stood = v.stations().size();
    near(stood, 67, "as many as may be");
    v.part(laid(1, 900, {{225, 0}, {900, 0.01}, {10, 90}, {400, 0}}), 1125);
    v.run(1.5);
    check(v.stations().size() < 67, "the turn is gone", v.stations().size());
    std::vector<Piece> later = {{350, 0}};
    for (int i = 0; i < 8; ++i) later.insert(later.end(), {{10, 90}, {40, 0}});
    v.part(laid(0, 900, later), 1126);
    v.run(1.5);
    const std::vector<int> out = v.stations();
    check(std::count_if(out.begin(), out.end(), [](int s) { return 1062 < s && s <= 1126; }) == 21, "those before the fork stand", out.size());
    near(v.stations().size(), 67, "as many as may be, those that stood among them");
}
void b7() {  // the wave runs by the metre
    World w(freshGame(), 200, 0);
    w.rows = turnRows(3, false);
    w.rows.pulse = kPulseSteady;
    w.road = &laid(0, 900, {{120, 0}, {60, 90}, {900, 0}});
    w.replace();
    w.run(1);
    Wave& wave = w.s.wave;
    near(wave.arrows, 10, "arrows of a straight from front to front");
    for (const int k : {300, 301, 302}) {
        wave.clock = 5 + 0.1 * (k - 300) / 3.0 + 1e-6;
        near(wave.pulses(k), 5, "a third of a step from place to place");
        wave.clock -= 2e-6;
        near(wave.pulses(k), 4, "and not before");
    }
    for (int spacing = 3; spacing <= 30; ++spacing) {
        for (const int wider : {0, 2, 6}) {
            w.rows = turnRows(wider, false, spacing);
            w.rows.pulse = kPulseMusic;
            w.beat = {};
            w.run(10);
            near(wave.arrows, 10, "no beat");
            w.beat = beatAt(w.now.t + kTick, 120);
            w.tick();
            const double gap = spacing * std::max(wider, 1), metres = wave.arrows * gap;
            check(wider || (87 <= metres && metres <= 112), "m from front to front", metres);
            check(std::fabs(metres - 100) <= gap / 2 || wave.arrows == 1, "as near to 100 as whole arrows go", metres);
        }
    }
    near(wave.arrows, 1, "arrows from front to front, at 30 m and 6x");
}
void b8() {  // which rows lay the arrows anew
    World w(freshGame());
    w.run(1);
    const auto gens = [&](auto&& change, double seconds) {
        const int gen = w.s.roster.gen;
        change(w.rows);
        w.run(seconds);
        return w.s.roster.gen - gen;
    };
    near(gens([](Rows& r) { r.spacing = 7; }, 1), 1, "Spacing");
    near(gens([](Rows& r) { r.wider = 3; }, 1), 1, "Wider On Straights");
    near(gens([](Rows& r) { r.turnsOnly = true; }, 1), 1, "Only At Turns");
    near(gens([](Rows& r) { r.size = 3, r.tilt = 20, r.thickness = 2, r.transparency = 50, r.pulse = 1, r.colour = 4, r.stoppedAfter = 60; }, 1), 0,
             "any other row");
    near(gens([](Rows& r) { r.spacing = 8; }, kTick), 1, "at once");
    near(gens([](Rows& r) { r.spacing = 9; }, 0.25), 0, "a second one waits");
    near(gens([](Rows&) {}, 0.1), 1, "...for 0.3 s");
    near(w.s.bends.gap, 9, "then it is there");
    w.rows.spacing = 10;
    w.replace();
    w.tick();
    near(w.s.bends.gap, 10, "a line that begins takes it at once");
    near(gens([](Rows& r) { r.spacing = 11; }, kTick), 1, "and does not begin the wait");
}
void b9() {  // the first metres of a line
    World w(freshGame());
    w.rows.turnsOnly = true;
    w.replace();
    w.run(1);
    const std::vector<int> out = w.stations();
    check(out.size() == 12 && out.front() == 1005 && out.back() == 1060, "from the car to 60 m on", out.size());
    w.rows.spacing = 6;
    w.run(1);
    near(w.stations().size(), 0, "none, when a row is set");
    w.rows.spacing = 5;  // another kind of route has other rows: its line begins as any other
    w.replace();
    w.run(1);
    near(w.stations().size(), 12, "a line that begins with other rows");
    Bends b;
    b.begin();
    b.turnsOnly = true, b.every = 1;
    b.start = 1060;
    b.road.next = 1000 + kTurnBefore + kTurnHole;  // one short of all that a turn there could light
    near(b.settled(), 999, "before the first metres a turn may still come");
    b.road.next += 1;
    near(b.settled(), 1060, "it cannot any more");
}
void b10() {  // what lies between two turns
    for (const int hole : {30, 31}) {
        Bends b;
        b.begin();
        b.start = 1060;
        b.road.all.add({700, 1000 - hole - kTurnAfter, false, -90, 90});
        b.road.all.add({1060 + hole + kTurnBefore, 1200, true, 90, 90});
        b.road.all.add({1200 + kTurnAfter + hole + kTurnBefore, 1400, false, -90, 90});
        near(b.atTurn(700 - kTurnBefore), 1, "before the first turn");
        near(b.atTurn(700 - kTurnBefore - 1), 0, "and no farther back");
        near(b.atTurn(985), hole == 30, "what is free before the first metres");
        near(b.atTurn(1000), 1, "the first metres");
        near(b.atTurn(1060), 1, "to their end");
        near(b.atTurn(1075), hole == 30, "what is free behind them");
        near(b.atTurn(1060 + hole), 1, "before the turn");
        near(b.atTurn(1230), 1, "behind it");
        near(b.atTurn(1245), hole == 30, "what is free between two");
        near(b.atTurn(1430), 1, "behind the last");
        near(b.atTurn(1431), 0, "and no farther");
    }
}
void b11() {  // road is put before the first point
    const std::vector<Piece> road = {{100, 0}, {60, 90}, {100, 0}, {15, -90}, {300, 0}, {20, 45}, {600, 0}};
    const Bend whole = found(laid(1, 900, road)).all[0];
    for (const int at : {1030, 1060, 1080, 1110}) {  // in the bend, and behind it
        Bends b;
        b.begin();
        b.anew(1100);
        cutBefore(const_cast<Shown&>(laid(0, 900, road)), at);
        b.tick(0, turnRows(3, true), g_roads[0], 1100, 200);
        std::map<int, bool> said;
        for (int k = at / 5; k * 5 <= b.sure; ++k) said[k] = b.has(k);
        check(said.size() > 40, "places", said.size());
        if (at < 1080) check(b.road.all[0].angle < 80, "a part of the bend", b.road.all[0].angle);
        b.tick(kTick, turnRows(3, true), laid(0, 900, road), 1100, 200);
        near(b.road.all[0].angle, whole.angle, "the whole bend", 0.5);
        near(b.road.all[0].begin, whole.begin, "from where it begins");
        for (const auto& s : said)
            if (s.first * 5 > b.from) check(b.has(s.first) == s.second, "a place beyond it changed", s.first * 5);
        check(b.from < 1200, "they are told apart soon", b.from);
    }
}

// ---- tables that fill ----------------------------------------------------------------------------------------------------------------
// The whole engine on a road along x, whose points a function gives
bool noGround(double, double, double, double*, double*, double*) { return false; }
struct Drive {
    State& s = g_state;
    Inputs in = {};
    Outputs out;
    ModelIcons& icons = freshGame();
    std::vector<P3> road;
    std::vector<Entry> turns;  // of the whole road
    int passed = 0;            // points that the game has taken off
    int most = kReadMost;      // points of a read
    double side = 0;           // of the car, to the left of y = 0
    WallPort feel = nullptr;

    explicit Drive(double reach) {
        start(s, out, icons);
        for (Rows& r : in.rows) r = {true, true, 0, 0, true, 0, 2, reach, 0, 5, 0, 0, 0, 1, 0, false};
        in.reach = reach;
        in.runs = in.hasCar = true;
        in.car.aims = true;
        in.car.forward = {1, 0};
        in.car.nose = 2.5;
        in.car.goneAt = 3.2;
    }
    void add(double x, double y, double z = 5) { road.push_back({x, y, z}); }
    // the car at x, `side` beside the road's own line y = 0
    void tick(double x) {
        while (passed + 2 < int(road.size()) && road[size_t(passed) + 1].x <= x) ++passed;
        Route& r = in.route;
        r.slot = 0;
        r.ok = r.ends = true;
        r.count = int(road.size()) - passed;
        r.n = std::min(r.count, most);
        r.whole = r.n == r.count;
        r.end = road.back();
        std::copy_n(road.begin() + passed, r.n, r.points);
        r.turns = 0;
        for (const Entry& e : turns)
            if (e.point > passed && (r.turns < kTurnsMost - 1 || e.code == kRouteEnd) && r.turns < kTurnsMost)
                r.list[r.turns++] = {e.point - passed, e.type, e.code, e.side};
        in.slots[0] = {r.count, 0, r.points[0]};
        in.car.at = {x, side, road[size_t(passed)].z + 1.27};
        in.now += kTick;
        line::tick(s, in, out, noGround, icons, feel);
    }
    const Shown& shown() const { return s.pool[s.keeper.line.shown]; }
    bool fills(Table t) const { return out.full >> t & 1; }
};

void t1() {  // points of a read, of a line
    Drive d(200);
    for (int i = 0; i < 2500; ++i) d.add(0.3 * i, 0);
    bool line = false;
    for (double x = 1; x < 450; x += 0.5) {
        d.tick(x);
        if (x < 300) check(d.fills(kReadTable), "768 points are read", d.in.route.n);
        line = line || d.fills(kPointsTable);
        const Spine road = d.shown().spine();
        check(d.s.keeper.line.n <= kPointsMost && road.hi() >= x + 228, "the road ahead stays, points behind the car go", road.hi() - x);
        check(road.lo <= std::max(0.0, x - 70), "as few of those as need be", road.lo - x);
        for (const ArrowNow& a : d.out.arrows) near(a.point.y, 0, "an arrow lies on the road");
    }
    check(line, "the points of the line filled", d.s.tables.most[kPointsTable]);
}
void t2() {  // lane steps
    Drive d(200);
    for (int i = 0; i < 48; ++i) {
        d.add(50 * i, i % 2 ? 4 : 0);
        d.add(50 * i + 40, i % 2 ? 4 : 0);
    }
    d.tick(1);
    check(d.fills(kStepsTable), "the lane steps fill", d.s.tables.most[kStepsTable]);
    near(d.shown().steps.n, kStepsMost, "as many as the table holds");
    near(d.shown().steps[0].side, 4, "the nearest is there");
    const LaneStep& last = d.shown().steps[kStepsMost - 1];
    near((last.begin + last.end) / 2, 45 + (50 + std::hypot(10, 4) - 10) * (kStepsMost - 1), "and the farthest are left out", 1);
}
void t3() {  // seas
    Drive d(200);
    for (int i = 0; i < 130; ++i) d.add(15 * i, 0, i % 3 ? 0.5 : 5);
    d.tick(1);
    check(d.fills(kSeasTable), "the seas fill", d.s.tables.most[kSeasTable]);
    near(d.shown().seas.n, kSeasMost, "as many as the table holds");
    near(d.shown().seas[0].from, 15, "the nearest is there", 1);
    check(d.shown().seas[kSeasMost - 1].to < 1700, "and the farthest are left out", d.shown().seas[kSeasMost - 1].to);
}
void t4() {  // the turn list, and the decision points
    Drive d(200);
    for (int i = 0; i < 400; ++i) d.add(2 * i, 0);
    for (int i = 1; i < 399; ++i) d.turns.push_back({i, 1, 10 + i % 20, 0});  // (two of one kind near each other are one)
    d.turns.push_back({399, 0, kRouteEnd, 0});
    bool filled = false;
    for (double x = 1; x < 300; x += 0.5) {
        d.tick(x);
        check(d.fills(kListTable), "64 entries are read", d.in.route.turns);
        filled = filled || d.fills(kTurnsTable);
        int ahead = 0;
        for (const Turn& t : d.shown().turns) ahead += t.s > x + 2.5;
        check(ahead >= 62, "those ahead stay, passed ones go first", ahead);
    }
    check(filled, "the decision points fill", d.s.tables.most[kTurnsTable]);
}
void t5() {  // wide steps
    Drive d(1000);
    for (int i = 0; i < 1500; i += 50) d.add(i, 0);
    for (int i = 0; i < 90; ++i) d.tick(1 + i * 0.01);
    d.road.clear();
    d.passed = 0;
    for (int i = 0; i < 30; ++i) {
        d.add(34 * i, i % 2 ? 6 : 0);
        d.add(34 * i + 20, i % 2 ? 6 : 0);
    }
    d.tick(2);
    check(d.fills(kWidesTable), "the wide steps fill", d.s.tables.most[kWidesTable]);
    near(d.s.work.wide[kWidesMost - 1].a.x, 34 * (kWidesMost - 1) + 20, "the farthest are left out");
    for (int i = 0; i < 300; ++i) d.tick(2 + i * 0.1);
    check(d.out.there && !d.out.held, "the engine goes on", 0);
}
void t6() {  // pieces of a front
    Change c = {};
    c.last = std::numeric_limits<double>::infinity();
    c.pieces.add({0, 0, 100});
    double before = c.reaches(1000);
    for (int n = 1; n <= 20; ++n) {
        c.quicken(0.1 * n, 100 + 50 * n);
        const double now = c.reaches(1000);
        check(n < kPiecesMost ? now < before : now == before, "a front runs faster until the table is full", now - before);
        before = now;
    }
    near(c.pieces.n, kPiecesMost, "pieces");
}
void t7() {  // hurries
    Drive d(200);
    for (int i = 0; i < 40; ++i) d.add(50 * i, 0);
    d.tick(1);
    Law& law = d.s.law;
    Change c = {};
    c.last = std::numeric_limits<double>::infinity();
    c.pieces.add({law.t, 0, 1});  // it needs very long
    c.pay = 1;
    law.changes.add(c);
    law.lines.add(law.lines[0]);
    law.speed = 30;
    for (int n = 0; n < 2 * kHurriesMost; ++n) {  // each time there is a little more to pay, so the line is late anew
        law.t += 0.001;
        law.changes[0].pieces[0].c *= 0.99;
        law.hurry({true, 200});
    }
    near(law.hurries.n, kHurriesMost, "hurries");
    check(d.s.tables.full >> kHurriesTable & 1, "it is said", 0);
    const double late = law.clock();
    law.t += 100;  // those are over
    law.changes[0].pieces[0].t += 1000;
    law.hurry({true, 5});
    check(law.hurries.n == 1 && law.clock() >= late + 100, "asked again when there is room", law.hurries.n);
}
void t8() {  // generations
    World w(freshGame());
    w.run(1);
    Roster& r = w.s.roster;
    for (int n = 0; n < 20; ++n) {
        r.tail(1010 + 8 * n);
        check(r.gens.n <= kGensMost, "generations", r.gens.n);
        near(r.genAt(1010 + 8 * n + 1), r.gen, "beyond the last fork the newest");
    }
    near(r.gens.n, kGensMost, "the table is full");
    check(r.genAt(1000) == r.genAt(1020), "the two oldest are one", r.genAt(1000));
    w.tick();
    near(r.arrows[r.order[0]].station, 1005, "the first arrow");
    for (const int i : r.order)
        if (r.arrows[i].station <= 1010) check(!r.arrows[i].leaves, "an arrow before the first fork stays", r.arrows[i].station);
    w.run(1);
    near(w.seen(), 40, "the row is whole again");
    while (r.gens.n < kGensMost) r.tail(r.gens[r.gens.n - 1].from + 1);  // the car is let go, and the table is full
    const int last = r.genAt(1200);
    const double fork = r.gens[1].from;
    r.anew(1005, w.now.t);
    check(r.gens.n <= kGensMost && r.genAt(1003) == r.gen, "what lies on the chain is of a new generation", r.genAt(1003));
    near(r.genAt(1200), last, "what lies beyond it stays");
    w.tick();
    for (const int i : r.order)
        if (const Arrow& a = r.arrows[i]; a.station <= 1005) check(a.leaves == (a.gen != r.gen), "the old ones fade, others come up", a.station);
    int between = 0;
    for (const int i : r.order)
        if (const Arrow& a = r.arrows[i]; 1005 < a.station && a.station <= fork) check(!a.leaves, "those between the chain and the first fork stay", a.station), ++between;
    check(between > 0, "there are some", between);
}
void t9() {  // the decision points of a line made of two
    Drive d(200);
    Pool& pool = d.s.pool;
    const Ref fresh = pool.take(), old = pool.take();
    for (const Ref& r : {fresh, old}) {
        Shown& s = pool[r];
        s.lo = s.steps.n = s.seas.n = s.turns.n = 0;
        s.n = s.final = 600;
        for (int i = 0; i < s.n; ++i) s.q[i] = {double(i), 0, 5};
        for (int i = 0; i < 80; ++i) s.turns.add({3.0 * i + (r == old ? 252 : 0), 0, false});
    }
    const Turns& far = pool[joined(pool, fresh, old, 250, 200)].turns;
    near(far.n, kLineTurnsMost, "as many as the table holds");
    near(far[far.n - 1].s, 252 + 3 * 79, "passed ones go first");
    const Turns& near30 = pool[joined(pool, fresh, old, 250, 30)].turns;
    near(near30[0].s, 30, "all passed ones have gone");
    near(near30[near30.n - 1].s, 252 + 3 * 25, "then the farthest");
}

// ---- how the line moves over ----------------------------------------------------------------------------------------------------------
void l1() {  // the row Lane Changes: a move of the route
    // The car has gone over `way` m, and stands. The route follows: an arrow is on its way for `pay` s, and one so many metres before the car sets off after
    // `after` s. Each line hangs on other numbers of its movement
    const struct { const char* what; int lane; bool sea; double way, pay, reach, metres, after; } all[] = {
        {"Wave", 0, false, 4, 0.70, 600, 300, 1.0},       {"Wave, three lanes", 0, false, 12, 1.10, 60, 30, 0.1},
        {"Smooth", 1, false, 4, 0.80, 200, 12, 0.1},      {"Smooth, the fast front", 1, false, 4, 0.80, 200, 100, 0.525},
        {"Smooth, a short reach", 1, false, 12, 1.20, 100, 90, 0.70},
        {"Quick", 2, false, 4, 0.50, 200, 100, 0.15},     {"Quick, a short reach", 2, false, 12, 0.90, 60, 30, 0.1},
        {"on water", 0, true, 4, 0.80, 600, 300, 0.5},    {"on water, whatever the row says", 1, true, 12, 1.00, 100, 50, 0.25},
    };
    for (const auto& m : all)
        for (const bool lead : {true, false}) {
            Drive d(m.reach);
            d.in.rows[0].lane = m.lane;
            d.in.rows[0].lead = lead;
            for (int i = 0; i < 40; ++i) d.add(50 * i, 0, m.sea ? kSea : 5);
            for (int n = 0; n < 6 * kRate; ++n) {
                d.side = clamp(n - 1.2 * kRate, 0, 2 * kRate) / (2 * kRate) * m.way;
                d.tick(1);
            }
            for (P3& p : d.road) p.y = m.way;
            d.tick(1);
            const Law& law = d.s.law;
            check(law.booked && law.changes.n == 1 && law.changes[0].moved, m.what, law.changes.n);
            if (!law.changes.n) continue;
            near(law.changes[0].pay, m.pay, m.what);
            near(law.changes[0].reaches(d.s.on.place.station + d.in.car.nose + m.metres) - law.clock(), m.after, m.what, 1e-4);
            near(law.changes[0].together, m.lane == 1 && !m.sea, m.what);
        }
}
// how far beside a straight route at y = 0 the chain lies `ahead` m before the bumper of a car that stands `side` m to the left of it
double chained(double side, double ahead) {
    const double apart = side * side * side / (side * side + kCalm * kCalm);
    return apart * std::max(0.0, 1 - ahead / (kChainLeast * std::pow(1 + std::pow(kChainWay * apart / kChainLeast, 4), 0.25)));
}
void l2() {  // the row Lead Me Back, and a step of the chain
    for (const double reach : {100, 600})
        for (const double side : {0.8, 3.0}) {
            Drive d(reach);
            for (int i = 0; i < 40; ++i) d.add(50 * i, 0);
            d.side = side;
            const Law& law = d.s.law;
            Roster& r = d.s.roster;
            const auto first = [&] {  // (one made anew stands behind the others in the order)
                for (const int i : r.order)
                    if (r.arrows[i].station == 5 && !r.arrows[i].leaves) return r.arrows[i].point.y;
                return kNoLimit;
            };
            const auto stepped = [&](const char* what) {
                const double front = d.s.on.place.station + d.in.car.nose;
                if (side < 1) {  // near the line they go over
                    check(law.booked && law.changes.n == 1 && !law.changes[0].moved && law.fades < 0 && !(law.gap > 0), what, law.changes.n);
                    if (!law.changes.n) return;
                    near(law.changes[0].pay, 0.30 + 0.05 * law.changes[0].way, what);
                    near(law.changes[0].reaches(front + 50) - law.clock(), reach == 100 ? 0.25 : 1.0 / 12, what);
                    return;
                }
                // Well beside it the row begins farther and farther ahead, until no arrow lies on the chain; then nearer and nearer. None goes over
                const double least = front + kChainLeast * (1 + kEndRound), ways = d.s.on.place.station + d.in.car.goneAt;
                const bool was = law.lines[0].leads;
                std::vector<uint32_t> ids(kIcons);
                std::vector<P3> at(kIcons);
                double farthest = 0, moved = 0;
                int over = 0;
                for (int n = 0; n < kRate; ++n) {
                    check(!law.booked && !law.changes.n && law.fades < 0, what, law.changes.n);
                    if (law.lines[0].leads != was && !over) {
                        over = n;
                        for (const int i : r.order) check(r.arrows[i].leaves || r.arrows[i].station >= law.over(), "no arrow lies on the chain", r.arrows[i].station);
                    }
                    farthest = std::max(farthest, law.gap);
                    for (const int i : r.order) {
                        const Arrow& a = r.arrows[i];
                        if (ids[size_t(i)] == a.id) moved = std::max(moved, dist(a.point, at[size_t(i)]));
                        ids[size_t(i)] = a.id;
                        at[size_t(i)] = a.point;
                    }
                    d.tick(1);
                }
                check(ways + farthest > least - kRate / 60.0 * 5 && ways + farthest < 2 * least, "as far as the chain goes", farthest);
                check(over > 0.5 * kOpens * kRate && over <= kOpens * kRate + 1, "in the time it takes", over);
                check(moved < 1e-9, "no arrow moves", moved);
                near(law.gap, 0, "back to the car");
            };
            const auto run = [&](double seconds) {
                for (int n = 0; n < seconds * kRate; ++n) d.tick(1);
            };
            d.in.rows[0].lead = false;
            d.in.rows[0].lane = 1;  // (what the row Lane Changes says is nothing to the chain)
            run(3);
            check(law.track.tracked && !law.changes.n, "a car beside the line, and no chain", law.changes.n);
            near(first(), 0, "the first arrow on the route");
            d.in.rows[0].lead = true;
            d.tick(1);
            stepped("switched on");
            run(3);
            near(first(), chained(side, 1.5), "the first arrow on the chain", 1e-6);  // (at station 5, the bumper at 3.5)
            d.in.rows[0].lead = false;
            d.tick(1);
            stepped("switched off");
            run(3);
            near(first(), 0, "on the route again");
            if (side > 1) continue;
            for (const bool on : {true, false}) {  // the switch back, with the step before it still being paid: no arrow leaps
                d.in.rows[0].lead = on;
                for (int n = 0; n < kRate / 10; ++n) {
                    const double was = first();
                    d.tick(1);
                    check(std::fabs(first() - was) < 0.15, "switched on and off at once", first() - was);
                }
            }
        }
}
void l3() {  // how far to the side the car is hooked to the line, and vouches for a move of its road
    Drive d(200);
    for (int i = 0; i < 40; ++i) d.add(50 * i, 0);
    const Law& law = d.s.law;
    const auto to = [&](double side, bool leads, bool vouches, const char* what) {
        for (const double way = side - d.side; std::fabs(side - d.side) > 1e-6; d.side += std::copysign(std::min(0.05, std::fabs(side - d.side)), way)) d.tick(1);
        for (int n = 0; n < 1.5 * kRate; ++n) d.tick(1);
        check(law.lines[law.lines.n - 1].leads == leads && d.s.on.wasTracked == vouches, what, side);
    };
    to(0, true, true, "on the line");
    to(13.9, true, true, "inside the chain's limit");
    d.in.car.forward = {0, 1};
    to(13.8, true, false, "across the road it stays hooked on");
    d.in.car.forward = {1, 0};
    to(14.1, false, false, "beyond the limit");
    to(9.1, false, false, "not near enough yet");
    to(8.9, true, false, "hooked on again");
    to(5.6, true, false, "not near enough yet to vouch");
    to(5.4, true, true, "it vouches again");
    to(15.9, false, true, "far beside its road");
    to(16.1, false, false, "on no road of the route");
    to(0, true, true, "back");
    d.tick(400);  // found elsewhere, at once
    check(law.track.tracked && !d.s.on.wasTracked, "a car that was found again stays hooked on, and does not vouch", law.track.tracked);
    d.in.car.forward = {-1, 0};
    d.tick(500);
    check(!law.track.tracked, "but not when it goes the other way", law.track.tracked);
    d.in.car.forward = {1, 0};
    d.side = 3;
    for (int n = 0; n < 1.5 * kRate; ++n) d.tick(400);
    const double over = law.lines[law.lines.n - 1].lead.over();
    d.tick(340);
    check(over > 415 && law.fades >= over, "and all that lay on the chain fades", law.fades);
}

void l4() {  // where the chain lies
    // the shortest way through any gates: no corner of it can be moved within its gate and make it shorter
    std::srand(4);
    const auto chance = [](double from, double to) { return from + (to - from) * std::rand() / RAND_MAX; };
    for (int round = 0; round < 400; ++round) {
        const double sign = round % 2 ? 1 : -1;
        Gates gates;
        gates.n = 0;
        double y = 0;
        for (int n = 1; n <= 20; ++n) {
            y += chance(-2, 2);
            const double wide = n < 20 ? chance(0, 5) : 0;
            gates.add({2.0 * n, {2.0 * n, y}, {2.0 * n, y + sign * wide}});
        }
        Links links;
        const Link hook = {0, {0, sign * chance(0, 5)}};
        taut(hook, gates, sign, links);
        double at[21] = {hook.at.y};
        for (int n = 1, i = 1; n <= 20; ++n) {
            while (links[i].s < 2 * n) ++i;
            const P2 p = links[i - 1].at, q = links[i].at;
            at[n] = p.y + (2 * n - p.x) / (q.x - p.x) * (q.y - p.y);
        }
        const auto length = [](double a, double b) { return std::hypot(2.0, b - a); };
        for (int n = 1; n <= 20; ++n) {
            const Gate& g = gates[n - 1];
            const double least = std::min(g.road.y, g.wall.y), most = std::max(g.road.y, g.wall.y);
            check(least - 1e-9 <= at[n] && at[n] <= most + 1e-9, "the chain goes through every gate", at[n]);
            if (n < 20)
                for (const double by : {-1e-4, 1e-4}) {
                    const double to = clamp(at[n] + by, least, most);
                    const double less = length(at[n - 1], at[n]) + length(at[n], at[n + 1]) - length(at[n - 1], to) - length(to, at[n + 1]);
                    check(less < 1e-9, "no shorter way", less);
                }
        }
    }
    // The arrows of a car that comes to x = `to` at 15 m/s, `side` m to the left. At x = 100 there is a corner of `degrees`
    const auto arrive = [](Drive& d, double side, double degrees, double to = 85) {
        d.road = {{0, 0, 5}, {100, 0, 5}};
        P3 p = d.road.back();
        for (int n = 1; n <= 12; ++n) {
            const double a = degrees * n / 12 * kPi / 180;
            d.road.push_back(p = {p.x + std::cos(a), p.y + std::sin(a), 5});
        }
        d.road.push_back({p.x + 400 * std::cos(degrees * kPi / 180), p.y + 400 * std::sin(degrees * kPi / 180), 5});
        d.turns = {{int(d.road.size()) - 1, 0, kRouteEnd, 0}};  // (without the list the corner would be a decision point)
        for (double x = 10; x <= to; x += 15.0 / kRate) {
            d.side = std::min(side, d.side + 0.05);
            d.tick(x);
        }
    };
    const auto beside = [](const Drive& d, double from, double to) {  // the farthest that an arrow there lies beside the route
        double most = 0;
        for (const int i : d.s.roster.order)
            if (const Arrow& a = d.s.roster.arrows[i]; !a.leaves && from <= a.station && a.station <= to) most = std::max(most, dist(a.point, d.shown().spine().at(a.station)));
        return most;
    };
    for (const double side : {4.0, 8.0}) {  // it swings wide before a right turn: the corner stays where it is
        Drive d(200);
        arrive(d, side, -90);
        check(beside(d, 88, 92) > 0.4 * side, "from the bumper", beside(d, 88, 92));
        check(beside(d, 112, 300) < 0.1, "round the corner on the route", beside(d, 112, 300));
    }
    for (const double side : {4.0, 8.0})
        for (const double degrees : {-180.0, 90.0, 180.0})
            for (const double to : {85.0, 104.0}) {  // (before the corner, and in it)
                Drive d(200);
                arrive(d, side, degrees, to);
                const Lead& l = d.s.law.lines[d.s.law.lines.n - 1].lead;
                check(l.apart > (to < 100 ? 0.9 * side : 0.1), "hooked on", l.apart);
                for (double s = l.front - 10; s < l.over() + 5; s += 0.5)
                    check(l.sign * l.aside(s) >= 0 && l.sign * l.aside(s) <= l.wall(s) + 1e-9, "between its walls, the rounded end too", l.aside(s));
            }
    Drive d(200);
    arrive(d, 4, 90);
    check(beside(d, 88, 300) < 4, "never farther beside the route than the car", beside(d, 88, 300));
    Drive near0(200);
    arrive(near0, 0.3, 0);
    check(beside(near0, 88, 300) < 0.1, "a car that weaves moves next to nothing", beside(near0, 88, 300));
}

void l5() {  // how long the chain is, at 15 m/s and hooked 4 m beside the route
    Lead l;
    l.start();
    Turns turns;
    const auto with = [&](double point) {  // a decision point so far before the front
        turns.n = 0;
        turns.add({point, 3, true});
        return l.reaches(turns, 15, 4);
    };
    turns.n = 0;
    const double whole = l.reaches(turns, 15, 4);
    near(whole, 28.72, "by the speed and the way aside", 0.01);
    check(whole < l.reaches(turns, 16, 4), "longer when faster", whole);
    near(l.reaches(turns, 1000, 4), kChainMost, "never longer than this", 0.01);
    near(with(150), whole, "a point far ahead", 0.05);
    for (double m = kMargin + whole / 2; m < 150; ++m) check(with(m) <= m - kMargin + 0.05 * whole, "it ends before the point", m);
    for (double m = 0; m < kMargin + whole / 2; ++m) near(with(m), whole / 2, "never under half", 0.08 * whole);
    near(with(-20), whole / 2 + 6, "it grows again behind it", 0.01 * whole);
    near(with(-100), whole, "until it is whole", 0.02);
    for (double m = 150, was = with(m); m > -150; m -= 0.1) {
        const double is = with(m);
        check(std::fabs(is - was) <= 0.101, "never at once", is - was);
        was = is;
    }
}

void l6() {  // the chain is on from the first tick of a line: the arrows come up once
    Drive d(200);
    for (int i = 0; i < 40; ++i) d.add(50 * i, 0);
    d.side = 3;
    const Law& law = d.s.law;
    int fades = 0, begun = 0;
    const auto run = [&](double seconds) {
        for (int n = 0; n < seconds * kRate; ++n) {
            const Ref was = d.s.law.seen;
            d.tick(100);
            begun += law.seen != was && law.lines.n == 1 && !law.changes.n;
            fades += law.fades > -kNoLimit;
        }
    };
    run(2);
    check(law.track.tracked && !fades, "a first line, 3 m beside the car", fades);
    for (P3& p : d.road) p.y = -5.7;  // another road: the car is 8.7 m beside it
    begun = 0;
    run(2);
    check(begun == 1, "another line", begun);
    check(law.track.tracked && !fades, "8.7 m beside it", fades);
    for (P3& p : d.road) p.y = 14;  // 11 m: farther than the chain is hooked on, and nearer than it is let go
    begun = 0;
    run(2);
    check(begun == 1, "another line again", begun);
    check(law.track.tracked && !fades, "a chain that was on stays on", fades);

    Drive back(200);  // out along y = 0, round, and back along y = 60: the car is set back from there to the road out, and lies on both
    back.add(0, 0);
    back.add(200, 0);
    for (int n = 1; n < 12; ++n) back.add(200 + 30 * std::sin(n * kPi / 12), 30 - 30 * std::cos(n * kPi / 12));
    back.add(200, 60);
    back.add(-200, 60);
    double most = 0;
    std::vector<P3> was(kIcons);
    std::vector<uint32_t> ids(kIcons);
    const auto drive = [&](double x, double y, double way) {
        back.in.car.forward = {way, 0};
        back.side = y;
        back.passed = 0;
        back.tick(x);
        for (const int i : back.s.roster.order) {
            const Arrow& a = back.s.roster.arrows[i];
            if (!a.leaves && ids[size_t(i)] == a.id) most = std::max(most, dist(a.point, was[size_t(i)]));
            ids[size_t(i)] = a.leaves ? 0 : a.id;
            was[size_t(i)] = a.point;
        }
    };
    for (double x = 20; x < 190; x += 0.5) drive(x, 0, 1);
    for (int n = 0; n < 12; ++n) drive(200 + 30 * std::sin(n * kPi / 12), 30 - 30 * std::cos(n * kPi / 12), 1);
    for (double x = 200; x > 150; x -= 0.5) drive(x, 60, -1);
    most = 0;
    drive(190, 0, 1);
    drive(190.5, 0, 1);
    check(most < 0.5, "set back to another stretch, no arrow leaps", most);
}

void l9() {  // the row begins where the chain would end, while the car is not hooked on
    Drive d(200);
    for (int i = 0; i < 40; ++i) d.add(50 * i, 0);
    const Law& law = d.s.law;
    const Roster& r = d.s.roster;
    double x = 100, moved = 0, leapt = 0;
    int fades = 0;
    std::vector<uint32_t> ids(kIcons);
    std::vector<P3> at(kIcons);
    const auto run = [&](double seconds, double side) {  // at 15 m/s, over to `side`
        for (int n = 0; n < seconds * kRate; ++n) {
            d.side += clamp(side - d.side, -0.1, 0.1);
            d.tick(x += 15.0 / kRate);
            fades += law.fades > -kNoLimit;
            if (law.still && d.turns.empty()) d.turns = {{int(d.road.size()) - 2, 0, 3, 1}, {int(d.road.size()) - 1, 0, kRouteEnd, 0}};  // (news on the way)
            for (const int i : r.order) {
                const Arrow& a = r.arrows[i];
                if (ids[size_t(i)] == a.id) (d.side > kHookKeep ? moved : leapt) = std::max(d.side > kHookKeep ? moved : leapt, dist(a.point, at[size_t(i)]));
                ids[size_t(i)] = a.id;
                at[size_t(i)] = a.point;
            }
        }
    };
    const auto first = [&] {  // m from the bumper to the nearest arrow of the line
        double out = kNoLimit;
        for (const int i : r.order)
            if (!r.arrows[i].leaves) out = std::min(out, r.arrows[i].station - d.s.on.place.station - d.in.car.nose);
        return out;
    };
    const double length = 43.8 * (1 + kEndRound);  // (of a chain 14 m aside at 15 m/s)
    run(2, 0);
    check(first() < 6, "at the bumper", first());
    run(5, 13);
    check(first() < 6, "13 m beside the line too", first());
    run(5, 20);
    check(!law.lines[0].leads && first() >= length - 1 && first() < length + 6, "where the chain would end", first());
    run(5, 40);
    check(first() >= length - 1 && first() < length + 6, "no farther when the car is farther off", first());
    check(moved < 1e-9, "all lie still from the moment the car is let go", moved);
    run(6, 10);
    check(!law.track.tracked && first() > 30 && first() < length, "nearer as the car comes back", first());
    run(3, 5);
    check(law.lines[0].leads && first() < 6, "hooked on, and at the bumper again", first());
    for (int n = 0; n < 40; ++n) {  // the row switched off and on faster than the arrows go, the car on its way across
        d.in.rows[0].lead = n % 2;
        run(0.05 * (n % 7 + 1), n % 4 < 2 ? 9 : 3);
    }
    d.in.rows[0].lead = true;
    run(3, 5);
    check(law.lines[0].leads && first() < 6, "and hooked on again", first());
    check(leapt < 0.2, "no arrow leaps", leapt);
    near(fades, 0, "nothing fades on the way");

    run(8, 20);  // away once more, and a turn ahead
    d.turns = {{int(std::ceil(x / 50)) + 3, 0, 3, 1}, {int(d.road.size()) - 1, 0, kRouteEnd, 0}};
    const double turn = 50.0 * d.turns[0].point;
    bool there = false;
    while (x + d.in.car.nose < turn - 1) {
        run(1.0 / kRate, 20);
        const double left = turn - x - d.in.car.nose;
        if (left < length + kMargin - 1 && left > kMargin + 4) {
            there = true;
            check(first() >= left - kMargin - 1 && first() < left - kMargin + 6, "10 m before the turn", first() - left);
        }
    }
    check(there, "the turn came near", turn);

    Drive across(200);  // a line begins beside a car that stands across it
    for (int i = 0; i < 40; ++i) across.add(50 * i, 0);
    across.in.car.forward = {0, 1};
    across.side = 2;
    for (int n = 0; n < kRate; ++n) {
        across.tick(100);
        for (const int i : across.s.roster.order) {
            const Arrow& a = across.s.roster.arrows[i];
            check(a.station > across.s.on.place.station + across.in.car.nose + kChainLeast, "nothing nearer than the chain's end, not for a tick", a.station);
        }
    }
    across.in.car.forward = {1, 0};
    for (int n = 0; n < 2 * kRate; ++n) across.tick(100);
    double nearest = kNoLimit;
    for (const int i : across.s.roster.order) nearest = std::min(nearest, across.s.roster.arrows[i].station);
    check(nearest < across.s.on.place.station + 10, "then up to the bumper", nearest);
}

void l7() {  // a corner cut short
    const auto cuts = [](const std::vector<Piece>& bend, double x, double y, double heading) {  // the car's place behind the corner, or -1
        std::vector<Piece> road = {{100, 0}};
        road.insert(road.end(), bend.begin(), bend.end());
        road.push_back({200, 0});
        const Spine l = laid(0, 0, road).spine();
        Moment now = {};
        now.at = {x, y, 5};
        now.nose = 2.5;
        now.heading = {std::cos(heading * kPi / 180), std::sin(heading * kPi / 180)};
        Place out;
        return cut(l, seenFrom(l, footFrom(l, x, now.at), now.at), now, out) ? out.station : -1.0;
    };
    // the road goes along x to 100 and round a corner
    near(cuts({{8, 90}}, 96, 9, 60), 113.6, "nearer to the road behind the corner", 0.5);
    near(cuts({{8, -90}}, 96, -9, -60), 113.6, "to the right as to the left", 0.5);
    near(cuts({{8, 90}}, 95.5, 8.5, 60), -1, "nearer to the road before it");
    near(cuts({{8, 90}}, 96, 14, -60), -1, "it goes the other way");
    near(cuts({{2, 90}}, 96.5, 2.9, 60), -1, "within a lane");
    near(cuts({{8, 90}}, 94, 14, 60), -1, "too far from the road behind it");
    near(cuts({{8, 60}}, 96.7, 11, 45), -1, "round a gentle bend the chain runs evenly");
    near(cuts({{10, 180}}, 60, 12, 120), -1, "the road behind it comes too late");
    near(cuts({{6, 90}, {14, 0}, {6, 90}}, 93.75, 13.8, 60), 117.2, "a road that is nearer still, and goes the other way, is not in its way", 0.5);
}

void l8() {  // a line that ends goes on with a bend, and lies elsewhere
    const auto turnsTight = [](double left, double radius, double degrees, double straight) {
        Pool& pool = g_state.pool;
        const Shown& to = laid(0, 0, {{40 + straight, 0}, {radius, degrees}, {200, 0}});
        const Ref fresh = pool.take(), old = pool.take();
        pool[fresh] = to;
        pool[old] = laid(1, 0, {{40, 0}});
        for (int i = 0; i < pool[old].n; ++i) pool[old].q[i].y = left;
        Whole line = {old, old, 40.0, {}, false, {}};
        return narrow(pool, line, fresh);
    };
    Drive d(200);  // (its pool)
    check(turnsTight(7.6, 4.5, 180, 20), "a U-turn round it", 0);
    check(turnsTight(-7.6, 4.5, -180, 20), "to the other side", 0);
    check(!turnsTight(-7.6, 4.5, 180, 20), "a U-turn away from it", 0);
    check(!turnsTight(2, 4.5, 180, 20), "wide enough for the way beside it", 0);
    check(!turnsTight(7.6, 30, 90, 20), "a wide bend", 0);
    check(!turnsTight(7.6, 4.5, 180, 120), "far beyond the end", 0);
}

// ---- a wall beside the road ----------------------------------------------------------------------------------------------------------------
struct Wall { double from, to, y; };          // along x, at y
std::vector<Wall> g_walls;
int g_felt = 0;
bool feelWalls(const P3& p, const P2& way, double* left, double* right) {  // (the way is nearly along x)
    ++g_felt;
    *left = *right = kFeels;
    for (const Wall& w : g_walls)
        if (w.from <= p.x && p.x <= w.to) (w.y > p.y ? *left : *right) = std::min(w.y > p.y ? *left : *right, std::fabs(w.y - p.y) / way.x);
    return true;
}
// A straight road, driven at 20 m/s with walls beside it: over the whole drive, of the arrows from 3 m to 45 m ahead of the car (they are eased in farther out)
struct Walled {
    double nearest = 1e9, farthest = 0, steps = 0, turns = 0;  // m to a wall beside it; m beside the road; m to the side in a tick; the most it turns, degrees
    double left = 0, right = 0;                                 // the farthest to each side
    int most = 0;                                               // spots felt in a tick
    double drawn = 0;                                           // the farthest beside the road that an icon was put
    double swings = 0;                                          // the most an arrow turned in a tick, degrees
};
Walled walled(const std::vector<Wall>& walls, WallPort feel = feelWalls) {
    Drive d(200);
    for (int i = 0; i < 40; ++i) d.add(50 * i, 0);
    d.feel = feel;
    g_walls = walls;
    Walled out;
    std::map<uint32_t, Lies> was;
    for (int n = 0; n < 25 * kRate; ++n) {
        const double x = n * 20.0 / kRate;
        g_felt = 0;
        d.tick(x);
        out.most = std::max(out.most, g_felt);
        for (const ModelIcons::Slot& c : d.icons.slots)
            if (c.ours) out.drawn = std::max(out.drawn, std::fabs(c.at.y));
        for (const ArrowNow& a : d.out.arrows) {
            if (a.leaves) continue;
            if (const auto it = was.find(a.id); it != was.end()) {
                out.steps = std::max(out.steps, std::fabs(a.point.y - it->second.at.y));
                out.swings = std::max(out.swings, std::fabs(turn(it->second.way, a.way)));
            }
            was[a.id] = {a.point, a.way};
            out.turns = std::max(out.turns, std::fabs(turn({1, 0}, a.way)));
            if (a.point.x < x + 3 || a.point.x > x + 45) continue;
            out.farthest = std::max(out.farthest, std::fabs(a.point.y));
            out.left = std::max(out.left, a.point.y);
            out.right = std::max(out.right, -a.point.y);
            for (const Wall& w : g_walls)
                if (w.from <= a.point.x && a.point.x <= w.to) out.nearest = std::min(out.nearest, std::fabs(w.y - a.point.y));
        }
    }
    return out;
}
void g1() {
    const double need = 1.0 + 0.3;  // (at the Size of 2)
    const Walled one = walled({{200, 320, 0.6}});
    check(one.nearest > need - 0.05, "clear of a wall on the left", one.nearest);
    near(one.right, need - 0.6, "no farther from it than it takes", 0.02);
    near(one.left, 0, "never toward it", 1e-9);
    near(one.drawn, one.right, "the icons too", 0.02);
    check(one.steps < 0.05 && one.turns < 5, "it bends gently", one.turns);
    check(one.most == 1, "one spot is felt in a tick", one.most);
    near(walled({{200, 320, -0.6}}).left, need - 0.6, "the same on the right", 0.02);
    const Walled two = walled({{200, 320, 0.6}, {200, 320, -1.0}});
    near(two.right, 0.2, "between two walls: midway", 0.02);
    near(walled({{200, 320, 1.5}, {200, 320, -2.5}}).farthest, 0, "walls that are not near", 1e-9);
    near(walled({{200, 320, 0.6}}, nullptr).farthest, 0, "a game that cannot tell", 1e-9);
    near(walled({{200, 320, 0.6}}, [](const P3&, const P2&, double*, double*) { return false; }).farthest, 0, "nothing can be told now", 1e-9);
    const Walled turn = walled({{200, 250, 0.6}, {260, 320, -0.6}});
    check(turn.nearest > need - 0.1, "a wall on the left, then one on the right", turn.nearest);
    check(turn.steps < 0.1 && turn.swings < 1, "...and it passes from one to the other smoothly", turn.swings);
    // spots at 45 m and 50 m that want it to the left, those before and behind them to the right: between them it goes no farther than they say
    Walls w;
    w.start();
    w.from = 0;
    for (int n = 8; n < 12; ++n) w.spots[Walls::slot(n)] = {n, true, false, {}, 0, 0, 0, n == 9 || n == 10 ? 1.75 : -1.75};
    double most = 0;
    for (double s = 40; s <= 55; s += 0.1) most = std::max(most, std::fabs(w.aside(s)));
    near(most, 1.75, "between two spots no farther aside than at them", 1e-9);
}
// Walls that were there: the car goes back, the line turns where it was felt, the game can tell no more
void g2() {
    Drive d(200);
    for (int i = 0; i < 40; ++i) d.add(50 * i, 0);
    d.feel = feelWalls;
    g_walls = {{200, 320, 0.01}};
    std::map<uint32_t, double> was;
    double steps = 0, aside = 0;
    const auto tick = [&](double x) {
        g_felt = 0;
        d.tick(x);
        aside = 0;
        for (const ArrowNow& a : d.out.arrows) {
            if (a.leaves) continue;
            if (const auto it = was.find(a.id); it != was.end()) steps = std::max(steps, std::fabs(a.point.y - it->second));
            was[a.id] = a.point.y;
            aside = std::max(aside, std::fabs(a.point.y));
        }
    };
    for (int n = 0; n < 8 * kRate; ++n) tick(150);
    near(aside, 1.29, "beside the wall", 0.02);
    check(g_felt == 0, "what was felt is not asked again", g_felt);
    Walls::Spot* there = nullptr;
    for (Walls::Spot& s : d.s.walls.spots)
        if (s.used && s.felt && s.lies.at.x > 205 && s.lies.at.x < 215) there = &s;
    check(there != nullptr, "a spot at 210 m", 0);
    if (!there) return;
    there->lies.way = {std::cos(0.2), std::sin(0.2)};
    tick(150);
    check(g_felt == 1, "the line points otherwise there: felt again", g_felt);
    there->lies.at.z += 1;
    tick(150);
    check(g_felt == 1, "...or lies higher", g_felt);
    for (int n = 0; n < 5 * kRate; ++n) tick(150);
    steps = 0;
    for (int n = 0; n < 12 * kRate; ++n) tick(150 - 10.0 * n / kRate);
    check(steps < 0.04, "going back, no arrow jumps", steps);
    for (int n = 0; n < 12 * kRate; ++n) tick(30 + 10.0 * n / kRate);
    d.feel = nullptr;
    for (int n = 0; n < 5 * kRate; ++n) tick(150);
    near(aside, 0, "the game can tell no more: back to the line", 1e-3);
    check(steps < 0.11, "...without a jump", steps);  // (1.29 m, eased from a standstill: 0.103)
}

// ---- how far a changed route is judged ------------------------------------------------------------------------------------------------------
void b12() {
    for (const bool with : {false, true}) {
        Drive d(100);
        for (Rows& r : d.in.rows) r.turnsOnly = with;
        for (int i = 0; i < 100; ++i) d.add(10 * i, 0);
        for (int i = 0; i < 5; ++i) d.tick(1 + 0.1 * i);
        for (int i = 31; i < 100; ++i) d.road[size_t(i)] = {300, 10.0 * (i - 30), 5};  // 200 m beyond the reach it goes another way
        d.tick(2);
        const News* const same = d.out.news.find(What::sameRoad);
        check(same && same->parts == with, "a new tail 200 m beyond the reach is seen", with);
    }
}

#if LINE_TRIP
// ---- the tripwire ------------------------------------------------------------------------------------------------------------------------
// What it says, and how often
void p1() {
    Drive d(200);
    for (int i = 0; i < 40; ++i) d.add(50 * i, 0);
    const auto said = [&](double aside) {
        d.tick(1);
        Arrow& a = d.s.roster.arrows[d.s.roster.order[1]];
        a.point.y += aside;
        return watch(d.s, d.out);
    };
    for (int n = 0; n < kRate; ++n) check(said(0).bound == Bound::none, "it is silent", n);
    const Trip trip = said(0.5);
    check(trip.bound == Bound::outside, "an arrow beside the line", int(trip.bound));
    near(trip.value, 0.5, "how far");
    near(trip.k, 2, "which one");
    near(trip.ahead, 10 - 1 - 2.5, "how far from the car's front");
    int spoke = 0;
    for (int n = 0; n < 45 * kRate; ++n) spoke += said(0.5).bound != Bound::none;
    near(spoke, 1, "once in 30 s");
}
void p2() {  // gaps on purpose are none to it, others are
    for (int n = 0; n < 4; ++n) {
        Drive d(200);
        for (Rows& r : d.in.rows) r = turnRows(3, n & 1);
        for (int i = 0; i < 12; ++i) d.add(10 * i, 0);
        for (int i = 1; i < 60; ++i) d.add(110, 10 * i);
        double x = 1;
        for (int i = 0; i < 2 * kRate; ++i) {
            d.tick(x += 0.2);
            check(watch(d.s, d.out).bound == Bound::none, "it is silent", i);
        }
        Roster& r = d.s.roster;
        const int gone = r.order[3];  // one in the middle, which is made again
        r.arrows[gone].id = 0;
        r.order.cut(3);
        if (n & 2) d.s.trip.last[gone].id = 0;  // (as if there had been none: that one is made is said too, not only that one went)
        d.tick(x);
        const Trip trip = watch(d.s, d.out);
        check(trip.bound == Bound::inside, "an arrow gone or made between two that were there", int(trip.bound));
    }
}
// The car drives 4 m beside a road that begins ahead of it. Then the game moves the road far ahead, so that a change is booked and the line becomes
// an older one, and with `before` it puts road before the first point, which comes from another side. Behind that tick the engine is given a
// fault at the arrow at station s: it lies `farther` off, or the older line goes through the same places there and heads `turns` radians elsewhere
Trip atFirst(bool before, double s, double farther, double turns) {
    Drive d(200);
    for (int i = 0; i < 50; ++i) d.add(20 + 10 * i, -4);
    double x = 5;
    for (int i = 0; i < 2 * kRate; ++i) {
        d.tick(x += 0.05);
        check(watch(d.s, d.out).bound == Bound::none, "it is silent before", i);
    }
    for (size_t i = 12; i < d.road.size(); ++i) d.road[i].y -= 1;
    if (before) d.road.insert(d.road.begin(), {{0, -4.8, 5}, {10, -4.4, 5}});
    d.tick(x += 0.05);
    Law& law = d.s.law;
    const auto is = std::find_if(d.s.roster.order.begin(), d.s.roster.order.end(), [&](int i) { return d.s.roster.arrows[i].station == s; });
    Arrow& a = d.s.roster.arrows[*is];
    if (turns)
        for (int n = 0; n < law.lines.n - 1; ++n) {
            const Ref own = d.s.pool.take();
            Shown& line = d.s.pool[own];
            line = d.s.pool[law.lines[n].shown];
            line.serial = own.serial;
            const int i = int(s) - line.lo;
            line.q[i + 1].y += turns;
            if (i) line.q[i - 1].y -= turns;
            law.lines[n].shown = own;
            a.point = law.pose(s).at;
        }
    a.point.x -= farther;
    const double moved = dist(a.point, d.s.trip.last[*is].point);
    check(moved > 1.3 * kTripTick, "the arrow moves", moved);
    return watch(d.s, d.out);
}
void p3() {  // an arrow on the first station of an older line, in the tick in which road is put before it
    const auto speaks = [](const Trip& trip, int k, double by, const char* what) {
        check(trip.bound == Bound::tick && trip.k == k, what, int(trip.bound));
        near(trip.value, by, "by how much", 0.002);
    };
    check(atFirst(true, 0, 0, 0).bound == Bound::none, "what the turn of its direction explains", 0);
    speaks(atFirst(true, 0, 0.03, 0), 0, 0.03, "more than that is a break");
    speaks(atFirst(true, 5, 0.04, 0), 1, 0.04, "an arrow beyond it may not move");
    speaks(atFirst(true, 5, 0, 0.03), 1, 0.035, "and the line may not turn there");
    speaks(atFirst(false, 0, 0, 0.03), 0, 0.071, "nor at its first station, when no road was put before it");
}
#endif

// ---- the hints ------------------------------------------------------------------------------------------------------------------------------
// The car drives along y = 0; the route goes on to x = 1000 and comes back beside it, at y = `back` and `up` m higher
struct Preview {
    Drive d;
    Hints h;
    ModelIcons icons;
    WholeRoute whole;
    double x = 100;
    int pulses = 0;
    explicit Preview(double reach, double back = 12, double up = 0, double turn = 1000) : d(reach) {
        h.start();
        icons.fresh();
        for (Rows& r : d.in.rows) r.hintsWithin = 60, r.pulse = kPulseSpeed;
        for (double at = 0; at <= turn; at += 20) d.add(at, 0);
        for (double at = turn; at >= -400; at -= 20) d.add(at, back, 5 + up);
    }
    void tick(double by = 0) {
        d.tick(x += by);
        whole.ok = true;
        whole.n = int(d.road.size()) - d.passed;
        std::copy_n(d.road.begin() + d.passed, whole.n, whole.points);
        static int asked;
        const uint32_t before = h.ids;
        asked = 0;
        h.tick(d.s, d.in, h.looks(d.s, d.in) ? &whole : nullptr, [](double, double, double, double*, double*, double*) { return ++asked, false; }, icons);
        check(d.s.heights.probes + asked <= kProbesMost, "one allowance of probes for the arrows and the hints", d.s.heights.probes + asked);
        for (int i = 0; i < h.drawer.arrows.n; ++i) {
            const auto& a = h.drawer.arrows.at[i];
            check(!a.pulse || a.id <= before, "no pulse as it comes", a.id);
            pulses += a.pulse;
        }
        check(h.drawer.icons == out(true), "an icon for each hint that shows", h.drawer.icons - out(true));
    }
    void run(double seconds, double by = 0) {
        for (int n = 0; n < seconds * kRate; ++n) tick(by);
    }
    int out(bool all = false) const {
        int n = 0;
        for (const Hint& a : h.hints) n += a.id && (all || !a.leaves);
        return n;
    }
};
void h1() {  // where they lie; they stay there while the car drives and the game takes points off
    Preview p(200);
    p.run(2);
    near(p.h.gap, 6.4, "a Route Preview of 60 m: 6.4 m apart");
    check(p.out() == 25 || p.out() == 26, "as many as the stretch takes", p.out());
    std::vector<Hint> were(p.h.hints, p.h.hints + kHintRecords);
    uint32_t last = 0;
    for (int n = 0; n < 20 * kRate; ++n) {
        p.tick(0.4);
        for (int i = 0; i < kHintRecords; ++i) {
            const Hint &a = p.h.hints[i], &was = were[size_t(i)];
            if (!a.id) continue;
            last = std::max(last, a.id);
            near(a.point.y, 12, "on the other side of the road", 0.001);
            near(a.way.x, -1, "the way the route runs there", 0.001);
            check(a.step <= 8, "half as strong as an arrow", a.step);
            check(a.off <= 80, "near the car", a.off);
            if (was.id == a.id) check(dist(was.point, a.point) == 0, "it never moves", dist(was.point, a.point));
            else check(a.step < 8 || n < 5, "it comes from afar", a.step);
            for (const Hint& b : p.h.hints)
                if (b.id && b.id != a.id && !a.leaves && !b.leaves)
                    near(std::remainder(a.point.x - b.point.x, 6.4), 0, "all on one grid", 0.01);
        }
        std::copy_n(p.h.hints, kHintRecords, were.begin());
    }
    check(last > 90, "new ones come as the car drives on", last);
    check(p.pulses > 100, "they pulse", p.pulses);
    check(p.out() >= 24, "and none is missing", p.out());
}
void h2() {  // the level, and the row
    Preview above(200, 12, 5);
    above.run(1);
    check(!above.out(true), "none on a road 5 m higher", above.out(true));
    Preview p(200, 12, 3.2);  // (the car's middle is 1.27 m over its road)
    p.run(1);
    const int all = p.out();
    check(all > 20, "a road less than 2 m over the car", all);
    for (P3& at : p.d.road) at.z += at.y > 0 ? 0.5 : 0;
    p.run(1);
    check(p.out() == all, "it stays up to 3 m", p.out());
    for (Rows& r : p.d.in.rows) r.hintsWithin = 0;
    p.tick();
    check(!p.out() && p.out(true) == all, "switched off they fade", p.out(true));
    p.run(0.35);
    check(!p.out(true) && !p.icons.used(), "and are gone", p.out(true));
    for (const double within : {20.0, 60.0, 150.0}) {
        for (Rows& r : p.d.in.rows) r.hintsWithin = within;
        p.tick();
        near(p.h.gap, within == 20 ? 5 : within == 60 ? 6.4 : 13.6, "how far apart");
    }
}
void h3() {  // another road, no road, and a route that cannot be read for a moment
    Preview p(200);
    p.run(2);
    const uint32_t before = p.h.ids;
    for (P3& at : p.d.road) at.y += at.y > 0 ? 4 : 0;
    p.run(0.25);
    check(!p.out() || p.h.ids > before, "the old ones fade", p.out());
    p.run(1);
    for (const Hint& a : p.h.hints)
        if (a.id) near(a.point.y, 16, "the new ones lie on the new road", 0.001);
    const int all = p.out();
    const auto blind = [&](double seconds) {
        for (int n = 0; n < seconds * kRate; ++n) {
            p.d.tick(p.x);
            p.whole.ok = false;
            p.h.tick(p.d.s, p.d.in, p.h.looks(p.d.s, p.d.in) ? &p.whole : nullptr, noGround, p.icons);
        }
    };
    blind(1.5);
    check(p.out() == all, "it cannot be read for a moment: they stay", p.out());
    blind(1);
    check(!p.out(true), "for longer: they go", p.out(true));
}
void h6() {  // of two later roads the one that has them keeps them, until the other is 5 m nearer
    Preview p(200);
    const size_t first = p.d.road.size();
    for (double at = -400; at <= 1000; at += 20) p.d.add(at, 17, 5);
    for (Rows& r : p.d.in.rows) r.hintsWithin = 150;
    p.run(1);
    for (const double y : {8.0, 6.0}) {
        for (size_t i = first; i < p.d.road.size(); ++i) p.d.road[i].y = y;
        p.run(1);
        check(p.out() > 20, "they are out", p.out());
        for (const Hint& a : p.h.hints)
            if (a.id && !a.leaves) near(a.point.y, y == 8 ? 12 : 6, "the road they lie on", 0.01);
    }
}
void h4() {  // the arrows come first
    Preview p(200, 12, 0, 180);  // the route comes back where the arrows still lie
    for (int n = 0; n < 4 * kRate; ++n) {
        p.tick(n > kRate ? 0.2 : 0);
        if (n == kRate) check(p.out() > 3, "beyond them there are some", p.out());
        for (const Hint& a : p.h.hints)
            for (const Arrow& b : p.d.s.roster.arrows)
                if (a.id && !a.leaves && b.id && !b.leaves) check(dist(a.point, b.point) > 2, "none among the arrows", dist(a.point, b.point));
    }
    check(!p.out(), "the arrows have taken all of it", p.out());
    Preview r(200);  // the game's new route goes over to where the hints lie; they are 13.6 m apart, the arrows 10
    for (Rows& rows : r.d.in.rows) rows.spacing = 10, rows.hintsWithin = 150;
    r.run(2);
    for (P3& of : r.d.road) of.y = of.x > 140 ? 12 : of.y;
    r.run(1.5);
    check(r.out() > 5, "some are left where the arrows are not", r.out());
    for (const Hint& a : r.h.hints)
        if (a.id && !a.leaves) check(!Hints::beside(r.d.s, r.d.in, a.point), "none between two arrows", a.point.x);
    Preview q(200);
    q.run(2);
    q.d.in.icons = kIcons - kSpare - q.d.s.roster.order.n - 5;
    q.run(1);
    check(q.out(true) == 5, "as many as there are icons for", q.out(true));
    for (const Hint& a : q.h.hints)
        if (a.id) check(a.off < 40, "the nearest ones", a.off);
    q.d.in.icons = kIcons;
    q.tick();
    check(!q.out(true), "none left for them", q.out(true));
}
void h5() {  // the pulse
    Preview p(200);
    for (Rows& r : p.d.in.rows) r.pulse = kPulseSteady;
    p.run(3);
    const int were = p.icons.calls[ModelIcons::kPulse], all = p.out();
    p.run(2);
    check(p.icons.calls[ModelIcons::kPulse] - were == 2 * all, "each one once a second", p.icons.calls[ModelIcons::kPulse] - were);
    // as an arrow would, so far along the route
    for (const Hint& a : p.h.hints)
        if (a.id) near(a.station - p.d.s.on.place.station, 2012 - p.x - a.point.x, "its place in the wave", 2.5);
}

struct Test { const char* name; void (*run)(); };
const Test kTests[] = {
#if LINE_TRIP
    {"P1", p1}, {"P2", p2}, {"P3", p3},
#endif
    {"W1", w1}, {"W2", w2}, {"W3", w3}, {"W4", w4}, {"W5", w5}, {"W6", w6}, {"W7", w7}, {"W8", w8}, {"W9", w9}, {"W10", w10}, {"W11", w11},
    {"W12", w12}, {"W13", w13}, {"W14", w14}, {"W15", w15}, {"W16", w16}, {"D1", d1}, {"D2", d2}, {"D4", d4}, {"D5", d5}, {"D6", d6},
    {"D7", d7}, {"D8", d8}, {"D9", d9}, {"D10", d10}, {"D11", d11}, {"D12", d12}, {"D13", d13}, {"D14", d14}, {"D15", d15}, {"D16", d16},
    {"D21", d21}, {"D22", d22}, {"D23", d23}, {"B1", b1}, {"B2", b2}, {"B3", b3}, {"B4", b4}, {"B5", b5}, {"B6", b6}, {"B7", b7}, {"B8", b8},
    {"B9", b9}, {"B10", b10}, {"B11", b11}, {"B12", b12}, {"R1", r1}, {"R2", r2},
    {"V1", v1}, {"V2", v2}, {"V3", v3}, {"V4", v4}, {"V5", v5}, {"V6", v6},
    {"L1", l1}, {"L2", l2}, {"L3", l3}, {"L4", l4}, {"L5", l5}, {"L6", l6}, {"L7", l7}, {"L8", l8}, {"L9", l9}, {"G1", g1}, {"G2", g2}, {"H1", h1}, {"H2", h2}, {"H3", h3}, {"H4", h4}, {"H5", h5}, {"H6", h6},
    {"T1", t1}, {"T2", t2}, {"T3", t3}, {"T4", t4}, {"T5", t5}, {"T6", t6}, {"T7", t7}, {"T8", t8}, {"T9", t9}};

}  // namespace

int main(int argc, char** argv) {
    int ran = 0;
    for (const Test& t : kTests) {
        bool asked = argc < 2;
        for (int i = 1; i < argc; ++i) asked = asked || std::string(argv[i]) == t.name;
        if (!asked) continue;
        g_test = t.name;
        t.run();
        ++ran;
    }
    if (g_failed || !ran) {
        std::printf("FAILED: %d of %d checks\n", g_failed, g_checks);
        return 1;
    }
    std::printf("ok %d tests, %d checks\n", ran, g_checks);
    return 0;
}
