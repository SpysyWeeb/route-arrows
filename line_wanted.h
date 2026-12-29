// Wanted: is the line shown? It answers with one number, `presence`, from 0 (hidden) to 1 (shown). The strength of an arrow takes it as one
// of its ramps.
//
//     a reason to hide    the line's own: there is none, it sleeps, its road ended or was not seen for too long
//                         the rows' of its kind: Show Arrows is off, on foot with Only In A Vehicle, stood long enough for Fade When Stopped
//     the ramp            a new goal, or a quicker way to the same one, starts from where presence is: it turns round there
//     standing still      the watch starts anew when the car leaves a circle round where it began, and with everything that is news to the
//                         driver: a new route, a row that was set, the end of a pause
//
// Hidden, the line, the law and the row of arrows go on: so the line is right when it comes back.
#pragma once

#include "line_road.h"

namespace line {

constexpr double kShowOver = 0.3;                      // s for the whole way up, whatever the reason
constexpr double kHideQuick = 0.3, kHideCalm = 1.0;    // s for the whole way down: when there is nothing to show; when it can take its time
constexpr double kStandRoom = 1.5;                     // m, flat: a car that stays so near to where its standing began stands still
constexpr double kRouteMoved = 10.0;                   // m, flat: a route whose end lies farther from where it lay is a new one

struct Rows {                    // the menu's rows of one kind of route
    bool arrows, vehicleOnly;
    int32_t colour, pulse;
    bool lead;                   // Lead Me Back
    int32_t lane;                // Lane Changes: 0 Wave, 1 Smooth, 2 Quick
    double size, reach, tilt, spacing, hintsWithin, stoppedAfter;
    double transparency, thickness;  // percent; so many times the game's own
    int32_t wider;                // Wider On Straights: so many times, 0: Off
    bool turnsOnly;               // Only At Turns
};

enum class Why : uint8_t {       // why the line is hidden, or on its way there. The first five are also the state of the Route keeper's line
    shown, noLine, coastOver, arrived, asleep, switchedOff, onFoot, stopped
};

template <class OnLine>
Why stateOf(const Keeper<OnLine>& keeper) {
    if (!keeper.there) return Why::noLine;
    if (keeper.asleep) return Why::asleep;
    if (!keeper.gap.on || keeper.gap.falls == 0) return Why::shown;
    return keeper.gap.falls <= kFallArrived ? Why::arrived : Why::coastOver;
}

struct Wanted {
    double goal, was, began, over;  // the ramp: from `was` at `began`; `over` is how long it takes for the whole way from 0 to 1
    bool watches;                   // the watch for standing still runs, since and round:
    double since;
    P3 at;
    bool ended;                     // the line had an end in the last tick, at:
    P3 end;
    Why why;

    void start() {
        goal = was = began = 0.0;
        over = kHideQuick;
        watches = ended = false;
        why = Why::noLine;
    }

    // Is it another route to the driver? Another line, one that was asleep, or one whose end lies elsewhere than in the last tick
    template <class OnLine>
    bool isNew(const Keeper<OnLine>& keeper) {
        bool out = false;
        for (const News& n : keeper.news)
            out = out || n.what == What::first || n.what == What::replaced || (n.what == What::back && n.asleep);
        const bool ends = keeper.there && keeper.line.ends;
        if (ends && ended && dist(keeper.line.end, end) > kRouteMoved) out = true;
        ended = ends;
        end = keeper.line.end;
        return out && !planted(kRouteUntold);
    }

    double presence(double now) const {
        const double way = goal - was;
        return way == 0 ? goal : was + way * std::min(1.0, (now - began) / (over * std::fabs(way)));
    }
    bool hidden(double now) const { return goal == 0 && presence(now) == 0; }

    void go(double to, double takes, double now) {
        const double is = presence(now);
        if (to == goal && !(takes < over && is != goal)) return;
        goal = to;
        was = is;
        began = now;
        over = takes;
    }

    // Once a tick that is not held. line: stateOf() the Route keeper. rows: those of the line's kind. resumed: the first tick after a pause
    // or a gap. touched: a row of any kind was set
    void tick(const Moment& now, Why line, const Rows& rows, bool resumed, bool newRoute, bool touched) {
        if (resumed || newRoute || touched || !watches || dist(now.at, at) > kStandRoom) {
            watches = true;
            at = now.at;
            since = now.t;
        }
        why = Why::shown;
        double takes = kShowOver;
        const auto hide = [&](bool is, Why reason, double way) {
            if (!is || (why != Why::shown && way >= takes)) return;  // (of two reasons the quicker one)
            why = reason;
            takes = way;
        };
        hide(line != Why::shown, line, line == Why::coastOver ? kHideCalm : kHideQuick);
        hide(!rows.arrows, Why::switchedOff, kHideQuick);
        hide(now.onFoot && rows.vehicleOnly, Why::onFoot, kHideCalm);
        hide(rows.stoppedAfter > 0 && now.t - since >= rows.stoppedAfter, Why::stopped, kHideCalm);
        go(why == Why::shown ? 1.0 : 0.0, takes, now.t);
    }
};

}  // namespace line
