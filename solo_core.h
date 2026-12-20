// Route Arrows: the parts of the plugin's menu and settings that need neither Windows nor the game: the kinds of route,
// each with its own values; the rows' values and choices; which changes a new kind of route brings; the menu and its
// tabs; RouteArrows.ini; the menu key; the rule for a controller's buttons in the open menu; what the menu names for
// the input used last; the rule for the notice to players who also run Kerosene; and the small timers of the menu's
// keys, the guard and the saving. So they can be tested natively. Plain C++17.
#pragma once
#include "probe_core.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

namespace solo {

// ---- the kinds of route ---------------------------------------------------------------------------------------------
// The kinds of route the arrows follow, each with its own values: the route to the waypoint, a mission's and a race's.
// The menu's arrow tabs, RouteArrows.ini's sections and the arrows all count them in this order.
enum RouteKind { kRouteWaypoint, kRouteMission, kRouteRace, kRouteKinds };
// A kind's names: its tab's, which is also its section's in RouteArrows.ini; that section's header line; and the State
// text's for its route ("Mission route: 48 arrows").
struct KindNames { const char* tab; const char* header; const char* route; };
inline const KindNames kKindNames[kRouteKinds] = {
    {"Waypoint", "[Waypoint]", "Waypoint"}, {"Missions", "[Missions]", "Mission"}, {"Races", "[Races]", "Race"}};
inline bool kindValid(int kind) { return kind >= 0 && kind < kRouteKinds; }

// ---- the rows' values ---------------------------------------------------------------------------------------------------
// The Lane Changes row's choices, in its order: what the arrows do when the car changes lanes. Lead Me Back bends the
// line of arrows towards the car over the stretch nearest it, so that the first few lead from it onto the route
// (probe::nudgeStep, probe::nudgeLine); with each of the first two the arrows slide as a domino when their line moves
// (probe::kSlideDomino), with Slow Shift after a wait and slower (probe::kSlideCalm).
enum LaneChoice { kLaneLead, kLaneQuick, kLaneSlow, kLaneChoices };
inline const char* const kLaneLabels[kLaneChoices] = {"Lead Me Back", "Quick Shift", "Slow Shift"};
// The Pulse row's choices, in its order (probe::Wave). Follows Music runs the wave in time with the music's beat
// (probe::waveToBeat), and as Follows Speed while there is none.
enum PulseChoice { kPulseOff, kPulseSteady, kPulseSpeed, kPulseMusic, kPulseChoices };
inline const char* const kPulseLabels[kPulseChoices] = {"Off", "Steady", "Follows Speed", "Follows Music"};
// The Style row's choices (local, not upstream): the arrows as the game draws them, or a line made of them, each
// stretched along the route to reach the next and narrowed to the Line Width row's width (probe::lineScale).
enum StyleChoice { kStyleArrows, kStyleLine, kStyleChoices };
inline const char* const kStyleLabels[kStyleChoices] = {"Arrows", "Line"};
// The Beat Colours row's choices: with a beat, the colour steps through kBeatColourOrder at each of the wave's periods
// (one to four beats, probe::beatsAWave) or at each bar's first beat. Off keeps the Colour row's colour. Sweep (on the
// music heard): at each onset the next colour runs out from the car with its swell, and the whole line takes it once
// the swell has passed its far end.
// Wave (local, only on the music heard): at each onset the next colour runs out from the car along the route and each
// piece it comes to keeps it, so a wave of colour goes up the line at each beat.
enum BeatColourChoice { kBeatColoursOff, kBeatColoursWave, kBeatColoursBar, kBeatColoursSweep, kBeatColoursRoll, kBeatColourChoices };
inline const char* const kBeatColourLabels[kBeatColourChoices] = {"Off", "Every Wave", "Every Bar", "Sweep", "Wave"};
// The Opacity row (after SpysyWeeb/route-arrows PR #4): percent of the arrows' full strength. The game multiplies what
// shows of each chevron by its strength, which fades set as the step's share of full brightness and this row scales.
constexpr int kOpacityLeast = 10, kOpacityMost = 100, kOpacityStep = 10;
inline float opacityShare(int percent) { return float(std::min(std::max(percent, 0), 100)) / 100.f; }
// The presets round the colour wheel (probe::kIconPresets' places): Red, Orange, Yellow, Green, Route Blue, Blue,
// Purple, Pink. White and Race Pink are left out.
inline const int kBeatColourOrder[] = {4, 3, 2, 8, 0, 7, 6, 5};
// The colour after `current` in kBeatColourOrder; from a colour not in it, the first.
inline int nextBeatColour(int current) {
    const int n = int(sizeof kBeatColourOrder / sizeof kBeatColourOrder[0]);
    for (int i = 0; i < n; ++i)
        if (kBeatColourOrder[i] == current) return kBeatColourOrder[(i + 1) % n];
    return kBeatColourOrder[0];
}
// On the music heard, the colour an onset turns the arrows to, from the music's tone as it sounded (probe::Onset: 0
// dark, 1 bright) and its strength. kBeatColourOrder runs from warm to cool, so the tone has a home colour along it:
// dark (bass, a quiet verse) Red and Orange, bright (hi-hats, a full chorus) Blue, Purple and Pink. A colour holds
// while the tone stays within a quarter step beyond its share; else it goes one step towards the home colour (so a
// change in the music runs through the colours between). At home, an accent (strength kColourAccent or more) steps to
// the neighbour on the side the tone leans to, and the next onset in that range keeps it. From a colour not in the
// order (the Colour row's, the game's own), straight to the home colour.
constexpr float kColourAccent = 0.85f;
inline int musicBeatColour(int current, float tone, float strength) {
    const int n = int(sizeof kBeatColourOrder / sizeof kBeatColourOrder[0]);
    const float t = std::min(std::max(tone, 0.f), 1.f);
    const int home = std::min(int(t * n), n - 1);
    int at = -1;
    for (int i = 0; i < n; ++i)
        if (kBeatColourOrder[i] == current) at = i;
    if (at < 0) return kBeatColourOrder[home];
    if (t >= (at - 0.25f) / n && t <= (at + 1.25f) / n) {
        if (strength < kColourAccent) return current;
        const int side = t >= (at + 0.5f) / n ? 1 : -1;
        return kBeatColourOrder[std::min(std::max(at + side, 0), n - 1)];
    }
    return kBeatColourOrder[at + (home > at ? 1 : -1)];
}

// One kind's values: the rows', kept between sessions in RouteArrows.ini. Each row's setter stores its value (the
// start hands it the ini's) and marks what the tick has to do about it; nothing else writes them but resetState, at
// the start. A default here is the row's own, the waypoint's route's where the kinds' differ (rowDefault).
struct Settings {
    bool arrows = true;                       // Show Arrows
    int colour = 0;                           // Colour: an index into probe::kIconPresets, Route Blue first
    float size = probe::kChevronSizeDefault;  // Size
    int tilt = 0;                             // Tilt: degrees the arrows lean back, tip up
    int pulse = kPulseMusic;                  // Pulse: a PulseChoice
    int reach = probe::kArrowReachDefault;    // Draw Distance: metres along the route
    int spacing = 5;                          // Spacing: metres along the route
    int lane = kLaneLead;                     // Lane Changes: a LaneChoice
    int hintsWithin = probe::kNearWithinDefault;  // Route Preview: metres (0: off)
    bool vehicleOnly = true;                      // Only In A Vehicle
    int stoppedAfter = probe::kIdleAfterDefault;  // Fade When Stopped: seconds (0: off)
    int style = kStyleArrows;                     // Style: a StyleChoice
    float lineWidth = float(probe::kLineWidthDefault);  // Line Width: metres
    int beatColours = kBeatColoursOff;            // Beat Colours: a BeatColourChoice
    int swell = probe::kLineSwellDefault;         // Swell: percent the pulse widens the Line by (0: not at all)
    int sensitivity = probe::kEarSensitivityDefault;  // Sensitivity: percent; how readily the music's onsets are heard
    int opacity = kOpacityMost;                   // Opacity: percent of full strength
};
// The rows' steps: what one press changes.
constexpr float kSizeStep = 0.5f;
constexpr double kLineWidthStep = 0.05;
constexpr int kSwellStep = 50, kSensitivityStep = 25;
constexpr int kReachStep = 10, kSpacingStep = 1, kTiltStep = 5, kHintsStep = 10, kStoppedStep = 2;

// ---- the rows -----------------------------------------------------------------------------------------------------------
// The rows, the same in each arrow tab, in its order; their labels are RouteArrows.ini's keys. A row's value is kept
// as its position, a whole number from 0: a switch's 0 is Off, a list's is its first choice, a number's is its least
// value, and a number with an Off's (kNumberOff) is Off, its 1 the least value. Stepping, clamping and wrapping are
// then exact, a value can never lie between two steps, and the menu, the ini and the setters all speak of the same
// thing. Every range, step, choice and default in the table comes from the arrows' own constants (probe_core.h), the
// steps above and Settings, never typed again.
enum RowId { kRowArrows, kRowColour, kRowSize, kRowTilt, kRowPulse, kRowDistance, kRowSpacing, kRowLane, kRowHints,
             kRowVehicleOnly, kRowFadeStopped, kRowStyle, kRowOpacity, kRowLineWidth, kRowSwell, kRowSensitivity,
             kRowBeatColours, kRowCount };
enum RowKind { kSwitch, kList, kNumber, kNumberOff };
enum Section { kSecTop, kSecLook, kSecWhere, kSecWhen, kSecLine };
struct Row {
    const char* label;   // the menu's label and the ini's key
    RowKind kind;
    Section section;
    int count;           // its positions: 2, a list's choices, a number's values (and Off, for kNumberOff)
    int def;             // the default's position, every kind's but where rowDefault says otherwise
    double lo, step;     // a number's least value (at position 0; 1 for kNumberOff), and from one position to the next
    int decimals;        // a number's decimals as shown and written
    const char* unit;    // what the menu shows after a number: "", " m", the degree sign
    const char* note;    // the ini's comment for it
};

// A switch's two positions, as the menu shows them and the ini holds them.
inline const char* const kSwitchLabels[2] = {"Off", "On"};
constexpr int kTiltLeast = 0;  // the Tilt row's least, flat on the road
// The position of a number's value on its steps, the nearest one, a half going up; and how many positions a number has
// from its least value to its most.
constexpr int positionOf(double value, double lo, double step) { return int((value - lo) / step + 0.5); }
constexpr int positionsIn(double lo, double most, double step) { return positionOf(most, lo, step) + 1; }
// The same for a number with an Off (kNumberOff), whose position 0 is Off: its values come one position later.
constexpr int positionOfOn(double value, double lo, double step) { return positionOf(value, lo, step) + 1; }
constexpr int positionsWithOff(double lo, double most, double step) { return positionsIn(lo, most, step) + 1; }

// Switches and lists count their positions from 0 in steps of 1, so that rowNumber gives their position.
inline const Row kRows[kRowCount] = {
    {"Show Arrows", kSwitch, kSecTop, 2, Settings{}.arrows, 0, 1, 0, "",
     "Lays arrows on the road along this kind of route. On or Off."},
    {"Colour", kList, kSecLook, probe::kIconPresetCount, Settings{}.colour, 0, 1, 0, "",
     "The arrows' colour: Route Blue, White, Yellow, Orange, Red, Pink, Purple, Blue, Green or Race Pink."},
    {"Size", kNumber, kSecLook, positionsIn(probe::kChevronSizeLeast, probe::kChevronSizeMost, kSizeStep),
     positionOf(Settings{}.size, probe::kChevronSizeLeast, kSizeStep), probe::kChevronSizeLeast, kSizeStep, 1, "",
     "How big each arrow is: 1.0 to 5.0 in steps of 0.5."},
    {"Tilt", kNumber, kSecLook, positionsIn(kTiltLeast, probe::kChevronTiltMost, kTiltStep),
     positionOf(Settings{}.tilt, kTiltLeast, kTiltStep), kTiltLeast, kTiltStep, 0, "\xC2\xB0",
     "How far the arrows lean back towards you, in degrees: 0 to 80 in steps of 5."},
    {"Pulse", kList, kSecLook, kPulseChoices, Settings{}.pulse, 0, 1, 0, "",
     "The wave the arrows pulse in: Off, Steady, Follows Speed or Follows Music."},
    {"Draw Distance", kNumber, kSecWhere, positionsIn(probe::kArrowReachLeast, probe::kArrowReachMost, kReachStep),
     positionOf(Settings{}.reach, probe::kArrowReachLeast, kReachStep), probe::kArrowReachLeast, kReachStep, 0, " m",
     "How far ahead the arrows reach, in metres: 50 to 600 in steps of 10."},
    {"Spacing", kNumber, kSecWhere, positionsIn(probe::kArrowSpacingLeast, probe::kArrowSpacingMost, kSpacingStep),
     positionOf(Settings{}.spacing, probe::kArrowSpacingLeast, kSpacingStep), probe::kArrowSpacingLeast, kSpacingStep,
     0, " m", "The gap between two arrows, in metres: 3 to 10."},
    {"Lane Changes", kList, kSecWhere, kLaneChoices, Settings{}.lane, 0, 1, 0, "",
     "What the arrows do when you change lanes: Lead Me Back, Quick Shift or Slow Shift."},
    {"Route Preview", kNumberOff, kSecWhere,
     positionsWithOff(probe::kNearWithinLeast, probe::kNearWithinMost, kHintsStep),
     positionOfOn(Settings{}.hintsWithin, probe::kNearWithinLeast, kHintsStep), probe::kNearWithinLeast, kHintsStep, 0,
     " m",
     "Dimmer arrows where a later part of the route passes within this many metres: "
     "Off, or 20 to 150 in steps of 10."},
    {"Only In A Vehicle", kSwitch, kSecWhen, 2, Settings{}.vehicleOnly, 0, 1, 0, "",
     "Shows the arrows only while you are in a vehicle. On or Off."},
    {"Fade When Stopped", kNumberOff, kSecWhen,
     positionsWithOff(probe::kIdleAfterLeast, probe::kIdleAfterMost, kStoppedStep),
     positionOfOn(Settings{}.stoppedAfter, probe::kIdleAfterLeast, kStoppedStep), probe::kIdleAfterLeast,
     kStoppedStep, 0, " s",
     "Fades the arrows out when you have stood still for this many seconds: Off, or 2 to 30 in steps of 2."},
    {"Style", kList, kSecLine, kStyleChoices, Settings{}.style, 0, 1, 0, "",
     "Arrows, or one Line along the route made of stretched, narrow arrows."},
    {"Opacity", kNumber, kSecLine, positionsIn(kOpacityLeast, kOpacityMost, kOpacityStep),
     positionOf(Settings{}.opacity, kOpacityLeast, kOpacityStep), kOpacityLeast, kOpacityStep, 0, " %",
     "How strongly the arrows or the Line show, in percent: 10 to 100 in steps of 10."},
    {"Line Width", kNumber, kSecLine, positionsIn(probe::kLineWidthLeast, probe::kLineWidthMost, kLineWidthStep),
     positionOf(Settings{}.lineWidth, probe::kLineWidthLeast, kLineWidthStep), probe::kLineWidthLeast, kLineWidthStep, 2,
     " m", "How wide the Line is, in metres: 0.05 to 0.60 in steps of 0.05. Its pulse widens it."},
    {"Swell", kNumber, kSecLine, positionsIn(0, probe::kLineSwellMost, kSwellStep),
     positionOf(Settings{}.swell, 0, kSwellStep), 0, kSwellStep, 0, " %",
     "How much the Line's pulse widens it, in percent of its width: 0 to 10000 in steps of 50."},
    {"Sensitivity", kNumber, kSecLine,
     positionsIn(probe::kEarSensitivityLeast, probe::kEarSensitivityMost, kSensitivityStep),
     positionOf(Settings{}.sensitivity, probe::kEarSensitivityLeast, kSensitivityStep), probe::kEarSensitivityLeast,
     kSensitivityStep, 0, " %",
     "With Follows Music, how readily a beat in the music heard swells the Line: 25 to 200 in steps of 25."},
    {"Beat Colours", kList, kSecLine, kBeatColourChoices, Settings{}.beatColours, 0, 1, 0, "",
     "With music, the colour follows its tone: Off, Every Wave, Every Bar, Sweep or Wave (it runs out and stays)."},
};

// Names the file held before these: still read (any case), never written. A row's old name is read as its present
// label wherever the file names a row; a list's old choice is read under its own row only.
struct OldKey { const char* was; int row; };
inline const OldKey kOldKeys[] = {{"Distance", kRowDistance}, {"Nearby Route Hints", kRowHints}};
struct OldValue { int row; const char* was; int pos; };
inline const OldValue kOldValues[] = {
    {kRowPulse, "Matches Your Speed", kPulseMusic},  // the default before: the new default takes its place
    {kRowPulse, "Constant", kPulseSteady},
    {kRowPulse, "Matches The Music", kPulseMusic},
    {kRowLane, "Nudge Me Over", kLaneLead},
    {kRowLane, "Follow The Route", kLaneQuick},
    {kRowLane, "Calm", kLaneSlow},
    {kRowColour, "Route", 0},
};
// The Pulse row's default before: it now means another choice, so a line read by it gets a note that says so.
inline const OldValue& kOldPulseDefault = kOldValues[0];

// The longest number the ini takes, in characters, its sign and point included; and how near a step, in steps, a value
// read from text counts as on it (a decimal such as 1.1 is seldom a binary fraction exactly).
constexpr size_t kNumberChars = 12;
constexpr double kStepSlack = 1e-9;

// Text compared without regard to case, ASCII only: the length of a, and b up to its end.
inline char lowerAscii(char c) { return c >= 'A' && c <= 'Z' ? char(c - 'A' + 'a') : c; }
inline bool sameText(const char* a, size_t n, const char* b) {
    for (size_t i = 0; i < n; ++i)
        if (!b[i] || lowerAscii(a[i]) != lowerAscii(b[i])) return false;
    return !b[n];
}

inline bool rowValid(int row) { return row >= 0 && row < kRowCount; }
// A position brought into its row's range.
inline int rowPosition(int row, int pos) { return std::min(std::max(pos, 0), kRows[row].count - 1); }

// A list's choice (and a switch's Off or On); "" for a number or a position out of range.
inline const char* optionLabel(int row, int pos) {
    if (!rowValid(row) || pos < 0 || pos >= kRows[row].count) return "";
    switch (row) {
    case kRowColour: return probe::kIconPresets[pos].label;
    case kRowPulse: return kPulseLabels[pos];
    case kRowLane: return kLaneLabels[pos];
    case kRowStyle: return kStyleLabels[pos];
    case kRowBeatColours: return kBeatColourLabels[pos];
    default: return kRows[row].kind == kSwitch ? kSwitchLabels[pos] : "";
    }
}

// A number's value (a switch's or a list's: its position); a number with an Off's is 0 at Off, its position 0.
inline double rowNumber(int row, int pos) {
    if (!rowValid(row)) return 0.0;
    const Row& r = kRows[row];
    if (r.kind == kNumberOff) return pos == 0 ? 0.0 : r.lo + r.step * (pos - 1);
    return r.lo + r.step * pos;
}

// As the ini holds it: "On", "Race Pink", "200", "2.0", "Off" (a number with an Off, at Off). A position out of range
// is brought into it.
inline void valueText(int row, int pos, char* out, size_t cap) {
    if (!cap) return;
    if (!rowValid(row)) {
        out[0] = 0;
        return;
    }
    pos = rowPosition(row, pos);
    const RowKind kind = kRows[row].kind;
    if (kind == kNumberOff && pos == 0) snprintf(out, cap, "%s", kSwitchLabels[0]);
    else if (kind == kNumber || kind == kNumberOff)
        snprintf(out, cap, "%.*f", kRows[row].decimals, rowNumber(row, pos));
    else snprintf(out, cap, "%s", optionLabel(row, pos));
}

// As the menu shows it: valueText and the unit, none after Off.
inline void shownText(int row, int pos, char* out, size_t cap) {
    valueText(row, pos, out, cap);
    if (!cap || !rowValid(row)) return;
    if (kRows[row].kind == kNumberOff && rowPosition(row, pos) == 0) return;
    const size_t n = std::strlen(out);
    snprintf(out + n, cap - n, "%s", kRows[row].unit);
}

// A number as the ini may hold it: an optional sign, digits, and optionally a point and digits; nothing else, and at
// most kNumberChars characters. So no exponent, no unit, no "nan" or "inf", and no value too long to read exactly.
inline bool parseNumber(const char* s, size_t n, double* value) {
    if (n == 0 || n > kNumberChars) return false;
    size_t i = 0;
    const bool negative = s[0] == '-';
    if (s[0] == '+' || s[0] == '-') ++i;
    uint64_t digits = 0;
    double scale = 1;
    auto isDigit = [](char c) { return c >= '0' && c <= '9'; };
    const size_t whole = i;
    while (i < n && isDigit(s[i])) digits = digits * 10 + uint64_t(s[i++] - '0');
    if (i == whole) return false;
    if (i < n && s[i] == '.') {
        const size_t fraction = ++i;
        while (i < n && isDigit(s[i])) {
            digits = digits * 10 + uint64_t(s[i++] - '0');
            scale *= 10;
        }
        if (i == fraction) return false;
    }
    if (i != n) return false;
    *value = (negative ? -1.0 : 1.0) * (double(digits) / scale);
    return true;
}

// The words a switch takes besides Off and On, any case.
struct SwitchWord { const char* word; int pos; };
inline const SwitchWord kSwitchWords[] = {{"0", 0}, {"false", 0}, {"no", 0}, {"1", 1}, {"true", 1}, {"yes", 1}};

// parseValue with the text's length given: the ini's values are pieces of a line, and may hold a zero byte. old: set to
// the entry of kOldValues the text was read by, else to null.
inline bool parseValueN(int row, const char* s, size_t n, int* pos, bool* exact, const OldValue** old = nullptr) {
    if (old) *old = nullptr;
    if (!rowValid(row) || !pos) return false;
    const Row& r = kRows[row];
    bool onStep = true;
    // A number with an Off takes a switch's words first: Off and its words are Off, On and its words the default (an
    // ini written while the row was a switch holds On or Off, and On means what it did then).
    if (r.kind == kNumberOff) {
        int found = -1;
        for (int p = 0; p < 2 && found < 0; ++p)
            if (sameText(s, n, kSwitchLabels[p])) found = p;
        for (const SwitchWord& w : kSwitchWords)
            if (found < 0 && sameText(s, n, w.word)) found = w.pos;
        if (found >= 0) {
            *pos = found ? r.def : 0;
            if (exact) *exact = true;
            return true;
        }
    }
    if (r.kind == kNumber || r.kind == kNumberOff) {
        const int from = r.kind == kNumberOff ? 1 : 0;  // the position of the least value
        double value = 0;
        if (!parseNumber(s, n, &value)) return false;
        const double steps = (value - r.lo) / r.step, nearest = std::floor(steps + 0.5 + kStepSlack);
        const double within = std::min(std::max(nearest, 0.0), double(r.count - 1 - from));
        *pos = int(within) + from;
        onStep = within == nearest && std::fabs(steps - nearest) <= kStepSlack;
    } else {
        int found = -1;
        for (int p = 0; p < r.count && found < 0; ++p)
            if (sameText(s, n, optionLabel(row, p))) found = p;
        if (r.kind == kSwitch)
            for (const SwitchWord& w : kSwitchWords)
                if (found < 0 && sameText(s, n, w.word)) found = w.pos;
        for (const OldValue& v : kOldValues)
            if (found < 0 && v.row == row && sameText(s, n, v.was)) {
                found = v.pos;
                if (old) *old = &v;
            }
        if (found < 0) return false;
        *pos = found;
    }
    if (exact) *exact = onStep;
    return true;
}

// The position a text names for a row: false, no value of this row; exact false, a number brought into range or onto a
// step (to the nearest, a half going up). A switch takes Off, On and the words of kSwitchWords, a list its choices'
// labels and then its old ones (kOldValues), all in any case; a number is as parseNumber reads it. A number with an
// Off takes a switch's words (Off, and On for its default) and a number onto its values, never onto Off.
inline bool parseValue(int row, const char* text, int* pos, bool* exact) {
    return text && parseValueN(row, text, std::strlen(text), pos, exact);
}

// The Colour row's default for each kind: Route Blue on the waypoint's route; on a mission's and a race's, Race Pink,
// the colour the minimap gives those routes.
inline const int kColourDefaults[kRouteKinds] = {Settings{}.colour, probe::kIconPresetGame, probe::kIconPresetGame};

// A row's default position for a kind of route: the row's own, but the Colour row's by kind (kColourDefaults); 0 for a
// row or a kind that is none.
inline int rowDefault(int kind, int row) {
    if (!kindValid(kind) || !rowValid(row)) return 0;
    return row == kRowColour ? kColourDefaults[kind] : kRows[row].def;
}

// Every kind's rows at their defaults.
inline void defaultPositions(int pos[kRouteKinds][kRowCount]) {
    for (int k = 0; k < kRouteKinds; ++k)
        for (int r = 0; r < kRowCount; ++r) pos[k][r] = rowDefault(k, r);
}

// Whether a row starts synced where no settings file was read (a first install): every row but two, so that one change
// sets it for all three kinds of route. Not Show Arrows, which is each kind's own switch (the arrows on one kind of
// route and not on another), nor Colour, whose default differs by kind while a synced row has one position in all
// three. False for a row that is none.
inline bool syncedByDefault(int row) { return rowValid(row) && row != kRowArrows && row != kRowColour; }

// Every row's sync as a first install has it (syncedByDefault).
inline void defaultSynced(bool synced[kRowCount]) {
    for (int r = 0; r < kRowCount; ++r) synced[r] = syncedByDefault(r);
}

// ---- the values in effect -------------------------------------------------------------------------------------------
// The arrows use the values of the kind of route they follow. When that kind changes, the new kind's values take over,
// and each row that differs has the effect the player's own change of it would have: another size or spacing lays the
// arrows again, another tilt poses them anew, another colour sets the chevron kind; the other rows are read from the
// next tick on. Marks: what such a change has to mark for the tick.
struct Marks { bool layAgain = false, poseAgain = false, colour = false, opacity = false; };
inline Marks marksBetween(const Settings& was, const Settings& now) {
    Marks m;
    m.layAgain = was.size != now.size || was.spacing != now.spacing || was.style != now.style;
    m.poseAgain = was.tilt != now.tilt || was.lineWidth != now.lineWidth || was.swell != now.swell;
    m.colour = was.colour != now.colour || was.beatColours != now.beatColours;
    m.opacity = was.opacity != now.opacity;
    return m;
}

// Whether any kind's Show Arrows is on: the arrows as a whole run while one is, and end when none is.
inline bool anyArrowsOn(const Settings sets[kRouteKinds]) {
    for (int k = 0; k < kRouteKinds; ++k)
        if (sets[k].arrows) return true;
    return false;
}

// ---- the menu -----------------------------------------------------------------------------------------------------------
// Four tabs: one for each kind of route, in RouteKind's order, then About. The tab before and the tab after go round
// the four and leave the selected row alone: the three arrow tabs share it, so that each kind's same row shows. In an
// arrow tab Up and Down move the selection round the rows. Left and Right flip a switch, go round a list's choices and
// step a number, which stops at its ends (a number that jumped from its most to its least would be a surprise); a
// number with an Off steps as a number, Left from its least value going to Off. Each changes that tab's kind's position
// only, unless the row is synced: then every kind's takes the new position. Enter switches the selected row's sync,
// which the three arrow tabs share: switched on, the tab's kind's position goes to the other two kinds; switched off,
// no position changes, and from then on each kind's changes apart again. So a synced row always has one position in
// all three kinds.
// About has one line that can be selected, the Menu Key line, which always is: it holds no position, Enter on it makes
// the menu ask for the new key (asking), and Up, Down, Left and Right do nothing there. While the menu asks no step
// does anything: the next key pressed is the answer (askedKey). A tab or a selected row out of range counts as the
// first.
enum Nav { kNavUp, kNavDown, kNavLeft, kNavRight, kNavEnter, kNavTabBefore, kNavTabAfter };
constexpr int kTabAbout = kRouteKinds, kTabs = kRouteKinds + 1;
inline const char* const kAboutName = "About";
// The menu: open or not, the tab shown (it opens on the one it showed last), the arrow tabs' selected row, each
// kind's positions, the rows that are synced (one flag a row, for all three arrow tabs), and whether it asks for its
// new key.
struct Menu {
    bool open = false;
    int tab = kRouteWaypoint;
    int cursor = 0;
    int pos[kRouteKinds][kRowCount];
    bool synced[kRowCount] = {};
    bool asking = false;
};
// What a step changed: a row of the tab's kind (kind), or nothing (row -1). all: the row's position was set for every
// kind, and each kind's is to be handed to its setter. sync: the row's sync was switched: the file is to be written.
struct MenuChange { int kind = -1, row = -1; bool all = false, sync = false; };

// A tab's name, as the tab line shows it; "" for a tab that is none.
inline const char* tabName(int tab) {
    if (kindValid(tab)) return kKindNames[tab].tab;
    return tab == kTabAbout ? kAboutName : "";
}

// One key's step in the open menu, and what it changed.
inline MenuChange menuStep(Menu& m, Nav key) {
    if (m.asking) return {};
    if (m.tab < 0 || m.tab >= kTabs) m.tab = 0;
    if (key == kNavTabBefore || key == kNavTabAfter) {
        m.tab = (m.tab + (key == kNavTabBefore ? kTabs - 1 : 1)) % kTabs;
        return {};
    }
    if (m.tab == kTabAbout) {
        m.asking = key == kNavEnter;
        return {};
    }
    if (m.cursor < 0 || m.cursor >= kRowCount) m.cursor = 0;
    if (key == kNavUp || key == kNavDown) {
        m.cursor = (m.cursor + (key == kNavUp ? kRowCount - 1 : 1)) % kRowCount;
        return {};
    }
    const int kind = m.tab, row = m.cursor;
    const Row& r = kRows[row];
    int& pos = m.pos[kind][row];
    auto toAll = [&m, row, &pos] {  // the tab's kind's position given to every kind
        for (int k = 0; k < kRouteKinds; ++k) m.pos[k][row] = pos;
    };
    if (key == kNavEnter) {
        bool& synced = m.synced[row];
        synced = !synced;
        if (synced) toAll();
        return {kind, row, synced, true};
    }
    const int was = rowPosition(row, pos);
    int now = was;
    if (r.kind == kSwitch) now = was ? 0 : 1;
    else if (r.kind == kList) now = (was + (key == kNavLeft ? r.count - 1 : 1)) % r.count;
    else if (key == kNavLeft) now = std::max(was - 1, 0);  // a number's, with an Off's: from its least value to Off
    else if (key == kNavRight) now = std::min(was + 1, r.count - 1);
    if (now == pos) return {};
    pos = now;
    if (!m.synced[row]) return {kind, row};
    toAll();
    return {kind, row, true, false};
}

// ---- keys ---------------------------------------------------------------------------------------------------------------
// Windows' virtual-key codes the menu uses: its own keys (Q and E go to the tab before and after), and F11.
constexpr int kKeyBack = 0x08, kKeyEnter = 0x0D, kKeyEsc = 0x1B, kKeyLeft = 0x25, kKeyUp = 0x26, kKeyRight = 0x27,
              kKeyDown = 0x28, kKeyE = 0x45, kKeyQ = 0x51, kKeyF11 = 0x7A;
// The menu key unless the ini names another: free under every loader (F7 is darner's, larp's and its forks' own).
constexpr int kMenuKeyDefault = kKeyF11;
constexpr int kKeyCodes = 256;  // codes run from 0 to 0xFF

// The keys the ini takes by name, any case. Any other key it takes by its code, as 0x and one or two hex digits.
struct KeyNamed { const char* name; int vk; };
inline const KeyNamed kKeyNames[] = {
    {"F1", 0x70},     {"F2", 0x71},      {"F3", 0x72},   {"F4", 0x73},  {"F5", 0x74},       {"F6", 0x75},
    {"F7", 0x76},     {"F8", 0x77},      {"F9", 0x78},   {"F10", 0x79}, {"F11", kKeyF11},   {"F12", 0x7B},
    {"Insert", 0x2D}, {"Delete", 0x2E},  {"Home", 0x24}, {"End", 0x23}, {"PageUp", 0x21},   {"PageDown", 0x22},
    {"Pause", 0x13},  {"ScrollLock", 0x91},
};

// The keys that can never open the menu, as ranges of codes: the menu's own keys, the mouse's buttons, Shift, Ctrl and
// Alt (each side's too), the Windows keys, a pad's buttons (only the keyboard opens the menu), and 0 and 0xFF, which
// name no key.
struct KeyRange { int from, to; };
inline const KeyRange kKeysNeverUsed[] = {
    {0x00, 0x00}, {0xFF, 0xFF},                                                     // no key
    {kKeyBack, kKeyBack}, {kKeyEnter, kKeyEnter}, {kKeyEsc, kKeyEsc}, {kKeyLeft, kKeyDown},  // the menu's own,
    {kKeyQ, kKeyQ}, {kKeyE, kKeyE},                                                 // ...its tabs' too
    {0x01, 0x06},                                                                   // the mouse's buttons
    {0x10, 0x12}, {0xA0, 0xA5},                                                     // Shift, Ctrl, Alt; each side's
    {0x5B, 0x5C},                                                                   // the Windows keys
    {0xC3, 0xDA},                                                                   // a pad's buttons
};

// Whether a key can open the menu: a code, and none of kKeysNeverUsed.
inline bool keyUsable(int vk) {
    if (vk < 0 || vk >= kKeyCodes) return false;
    for (const KeyRange& r : kKeysNeverUsed)
        if (vk >= r.from && vk <= r.to) return false;
    return true;
}

inline int hexDigit(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    c = lowerAscii(c);
    return c >= 'a' && c <= 'f' ? c - 'a' + 10 : -1;
}

// parseKey with the text's length given, for the ini's values.
inline bool parseKeyN(const char* s, size_t n, int* vk) {
    *vk = kMenuKeyDefault;
    int code = -1;
    for (const KeyNamed& k : kKeyNames)
        if (sameText(s, n, k.name)) code = k.vk;
    if (code < 0 && (n == 3 || n == 4) && s[0] == '0' && lowerAscii(s[1]) == 'x') {
        const int hi = hexDigit(s[2]), lo = n == 4 ? hexDigit(s[3]) : 0;
        if (hi >= 0 && lo >= 0) code = n == 4 ? hi * 16 + lo : hi;
    }
    if (!keyUsable(code)) return false;
    *vk = code;
    return true;
}

// The ini's Menu Key: a name of kKeyNames or a code, any case. False: it names no key that can be used, the empty text
// and auto (which an earlier build took) among them; *vk is then kMenuKeyDefault.
inline bool parseKey(const char* text, int* vk) {
    if (!vk) return false;
    *vk = kMenuKeyDefault;
    return text && parseKeyN(text, std::strlen(text), vk);
}

// "F11", or "0x4B" for a key with no name; "none" for no key (0, or no code at all).
inline void keyName(int vk, char* out, size_t cap) {
    if (!cap) return;
    for (const KeyNamed& k : kKeyNames)
        if (k.vk == vk) {
            snprintf(out, cap, "%s", k.name);
            return;
        }
    if (vk > 0 && vk < kKeyCodes) snprintf(out, cap, "0x%02X", unsigned(vk));
    else snprintf(out, cap, "none");
}

// A key as the menu shows it: a letter's or a digit's key by its character, any other as keyName writes it.
inline void keyShown(int vk, char* out, size_t cap) {
    if ((vk >= '0' && vk <= '9') || (vk >= 'A' && vk <= 'Z')) snprintf(out, cap, "%c", char(vk));
    else keyName(vk, out, cap);
}

// Shift, Ctrl and Alt (each side's too) and the Windows keys.
inline const KeyRange kModifierKeys[] = {{0x10, 0x12}, {0xA0, 0xA5}, {0x5B, 0x5C}};

// While the menu asks for its new key: the key pressed since the last frame that can be the menu key, the lowest code
// when there are several, or 0. Never one of ViceHook's own two, whose presses do not reach a plugin, and none while
// a modifier is held (down): Alt+Tab pressed to leave the game must not make Tab the menu key.
inline int askedKey(const bool hit[kKeyCodes], const bool down[kKeyCodes], int hookConsole, int hookReload) {
    for (const KeyRange& r : kModifierKeys)
        for (int vk = r.from; vk <= r.to; ++vk)
            if (down[vk]) return 0;
    for (int vk = 0; vk < kKeyCodes; ++vk)
        if (hit[vk] && keyUsable(vk) && vk != hookConsole && vk != hookReload) return vk;
    return 0;
}

// The menu key in effect: the key the ini names, unless it is one of ViceHook's own two (its console's and its plugin
// reload's, whose presses never reach a plugin; refused is then set); then F11, unless that too is one of them: 0, no
// menu key. There is no second fallback: which key it is should not be a question only the log answers.
inline int menuKeyFor(int want, int hookConsole, int hookReload, bool* refused) {
    auto hooks = [&](int vk) { return vk == hookConsole || vk == hookReload; };
    const bool named = keyUsable(want);
    if (refused) *refused = named && hooks(want);
    if (named && !hooks(want)) return want;
    return hooks(kMenuKeyDefault) ? 0 : kMenuKeyDefault;
}

// ---- the pad ------------------------------------------------------------------------------------------------------------
// A controller in the open menu: the D-pad moves and changes, the left and the right bumper go to the tab before and
// after, A does what Enter does, B closes; only the keyboard opens the menu. Its eight buttons are bits in PadButton's
// order, the directions in Nav's, whichever source they come from: ViceHook's key handler, which passes a pad's
// buttons as key codes (VK_GAMEPAD_*), or getPadState, which gives them in XINPUT_GAMEPAD's layout. On a PlayStation
// pad A is Cross, B is Circle and the bumpers are L1 and R1 (ViceHook's layout).
enum PadButton { kPadUp, kPadDown, kPadLeft, kPadRight, kPadA, kPadB, kPadLB, kPadRB, kPadButtons };
struct PadCode { int key; unsigned bit; };     // as the key handler names the button, and its bit in getPadState's
inline constexpr PadCode kPadCodes[kPadButtons] = {{0xCB, 0x0001}, {0xCC, 0x0002}, {0xCD, 0x0004}, {0xCE, 0x0008},
                                                   {0xC3, 0x1000}, {0xC4, 0x2000}, {0xC8, 0x0100}, {0xC7, 0x0200}};
constexpr unsigned kPadAll = (1u << kPadButtons) - 1;
constexpr int kKeyPadB = 0xC4;                 // B as a key, for the linger after it closed the menu
static_assert(int(kPadUp) == int(kNavUp) && int(kPadDown) == int(kNavDown) && int(kPadLeft) == int(kNavLeft) &&
                  int(kPadRight) == int(kNavRight),
              "a D-pad direction's bit is its Nav");
static_assert(kKeyPadB == kPadCodes[kPadB].key, "B as a key is B's code");

// The buttons held, from the key handler's flags (bit b: button b of PadButton is held).
inline unsigned padFromKeys(const bool keyDown[kKeyCodes]) {
    unsigned held = 0;
    for (int b = 0; b < kPadButtons; ++b)
        if (keyDown[kPadCodes[b].key]) held |= 1u << b;
    return held;
}

// The same, from getPadState's buttons; every other bit of its word is ignored.
inline unsigned padFromButtons(unsigned buttons) {
    unsigned held = 0;
    for (int b = 0; b < kPadButtons; ++b)
        if (buttons & kPadCodes[b].bit) held |= 1u << b;
    return held;
}

// The buttons held at the last frame the pad counted in. A new watch holds every button as down, so that a button
// counts as pressed only once it has been seen up: one held as the menu opens, one held when the game comes back into
// view and B held from the menu's last close do nothing (as Kerosene's pad swallow does).
struct PadWatch { unsigned was = kPadAll; };

// The buttons that went down in this frame. seen: a press of the pad counts now (the game is in view where the pad is
// asked); a frame it does not count in gives none and leaves every button down until it is seen up.
inline unsigned padPresses(PadWatch& w, bool seen, unsigned held) {
    if (!seen) {
        w.was = kPadAll;   // whatever is down when the pad counts again was not pressed for the menu
        return 0;
    }
    held &= kPadAll;
    const unsigned pressed = held & ~w.was;
    w.was = held;
    return pressed;
}

// ---- what the menu names --------------------------------------------------------------------------------------------
// The input used last in the open menu, whose keys or buttons the menu names: the keyboard until a press of the pad's
// reaches the open menu, and again after a key's; then the pad, a PlayStation pad's names when getPadKind says it is
// one, an Xbox pad's for any other pad and where ViceHook cannot say.
enum Input { kInputKeyboard, kInputXbox, kInputPlayStation, kInputs };
constexpr int kPadKindPlayStation = 2;  // getPadKind's answer for a PlayStation pad (VH_PAD_PLAYSTATION)
// padLast: the open menu's last press was the pad's. padKind: getPadKind's answer, or 0 where ViceHook has none.
inline Input inputUsed(bool padLast, int padKind) {
    if (!padLast) return kInputKeyboard;
    return padKind == kPadKindPlayStation ? kInputPlayStation : kInputXbox;
}

// What the menu names for each input: the buttons at the tab line's ends, for the tab before and the tab after, and the
// bottom line on an arrow tab (arrows: the selected row is not synced, and Enter syncs it; synced: Enter ends that), on
// About and while the menu asks for its new key. Three spaces part a line's parts; %s, in the keyboard's first three
// lines only, is the menu key as keyShown gives it. With the menu key's longest name put in, no bottom line is longer
// than the line the panel was first laid out for, "Arrows: move, change   Enter: switch   %s/Esc: close", with that
// name: the longest, the keyboard's synced line, is exactly as long.
struct InputTexts {
    const char* before;
    const char* after;
    const char* arrows;
    const char* synced;
    const char* about;
    const char* asking;
};
inline const InputTexts kInputTexts[kInputs] = {
    {"Q", "E", "Arrows: move, change   Enter: sync   %s/Esc: close",
     "Arrows: move, change   Enter: unsync   %s/Esc: close", "Enter: set a new key   %s/Esc: close",
     "Press the new key   Esc: cancel"},
    {"LB", "RB", "D-pad: move, change   A: sync   B: close", "D-pad: move, change   A: unsync   B: close",
     "A: set a new key   B: close", "Press the new key on the keyboard   B: cancel"},
    {"L1", "R1", "D-pad: move, change   Cross: sync   Circle: close",
     "D-pad: move, change   Cross: unsync   Circle: close", "Cross: set a new key   Circle: close",
     "Press the new key on the keyboard   Circle: cancel"},
};
// The two tab buttons' names and the bottom line (a format for the menu key's name) for the input used last, on About
// or an arrow tab, the menu asking or not, the arrow tab's selected row synced or not. An input that is none is taken
// for the keyboard.
struct MenuNames { const char* before; const char* after; const char* bottom; };
inline MenuNames menuNames(Input input, bool about, bool asking, bool synced) {
    const InputTexts& t = kInputTexts[input >= 0 && input < kInputs ? input : kInputKeyboard];
    return {t.before, t.after, asking ? t.asking : about ? t.about : synced ? t.synced : t.arrows};
}

// ---- the sync mark --------------------------------------------------------------------------------------------------
// The mark a synced row shows: the link sign, two open chain links with a bar through both, in whole pixels so that it
// is as sharp at every window size. A rectangle in pixels from the mark's top left corner.
struct MarkRect { int x, y, w, h; };
constexpr int kMarkCapMost = 104, kMarkLeast = 6;               // the tallest and the least mark, in pixels
constexpr int kMarkStrokeMost = (4 * kMarkCapMost + 13) / 26;  // the tallest mark's stroke
// A mark: its size, its stroke and its rectangles, none overlapping another; h 0: no mark.
struct SyncMark {
    int w = 0, h = 0, stroke = 0, count = 0;
    MarkRect rects[4 * kMarkStrokeMost + 3];
};

// The mark for a capital letter cap pixels high, at most room pixels across. Its height is the tallest from cap (at
// most kMarkCapMost) down to kMarkLeast whose stroke, a sixth and a half of the height to the nearest pixel and 2 at
// least, leaves an even height over, so that the bar through both links lies in the very middle, and whose width fits
// room; no height fits: no mark. A link is 0.92 of the height wide and the gap between the two 0.46. Each link is its
// two bars, each row of them a step further in at the outer corner, which rounds it, and its outer wall; it is open on
// its inner side, and the right link is the left one mirrored. The bar reaches 0.45 of a link into each.
inline SyncMark syncMark(int cap, int room) {
    SyncMark m;
    int link = 0, gap = 0;
    for (int h = std::min(cap, kMarkCapMost); h >= kMarkLeast; --h) {
        const int stroke = std::max(2, (4 * h + 13) / 26);
        link = (92 * h + 50) / 100;
        gap = (46 * h + 50) / 100;
        if ((h - stroke) % 2 == 0 && 2 * link + gap <= room) {
            m.w = 2 * link + gap;
            m.h = h;
            m.stroke = stroke;
            break;
        }
    }
    if (!m.h) return m;
    const int s = m.stroke, h = m.h;
    auto add = [&m](int x, int y, int w, int rows) { m.rects[m.count++] = {x, y, w, rows}; };
    for (int i = 0; i < s; ++i) {  // the left link's bars: row i starts s - i in from the outer wall's edge
        add(s - i, i, link - (s - i), 1);
        add(s - i, h - 1 - i, link - (s - i), 1);
    }
    add(0, s, s, h - 2 * s);
    const int right = m.w - link;
    for (int i = 0; i < s; ++i) {  // the right link's, ending s - i short of the mark's right edge
        add(right, i, link - (s - i), 1);
        add(right, h - 1 - i, link - (s - i), 1);
    }
    add(m.w - s, s, s, h - 2 * s);
    const int reach = (45 * link + 50) / 100;
    add(link - reach, (h - s) / 2, gap + 2 * reach, s);
    return m;
}

// ---- the notice ---------------------------------------------------------------------------------------------------------
// Kerosene's Noclip is on F11 under every loader unless its player moved it, so with both installed one press of F11
// would open the menu and switch Noclip. What a start does about it: nothing; a line in the log; or that line and a
// corner message, once ever (RouteArrows.ini remembers it).
enum class Notice { None, Log, Show };

// keroseneBeside: a file Kerosene.asi lies beside RouteArrows.asi. menuKey: the key in effect (0: none). shownBefore:
// the ini says the message was shown. canRemember: false only when RouteArrows.ini is there and could not be read; the
// message would then have to write over a file nobody could read just to remember itself, so it stays in the log.
inline Notice noclipNotice(bool keroseneBeside, int menuKey, bool shownBefore, bool canRemember) {
    if (!keroseneBeside || menuKey != kKeyF11) return Notice::None;
    return shownBefore || !canRemember ? Notice::Log : Notice::Show;
}

// ---- the ini ------------------------------------------------------------------------------------------------------------
// RouteArrows.ini: plain ASCII text, one "key = value" a line, the keys the rows' labels, Menu Key, the notice's and
// Synced Settings; those three at the top, then a section for each kind of route, under its header, with that kind's
// rows. Notes on what was wrong in it go to the log: at most kNotesMost, and then one line that says more were wrong; a
// line of the file is quoted in a note up to kQuoteMost characters.
constexpr const char* kMenuKeyLabel = "Menu Key";
constexpr const char* kNoticeLabel = "Kerosene Notice Shown";
constexpr const char* kSyncedLabel = "Synced Settings";
constexpr const char* kSyncedNone = "None";  // Synced Settings' value when no row is synced
constexpr int kNotesMost = 12;
constexpr size_t kQuoteMost = 40;
// synced: the rows that are synced (the menu's synced), each with one position in all three kinds. renamed: a line was
// read by an old name (kOldKeys, kOldValues), so that the file is to be written anew with the present ones.
struct Ini { int pos[kRouteKinds][kRowCount]; bool synced[kRowCount] = {}; int menuKey = kMenuKeyDefault;
             bool noticeShown = false; int found = 0; bool renamed = false; std::vector<std::string> notes; };
// What the plugin starts from when no settings file is read: every kind's rows at their defaults, the rows a first
// install syncs (defaultSynced), and the rest as Ini{} has it.
inline Ini defaultIni() {
    Ini ini;
    defaultPositions(ini.pos);
    defaultSynced(ini.synced);
    return ini;
}
// The settings a key names, as settingNamed numbers them: the rows by their RowId, then Menu Key, the notice and
// Synced Settings.
constexpr int kSettingMenuKey = kRowCount, kSettingNotice = kRowCount + 1, kSettingSynced = kRowCount + 2;
// The settings the file holds: each kind's rows, Menu Key, the notice and Synced Settings.
constexpr int kIniSettings = kRouteKinds * kRowCount + 3;

// The fixed text at the file's top, and above Menu Key: line by line, "" a blank one.
inline const char* const kIniHead[] = {
    "; Route Arrows settings.",
    "; The menu in the game changes them and then writes this file anew: text you add here is not kept.",
    "; To change them here, close the game first, or press ViceHook's plugin reload key (Insert) after you save.",
    "; A setting that is missing or makes no sense takes its default.",
    "",
    "; The key that opens and closes the menu: F1 to F12, Insert, Delete, Home, End, PageUp, PageDown, Pause, ScrollLock,",
    "; or another key's code such as 0x4B (K). Only the keyboard opens the menu; a controller works inside it.",
};
// The fixed text above the notice's line, under Menu Key's, in the same way. It is not a row: the menu has no place for
// it.
inline const char* const kIniNotice[] = {
    "",
    "; Only for players who also use Kerosene, whose Noclip key is F11 too. Route Arrows says so once, in a corner message,",
    "; and then writes Yes here. Write No to see that message again.",
};
// The notice's setting as the file holds it: not shown, shown.
inline const char* const kNoticeWords[2] = {"No", "Yes"};
// The fixed text above Synced Settings' line, under the notice's, in the same way.
inline const char* const kIniSynced[] = {
    "",
    "; The settings kept the same for all three kinds of route (in the menu: Enter, or A on a controller, on a row):",
    "; their names with commas between, or None.",
};
// The fixed text under Synced Settings' line, above the kinds' sections, in the same way.
inline const char* const kIniKinds[] = {
    "",
    "; Each kind of route has its own arrows: the route to your waypoint, a mission's route and a race's.",
    "; The three sections below hold the same settings, one set for each.",
    "",
};
// Under each section's header but the first's, in place of the rows' notes: this, the first's header and a full stop.
inline const char* const kIniSameAs = "; The same settings as under ";

inline bool blank(char c) { return c == ' ' || c == '\t'; }
// [b, e) of s without the spaces and tabs around it.
inline void trimSpan(const char* s, size_t& b, size_t& e) {
    while (b < e && blank(s[b])) ++b;
    while (e > b && blank(s[e - 1])) --e;
}

// A piece of the file as a note quotes it: what is not printable ASCII as '?', cut at kQuoteMost characters with "...".
inline void quoteText(const char* s, size_t n, char* out, size_t cap) {
    size_t at = 0;
    for (size_t i = 0; i < n && i < kQuoteMost && at + 1 < cap; ++i)
        out[at++] = s[i] >= ' ' && s[i] <= '~' ? s[i] : '?';
    out[at] = 0;
    if (n > kQuoteMost) snprintf(out + at, cap - at, "...");
}

inline void addNote(Ini& ini, const char* text) {
    if (int(ini.notes.size()) < kNotesMost) ini.notes.emplace_back(text);
    else if (int(ini.notes.size()) == kNotesMost) ini.notes.emplace_back("more lines were wrong: not listed");
}

// The row a name names, by its label, or else by an old name of it (kOldKeys: *old is then set), in any case; or -1.
inline int rowNamed(const char* s, size_t n, bool* old = nullptr) {
    if (old) *old = false;
    for (int r = 0; r < kRowCount; ++r)
        if (sameText(s, n, kRows[r].label)) return r;
    for (const OldKey& k : kOldKeys)
        if (sameText(s, n, k.was)) {
            if (old) *old = true;
            return k.row;
        }
    return -1;
}

// The setting a key names: a row's RowId (as rowNamed names it, old with it), kSettingMenuKey, kSettingNotice or
// kSettingSynced; or -1.
inline int settingNamed(const char* s, size_t n, bool* old = nullptr) {
    if (old) *old = false;
    if (sameText(s, n, kMenuKeyLabel)) return kSettingMenuKey;
    if (sameText(s, n, kNoticeLabel)) return kSettingNotice;
    if (sameText(s, n, kSyncedLabel)) return kSettingSynced;
    return rowNamed(s, n, old);
}

// The kind whose section a line names, the line without the spaces and tabs around it: '[', the kind's section name
// (its tab's) in any case with spaces and tabs around it allowed, and ']'; or -1.
inline int sectionNamed(const char* s, size_t n) {
    if (n < 2 || s[0] != '[' || s[n - 1] != ']') return -1;
    size_t b = 1, e = n - 1;
    trimSpan(s, b, e);
    for (int k = 0; k < kRouteKinds; ++k)
        if (sameText(s + b, e - b, kKindNames[k].tab)) return k;
    return -1;
}

// The notice's setting: Yes or No, or another word a switch takes for its two positions (kSwitchWords), in any case.
// False: none of them, and *shown is then false.
inline bool parseNoticeN(const char* s, size_t n, bool* shown) {
    *shown = false;
    for (const SwitchWord& w : kSwitchWords)
        if (sameText(s, n, w.word)) {
            *shown = w.pos == 1;
            return true;
        }
    return false;
}

// Synced Settings' value as the file holds it: the synced rows' labels in the rows' order with ", " between, or None.
inline std::string syncedText(const bool synced[kRowCount]) {
    std::string s;
    for (int r = 0; r < kRowCount; ++r)
        if (synced[r]) s.append(s.empty() ? "" : ", ").append(kRows[r].label);
    return s.empty() ? kSyncedNone : s;
}

// Synced Settings' value read into synced: the rows it names, by their labels or old names (rowNamed; an old one sets
// renamed) in any case, with commas between and spaces and tabs around each; None, nothing, or nothing between two
// commas names none. A name that is no row's gets a note (line: the file's line), and the names after it are still
// read. False: a name was wrong.
inline bool parseSyncedN(Ini& ini, int line, const char* s, size_t n, bool synced[kRowCount]) {
    std::fill(synced, synced + kRowCount, false);
    if (sameText(s, n, kSyncedNone)) return true;
    bool right = true;
    char quoted[kQuoteMost + 4], note[192];
    for (size_t at = 0; at < n;) {
        size_t b = at, e = at;
        while (e < n && s[e] != ',') ++e;
        at = e + 1;
        trimSpan(s, b, e);
        if (b == e) continue;
        bool old = false;
        const int named = rowNamed(s + b, e - b, &old);
        if (named >= 0) {
            synced[named] = true;
            ini.renamed = ini.renamed || old;
            continue;
        }
        right = false;
        quoteText(s + b, e - b, quoted, sizeof quoted);
        snprintf(note, sizeof note, "line %d: %s names \"%s\", which is none of the sections' settings", line,
                 kSyncedLabel, quoted);
        addNote(ini, note);
    }
    return right;
}

// The file's text, any bytes. A UTF-8 byte order mark at its start is skipped; lines end at LF, and a CR before it is
// dropped; spaces and tabs around a line, a key and a value are dropped. Empty lines and those starting with ';' or '#'
// are skipped. Keys and sections' names are matched without regard to case. A line that starts with '[' is a kind's
// section header when sectionNamed says so: the rows' lines after it are that kind's. Any other such line gets a note,
// and the lines after it, up to the next line that starts with '[', are skipped with none. Menu Key, the notice and
// Synced Settings are read wherever they stand outside such a skipped part; a row's line before the first header gets a
// note and changes nothing. Each line stands for itself: when a setting comes twice (in a section that comes twice too)
// the later line decides, a wrong value gives its setting's default, and a wrong line never changes another setting.
// A key and a list's value are also read by their old names (kOldKeys, kOldValues), which sets renamed. Such a line is
// read rightly, with no note, but for the Pulse row's default before (kOldPulseDefault), which now means the new
// default: each line that says it gets a note that says so, and is still read rightly. found: the settings whose
// deciding line was read rightly, up to kIniSettings. Then, so that a synced row has one position in all three kinds
// from the start: where a synced row's three differ, the waypoint's is taken for all three, with a note that names the
// row. A file without Synced Settings syncs no row, not the rows a first install syncs (defaultSynced): it is an
// earlier version's, whose rows stay apart, as they were.
inline Ini parseIni(const char* text, size_t n) {
    static_assert(kRouteKinds == 3, "the note on a row's line before any header names the three sections");
    Ini ini;
    defaultPositions(ini.pos);
    // By setting: its deciding line was read rightly.
    bool rowRight[kRouteKinds][kRowCount] = {};
    bool keyRight = false, noticeRight = false, syncedRight = false;
    int kind = -1;          // the section the lines are in: a kind, or -1 before the first header
    bool skipped = false;   // the lines are in a section that is none of the kinds'
    static const char kBom[] = "\xEF\xBB\xBF";
    size_t i = n >= 3 && std::memcmp(text, kBom, 3) == 0 ? 3 : 0;
    char quoted[kQuoteMost + 4], shown[32], note[192];
    for (int line = 1; i < n; ++line) {
        size_t b = i, e = i;
        while (e < n && text[e] != '\n') ++e;
        i = e + 1;
        if (e > b && text[e - 1] == '\r') --e;
        trimSpan(text, b, e);
        if (b == e || text[b] == ';' || text[b] == '#') continue;
        if (text[b] == '[') {
            const int named = sectionNamed(text + b, e - b);
            skipped = named < 0;
            if (!skipped) {
                kind = named;
                continue;
            }
            quoteText(text + b, e - b, quoted, sizeof quoted);
            snprintf(note, sizeof note, "line %d: \"%s\" is not a section", line, quoted);
            addNote(ini, note);
            continue;
        }
        if (skipped) continue;
        const void* eq = std::memchr(text + b, '=', e - b);
        if (!eq) {
            quoteText(text + b, e - b, quoted, sizeof quoted);
            snprintf(note, sizeof note, "line %d: no '=' in \"%s\"", line, quoted);
            addNote(ini, note);
            continue;
        }
        size_t kb = b, ke = size_t(static_cast<const char*>(eq) - text), vb = ke + 1, ve = e;
        trimSpan(text, kb, ke);
        trimSpan(text, vb, ve);
        bool oldKey = false;
        const int which = settingNamed(text + kb, ke - kb, &oldKey);
        ini.renamed = ini.renamed || oldKey;
        if (which < 0) {
            quoteText(text + kb, ke - kb, quoted, sizeof quoted);
            snprintf(note, sizeof note, "line %d: \"%s\" is not a setting", line, quoted);
            addNote(ini, note);
            continue;
        }
        quoteText(text + vb, ve - vb, quoted, sizeof quoted);
        if (which == kSettingMenuKey) {
            keyRight = parseKeyN(text + vb, ve - vb, &ini.menuKey);
            if (!keyRight) {
                keyName(kMenuKeyDefault, shown, sizeof shown);
                snprintf(note, sizeof note, "line %d: %s = \"%s\" names no key that can be used: %s is used", line,
                         kMenuKeyLabel, quoted, shown);
                addNote(ini, note);
            }
            continue;
        }
        if (which == kSettingNotice) {
            noticeRight = parseNoticeN(text + vb, ve - vb, &ini.noticeShown);
            if (!noticeRight) {
                snprintf(note, sizeof note, "line %d: %s = \"%s\" is neither %s nor %s: %s is used", line, kNoticeLabel,
                         quoted, kNoticeWords[1], kNoticeWords[0], kNoticeWords[0]);
                addNote(ini, note);
            }
            continue;
        }
        if (which == kSettingSynced) {
            syncedRight = parseSyncedN(ini, line, text + vb, ve - vb, ini.synced);
            continue;
        }
        if (kind < 0) {
            quoteText(text + kb, ke - kb, quoted, sizeof quoted);
            snprintf(note, sizeof note, "line %d: \"%s\" belongs under %s, %s or %s", line, quoted,
                     kKindNames[kRouteWaypoint].header, kKindNames[kRouteMission].header,
                     kKindNames[kRouteRace].header);
            addNote(ini, note);
            continue;
        }
        const int def = rowDefault(kind, which);
        int pos = def;
        bool exact = false;
        const OldValue* oldValue = nullptr;
        const bool read = parseValueN(which, text + vb, ve - vb, &pos, &exact, &oldValue);
        ini.pos[kind][which] = read ? pos : def;
        rowRight[kind][which] = read && exact;
        ini.renamed = ini.renamed || oldValue;
        if (oldValue == &kOldPulseDefault) {
            snprintf(note, sizeof note, "line %d: %s = \"%s\" is now %s, the new default (%s is what it was)", line,
                     kRows[which].label, quoted, optionLabel(which, oldValue->pos), optionLabel(which, kPulseSpeed));
            addNote(ini, note);
        }
        if (rowRight[kind][which]) continue;
        valueText(which, ini.pos[kind][which], shown, sizeof shown);
        if (read)
            snprintf(note, sizeof note, "line %d: %s = \"%s\" is not one of its values: %s is used", line,
                     kRows[which].label, quoted, shown);
        else
            snprintf(note, sizeof note, "line %d: %s = \"%s\" makes no sense: %s is used", line, kRows[which].label,
                     quoted, shown);
        addNote(ini, note);
    }
    ini.found = int(keyRight) + int(noticeRight) + int(syncedRight);
    for (const auto& rights : rowRight) ini.found += int(std::count(std::begin(rights), std::end(rights), true));
    for (int r = 0; r < kRowCount; ++r) {  // a synced row whose three positions differ takes the waypoint's
        if (!ini.synced[r]) continue;
        const int first = ini.pos[kRouteWaypoint][r];
        bool same = true;
        for (int k = 0; k < kRouteKinds; ++k) same = same && ini.pos[k][r] == first;
        if (same) continue;
        for (int k = 0; k < kRouteKinds; ++k) ini.pos[k][r] = first;
        valueText(r, first, shown, sizeof shown);
        snprintf(note, sizeof note, "%s is synced but differs between the sections: %s, the value under %s, is used "
                 "for all three", kRows[r].label, shown, kKindNames[kRouteWaypoint].header);
        addNote(ini, note);
    }
    return ini;
}

// The whole file: kIniHead, Menu Key (the key's name; F11's for a code keyUsable refuses), kIniNotice and the notice's
// line, kIniSynced and Synced Settings' line (syncedText), kIniKinds; then each kind's section, a blank line between
// two: its header and its rows' lines, the first kind's each under its note with a blank line before the first row of
// each of the menu's sections but the top's, the others' under kIniSameAs alone. ASCII, lines ending CR LF.
inline std::string formatIni(const int pos[kRouteKinds][kRowCount], const bool synced[kRowCount], int menuKey,
                             bool noticeShown) {
    static const char kEnd[] = "\r\n";
    std::string s;
    char value[32];
    for (const char* line : kIniHead) s.append(line).append(kEnd);
    keyName(keyUsable(menuKey) ? menuKey : kMenuKeyDefault, value, sizeof value);
    s.append(kMenuKeyLabel).append(" = ").append(value).append(kEnd);
    for (const char* line : kIniNotice) s.append(line).append(kEnd);
    s.append(kNoticeLabel).append(" = ").append(kNoticeWords[noticeShown ? 1 : 0]).append(kEnd);
    for (const char* line : kIniSynced) s.append(line).append(kEnd);
    s.append(kSyncedLabel).append(" = ").append(syncedText(synced)).append(kEnd);
    for (const char* line : kIniKinds) s.append(line).append(kEnd);
    for (int k = 0; k < kRouteKinds; ++k) {
        const bool first = k == 0;
        if (!first) s.append(kEnd);
        s.append(kKindNames[k].header).append(kEnd);
        if (!first) s.append(kIniSameAs).append(kKindNames[kRouteWaypoint].header).append(".").append(kEnd);
        for (int r = 0; r < kRowCount; ++r) {
            if (first && r > 0 && kRows[r].section != kRows[r - 1].section) s.append(kEnd);
            if (first) s.append("; ").append(kRows[r].note).append(kEnd);
            valueText(r, pos[k][r], value, sizeof value);
            s.append(kRows[r].label).append(" = ").append(value).append(kEnd);
        }
    }
    return s;
}

// ---- timers and small rules ---------------------------------------------------------------------------------------------
// Up, Down, Left and Right repeat while held: the first repeat this long after the press, then this often.
constexpr double kRepeatAfter = 0.40, kRepeatEvery = 0.07;
struct Hold { double next = -1; };     // when the held key steps next; below 0: not pressed since it was last up
// Whether a key steps in this frame. hit: it was pressed since the last frame; down: it is held now. A press steps at
// once; a key held with no press since it was last up never steps (one held as the menu opened); a held key steps when
// its time has come, and next kRepeatEvery from now, so that a long frame gives one step and not a burst.
inline bool holdStep(Hold& h, bool hit, bool down, double now) {
    if (hit) {
        h.next = down ? now + kRepeatAfter : -1;
        return true;
    }
    if (!down) {
        h.next = -1;
        return false;
    }
    if (h.next < 0 || now < h.next) return false;
    h.next = now + kRepeatEvery;
    return true;
}

// After the menu closes, the keyboard and the pad's menu buttons are kept from the game while the key or button that
// closed it is held (Esc is the game's pause menu, B its "back"), for kLingerMost at most after the close, and for
// kLingerAfter after it was let go. The cap ends a block that a missed key-up would keep for good.
constexpr double kLingerAfter = 0.25, kLingerMost = 2.0;
struct Linger { int key = 0; double since = 0, until = 0; };  // key: a key's code, or kKeyPadB for the pad's B
inline void lingerStart(Linger& l, int key, double now) { l = Linger{key, now, now + kLingerAfter}; }
// The keyboard and the pad's menu buttons are still kept from the game. Then, or when the clock runs back, the linger
// forgets its key.
inline bool lingerStep(Linger& l, bool keyDown, double now) {
    if (!l.key) return false;
    if (now >= l.since) {
        if (keyDown && now - l.since < kLingerMost) l.until = now + kLingerAfter;
        if (now < l.until) return true;
    }
    l = Linger{};
    return false;
}

// The plugin's guard (solo.inc) stops it at the kFaultLimit-th fault within kFaultWindow seconds: Kerosene's defaults.
constexpr int kFaultLimit = 3;  constexpr double kFaultWindow = 30.0;
struct Faults { double at[kFaultLimit] = {}; int n = 0; };
// Counts a fault, keeping the last kFaultLimit times: whether this one is the kFaultLimit-th within kFaultWindow.
inline bool faultStep(Faults& f, double now) {
    if (f.n < 0 || f.n > kFaultLimit) f = Faults{};
    if (f.n == kFaultLimit) {
        std::copy(f.at + 1, f.at + kFaultLimit, f.at);
        --f.n;
    }
    f.at[f.n++] = now;
    return f.n == kFaultLimit && now - f.at[0] <= kFaultWindow;
}

// A change in the menu is saved when the menu closes, or this long after the last change with it still open, so that
// holding Right on Draw Distance writes the file once.
constexpr double kSaveAfter = 1.0;
inline bool saveDue(bool unsaved, bool menuOpen, double sinceChange) {
    return unsaved && (!menuOpen || sinceChange >= kSaveAfter);
}

// Text broken into lines of at most maxChars characters (below kWrapChars, the line's buffer) at its spaces, never
// inside a word that fits a line; a word longer than a line is cut. Text that does not fit maxLines ends in "..."
// within maxChars. No line starts or ends with a space. Returns the lines written; allocates nothing.
constexpr size_t kWrapChars = 64;      // a line's buffer; maxChars is below it
constexpr char kEllipsis[] = "...";
inline int wrapText(const char* s, size_t maxChars, int maxLines, char out[][kWrapChars]) {
    maxChars = std::min(maxChars, kWrapChars - 1);
    if (!s || !maxChars || maxLines <= 0) return 0;
    while (*s == ' ') ++s;
    size_t rest = std::strlen(s);
    while (rest && s[rest - 1] == ' ') --rest;
    const size_t dots = std::strlen(kEllipsis);
    int lines = 0;
    while (rest && lines < maxLines) {
        char* line = out[lines++];
        if (rest <= maxChars) {  // the rest fits this line
            std::memcpy(line, s, rest);
            line[rest] = 0;
            break;
        }
        const bool last = lines == maxLines;
        const size_t room = last ? maxChars - std::min(dots, maxChars) : maxChars;
        size_t cut = room;  // break before the last space within room, or cut a word longer than it
        if (s[room] != ' ')
            for (size_t k = room; k > 1; --k)
                if (s[k - 1] == ' ') {
                    cut = k - 1;
                    break;
                }
        size_t len = cut;
        while (len && s[len - 1] == ' ') --len;
        std::memcpy(line, s, len);
        line[len] = 0;
        if (last) snprintf(line + len, kWrapChars - len, "%.*s", int(maxChars - len), kEllipsis);
        s += cut;
        rest -= cut;
        while (rest && *s == ' ') {
            ++s;
            --rest;
        }
    }
    return lines;
}

}  // namespace solo
