// The Drawer: how strongly each arrow is shown, and what the game is told of its icon. It decides nothing about where an arrow lies.
//
//     a record     has one icon at most. The icon belongs to the arrow by its id: a record that was taken over has another arrow, so the old
//                  icon goes and the new one comes, in one tick
//     the step     the arrow's own (Roster), held down by presence and by the age of its icon. An icon is out exactly while it is 1 or more:
//                  so the passing point, the end of a fade and a hidden line are one rule
//     a tick       the icons that go; what changed of the others; the icons that come, kCreates at most, the nearest first
//     the light    what the game is told of the strength is the step's part of `share`, the row Transparency's: so every fade runs in the same steps
//                  and the same time, from a lighter arrow
//     sent         a pose is compared with the one last sent, so nothing adds up below kPoseLeast
//     lost         the game has no such icon any more: it may have cleared them all, so all others are asked at once, and they are made again
//     refused      the game has none to spare: no more in this tick. The place stays open, and the row gets no new arrow in the next
#pragma once

#include "line_height.h"

namespace line {

enum class Answer : uint8_t { ok, refused, lost };
struct Pose {             // how a chevron lies
    P3 at;                // its z is the height that is shown
    P2 way;
    double along, across; // how much the ground rises a metre its way, and to its right
    double size, tilt;    // m; degrees
    double thick;         // so many times the game's own
};
// An icon port, `Icons` below, is any type with these; i is an arrow's record:
//     bool start()                                       before the first create. False: the icons cannot be moved in this session
//     Answer create(int i, const Pose&, double share)
//     Answer write(int i, const Pose&)
//     Answer size(int i, double metres)
//     Answer strength(int i, double share)
//     Answer pulse(int i, double metres)                 the size is written behind it: a pulse clears it
//     Answer alive(int i)
//     void remove(int i)
// A template and no virtual functions: the plugin's port has no linkage, and a table of its functions would carry a sum of the source
// file's path into the plugin.

constexpr double kPoseLeast = 0.002;  // m: a pose is sent when some point of the chevron would lie so far from where it was last put
constexpr double kAskEvery = 1.0;     // s after which an icon that gave no answer is asked whether it is still there

struct ToDraw {           // an arrow, as the Drawer is given it
    int32_t i;            // its record
    uint32_t id;
    double station;       // the lowest is made first
    bool leaves, pulse;   // pulse: one is due
    int32_t step;         // its own strength
    Pose pose;
};

struct Drawer {
    struct Drawn {        // what the game was last told of an icon. id: the arrow it belongs to, 0: there is none
        uint32_t id;
        Pose pose;
        int32_t step;
        double share;
        double since, asked;  // when it was made; when it last gave an answer
    };
    Drawn drawn[kRecordsMost];              // beside the arrows' records
    bool refused;                           // a place waits because the game had no icon to spare
    int32_t creates, removes, icons;        // made and taken away in this tick; out behind it
    List<ToDraw, kRecordsMost> arrows;      // this tick's, filled by the caller

    void start() {
        for (Drawn& d : drawn) d.id = 0;
        refused = false;
        creates = removes = icons = 0;
        arrows.n = 0;
    }

    // how strongly it is shown. d: what the game was told of this very arrow, or null
    static int shown(const ToDraw& a, const Drawn* d, double presence, double now) {
        if (a.leaves) return d ? std::min(a.step, d->step) : 0;
        const double rise = d ? std::max((now - d->since) / kArrowRise, 1.0 / kSteps) : 1.0 / kSteps;
        return std::min({int(a.step), steps(presence), steps(rise)});
    }

    // how far some point of the chevron would lie from where it was
    static double moved(const Pose& a, const Pose& b) {
        const double turned = std::fabs(std::atan2(a.way.x * b.way.y - a.way.y * b.way.x, a.way.x * b.way.x + a.way.y * b.way.y));
        return std::hypot(dist(a.at, b.at), a.at.z - b.at.z) +
               b.size / 2 * (turned + std::fabs(b.along - a.along) + std::fabs(b.across - a.across));
    }

    // share: how strongly an arrow is shown that is all there
    template <class Icons>
    void tick(double now, double presence, double share, Icons& port) {
        creates = removes = 0;
        const ToDraw* of[kRecordsMost] = {};
        int step[kRecordsMost] = {};
        for (const ToDraw& a : arrows) of[a.i] = &a;
        for (int i = 0; i < kRecordsMost; ++i) {
            Drawn& d = drawn[i];
            if (!d.id) continue;
            if (of[i] && of[i]->id == d.id) step[i] = shown(*of[i], &d, presence, now);
            if (step[i]) continue;
            port.remove(i);  // (first of all: it frees the game's place in the same tick)
            d.id = 0;
            ++removes;
        }

        bool lost = false;
        for (int i = 0; i < kRecordsMost; ++i)
            if (drawn[i].id && !send(i, *of[i], step[i], share, now, port)) lost = true;
        if (lost)
            for (int i = 0; i < kRecordsMost; ++i)
                if (drawn[i].id && port.alive(i) == Answer::lost) drawn[i].id = 0;

        refused = false;
        while (creates < kCreates) {
            const ToDraw* next = nullptr;
            for (const ToDraw& a : arrows)
                if (!drawn[a.i].id && shown(a, nullptr, presence, now) && (!next || a.station < next->station)) next = &a;
            if (!next) break;
            const int first = shown(*next, nullptr, presence, now);
            refused = port.create(next->i, next->pose, double(first) / kSteps * share) != Answer::ok;
            if (refused) break;
            drawn[next->i] = {next->id, next->pose, first, share, now, now};
            ++creates;
        }
        icons = 0;
        for (const Drawn& d : drawn) icons += d.id != 0;
    }

    // What changed of one icon. A leaving arrow lies still, is not pulsed and keeps its share: the arrows that come in its place may be of another
    // kind of route, with rows of their own. False: the game has it no more
    template <class Icons>
    bool send(int i, const ToDraw& a, int step, double share, double now, Icons& port) {
        Drawn& d = drawn[i];
        bool asked = false, there = true;
        const auto told = [&](Answer answer) {
            asked = true;
            there = answer != Answer::lost;
        };
        if (a.leaves) {
            share = d.share;
        } else {
            const bool sized = a.pose.size != d.pose.size;
            if (sized || a.pose.tilt != d.pose.tilt || a.pose.thick != d.pose.thick || moved(d.pose, a.pose) >= kPoseLeast) {
                told(port.write(i, a.pose));
                d.pose = a.pose;
            }
            if (there && sized) told(port.size(i, a.pose.size));
            if (there && a.pulse) told(port.pulse(i, a.pose.size));
        }
        if (there && (step != d.step || share != d.share)) {
            told(port.strength(i, double(step) / kSteps * share));
            d.step = step;
            d.share = share;
        }
        if (!asked && now - d.asked >= kAskEvery) told(port.alive(i));
        if (asked) d.asked = now;
        if (!there) d.id = 0;
        return there;
    }

    // every icon at once
    template <class Icons>
    void stop(Icons& port) {
        for (int i = 0; i < kRecordsMost; ++i)
            if (drawn[i].id) port.remove(i);
        start();
    }
};

// ---- a model of the game's icons ----------------------------------------------------------------------------------------------
// For the tests: the game's table and the port over it.
struct ModelIcons {
    struct Slot {
        bool ours;
        P3 at;
        double size, strength;
    };
    struct Icon { int32_t slot; P3 at; };  // slot -1: none. at: the place last written, by which the game's slot is known to be ours still
    enum Call { kCreate, kWrite, kStrength, kSize, kPulse, kAlive, kRemove, kCalls };

    // the game's side
    Slot slots[kIcons];
    int32_t game;          // so many more it holds itself
    int32_t refuses;       // so many creates come back with none
    bool writable;
    // the port's
    Icon icon[kRecordsMost];
    int32_t calls[kCalls]; // so far

    // a game that has just begun
    void fresh() {
        for (Slot& s : slots) s = {};
        game = refuses = 0;
        writable = true;
        for (Icon& c : icon) c.slot = -1;
        for (int32_t& n : calls) n = 0;
    }
    int used() const {
        int n = game;
        for (const Slot& s : slots) n += s.ours;
        return n;
    }

    // what an unload left hidden goes, before anything is made
    bool start() {
        if (!writable) return false;
        for (Slot& s : slots) s.ours = false;
        for (Icon& c : icon) c.slot = -1;
        return true;
    }
    Answer create(int i, const Pose& pose, double share) {
        ++calls[kCreate];
        if (refuses > 0) {
            --refuses;
            return Answer::refused;
        }
        if (used() >= kIcons - kSpare) return Answer::refused;
        int n = 0;
        while (slots[n].ours) ++n;
        slots[n] = {true, pose.at, pose.size, share};
        icon[i] = {n, pose.at};
        return Answer::ok;
    }
    // the slot of a record's icon; null, and the icon forgotten, when it is not ours any more
    Slot* slotOf(int i) {
        Icon& c = icon[i];
        if (c.slot >= 0 && slots[c.slot].ours && slots[c.slot].at == c.at) return &slots[c.slot];
        c.slot = -1;
        return nullptr;
    }
    Answer write(int i, const Pose& pose) {
        ++calls[kWrite];
        Slot* s = slotOf(i);
        if (!s) return Answer::lost;
        s->at = icon[i].at = pose.at;
        return Answer::ok;
    }
    Answer size(int i, double metres) { return sized(kSize, i, metres); }
    Answer pulse(int i, double metres) { return sized(kPulse, i, metres); }
    Answer sized(Call call, int i, double metres) {
        ++calls[call];
        Slot* s = slotOf(i);
        if (!s) return Answer::lost;
        s->size = metres;
        return Answer::ok;
    }
    Answer strength(int i, double share) {
        ++calls[kStrength];
        Slot* s = slotOf(i);
        if (!s) return Answer::lost;
        s->strength = share;
        return Answer::ok;
    }
    Answer alive(int i) {
        ++calls[kAlive];
        return slotOf(i) ? Answer::ok : Answer::lost;
    }
    void remove(int i) {
        ++calls[kRemove];
        if (Slot* s = slotOf(i)) s->ours = false;
        icon[i].slot = -1;
    }
    // The plugin is being freed, no call into the game may be made: what is lit is hidden in memory, the leaving arrows' too
    void unloaded() {
        for (int i = 0; i < kRecordsMost; ++i)
            if (Slot* s = slotOf(i)) s->strength = 0.0;
    }
};

}  // namespace line
