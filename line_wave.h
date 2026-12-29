// The wave of pulses that runs along the row of arrows. Its clock, and what brings that to the beat of the music, are the plugin's own
// (probe_core.h: waveStep, waveToBeat). Here an arrow's place in the wave is its number in the row, k, by the places from one arrow to the next
// on a straight (line_bends.h), so that one between those has its share of a step. It is the arrow's for as long as it lives, whatever the
// route does.
//
//     length    the race's arrows from one front to the next; with Follows Music, while its beat is held, probe::kMusicWaveLength metres
//     lead      the place, not a whole one, that an arrow at the passing point would have
//     a pulse   is due when an arrow's count rises. A new arrow begins with the count of now, and all do when the wave gets another length
#pragma once

#include "line_roster.h"
#include "probe_core.h"

namespace line {

enum Pulse : int32_t { kPulseOff, kPulseSteady, kPulseSpeed, kPulseMusic };  // the row Pulse. Off: the clock and the counts go on, nothing is sent

struct Beat {        // of the music that can be heard, as the game gives it
    bool valid;
    double toNext;   // s to the next one
    double bpm;      // beats a minute
    int32_t inBar;   // 1 to 4
};

struct Wave {
    struct Count { uint32_t id; int32_t pulses; };  // id: the arrow it is of
    double clock, lead;
    int32_t arrows;               // from one front to the next, on a straight
    int32_t every;                // places from the one to the other
    double gap;                   // m from arrow to arrow on a straight
    double when, heard;           // when it was stepped last, and a sound beat was had last; negative: never
    probe::V3 at;                 // where the car was then
    Count counts[kRecordsMost];   // beside the arrows' records

    void start() {
        clock = lead = 0.0;
        arrows = probe::kPulseWave;
        every = 1;
        gap = 1.0;
        when = heard = -1.0;
        forget();
    }
    void forget() {
        for (Count& c : counts) c.id = 0;
    }

    // station: the car's
    void tick(const Moment& now, double station, const Rows& rows, const Bends& bends, const Beat& given) {
        const probe::Beat beat{given.valid, given.toNext, given.bpm, given.inBar};
        const probe::V3 car{float(now.at.x), float(now.at.y), float(now.at.z)};
        const bool music = rows.pulse == kPulseMusic, sounds = music && probe::beatSound(beat);
        probe::BeatHold hold{heard};
        const int was = arrows;
        gap = bends.gap * bends.every;
        every = bends.every;
        arrows = probe::kPulseWave;
        if (probe::beatHeld(hold, music, sounds, now.t)) arrows = std::max((2 * probe::kMusicWaveLength + int(gap)) / (2 * int(gap)), 1);
        heard = hold.last;
        if (arrows != was) forget();
        lead = (station + now.goneAt) / gap;
        probe::Wave wave{clock, when, at};
        if (sounds) probe::waveToBeat(wave, beat, lead, car, now.t, probe::pulseStep(arrows));
        else probe::waveStep(wave, music || rows.pulse == kPulseSpeed, car, now.t, gap, probe::pulseStep(arrows));
        clock = wave.clock;
        when = wave.when;
        at = wave.at;
    }

    // how many pulses the arrow of number k is due by now, -1 before its first
    int pulses(int k) const {
        const int ring = arrows * every, place = (k % ring + ring) % ring;
        const double since = clock - probe::pulseStep(arrows) * (place / double(every));
        return since < 0 ? -1 : static_cast<int>(std::floor(since / probe::kPulsePeriod));
    }

    // the same for a place between two arrows, by its station
    int pulsesAt(double station) const {
        const double place = station / gap, since = clock - probe::pulseStep(arrows) * (place - arrows * std::floor(place / arrows));
        return since < 0 ? -1 : static_cast<int>(std::floor(since / probe::kPulsePeriod));
    }

    // Is a pulse of the arrow in record i due? Once a tick
    bool due(int i, const Arrow& a) {
        Count& c = counts[i];
        const Count is = {a.id, pulses(a.k)};
        const bool rose = c.id == is.id && is.pulses > c.pulses;
        c = is;
        return rose;
    }
};

}  // namespace line
