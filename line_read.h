// How a slot's route is read from the game's memory, and where a slot keeps its parts.
#pragma once
#include "probe_core.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>

namespace line {

constexpr int kLongMost = 768;  // the most points of a read
struct RawPoint { uint8_t bytes[16]; };  // a route point as the game holds it: x, y, z and a fourth float
enum LongStop : uint8_t { kStopLength, kStopCount, kStopCap, kStopNotFinite, kStopFailed };  // bits 0 to 2 of the flags
constexpr uint8_t kLongDiffered = 8;  // bit 3: the second look found other points (a is not 0) or another count
struct LongMeta {
    int32_t countBefore, countAfter;  // -1: not read. countAfter also when the second look at the points failed
    uint16_t n;                       // points read
    float readTo;                     // the path length at which the read was to stop
    uint8_t flags;
    uint8_t a;
};
constexpr int kLookAgain = 16;  // points looked at again, at each end of the read
struct LongAgain { uint16_t index; RawPoint raw; };  // a point that differed at the second look, as it was then

// Where a route slot keeps its point count, its turn list's count and pointer, and its points.
constexpr size_t kSlotCountAt = 0x10, kSlotTurnsAt = 0x84, kSlotTurnsPointerAt = 0x88, kSlotPointsAt = 0xA0;

inline bool same(const RawPoint& a, const RawPoint& b) { return std::memcmp(&a, &b, sizeof a) == 0; }

constexpr float kReadBeyond = 190.f;  // m of the route that are read beyond the reach

// A read of a slot's route: pts holds meta.n points, `again` the meta.a that differed at the second look.
struct LongRead {
    LongMeta meta;
    LongAgain again[2 * kLookAgain];
    RawPoint pts[kLongMost];
};

// Reads a slot's route from its first point on, in pieces of 16 as the engine does: until the path (flat, as the
// engine measures it) is `until` metres long, or the count is reached, or kLongMost points, or a point is not finite,
// or a read fails. The piece in which it stops is kept whole, so that the engine's shorter read is the start of this
// one. Then the count, the first 16 and the last 16 points are read again. read(at, to, bytes): false when it cannot.
template <class Read>
void readLong(LongRead& r, uint64_t countAt, uint64_t pointsAt, double until, Read&& read) {
    constexpr int kPiece = 16;
    r.meta = LongMeta{-1, -1, 0, float(until), 0, 0};
    int32_t count = 0;
    const bool counted = read(countAt, &count, sizeof count);
    if (counted) r.meta.countBefore = count;
    int n = 0;
    LongStop stop = kStopFailed;
    probe::V3 last{};
    double path = 0;
    for (bool more = counted; more;) {
        if (n >= count || n >= kLongMost) {
            stop = n >= count ? kStopCount : kStopCap;
            break;
        }
        const int piece = std::min({kPiece, count - n, kLongMost - n});
        if (!read(pointsAt + uint64_t(n) * sizeof(RawPoint), r.pts + n, size_t(piece) * sizeof(RawPoint))) break;
        for (int k = n; k < n + piece && more; ++k) {
            probe::V3 p;
            std::memcpy(&p, &r.pts[k], sizeof p);
            if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) {
                stop = kStopNotFinite;
                more = false;
            } else {
                if (k > 0) path += probe::flatDist(last, p);
                last = p;
                if (path >= until) stop = kStopLength, more = false;
            }
        }
        n += piece;
    }
    r.meta.n = uint16_t(n);

    bool looked = read(countAt, &count, sizeof count);
    auto lookAgain = [&](int from, int to) {
        RawPoint now[kLookAgain];
        if (from >= to || !looked) return;
        looked = read(pointsAt + uint64_t(from) * sizeof *now, now, size_t(to - from) * sizeof *now);
        for (int k = from; k < to && looked; ++k)
            if (!same(now[k - from], r.pts[k])) r.again[r.meta.a++] = {uint16_t(k), now[k - from]};
    };
    lookAgain(0, std::min(kLookAgain, n));
    lookAgain(std::max(kLookAgain, n - kLookAgain), n);
    if (looked) r.meta.countAfter = count;
    const bool recounted = counted && looked && count != r.meta.countBefore;
    r.meta.flags = uint8_t(stop | (r.meta.a || recounted ? kLongDiffered : 0));
}

}  // namespace line
