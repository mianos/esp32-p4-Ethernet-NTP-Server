/* When a learned PPS floor may replace the one in NVS.
 *
 * The floor is the fixed path from the edge to the clock read, so a lower one is
 * a better measurement -- but a running minimum keeps finding a nanosecond, and
 * a floor written on every lucky capture becomes the value every later boot is
 * seeded with. These gates are what make a write mean something: enough edges to
 * have measured the path, floors a few edges agree on, a real improvement, and a
 * gap since the last write.
 *
 * A boot on a slower path must never overwrite a better floor, which is the bug
 * that made this a module rather than four booleans in service(): a reboot that
 * lost 400 ns was saving its own worse floor inside the same second.
 *
 * Plain values in, a verdict out: no ESP-IDF headers and no state, so a host
 * test can state what each gate does (test/floor_persist_test.cpp). */
#pragma once

#include <cstdint>

namespace floor_persist {

/* Edges within kBandNs of a floor that corroborate it: one lucky capture is not
 * a property of the path. */
constexpr int64_t  kBandNs      = 200;
constexpr uint32_t kCorroborate = 3;
/* Edges before any write is considered. The seed came from NVS and this boot has
 * not yet earned the right to replace it. */
constexpr uint32_t kSettleEdges = 30;
/* Only a real improvement is written; a path that changed moves by
 * microseconds, not by a nanosecond at a time. */
constexpr int64_t kImproveNs = 50;
/* At most one write in this long, which bounds a path still walking down. */
constexpr int64_t kGapUs = 600000000;

/* Both floors are written together: they are properties of the same path from
 * the same board, and one without the other would seed the next boot with a
 * stamp figure measured against a different PHC figure. */
enum Which : unsigned { kStamp = 1, kPhc = 2 };

struct Gate {
    int64_t  stampFloorNs = 0; /* this boot's own floor */
    int64_t  phcFloorNs   = 0;
    int64_t  savedStampNs = 0; /* what NVS holds; 0 when the key is missing */
    int64_t  savedPhcNs   = 0;
    uint32_t stampBand    = 0; /* edges within kBandNs of stampFloorNs */
    uint32_t phcBand      = 0;
    uint32_t edges        = 0;
    bool     wroteBefore  = false; /* a floor has been written before */
    int64_t  sinceSaveUs  = 0;     /* since that write */
    bool     inFlight     = false;
};

/* A saved floor this far above what this boot corroborates is stale, not
 * better: the path itself changed, because a firmware change moved the handler
 * or a different clock source is being read. The rule below ("a slower boot
 * must never overwrite a better floor") is right for a nanosecond of luck and
 * wrong for a path that moved, and while it was absolute a stale seed biased
 * every stamp of every boot after it. */
constexpr int64_t kStaleNs = 500;

constexpr bool stale(int64_t floorNs, int64_t savedNs)
{
    return savedNs != 0 && floorNs > 0 && floorNs - savedNs > kStaleNs;
}

constexpr bool corroborated(uint32_t band)
{
    return band >= kCorroborate;
}

/* A floor worth writing: a missing key means anything measured is worth saving,
 * and otherwise it has to beat what is stored by more than kImproveNs. */
constexpr bool worthSaving(int64_t floorNs, int64_t savedNs)
{
    return savedNs == 0 || floorNs + kImproveNs <= savedNs;
}

struct Verdict {
    unsigned which = 0; /* the floors that justify the write; 0 for none */

    bool due() const { return which != 0; }
};

inline Verdict judge(const Gate &g)
{
    Verdict v;
    if (g.inFlight || g.stampFloorNs <= 0 || g.phcFloorNs <= 0) {
        return v;
    }
    if (g.edges < kSettleEdges || !corroborated(g.stampBand) || !corroborated(g.phcBand)) {
        return v;
    }
    if (worthSaving(g.stampFloorNs, g.savedStampNs)) {
        v.which |= kStamp;
    }
    if (worthSaving(g.phcFloorNs, g.savedPhcNs)) {
        v.which |= kPhc;
    }
    if (v.which == 0) {
        return v;
    }
    if (g.wroteBefore && g.sinceSaveUs < kGapUs) {
        v.which = 0;
    }
    return v;
}

} // namespace floor_persist
