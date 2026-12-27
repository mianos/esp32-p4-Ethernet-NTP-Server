/* PPS interrupt latency, and the stamps with its variable part removed.
 *
 * A GPIO ETM event captures a GPTimer at the edge; the handler reads the same
 * timer, and the difference is its latency. The floor (the fixed path) cancels
 * in the fit; the excess over it is subtracted from the stamps. */
#pragma once

#include <cstdint>
#include "esp_err.h"

namespace pps_latency {

/* Six buckets, as upper bounds in ns: under 1 us, 1-2, 2-5, 5-10, 10-20, over
 * 20. The last one is unbounded. */
struct Stats {
    uint32_t edges;
    uint32_t unmatched; /* the capture did not land between the reads */
    uint32_t dropped;   /* a clock read was itself stalled, so the edge was not used */
    uint32_t stampStalls; /* dropped because the mono read took longer than its floor */
    uint32_t phcStalls;   /* dropped because the PHC read took longer than its floor */
    int64_t  lastNs;
    int64_t  minNs; /* the floor: the fixed path, which the fit absorbs */
    int64_t  maxNs;
    /* The two floors the stamps are corrected against, and what the last
     * edge had taken off each. Their difference is what the two anchors
     * served time can be taken from can disagree by. */
    int64_t  stampFloorNs;
    int64_t  phcFloorNs;
    int64_t  lastStampTrimNs;
    int64_t  lastPhcLateNs;
    /* How long this edge's PHC read took. ptp::nowNs() reads the EMAC
     * PTP registers directly, with no bus transaction. */
    int64_t  lastPhcReadNs;
    int64_t  lastStampSpanNs;
    int64_t  lastPhcSpanNs;
    int64_t  minStampSpanNs;
    int64_t  minPhcSpanNs;
    int64_t  lastStampStallSpanNs;
    int64_t  lastPhcStallSpanNs;
    int64_t  maxStampSpanNs;
    int64_t  maxPhcSpanNs;
    /* CPU cycles the reads themselves took. The GPTimer spans above also
     * include the bracket reads, so only these decide a stall. */
    uint32_t lastMonoCycles;
    uint32_t minMonoCycles;
    uint32_t maxMonoCycles;
    uint32_t lastPhcCycles;
    uint32_t minPhcCycles;
    uint32_t maxPhcCycles;
    int64_t  phcReadMinNs;
    int64_t  phcReadMaxNs;
    uint32_t phcReadHist[6];
    /* What NVS holds as far as this boot knows: the seed, then whatever this
     * boot has since written back. The value this boot was seeded with, the
     * best it has reached on its own, and how many times they have been saved.
     * seenNs above seedNs means the path has got slower since it was saved. */
    int64_t  storedStampNs;
    int64_t  storedPhcNs;
    int64_t  seedStampNs;
    int64_t  seedPhcNs;
    int64_t  seenStampNs;
    int64_t  seenPhcNs;
    /* Edges that landed within the persistence band of each floor: how well the
     * floor is corroborated, which decides whether it may be saved at all. */
    uint32_t stampBand;
    uint32_t phcBand;
    bool     seeded;
    uint32_t writes;
    uint32_t hist[6];
};

/* Call once, from the core the PPS interrupt is installed on and before the
 * handler is. Returns an error if the timer, the ETM event or the channel
 * cannot be had; the probe is then inactive. */
esp_err_t begin(int pin);

/* The edge as the handler should record it. */
struct Edge {
    int64_t edgeNs;    /* the mono stamp, less this edge's wait above the floor */
    int64_t phcLateNs; /* the same for the PHC read, to subtract from it */
    bool    placed;    /* false: a read stalled between its brackets, so drop the edge */
};

/* The handler's probe reads, around its mono stamp and its PHC read.
 * The GPTimer brackets place each read against the edge. The cycle
 * brackets, taken inside the same calls, time each read alone, so a
 * slow bracket read cannot drop a good edge. */
void beforeStamp();
void afterStamp();
void afterPhc();

/* Publishes this edge's figures and returns its corrected stamps. Without a
 * running probe or a usable capture the stamps come back as taken. Safe with
 * the flash cache off. */
Edge finish(int64_t stampNs);

/* The last edge and its latency, for the anchor to compare with the fit error.
 * Keyed by the corrected stamp in us, as recorded. False when that stamp is not
 * the last one, or it had no usable capture. */
bool forEdge(int64_t stampUs, int64_t *ns);

/* A consistent copy of the counters. False when the probe is not running. */
bool stats(Stats *out);

/* Clear the dropped-edge count. Called once when GPS first locks, so the
 * quality value starts with the locked receiver rather than the boot. */
void resetDropped();

/* Saves the floors when this boot has learned a lower one than NVS holds. Call
 * it from a task at about 1 Hz; the write runs on its own short-lived task, off
 * the timing core, so erasing a page cannot hold up the receiver. */
void service();

}  // namespace pps_latency
