/* The servo's verdict on one PPS edge: whether it is the next second, whether it
 * is close enough to the fit to be anchored from, and whether it is a spike.
 *
 * Each gate here was added by its own measurement -- regular spacing, second
 * continuity, a resumed gap, the outlier window, the spike count -- and until
 * now they were eight bare booleans inside anchor(), where nothing could reach
 * them. Plain values in, a verdict out: no ESP-IDF headers and no state, so a
 * host test can state what each gate does (test/edge_policy_test.cpp) and the
 * caller keeps the locking. */
#pragma once

#include <cstdint>

namespace edge_policy {

/* Gates. Named here, next to the code that applies them and the test that
 * asserts them, so a change is a change the test sees. */
constexpr int64_t kRegularMinUs = 900000;  /* outside: a missed or extra pulse */
constexpr int64_t kRegularMaxUs = 1100000;
constexpr int64_t kResumeGapUs  = 3000000; /* a gap this long ends the lock */
constexpr int64_t kLockWindowUs = 3000000; /* past this there is no fit to be far from */
constexpr int64_t kSpikeNs      = 1000000; /* 1 ms: a corrupt pulse */
constexpr int64_t kOutlierNs    = 20000;   /* 20 us: refused, so it cannot hold the fit */

/* Consecutive refused edges after which the fit is discarded and rebuilt. */
constexpr uint32_t kReacquireStreak = 45;

struct Inputs {
    bool    havePreviousEdge    = false;
    int64_t gapSinceEdgeUs      = 0; /* previous edge to this one */
    bool    previousSecondKnown = false;
    int64_t secondDelta         = 0; /* module seconds advanced across the gap */
    bool    haveAnchor          = false;
    bool    rateKnown           = false; /* enough samples for a fit */
    int64_t sinceAnchorUs       = 0;     /* anchor to this edge */
    int64_t errorNs             = 0;     /* this edge against the prediction */
};

struct Verdict {
    bool spaced  = false; /* the next second, after a regular or a resumed gap */
    bool outlier = false; /* far from the fit: not anchored */
    bool trusted = false; /* anchored, fitted and steered */
    /* Over kSpikeNs, so also over kOutlierNs: a spike is never trusted, it is
     * only counted separately from an ordinary outlier. */
    bool spike   = false;
};

/* The instant an edge is measured against: the anchor plus the elapsed time,
 * less the rate error. A positive rate runs fast. The rate term divides 64 bits,
 * and keeping it here is what keeps that division out of the section the PPS
 * interrupt waits on. */
constexpr int64_t predictUtcNs(int64_t anchorUtcNs, int64_t sinceAnchorUs, int32_t ratePpb)
{
    return anchorUtcNs + sinceAnchorUs * 1000 - sinceAnchorUs * ratePpb / 1000000;
}

/* Seconds the module's clock should advance across a gap: rounded to the
 * nearest second, and one where there is no gap to go on. */
constexpr int64_t expectedSeconds(bool havePreviousEdge, int64_t gapSinceEdgeUs)
{
    return havePreviousEdge ? (gapSinceEdgeUs + 500000) / 1000000 : 1;
}

inline Verdict decide(const Inputs &in)
{
    Verdict v;
    const bool regular =
        !in.havePreviousEdge ||
        (in.gapSinceEdgeUs >= kRegularMinUs && in.gapSinceEdgeUs <= kRegularMaxUs);
    const bool advance =
        in.previousSecondKnown &&
        in.secondDelta == expectedSeconds(in.havePreviousEdge, in.gapSinceEdgeUs);
    /* An edge that ends a long gap is accepted despite its spacing: the fit
     * restarts across it, so continuity is all that is being asked. */
    const bool resumed = in.havePreviousEdge && in.gapSinceEdgeUs >= kResumeGapUs;
    v.spaced           = advance && (regular || resumed);

    /* An outlier needs a fit to be far from, and the fit only speaks for the
     * lock window. A spike does not: it is also counted before the rate is
     * known, which is how a corrupt pulse gets noticed during acquisition. */
    const bool anchorWindow = v.spaced && in.haveAnchor && in.sinceAnchorUs < kLockWindowUs;
    const bool fitWindow    = anchorWindow && in.rateKnown;
    v.outlier = fitWindow && (in.errorNs > kOutlierNs || in.errorNs < -kOutlierNs);
    v.trusted = v.spaced && !v.outlier;
    v.spike   = anchorWindow && (in.errorNs > kSpikeNs || in.errorNs < -kSpikeNs);
    return v;
}

} // namespace edge_policy
