/* The lock decision: which gate fails first, and how long one second's facts
 * are trusted.
 *
 * Two kinds of gate. The hard ones ask whether the receiver has a time
 * solution at all -- an anchor, a NAV-PVT date and time, a fix type of 2 or
 * above, an anchor inside the window. The soft ones ask whether this edge can
 * be believed -- refused, jammed, far from the fit -- and are voted over
 * consecutive edges, because one bad edge among good ones must not cost the
 * lock.
 *
 * The hard gates used to read NAV-PVT as each epoch arrived, so one epoch of
 * bad facts cost stratum 1 for 1.08 s. They read facts held for kFactHoldUs
 * instead: 2 s at the crystal's worst allowed rate (1 ppm) is 2 us, less than
 * the dispersion already served.
 *
 * One hard gate is not the receiver's to answer: fit or no fit. Until the
 * servo has fitted the crystal's rate the counter is unsteered, so the clock
 * runs at the crystal's own error -- 30 ppm on this board, 2 ms a minute -- and
 * a stratum-1 reply would be that far out. The gate reads a latch set by the
 * first fit, not the live sample count, so a refit after a gap or a reference
 * step costs the fit window but never the lock.
 *
 * One hard gate is not the receiver's to answer either: the counter's own phase
 * against the edge. Replies and PTP carry the counter, and the servo steers the
 * counter rather than the reading, so a counter outside the band is a claim
 * that far out however good the reading is. Hard, because it is a measurement
 * of what is being served and not a judgement about one edge -- and because a
 * voted gate only demotes: a box that has never been in lock would still claim
 * after two bad votes, which is the boot this gate is for. With the rate gate,
 * stratum 1 waits for the edge after the counter is stepped.
 *
 * Plain values in, a verdict out, no ESP-IDF headers and no state, so
 * test/lock_gate_test.cpp can state every gate and their order.
 */
#pragma once

#include <cstdint>

#include "gps/edge_policy.h"

namespace lock_gate {

/* How long the newest good NAV-PVT verdict stands after it was seen. */
constexpr int64_t kFactHoldUs = 2000000;

/* Consecutive bad edges before the soft gates demote. */
constexpr uint32_t kStreak = 3;

/* The served counter's phase against the edge beyond which the reference is
 * not locked, so a servo that is still ringing is not served as stratum 1. */
constexpr int64_t kOffsetNs = 100000;

/* How far the system clock may lag behind the counter beyond what its rate
 * error explains. Nothing rate-corrects CLOCK_REALTIME -- adjtime() takes out
 * what it is handed, once per edge, and nothing more -- so its lag is a
 * sawtooth of one second's rate error (30 us on this board), not zero. A clock
 * still handed a correction every second but no longer following it grows at
 * that same 30 us, so a band this size catches it in under twenty seconds. */
constexpr int64_t kSlewLagNs = 500000;

constexpr double kTieMaxNs = 20000.0;

/* The first gate that fails, in the order they are applied. */
enum class Reason : uint8_t {
    none,
    noAnchor,
    noTime,
    noFix,
    staleAnchor,
    noRate,
    counterPhase,
    untrusted,
    jammed,
    offset,
    tie,
};

/* The log line names the fault, not the symptom: "fix time-only" is the normal
 * steady state here, so it cannot explain a demotion. */
constexpr const char *reasonText(const Reason r)
{
    switch (r) {
    case Reason::none:
        return "in lock";
    case Reason::noAnchor:
        return "no anchor since boot";
    case Reason::noTime:
        return "no valid time for 2 s";
    case Reason::noFix:
        return "no fix for 2 s";
    case Reason::staleAnchor:
        return "anchor older than the lock window";
    case Reason::noRate:
        return "no rate fitted yet";
    case Reason::counterPhase:
        return "served counter outside the lock band";
    case Reason::untrusted:
        return "edges refused";
    case Reason::jammed:
        return "jamming reported";
    case Reason::offset:
        return "phase outside the lock band";
    case Reason::tie:
        return "residual over the lock band";
    }
    return "unknown";
}

struct Inputs {
    bool     anchored     = false;
    bool     timeValid    = false; /* a good NAV-PVT inside kFactHoldUs */
    bool     fixOk        = false; /* fix type 2 or above inside kFactHoldUs */
    int64_t  anchorAgeUs  = -1;
    int64_t  lockWindowUs = 0;
    bool     trusted      = true;
    int64_t  offsetNs     = 0;
    /* The lag CLOCK_REALTIME is expected to show: one second's rate error since
     * its last correction, from GpsTime::slewLagNs(). Zero before any rate. */
    int64_t  slewLagNs    = 0;
    /* The served counter against the edge, and whether a current edge with a
     * counter read produced that value: a stale one says nothing about where
     * the counter is now. */
    int64_t  phcPhaseNs   = 0;
    bool     phcObserved  = false;
    bool     rateKnown    = false; /* anchors in the fit, for the tie gate */
    bool     rateFitted   = false; /* a rate has been fitted since boot */
    double   tieMaxNs     = 0;
    uint8_t  jamState     = 0;
    uint32_t ppsCount     = 0; /* which edge votes; not a gate */
};

struct Verdict {
    Reason reason = Reason::none;
    bool   bad    = false; /* counts toward kStreak */
    bool   hard   = false; /* decided at once, not voted */
};

constexpr Verdict decide(const Inputs &in)
{
    if (!in.anchored) {
        return {Reason::noAnchor, false, true};
    }
    if (!in.timeValid) {
        return {Reason::noTime, false, true};
    }
    /* 5, time only, passes: it is the steady state with a held position. */
    if (!in.fixOk) {
        return {Reason::noFix, false, true};
    }
    if (in.anchorAgeUs < 0 || in.anchorAgeUs >= in.lockWindowUs) {
        return {Reason::staleAnchor, false, true};
    }
    /* An old anchor says nothing about this edge, so the phase gates apply
     * only inside the short window; that is what lets a holdover lock hold. */
    const bool fresh = in.anchorAgeUs <= edge_policy::kLockWindowUs;
    /* The box's own readiness, and the one hard gate the receiver cannot
     * answer: an unsteered counter is a 30 ppm clock. Hard so it cannot be
     * outvoted, latched so it costs the boot and not every refit. */
    if (!in.rateFitted) {
        return {Reason::noRate, false, true};
    }
    /* The counter's own phase, the second of the box's own facts: at boot it is
     * walked onto the edge at 30 ppm and the fit lands before the step does, so
     * without this the one second between them is served as stratum 1. */
    if (fresh && in.phcObserved && (in.phcPhaseNs > kOffsetNs || in.phcPhaseNs < -kOffsetNs)) {
        return {Reason::counterPhase, false, true};
    }
    if (!in.trusted) {
        return {Reason::untrusted, true, false};
    }
    /* A jammed receiver can keep a regular pulse. */
    if (in.jamState == 3) {
        return {Reason::jammed, true, false};
    }
    /* The system clock's lag, less the rate error that is expected to be in it:
     * the sawtooth is not a fault, a lag the rate does not explain is. */
    if (fresh && (in.offsetNs > in.slewLagNs + kSlewLagNs ||
                  in.offsetNs < -in.slewLagNs - kSlewLagNs)) {
        return {Reason::offset, true, false};
    }
    if (fresh && in.rateKnown && in.tieMaxNs > kTieMaxNs) {
        return {Reason::tie, true, false};
    }
    return {};
}

}  // namespace lock_gate
