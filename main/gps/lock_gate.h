/* The lock decision: which gate fails first, and how long one second's facts
 * are trusted.
 *
 * Two kinds of gate. The hard ones ask whether the receiver has a time
 * solution at all -- an anchor, a NAV-PVT date and time, a fix type of 2 or
 * above, an anchor inside the window. The soft ones ask whether this edge can
 * be believed -- refused, jammed, far from the fit -- and those are voted over
 * consecutive edges, because one bad edge among good ones must not cost the
 * lock.
 *
 * The hard gates used to be read the instant a NAV-PVT arrived, so the lock
 * followed a single epoch: one bad second of facts was enough, and that cost
 * stratum 1 for 1.08 s with nothing in the log to say which gate had tripped.
 * The facts are held for kFactHoldUs instead, so the last good verdict stands
 * for two seconds. Nothing is hidden by that: a second of the crystal's worst
 * allowed rate (1 ppm) is a microsecond, and the dispersion already served
 * grows faster than that -- while the fit's own uncertainty puts two seconds
 * of coasting in the tens of nanoseconds.
 *
 * Plain values in, a verdict out: no ESP-IDF headers and no state, so a host
 * test states each gate and the order they are applied in
 * (test/lock_gate_test.cpp).
 */
#pragma once

#include <cstdint>

#include "gps/edge_policy.h"

namespace lock_gate {

/* How long the newest good NAV-PVT verdict stands after it was seen. */
constexpr int64_t kFactHoldUs = 2000000;

/* Consecutive bad edges before the soft gates demote. */
constexpr uint32_t kStreak = 3;

/* Phase offset and worst fit residual beyond which the reference is not
 * locked, so a servo that is still ringing is not served as stratum 1. */
constexpr int64_t kOffsetNs = 100000;

constexpr double kTieMaxNs = 20000.0;

/* The first gate that fails, in the order they are applied. */
enum class Reason : uint8_t {
    none,
    noAnchor,
    noTime,
    noFix,
    staleAnchor,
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
    bool     rateKnown    = false;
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
    if (!in.trusted) {
        return {Reason::untrusted, true, false};
    }
    /* A jammed receiver can keep a regular pulse. */
    if (in.jamState == 3) {
        return {Reason::jammed, true, false};
    }
    /* An old anchor says nothing about this edge, so the phase gates apply
     * only inside the short window; that is what lets a holdover lock hold. */
    const bool fresh = in.anchorAgeUs <= edge_policy::kLockWindowUs;
    if (fresh && (in.offsetNs > kOffsetNs || in.offsetNs < -kOffsetNs)) {
        return {Reason::offset, true, false};
    }
    if (fresh && in.rateKnown && in.tieMaxNs > kTieMaxNs) {
        return {Reason::tie, true, false};
    }
    return {};
}

}  // namespace lock_gate
