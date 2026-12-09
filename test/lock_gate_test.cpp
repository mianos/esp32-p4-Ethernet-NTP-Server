/* Host tests for the lock gates: which gate fails first, whether that failure
 * is voted or immediate, and how long one NAV-PVT second's facts are trusted.
 *
 * This compiles main/gps/lock_gate.h itself, not a copy of it. The 1.08 s
 * demotion is why the hold is pinned here; the vote is pinned so a soft gate
 * cannot start demoting on single edges. The offset band is pinned with the
 * sawtooth it has to allow for: nothing rate-corrects CLOCK_REALTIME, so a
 * second of the fitted rate error is expected of it.
 *
 *     ./test/run.sh
 */
#include <cstdint>
#include <cstdio>
#include <cstring>

#include "gps/lock_gate.h"

namespace {

int gChecks = 0;
int gFailed = 0;

void expectEq(const char *what, long want, long got, int line)
{
    ++gChecks;
    if (want != got) {
        ++gFailed;
        std::printf("  FAIL %s:%d  %s: want %ld, got %ld\n", __FILE__, line, what, want, got);
    }
}

#define EXPECT(what, want, got) \
    expectEq((what), static_cast<long>(want), static_cast<long>(got), __LINE__)

/* A reference in lock, a second after an edge: every gate passes. */
lock_gate::Inputs locked(int64_t anchorAgeUs = 1000000)
{
    lock_gate::Inputs in;
    in.anchored     = true;
    in.timeValid    = true;
    in.fixOk        = true;
    in.anchorAgeUs  = anchorAgeUs;
    in.lockWindowUs = edge_policy::kLockWindowUs;
    in.trusted      = true;
    in.offsetNs     = 0;
    in.phcPhaseNs   = 0;
    in.phcObserved  = true;
    in.rateKnown    = true;
    in.rateFitted   = true;
    in.tieMaxNs     = 100.0;
    in.jamState     = 0;
    in.ppsCount     = 1;
    return in;
}

long reasonOf(const lock_gate::Inputs &in)
{
    return static_cast<long>(lock_gate::decide(in).reason);
}

void testInLock()
{
    const lock_gate::Verdict v = lock_gate::decide(locked());
    EXPECT("a locked reference fails no gate", static_cast<long>(lock_gate::Reason::none),
           static_cast<long>(v.reason));
    EXPECT("a locked reference is not a bad vote", 0, v.bad);
    EXPECT("a locked reference is not a hard stop", 0, v.hard);
}

void testHardGates()
{
    lock_gate::Inputs in = locked();

    in.anchored = false;
    EXPECT("no anchor is the first gate", static_cast<long>(lock_gate::Reason::noAnchor),
           reasonOf(in));
    EXPECT("no anchor is decided at once", 1, lock_gate::decide(in).hard);

    in = locked();
    in.timeValid = false;
    EXPECT("no valid time is the second gate", static_cast<long>(lock_gate::Reason::noTime),
           reasonOf(in));
    EXPECT("no valid time is decided at once", 1, lock_gate::decide(in).hard);

    in = locked();
    in.fixOk = false;
    EXPECT("no fix is the third gate", static_cast<long>(lock_gate::Reason::noFix), reasonOf(in));
    EXPECT("no fix is decided at once", 1, lock_gate::decide(in).hard);
    /* Fix 5, time only, is what a surveyed receiver reports: it must pass. */
    in.fixOk = true;
    EXPECT("a time-only fix passes the fix gate", static_cast<long>(lock_gate::Reason::none),
           reasonOf(in));

    in = locked();
    in.anchorAgeUs = edge_policy::kLockWindowUs;
    EXPECT("an anchor at the window is stale", static_cast<long>(lock_gate::Reason::staleAnchor),
           reasonOf(in));
    in.anchorAgeUs = edge_policy::kLockWindowUs - 1;
    EXPECT("an anchor inside the window is not", static_cast<long>(lock_gate::Reason::none),
           reasonOf(in));
    in.anchorAgeUs = -1;
    EXPECT("a negative age is no anchor", static_cast<long>(lock_gate::Reason::staleAnchor),
           reasonOf(in));
}

void testSoftGates()
{
    lock_gate::Inputs in = locked();

    in.trusted = false;
    EXPECT("a refused edge is a bad vote", 1, lock_gate::decide(in).bad);
    EXPECT("a refused edge is voted, not immediate", 0, lock_gate::decide(in).hard);
    EXPECT("a refused edge is named", static_cast<long>(lock_gate::Reason::untrusted),
           reasonOf(in));

    in          = locked();
    in.jamState = 3;
    EXPECT("critical jamming is a bad vote", static_cast<long>(lock_gate::Reason::jammed),
           reasonOf(in));
    in.jamState = 2;
    EXPECT("warning jamming is not", static_cast<long>(lock_gate::Reason::none), reasonOf(in));

    in          = locked();
    in.offsetNs = lock_gate::kSlewLagNs;
    EXPECT("an offset at the band edge is inside it", static_cast<long>(lock_gate::Reason::none),
           reasonOf(in));
    in.offsetNs = lock_gate::kSlewLagNs + 1;
    EXPECT("an offset past the band is a bad vote", static_cast<long>(lock_gate::Reason::offset),
           reasonOf(in));
    in.offsetNs = -lock_gate::kSlewLagNs - 1;
    EXPECT("the band is symmetric", static_cast<long>(lock_gate::Reason::offset), reasonOf(in));

    in          = locked();
    in.tieMaxNs = lock_gate::kTieMaxNs;
    EXPECT("a residual at the limit is inside it", static_cast<long>(lock_gate::Reason::none),
           reasonOf(in));
    in.tieMaxNs = lock_gate::kTieMaxNs + 0.5;
    EXPECT("a residual past the limit is a bad vote", static_cast<long>(lock_gate::Reason::tie),
           reasonOf(in));
    in.rateKnown = false;
    EXPECT("no rate fit means no residual to judge", static_cast<long>(lock_gate::Reason::none),
           reasonOf(in));
}

/* What a reply carries is the counter, so the counter's own phase is judged
 * beside the reading the servo steers by. A boot is the case that found this: a
 * fitted rate and an offset of a few microseconds held the lock while the
 * counter was still 2 ms from its edge. Immediate, not voted: a voted gate only
 * demotes, so a box that has never been in lock would claim after two bad votes
 * -- which is the second the fit and the step are apart. */
void testCounterPhase()
{
    lock_gate::Inputs in = locked();

    in.phcPhaseNs = lock_gate::kOffsetNs;
    EXPECT("a counter phase at the band edge is inside it",
           static_cast<long>(lock_gate::Reason::none), reasonOf(in));
    in.phcPhaseNs = lock_gate::kOffsetNs + 1;
    const lock_gate::Verdict v = lock_gate::decide(in);
    EXPECT("a counter phase past the band loses the lock",
           static_cast<long>(lock_gate::Reason::counterPhase), static_cast<long>(v.reason));
    EXPECT("and it is decided at once", 1, v.hard);
    EXPECT("so it is not waiting on votes", 0, v.bad);
    in.phcPhaseNs = -lock_gate::kOffsetNs - 1;
    EXPECT("the counter band is symmetric", static_cast<long>(lock_gate::Reason::counterPhase),
           reasonOf(in));

    /* The boot reading: a rate fitted, the reading good to 3 us, the counter
     * 2 ms behind its edge -- the fit lands before the step does. */
    in            = locked();
    in.offsetNs   = 3060;
    in.phcPhaseNs = -1985810;
    EXPECT("a fitted rate does not excuse an out-of-band counter",
           static_cast<long>(lock_gate::Reason::counterPhase), reasonOf(in));

    /* A phase nobody measured is not a phase: TIM-TP silent, or a step that
     * dropped the anchor, leaves a reading that says nothing about now. */
    in             = locked();
    in.phcObserved = false;
    in.phcPhaseNs  = 5000000;
    EXPECT("an unobserved counter is not judged", static_cast<long>(lock_gate::Reason::none),
           reasonOf(in));
    EXPECT("and it is not a bad vote", 0, lock_gate::decide(in).bad);

    /* The box's own facts, ordered: no rate at all is the larger fault, and both
     * come before the receiver's soft gates so neither can be outvoted. */
    in             = locked();
    in.rateFitted  = false;
    in.phcPhaseNs  = 5000000;
    EXPECT("no rate outranks an out-of-band counter",
           static_cast<long>(lock_gate::Reason::noRate), reasonOf(in));
    in            = locked();
    in.trusted    = false;
    in.phcPhaseNs = 5000000;
    EXPECT("the counter outranks a refused edge",
           static_cast<long>(lock_gate::Reason::counterPhase), reasonOf(in));
}

/* CLOCK_REALTIME is not rate-corrected: adjtime() moves it and leaves its rate
 * alone, so between corrections it falls behind by the rate error that built up
 * -- a sawtooth of |ratePpb| a second, not zero. One boot spent 1.04 s at
 * stratum 16 because that sawtooth crossed a band that allowed for none of it.
 * The counter's gate is hard and outranks this one, so a demotion named here is
 * one the counter did not cause. */
void testSlewLag()
{
    lock_gate::Inputs in = locked();

    /* This board: -30.176 ppm fitted, so 30.176 us a second of lag. */
    in.slewLagNs = 30176;
    in.offsetNs  = 30176;
    EXPECT("the lag a second of rate error explains is not a fault",
           static_cast<long>(lock_gate::Reason::none), reasonOf(in));
    in.offsetNs = 77855; /* the worst it showed in 120 samples */
    EXPECT("nor is the scatter above it", static_cast<long>(lock_gate::Reason::none),
           reasonOf(in));
    in.offsetNs = 30176 + lock_gate::kSlewLagNs;
    EXPECT("the band edge moves with the expected lag",
           static_cast<long>(lock_gate::Reason::none), reasonOf(in));
    in.offsetNs = 30176 + lock_gate::kSlewLagNs + 1;
    EXPECT("a lag the rate does not explain is a bad vote",
           static_cast<long>(lock_gate::Reason::offset), reasonOf(in));
    in.offsetNs = -30176 - lock_gate::kSlewLagNs - 1;
    EXPECT("and the band is symmetric", static_cast<long>(lock_gate::Reason::offset), reasonOf(in));

    /* A clock still handed a correction every second but no longer following
     * it lags by the same 30 us a second, so the band is no hiding place:
     * twenty seconds of that is a demotion. */
    in.slewLagNs = 30176;
    in.offsetNs  = 601000;
    EXPECT("a clock that stopped following still demotes",
           static_cast<long>(lock_gate::Reason::offset), reasonOf(in));

    /* Before the first slew there is no rate to expect; noRate holds the lock
     * until the first fit, and the slack alone is the band after it. */
    in          = locked();
    in.offsetNs = lock_gate::kSlewLagNs + 1;
    EXPECT("with no expected lag the band is the slack",
           static_cast<long>(lock_gate::Reason::offset), reasonOf(in));
}

void testOrder()
{
    /* The first failing gate is the one logged, so the order is a decision:
     * "edges refused" must not hide "no valid time". */
    lock_gate::Inputs in = locked();
    in.anchored          = false;
    in.timeValid         = false;
    in.trusted           = false;
    EXPECT("the anchor is asked first", static_cast<long>(lock_gate::Reason::noAnchor),
           reasonOf(in));

    in           = locked();
    in.timeValid = false;
    in.trusted   = false;
    EXPECT("then the time", static_cast<long>(lock_gate::Reason::noTime), reasonOf(in));

    in          = locked();
    in.trusted  = false;
    in.jamState = 3;
    in.offsetNs = lock_gate::kSlewLagNs + 1;
    EXPECT("a refused edge is reported over a jam", static_cast<long>(lock_gate::Reason::untrusted),
           reasonOf(in));

    in          = locked();
    in.jamState = 3;
    in.offsetNs = lock_gate::kSlewLagNs + 1;
    EXPECT("a jam is reported over an offset", static_cast<long>(lock_gate::Reason::jammed),
           reasonOf(in));
}

/* Boot. The first fit lands at kRateMinSamples anchors, about 68 s in, and
 * until then the counter is unsteered: this gate is what keeps stratum 1 back
 * through that minute. */
void testRateGate()
{
    lock_gate::Inputs       in = locked();
    in.rateFitted              = false;
    const lock_gate::Verdict v = lock_gate::decide(in);
    EXPECT("no rate fitted yet fails the lock", static_cast<long>(lock_gate::Reason::noRate),
           static_cast<long>(v.reason));
    EXPECT("no rate fitted yet is decided at once", 1, v.hard);
    EXPECT("no rate fitted yet is not a bad vote", 0, v.bad);

    /* The latch, not the live count: a refit after a gap leaves rateKnown
     * false and the lock alone. */
    in.rateFitted = true;
    in.rateKnown  = false;
    EXPECT("a refit keeps the lock", static_cast<long>(lock_gate::Reason::none), reasonOf(in));

    /* Receiver faults are named first: a dead receiver is not a servo that has
     * not fitted yet. */
    in            = locked();
    in.rateFitted = false;
    in.anchored   = false;
    EXPECT("no anchor outranks no rate", static_cast<long>(lock_gate::Reason::noAnchor),
           reasonOf(in));
    in             = locked();
    in.rateFitted  = false;
    in.anchorAgeUs = edge_policy::kLockWindowUs;
    EXPECT("a stale anchor outranks no rate", static_cast<long>(lock_gate::Reason::staleAnchor),
           reasonOf(in));
    /* And it outranks the soft gates, which is why it is hard: a soft gate
     * ahead of it would leave a boot-time lock to the vote. */
    in            = locked();
    in.rateFitted = false;
    in.trusted    = false;
    EXPECT("no rate outranks a refused edge", static_cast<long>(lock_gate::Reason::noRate),
           reasonOf(in));
}

void testStaleAnchorIgnoresPhase()
{
    /* In holdover the anchor is minutes old and the phase is meaningless: the
     * lock must not be lost to it. */
    lock_gate::Inputs in = locked(120000000);
    in.lockWindowUs      = 600000000;
    in.offsetNs          = 5000000;
    in.phcPhaseNs        = 5000000;
    in.tieMaxNs          = 50000.0;
    EXPECT("an old anchor does not judge the phase", static_cast<long>(lock_gate::Reason::none),
           reasonOf(in));
    EXPECT("and it is not a bad vote", 0, lock_gate::decide(in).bad);
}

void testHold()
{
    /* The numbers the README quotes: two seconds of facts, three bad edges. */
    EXPECT("facts stand for two seconds", 2000000, lock_gate::kFactHoldUs);
    EXPECT("three bad edges demote", 3, lock_gate::kStreak);
}

void testReasonText()
{
    constexpr lock_gate::Reason kAll[] = {
        lock_gate::Reason::none,      lock_gate::Reason::noAnchor,    lock_gate::Reason::noTime,
        lock_gate::Reason::noFix,     lock_gate::Reason::staleAnchor, lock_gate::Reason::noRate,
        lock_gate::Reason::counterPhase, lock_gate::Reason::untrusted, lock_gate::Reason::jammed,
        lock_gate::Reason::offset,    lock_gate::Reason::tie,
    };
    for (const lock_gate::Reason r : kAll) {
        EXPECT("every reason has text", 1, std::strlen(lock_gate::reasonText(r)) > 0 ? 1 : 0);
        for (const lock_gate::Reason other : kAll) {
            if (other != r) {
                EXPECT("no two reasons read the same", 1,
                       std::strcmp(lock_gate::reasonText(r), lock_gate::reasonText(other)) != 0
                           ? 1
                           : 0);
            }
        }
    }
}

}  // namespace

int main()
{
    testInLock();
    testHardGates();
    testRateGate();
    testCounterPhase();
    testSlewLag();
    testSoftGates();
    testOrder();
    testStaleAnchorIgnoresPhase();
    testHold();
    testReasonText();

    std::printf("%d checks, %d failed\n", gChecks, gFailed);
    return gFailed == 0 ? 0 : 1;
}
