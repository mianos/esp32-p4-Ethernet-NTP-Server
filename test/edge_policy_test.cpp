/* Host tests for the edge gates: what makes a PPS edge the next second, what
 * makes it an outlier, and what makes it a spike.
 *
 * This compiles main/gps/edge_policy.h itself -- not a twin of it -- because
 * these gates decide lock. A gap accepted as a second when it is not one shifts
 * every later anchor by a whole second; an edge refused as an outlier when it is
 * real opens a gap the fit has to restart across. Both were bugs found on the
 * bench, so both are pinned here.
 *
 *     ./test/run.sh
 */
#include <cstdint>
#include <cstdio>

#include "gps/edge_policy.h"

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

/* A steady stream that is already locked: the shape most edges arrive in. */
edge_policy::Inputs locked(int64_t gapUs = 1000000, int64_t errorNs = 0)
{
    edge_policy::Inputs in;
    in.havePreviousEdge    = true;
    in.gapSinceEdgeUs      = gapUs;
    in.previousSecondKnown = true;
    in.secondDelta         = 1;
    in.haveAnchor          = true;
    in.rateKnown           = true;
    in.sinceAnchorUs       = gapUs;
    in.errorNs             = errorNs;
    return in;
}

bool spaced(int64_t gapUs, int64_t secondDelta)
{
    edge_policy::Inputs in = locked(gapUs);
    in.secondDelta         = secondDelta;
    return edge_policy::decide(in).spaced;
}

/* The first edge has no previous second to be continuous with, so it cannot be
 * accepted as the next one: it arms the count. The second edge is the first that
 * can be anchored -- which also means a reboot always costs one edge of lock, and
 * that is worth having in writing. */
void testFirstEdge()
{
    edge_policy::Inputs in;
    const auto          v = edge_policy::decide(in);
    EXPECT("the first edge is not spaced", false, v.spaced);
    EXPECT("the first edge is not trusted", false, v.trusted);
    EXPECT("the first edge is not an outlier", false, v.outlier);
    EXPECT("the first edge is not a spike", false, v.spike);

    /* The edge after it, with a gap that agrees with the second it names, is. */
    edge_policy::Inputs second = locked();
    second.haveAnchor          = false;
    second.rateKnown           = false;
    const auto sv              = edge_policy::decide(second);
    EXPECT("the second edge is the first anchor", true, sv.trusted);
    EXPECT("the second edge is not yet an outlier", false, sv.outlier);
}

/* Spacing accepted as the next second. 900 ms to 1.1 s either side; outside is a
 * missed or an extra pulse. */
void testSpacing()
{
    EXPECT("1.000 s is the next second", true, spaced(1000000, 1));
    EXPECT("900 ms is the next second", true, spaced(900000, 1));
    EXPECT("1.1 s is the next second", true, spaced(1100000, 1));
    EXPECT("899 ms is not", false, spaced(899000, 1));
    EXPECT("1.101 s is not", false, spaced(1101000, 1));
    EXPECT("a bounce 500 us later is not", false, spaced(500, 1));
}

/* Continuity: the module's own second has to have advanced by as much as the gap
 * says. A pulse that arrives on time but names the wrong second would otherwise
 * be anchored, and every second after it would be out by one. */
void testContinuity()
{
    EXPECT("a missed second is not the next one", false, spaced(1000000, 2));
    EXPECT("a repeated second is not the next one", false, spaced(1000000, 0));
    EXPECT("a negative jump is not the next one", false, spaced(1000000, -1));

    /* Rounding: 1.4 s is one second and 1.6 s is two. Both are outside the
     * regular window, so they only pass as a resumed gap. */
    EXPECT("1.4 s is expected one second", 1, edge_policy::expectedSeconds(true, 1400000));
    EXPECT("1.6 s is expected two seconds", 2, edge_policy::expectedSeconds(true, 1600000));
    EXPECT("2.5 s rounds up to three", 3, edge_policy::expectedSeconds(true, 2500000));
    EXPECT("no gap expects one second", 1, edge_policy::expectedSeconds(false, 0));

    /* Unknown previous second: spacing alone cannot keep the count, so the edge
     * is not accepted as the next one however regular it looks. */
    edge_policy::Inputs in = locked();
    in.previousSecondKnown = false;
    EXPECT("no previous second is not spaced", false, edge_policy::decide(in).spaced);
}

/* A gap long enough to end the lock is accepted again once it ends, which is the
 * only way back after the receiver has been reconfigured or the antenna moved.
 * Continuity still has to hold. */
void testResume()
{
    EXPECT("3 s gap ends the lock and resumes", true, spaced(3000000, 3));
    EXPECT("10 minutes of holdover resumes", true, spaced(600000000, 600));
    EXPECT("a resume that lost a second is refused", false, spaced(3000000, 2));
    EXPECT("just under the resume gap is neither regular nor resumed", false,
           spaced(2999000, 3));
}

/* An outlier is an edge far from the fit. It needs a fit, and the fit only speaks
 * for the lock window: past that the prediction is stale and a large error means
 * nothing. */
void testOutlier()
{
    const auto far = edge_policy::decide(locked(1000000, edge_policy::kOutlierNs + 1));
    EXPECT("25 us from the fit is an outlier", true, far.outlier);
    EXPECT("25 us from the fit is not trusted", false, far.trusted);

    const auto near = edge_policy::decide(locked(1000000, edge_policy::kOutlierNs));
    EXPECT("exactly the outlier limit is trusted", true, near.trusted);

    /* No rate estimate yet: nothing to be an outlier against. */
    edge_policy::Inputs in = locked(1000000, 25000);
    in.rateKnown           = false;
    const auto noFit       = edge_policy::decide(in);
    EXPECT("no fit means no outlier", false, noFit.outlier);
    EXPECT("no fit still trusts a spaced edge", true, noFit.trusted);

    /* Past the lock window the anchor is not carried, so a large error is not
     * evidence of anything: the edge is trusted on its spacing alone. */
    edge_policy::Inputs staleIn = locked(1000000, 25000);
    staleIn.sinceAnchorUs       = edge_policy::kLockWindowUs;
    const auto stale            = edge_policy::decide(staleIn);
    EXPECT("outside the lock window is no outlier", false, stale.outlier);
    EXPECT("outside the lock window is still trusted", true, stale.trusted);
    EXPECT("outside the lock window is not a spike either", false, stale.spike);

    /* Before the first anchor there is nothing to be far from. */
    edge_policy::Inputs noAnchor = locked(1000000, 25000);
    noAnchor.haveAnchor          = false;
    EXPECT("no anchor means no outlier", false, edge_policy::decide(noAnchor).outlier);
}

/* A spike is counted, not refused: one corrupt pulse among good ones must not
 * cost the lock. It is noticed before the rate is known, which is when the
 * receiver is most likely to be misbehaving. */
void testSpike()
{
    const auto one = edge_policy::decide(locked(1000000, edge_policy::kSpikeNs + 1));
    EXPECT("2 ms from the prediction is a spike", true, one.spike);
    EXPECT("a spike is also an outlier when the rate is known", true, one.outlier);
    EXPECT("a spike is not trusted", false, one.trusted);

    edge_policy::Inputs noFitIn = locked(1000000, edge_policy::kSpikeNs + 1);
    noFitIn.rateKnown           = false;
    const auto noFit            = edge_policy::decide(noFitIn);
    EXPECT("a spike counts before the rate is known", true, noFit.spike);
    EXPECT("a spike before the rate is known is trusted", true, noFit.trusted);

    const auto justUnder = edge_policy::decide(locked(1000000, edge_policy::kSpikeNs));
    EXPECT("exactly the spike limit is not a spike", false, justUnder.spike);

    /* An unspaced edge is neither: it is not the next second at all, and the
     * caller refuses it before the error matters. */
    edge_policy::Inputs unspacedIn = locked(1000000, edge_policy::kSpikeNs + 1);
    unspacedIn.secondDelta         = 2;
    const auto unspaced            = edge_policy::decide(unspacedIn);
    EXPECT("an unspaced edge is not a spike", false, unspaced.spike);
    EXPECT("an unspaced edge is not trusted", false, unspaced.trusted);
}

/* The prediction the error is measured against. The rate term is a 64-bit
 * multiply and divide, and its sign is what a fast crystal means. */
void testPredict()
{
    const int64_t anchor = 1700000000000000000LL;
    EXPECT("no rate: the anchor plus the gap", anchor + 1000000000LL,
           edge_policy::predictUtcNs(anchor, 1000000, 0));
    EXPECT("100 ppb fast is 100 ns early", anchor + 1000000000LL - 100,
           edge_policy::predictUtcNs(anchor, 1000000, 100));
    EXPECT("100 ppb slow is 100 ns late", anchor + 1000000000LL + 100,
           edge_policy::predictUtcNs(anchor, 1000000, -100));
    EXPECT("an hour of 1 ppm is 3.6 ms", anchor + 3600000000000LL - 3600000,
           edge_policy::predictUtcNs(anchor, 3600000000LL, 1000));
    EXPECT("zero gap is the anchor", anchor, edge_policy::predictUtcNs(anchor, 0, 5000));
}

} // namespace

int main()
{
    testFirstEdge();
    testSpacing();
    testContinuity();
    testResume();
    testOutlier();
    testSpike();
    testPredict();

    std::printf("%d checks, %d failed\n", gChecks, gFailed);
    return gFailed == 0 ? 0 : 1;
}
