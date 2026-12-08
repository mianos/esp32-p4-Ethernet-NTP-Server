/* Host tests for the 1588 counter's phase slew: the bias that replaces a step
 * when the counter's second boundary is near the PPS edge's.
 *
 * This compiles main/gps/phcslew.h itself -- not a twin of it -- because what
 * matters here is the loop's behaviour, not one value: whether a phase walks in
 * without overshooting, whether it settles rather than oscillating against a
 * drifting crystal, and whether the rate excursion stays inside what a PTP
 * slave can follow. A sign error here would push the served time away from the
 * edge instead of onto it, and a loop that overshoots would turn one 10 us
 * phase into a 20 us one.
 *
 *     ./test/run.sh
 */
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <initializer_list>

#include "gps/phcslew.h"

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

void expectWithin(const char *what, long limit, long got, int line)
{
    ++gChecks;
    if (got > limit || -got > limit) {
        ++gFailed;
        std::printf("  FAIL %s:%d  %s: |%ld| over %ld\n", __FILE__, line, what, got, limit);
    }
}

/* For the loop statistics, which are means and so are not integers. */
void expectUnder(const char *what, double limit, double got, int line)
{
    ++gChecks;
    if (got > limit) {
        ++gFailed;
        std::printf("  FAIL %s:%d  %s: %.1f over %.1f\n", __FILE__, line, what, got, limit);
    }
}

#define EXPECT(what, want, got) \
    expectEq((what), static_cast<long>(want), static_cast<long>(got), __LINE__)
#define EXPECT_WITHIN(what, limit, got) \
    expectWithin((what), static_cast<long>(limit), static_cast<long>(got), __LINE__)

#define EXPECT_UNDER(what, limit, got) \
    expectUnder((what), static_cast<double>(limit), static_cast<double>(got), __LINE__)

/* One second of the loop as the firmware runs it. The phase is read at the
 * edge, biasPpb() biases the applied rate, and over the second that follows the
 * counter gains its own drift less the bias: a positive phase (counter ahead)
 * falls, a negative one rises. Returns the phase after `seconds`. */
int64_t simulate(int64_t phaseNs, int64_t driftNsPerS, int seconds, int64_t *worstRate = nullptr)
{
    int64_t worst = 0;
    for (int i = 0; i < seconds; ++i) {
        const int64_t bias = phcslew::biasPpb(phaseNs);
        worst              = bias > worst ? bias : (-bias > worst ? -bias : worst);
        phaseNs += driftNsPerS - bias;
    }
    if (worstRate != nullptr) {
        *worstRate = worst;
    }
    return phaseNs;
}

void testBiasValues()
{
    EXPECT("inside the deadband: zero", 0, phcslew::biasPpb(0));
    EXPECT("deadband edge positive: zero", 0, phcslew::biasPpb(phcslew::kDeadbandNs));
    EXPECT("deadband edge negative: zero", 0, phcslew::biasPpb(-phcslew::kDeadbandNs));
    /* Positive phase is a counter ahead, which has to run slow, by a
     * kSlewSeconds-th of it: written as the proportion so retuning the slew does
     * not rewrite the test. Truncating toward zero, so never more than that. */
    EXPECT("1 us ahead: slows", 1000 / phcslew::kSlewSeconds, phcslew::biasPpb(1000));
    EXPECT("1 us behind: speeds up", -1000 / phcslew::kSlewSeconds, phcslew::biasPpb(-1000));
    EXPECT("10 us ahead", 10000 / phcslew::kSlewSeconds, phcslew::biasPpb(10000));
    EXPECT("201 ns ahead", 201 / phcslew::kSlewSeconds, phcslew::biasPpb(201));
    EXPECT("saturates", phcslew::kMaxBiasPpb, phcslew::biasPpb(phcslew::kStepOverNs));
    EXPECT("saturates negative", -phcslew::kMaxBiasPpb, phcslew::biasPpb(-phcslew::kStepOverNs));
    EXPECT("far out saturates too", phcslew::kMaxBiasPpb, phcslew::biasPpb(5000000000LL));
}

/* The slew has to reach the register on the edge it is decided, including the
 * edge that drops it back to zero -- the case that was missed, and that left a
 * 10 ppb trim running for ten seconds at a time. The fit rate alone is not
 * pushed every edge, which is what the thresholds are for. */
void testPushRate()
{
    EXPECT("first push after a boot", true, phcslew::pushRateNow(30000, 0, false, false, 0));
    EXPECT("nothing moved: no write", false, phcslew::pushRateNow(30000, 30000, false, true, 0));
    EXPECT("a slew appearing is pushed", true, phcslew::pushRateNow(30012, 30000, true, true, 0));
    EXPECT("a slew returning to zero is pushed", true,
           phcslew::pushRateNow(30000, 30012, true, true, 0));
    EXPECT("499 ppb of fit: left alone", false, phcslew::pushRateNow(30499, 30000, false, true, 0));
    EXPECT("500 ppb of fit: pushed", true, phcslew::pushRateNow(30500, 30000, false, true, 0));
    EXPECT("500 ppb down: pushed", true, phcslew::pushRateNow(29500, 30000, false, true, 0));
    EXPECT("the 30 s heartbeat", true,
           phcslew::pushRateNow(30000, 30000, false, true, 30000001));
    EXPECT("just before it", false, phcslew::pushRateNow(30000, 30000, false, true, 29999999));
}

void testStepOver()
{
    EXPECT("1 ms: a step", true, phcslew::stepInstead(phcslew::kStepOverNs));
    EXPECT("1 ms negative: a step", true, phcslew::stepInstead(-phcslew::kStepOverNs));
    EXPECT("just inside: a slew", false, phcslew::stepInstead(phcslew::kStepOverNs - 1));
    EXPECT("just inside negative: a slew", false, phcslew::stepInstead(-phcslew::kStepOverNs + 1));
    EXPECT("zero: a slew", false, phcslew::stepInstead(0));
}


/* Every phase this box produces on its own: 20-100 ns of tie, a few us of
 * crystal wander, and the ~29 us the counter starts out with. */
void testConvergesWithoutOvershoot()
{
    for (int64_t start : {10000LL, -10000LL, 28915LL, -28915LL, 500000LL, -500000LL}) {
        int64_t phase     = start;
        bool    crossed   = false;
        int64_t worstRate = 0;
        int     settledAt = -1;
        for (int i = 0; i < 400; ++i) {
            const int64_t bias = phcslew::biasPpb(phase);
            worstRate = bias > worstRate ? bias : (-bias > worstRate ? -bias : worstRate);
            phase += -bias;
            if ((start > 0 && phase < 0) || (start < 0 && phase > 0)) {
                crossed = true;
            }
            if (settledAt < 0 && phase <= phcslew::kDeadbandNs && phase >= -phcslew::kDeadbandNs) {
                settledAt = i + 1;
            }
        }
        EXPECT("never overshoots the edge", false, crossed);
        EXPECT_WITHIN("stays inside the deadband", phcslew::kDeadbandNs, phase);
        EXPECT("settles inside 400 s", true, settledAt > 0);
        EXPECT_WITHIN("rate excursion within the cap", phcslew::kMaxBiasPpb, worstRate);
    }

    /* 10 us of phase is gone in about 38 edges at 1/10 per edge. */
    EXPECT("10 us settles within 60 s", true, simulate(10000, 0, 60) <= phcslew::kDeadbandNs);
    /* 0.5 ms is a clamped slew: 20 us/s, so about 25 s. */
    EXPECT("0.5 ms settles within 200 s", true, simulate(500000, 0, 200) <= phcslew::kDeadbandNs);
    EXPECT("0.5 ms is still a slew", false, phcslew::stepInstead(500000));
}

/* With the crystal drifting, the loop parks the phase at about drift * the slew
 * constant, and the bias it holds there is the drift: tens of ppb, not the
 * thousands a step would leave behind. */
void testHoldsAgainstDrift()
{
    for (int64_t drift : {1LL, 2LL, 10LL, 60LL, -60LL}) {
        int64_t worstPhase = 0;
        int64_t worstRate  = 0;
        int64_t phase      = 0;
        for (int i = 0; i < 2000; ++i) {
            const int64_t bias = phcslew::biasPpb(phase);
            worstRate = bias > worstRate ? bias : (-bias > worstRate ? -bias : worstRate);
            phase += drift - bias;
            if (i > 1000) {
                worstPhase =
                    phase > worstPhase ? phase : (-phase > worstPhase ? -phase : worstPhase);
            }
        }
        /* The bias is proportional, so the loop parks where it equals the
         * drift: drift * kSlewSeconds, or, when the drift is small, a limit
         * cycle that tops out one edge's drift above the deadband. */
        const int64_t driftMag = drift < 0 ? -drift : drift;
        const int64_t hold     = phcslew::kSlewSeconds * driftMag;
        const int64_t cycle    = phcslew::kDeadbandNs + driftMag;
        EXPECT_WITHIN("settled phase", hold > cycle ? hold : cycle, worstPhase);
        /* At the deadband the bias is (deadband + drift)/kSlewSeconds. */
        EXPECT_WITHIN("settled rate excursion", 100, worstRate);
    }
}

/* 20 ppm is 20 us/s, so the full 1 ms takes 50 s clamped and about 37 more to
 * fall from 200 us to the deadband: inside 90 s, and never past zero. */
void testWorstCaseSlew()
{
    int64_t       worstRate = 0;
    const int64_t after     = simulate(phcslew::kStepOverNs - 1, 0, 150, &worstRate);
    EXPECT_WITHIN("1 ms is inside the deadband after 150 s", phcslew::kDeadbandNs, after);
    EXPECT("1 ms uses the full cap", phcslew::kMaxBiasPpb, worstRate);
    EXPECT("1 ms never crosses the edge", true, after >= 0);
}

/* --- the phase filter ------------------------------------------------------ */

/* The filter seeds rather than walking in from zero, converges on a steady
 * reading to within its own truncation, and forgets everything on reset. */
void testFilterSeedsAndConverges()
{
    phcslew::Filter f;
    EXPECT("first reading passes through", 5000, f.push(5000));
    EXPECT("seeded from it", 5000, f.filteredNs);

    for (int i = 0; i < 40; ++i) {
        f.push(400);
    }
    EXPECT_WITHIN("converges on a steady reading", 3, f.filteredNs - 400);

    f.reset();
    EXPECT("reset forgets the phase", 0, f.filteredNs);
    EXPECT("reset re-seeds", -8000, f.push(-8000));
}

/* What the filter is for: a reading that alternates +-150 ns edge to edge (25 ns
 * of trim plus MDIO jitter) comes out at a seventh of that, inside the band and
 * so never turned into rate, while the raw reading would leave the band every
 * edge. */
void testFilterDampsReadScatter()
{
    phcslew::Filter f;
    f.push(0);
    int64_t worst  = 0;
    int     biased = 0;
    for (int i = 0; i < 400; ++i) {
        const int64_t raw      = i % 2 == 0 ? 150 : -150;
        const int64_t filtered = f.push(raw);
        if (i > 100) {
            const int64_t mag = filtered < 0 ? -filtered : filtered;
            worst             = mag > worst ? mag : worst;
            biased += phcslew::biasPpb(filtered) != 0 ? 1 : 0;
        }
    }
    /* 150 * (1/4) / (2 - 1/4) = 21 ns. */
    EXPECT_WITHIN("alternating scatter damps to about 21 ns", 25, worst);
    EXPECT("damped scatter never biases", 0, biased);
    EXPECT("the raw reading would", true, phcslew::biasPpb(150) != 0);
}

/* The cost of that damping, for a ramp the loop did not cause: three edges of
 * lag, 210 ns at 70 ns/s. That is why the loop's own slew is taken out of the
 * signal before it is averaged, and why a step still takes the raw phase. */
void testFilterLagsARamp()
{
    phcslew::Filter f;
    f.push(0);
    int64_t raw = 0;
    for (int i = 0; i < 200; ++i) {
        raw += 70;
        f.push(raw);
    }
    /* (1 - 1/4) / (1/4) = 3 edges, give or take the truncation. */
    EXPECT_WITHIN("three edges of lag on a 70 ns/s ramp", 8, raw - f.filteredNs - 3 * 70);
}

/* The loop as it ran before the filter: a 200 ns band on the raw reading. Kept
 * so the comparison below is against something that shipped, not a straw man. */
int32_t legacyBiasPpb(int64_t phaseNs)
{
    if (phaseNs <= 200 && phaseNs >= -200) {
        return 0;
    }
    const int64_t bias = phaseNs / 10;
    if (bias > 20000) {
        return 20000;
    }
    if (bias < -20000) {
        return -20000;
    }
    return static_cast<int32_t>(bias);
}

/* The correction that makes a filtered loop safe: the loop's own move is applied
 * to the estimate, so the filter never trails the slew it is causing. Without it
 * a 10 us walk-out crosses the edge by 3 us and a clamped one by 60 us. */
void testFilterFollowsTheLoopsOwnMove()
{
    phcslew::Filter f;
    EXPECT("a fresh filter estimates the reading", 1000, f.push(1000));

    f.appliedBias(200);
    EXPECT("the estimate follows the bias the loop applied", 800, f.filteredNs);
    EXPECT("so a reading that moved with it is not lagged", 800, f.push(800));

    /* A reading that moved on its own is still averaged. */
    EXPECT("a step the loop did not ask for is averaged", 850, f.push(1000));

    f.reset();
    EXPECT("a reset forgets the phase", 0, f.filteredNs);
    EXPECT("and re-seeds", -8000, f.push(-8000));
}

/* Twelve uniforms less six: normal enough for a plant model, and unlike
 * <random>'s distributions it gives the same numbers on every host. */
struct Noise {
    uint32_t state;
    explicit Noise(uint32_t seed) : state(seed | 1u) {}
    double uniform()
    {
        state ^= state << 13;
        state ^= state >> 17;
        state ^= state << 5;
        return static_cast<double>(state >> 8) * (1.0 / 16777216.0);
    }
    double normal()
    {
        double sum = 0;
        for (int i = 0; i < 12; ++i) {
            sum += uniform();
        }
        return sum - 6.0;
    }
};

struct LoopStats {
    double rmsPhase;
    double worstPhase;
    double rateJitter; /* rms of the edge-to-edge change in applied bias */
    double activePct;
};

/* One plant, two controllers. The plant is what /gps/info shows on the box: a
 * rate error wandering a few ppb over tens of seconds, a phase that integrates
 * it, and a reading that scatters ~50 ns an edge. */
LoopStats runLoop(bool filtered, uint32_t seed)
{
    Noise           noise(seed);
    phcslew::Filter f;
    double          rate   = 0;
    double          phase  = 0;
    double          sum2   = 0;
    double          worst  = 0;
    double          dsum2  = 0;
    double          prev   = 0;
    long            active = 0;
    int             n      = 0;
    for (int i = 0; i < 4000; ++i) {
        /* sqrt(1 - 0.98^2) = 0.199, so the wander settles at 8 ppb. */
        rate = 0.98 * rate + noise.normal() * 8.0 * 0.199;
        const int64_t raw  = static_cast<int64_t>(phase + noise.normal() * 50.0);
        const int64_t est  = filtered ? f.push(raw) : raw;
        const int64_t bias = filtered ? phcslew::biasPpb(est) : legacyBiasPpb(est);
        if (filtered) {
            f.appliedBias(static_cast<int32_t>(bias));
        }
        phase += rate - static_cast<double>(bias);
        if (i > 200) {
            sum2 += phase * phase;
            const double mag = phase < 0 ? -phase : phase;
            worst            = mag > worst ? mag : worst;
            dsum2 += (bias - prev) * (bias - prev);
            prev = bias;
            active += bias != 0 ? 1 : 0;
            ++n;
        }
    }
    LoopStats st;
    st.rmsPhase   = std::sqrt(sum2 / n);
    st.worstPhase = worst;
    st.rateJitter = std::sqrt(dsum2 / n);
    st.activePct  = 100.0 * static_cast<double>(active) / n;
    return st;
}

/* Why the filter is shipped: against the same plant the filtered loop holds the
 * phase in less than two thirds of the space and moves the bias half as much,
 * because the raw reading alone crosses the band and gets turned into rate. */
void testFilteredLoopIsQuieter()
{
    const LoopStats before = runLoop(false, 0x5eed1234u);
    const LoopStats after  = runLoop(true, 0x5eed1234u);
    EXPECT_UNDER("filtered loop rms phase is under 2/3", before.rmsPhase * 0.66, after.rmsPhase);
    EXPECT_UNDER("filtered loop worst phase is under 3/4", before.worstPhase * 0.75,
                 after.worstPhase);
    EXPECT_UNDER("and it moves the bias three quarters as much", before.rateJitter * 0.75,
                 after.rateJitter);
    /* Absolute bounds too: a band that pinned the phase with a saturated bias
     * would satisfy the comparisons above and still be wrong. */
    EXPECT_UNDER("the bias it applies stays a few ppb", 10.0, after.rateJitter);
    EXPECT_UNDER("the phase it holds stays under 400 ns", 400.0, after.worstPhase);
    /* A loop that never acted would trivially be "quieter": it still has to
     * steer, and it must not be steering every edge. */
    EXPECT_UNDER("it is still steering", 100.0, after.activePct);
    EXPECT_UNDER("it is not steering every edge", 70.0, after.activePct);
}

/* And the filtered loop must land on the edge, not past it: the same starts the
 * raw loop is tested with, with the bias fed back so the filter's lag is
 * compensated. Without that feedback these all cross. */
void testFilteredWalkOut()
{
    for (int64_t start : {10000LL, -10000LL, 500000LL, -500000LL}) {
        phcslew::Filter f;
        int64_t         phase   = start;
        bool            crossed = false;
        for (int i = 0; i < 400; ++i) {
            const int64_t bias = phcslew::biasPpb(f.push(phase));
            f.appliedBias(static_cast<int32_t>(bias));
            phase += -bias;
            if ((start > 0 && phase < 0) || (start < 0 && phase > 0)) {
                crossed = true;
            }
        }
        EXPECT("a filtered walk-out never crosses the edge", false, crossed);
        EXPECT_WITHIN("a filtered walk-out settles in the band", phcslew::kDeadbandNs, phase);
    }
}

} // namespace

int main()
{
    testBiasValues();
    testPushRate();
    testStepOver();
    testFilterSeedsAndConverges();
    testFilterDampsReadScatter();
    testFilterLagsARamp();
    testFilterFollowsTheLoopsOwnMove();
    testConvergesWithoutOvershoot();
    testHoldsAgainstDrift();
    testWorstCaseSlew();
    testFilteredWalkOut();
    testFilteredLoopIsQuieter();

    std::printf("%d checks, %d failed\n", gChecks, gFailed);
    return gFailed == 0 ? 0 : 1;
}
