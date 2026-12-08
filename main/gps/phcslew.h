/* The 1588 counter's phase against the PPS edge: stepped, or slewed.
 *
 * The counter carries PTP's timestamps raw, so a step is a discontinuity a
 * slave follows, and it leaves the counter's own read-to-set gap (about 20 us)
 * behind as a landing error. Between kDeadbandNs and kStepOverNs the phase is
 * therefore walked out with a rate bias instead: the counter runs wrong by
 * biasPpb() for as long as it takes, and its second boundary never moves
 * discontinuously. Beyond kStepOverNs a slew at kMaxBiasPpb would take minutes,
 * so the counter is stepped there.
 *
 * The bias is a proportional term, so with a drift of r ns/s the loop settles at
 * about r * kSlewSeconds and cannot overshoot: each edge takes off a fixed
 * fraction of what is left.
 *
 * The phase it acts on is not the raw reading. That reading is one MDIO
 * transaction into the counter, its late trim moves in 25 ns steps, and edge to
 * edge it scatters by more than the tie the loop exists to hold, while the
 * crystal's wander takes seconds to cover the same ground. A proportional term
 * fed the raw reading turns that scatter into rate: the counter gets nudged by
 * noise it cannot see. So the bias is taken from Filter's output, and the band
 * can be a fifth of what an unfiltered reading needed. The step decision keeps
 * the raw phase, since a filter would delay the one case where waiting is
 * wrong.
 *
 * Plain values only, no ESP-IDF, so test/phcslew_test.cpp can exercise the loop
 * and the filter on a host. */
#pragma once

#include <cstdint>

namespace phcslew {

/* Inside this the phase is left alone. Narrow because the reading is filtered
 * first: what remains inside the band is the tie (20-100 ns) and the counter's
 * 25 ns trim, not the read's scatter. */
constexpr int64_t kDeadbandNs = 50;

/* Further out than this a slew is minutes long, so the counter is stepped. */
constexpr int64_t kStepOverNs = 1000000; /* 1 ms */

/* Seconds the phase takes to fall towards the edge, so each edge takes a fifth
 * of what is left. The loop then parks at kSlewSeconds * drift -- tens of ns for
 * a few ppb, inside the band -- and a 1 ms walk-out takes 50 s at the cap plus
 * 37 more to reach the band. */
constexpr int32_t kSlewSeconds = 5;

/* Caps the rate excursion while a large phase is walked out. */
constexpr int32_t kMaxBiasPpb = 20000; /* 20 ppm */

/* Fraction of each new reading that Filter takes: a quarter, which damps an
 * alternating scatter sevenfold. */
constexpr int kFilterShift = 2;

/* First-order low-pass on the phase, in ns, held in the frame of the counter:
 * the loop's own contribution to the phase is known exactly, so it is applied
 * to the estimate rather than waited out by the filter. Truncating division, so
 * a residual under one step of the shift holds: what is left is the deadband's
 * to decide, not the filter's to chase.
 *
 * That correction is what makes a filtered loop safe. A plain low-pass trailed
 * a ramp by (1 - 1/4) / (1/4) = three edges, and a filtered estimate handed to a
 * proportional term lands the counter late by exactly that: at kMaxBiasPpb the
 * loop moves the phase 20 us a second, so a clamped walk-out would overshoot by
 * 60 us and every 10 us one by 3 us. Taking the loop's move out of the signal
 * before smoothing means the filter only ever averages the read's scatter and
 * the drift it cannot predict. */
struct Filter {
    int64_t filteredNs = 0;
    bool    seeded     = false;

    /* Seeds on the first reading after a reset, so a fresh counter does not walk
     * in from zero. Returns the estimate of the phase now. */
    int64_t push(int64_t phaseNs)
    {
        if (!seeded) {
            seeded     = true;
            filteredNs = phaseNs;
            return filteredNs;
        }
        filteredNs += (phaseNs - filteredNs) / (1 << kFilterShift);
        return filteredNs;
    }

    /* The bias this edge applied: the next reading is that much lower, and the
     * estimate moves with it now rather than three edges from now. */
    void appliedBias(int32_t biasPpb) { filteredNs -= biasPpb; }

    void reset()
    {
        seeded     = false;
        filteredNs = 0;
    }
};

/* Phase is the counter's reading at the edge minus the edge's second, as Filter
 * leaves it, so a positive value means the counter is ahead and has to run
 * slow: the caller subtracts this from the rate it applies. */
inline int32_t biasPpb(int64_t phaseNs)
{
    if (phaseNs <= kDeadbandNs && phaseNs >= -kDeadbandNs) {
        return 0;
    }
    const int64_t bias = phaseNs / kSlewSeconds;
    if (bias > kMaxBiasPpb) {
        return kMaxBiasPpb;
    }
    if (bias < -kMaxBiasPpb) {
        return -kMaxBiasPpb;
    }
    return static_cast<int32_t>(bias);
}

/* Whether this edge's rate has to reach the counter now. A change in the slew
 * must: the phase model (Filter::appliedBias) assumes the counter runs with the
 * bias from this edge on, and a register left holding an older trim walks the
 * phase out at a rate the loop believes it has removed. That is not theory: on
 * the box, 7 of 9 stretches inside the deadband walked at the trim that had
 * just been dropped, for tens of seconds at a time, which is the sawtooth it
 * showed in phc_phase_ns.
 * The fit rate alone is not worth an MDIO write an edge, hence the 500 ppb step
 * and the 30 s heartbeat (a MAC restart loses the register). */
inline bool pushRateNow(int32_t appliedPpb, int32_t lastAppliedPpb, bool slewMoved, bool lastSet,
                        int64_t sinceUs)
{
    const int64_t step = static_cast<int64_t>(appliedPpb) - static_cast<int64_t>(lastAppliedPpb);
    return !lastSet || slewMoved || step >= 500 || step <= -500 || sinceUs > 30000000;
}

/* Whether this phase is too far to slew, and so has to be stepped. At or beyond
 * kStepOverNs, since that is where the clamp would still be running after a
 * minute. Takes the raw phase, not the filter's: a step is the one decision a
 * lag must not touch. */
inline bool stepInstead(int64_t phaseNs)
{
    return phaseNs >= kStepOverNs || phaseNs <= -kStepOverNs;
}

} // namespace phcslew
