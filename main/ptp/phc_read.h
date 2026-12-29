/* The 1588 counter's seconds and sub-second registers are not latched
 * together, so a read can straddle a second boundary. This header keeps the
 * read's rule and its arithmetic apart from the registers, so a host test can
 * drive the retry with a counter it controls. */
#pragma once

#include <cstdint>

/* nowNs() runs in the PPS handler with the flash cache off, so ptp.h marks the
 * helpers below IRAM. The macro is empty here, which is what lets a host test
 * include this header without ESP-IDF. */
#ifndef PHC_IRAM
#define PHC_IRAM
#endif

namespace phc {

/* Attempts before the loop gives up. A straddle lasts a few hundred ns against
 * a 1 s period, so the bound is unreachable in practice. */
inline constexpr int kAttempts = 16;

/* The counter in ns. The sub-second field holds nanoseconds only because
 * ptp.cpp enables ETH_PTP_DIGITAL_ROLLOVER, and IDF rescales the raw field
 * otherwise. Drop the roll type alone and every reading is 2.147 times true. */
inline PHC_IRAM int64_t assembleNs(uint32_t sec, uint32_t ns)
{
    return static_cast<int64_t>(sec) * 1000000000LL + ns;
}

/* True when no boundary fell between the two second reads. Both fields are
 * volatile, which is what lets the loop see the second move. */
inline PHC_IRAM bool stable(uint32_t sec, uint32_t secAfter)
{
    return sec == secAfter;
}

/* Reads until the pair is stable: the seconds, the sub-seconds, then the
 * seconds again. Once kAttempts is spent the last sample is returned, because
 * an unbounded spin inside the PPS handler would damage the timing path it
 * serves. */
template <class Seconds, class Nanoseconds>
inline PHC_IRAM int64_t readWithRetry(Seconds seconds, Nanoseconds nanoseconds)
{
    uint32_t sec = 0;
    uint32_t ns  = 0;
    for (int attempt = 0; attempt < kAttempts; ++attempt) {
        sec = seconds();
        ns  = nanoseconds();
        if (stable(sec, seconds())) {
            return assembleNs(sec, ns);
        }
    }
    return assembleNs(sec, ns);
}

} // namespace phc