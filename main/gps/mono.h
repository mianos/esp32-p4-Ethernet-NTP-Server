/* The mono counter at the resolution a PPS edge needs.
 *
 * esp_timer reports whole microseconds. The counter underneath it is the
 * systimer, which the P4 runs at 16 MHz (XTAL through a fixed 2.5 divider). The
 * same instant is therefore available 62.5 ns at a time, without leaving the
 * time base the servo already fits against. */
#pragma once

#include <cstdint>

#include "esp_attr.h"

namespace mono {

/* Nanoseconds on esp_timer's epoch. Falls back to esp_timer's microseconds
 * until begin() has confirmed the tick. Safe from an interrupt with the flash
 * cache off. */
int64_t nowNs();

/* How the systimer snapshot behaved. A snapshot is shared with esp_timer on
 * both cores; a spin or a second low/high pass is evidence of a collision. */
struct Stats {
    uint32_t reads;
    uint32_t snapshotSpins;
    uint32_t maxSnapshotSpins;
    uint32_t snapshotSlowReads;
    uint32_t lowHighLoops;
    uint32_t slowReads;
    uint32_t maxLowHighLoops;
};
bool stats(Stats *out);
void resetStats();

/* Confirms the tick against esp_timer, so a wrong divisor cannot scale every
 * edge and reach the servo as a rate error no crystal has. False: nowNs() stays
 * on microseconds. */
bool begin();

}  // namespace mono
