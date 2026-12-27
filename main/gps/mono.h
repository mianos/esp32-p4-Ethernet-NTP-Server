/* The mono counter at the resolution a PPS edge needs: a dedicated GPTimer
 * on PLL_F80M, aligned to esp_timer's epoch. */
#pragma once

#include <cstdint>

#include "esp_attr.h"

namespace mono {

/* Nanoseconds on esp_timer's epoch. Falls back to esp_timer's microseconds
 * until begin() has confirmed the tick. Safe from an interrupt with the flash
 * cache off. */
int64_t nowNs();

/* Reads of the dedicated GPTimer since the last reset. */
struct Stats {
    uint32_t reads;
};
bool stats(Stats *out);
void resetStats();

/* Confirms the tick against esp_timer, so a wrong divisor cannot scale every
 * edge and reach the servo as a rate error no crystal has. False: nowNs() stays
 * on microseconds. */
bool begin();

}  // namespace mono
