/* The mono counter at the resolution a PPS edge needs: the systimer's own ticks.
 *
 * esp_timer reports microseconds by dividing this counter by 16. Reading it
 * here is a finer look at the same epoch, not a second time base, so the rate
 * error the servo measures stays the crystal's. Consumers that compare a stamp
 * with esp_timer_get_time() still agree within a microsecond. */
#include "gps/mono.h"

#include <atomic>

#include "esp_log.h"
#include "esp_private/systimer.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "hal/systimer_ll.h"
#include "soc/systimer_struct.h"

namespace mono {
namespace {

constexpr const char *TAG = "mono";

/* The P4 counters run at 16 MHz from XTAL, 62.5 ns a tick. */
constexpr int64_t kTicksPerUs = 16;

std::atomic<bool> s_live{false};
uint64_t s_offsetTicks = 0;

/* Counter 0 is shared with esp_timer; counter 1 is the FreeRTOS tick unit.
 * Reading the tick unit avoids the much more frequent esp_timer snapshots. */
constexpr uint32_t kMonoCounter = SYSTIMER_COUNTER_OS_TICK;
std::atomic<uint32_t> s_reads{0};
std::atomic<uint32_t> s_snapshotSpins{0};
std::atomic<uint32_t> s_maxSnapshotSpins{0};
std::atomic<uint32_t> s_snapshotSlowReads{0};
std::atomic<uint32_t> s_lowHighLoops{0};
std::atomic<uint32_t> s_slowReads{0};
std::atomic<uint32_t> s_maxLowHighLoops{0};
constexpr uint32_t kSnapshotSlowSpins = 8;

/* systimer_hal_get_counter_value() without the HAL's context: latch, wait for
 * the latch, then read low, high and low again so a carry between the reads
 * cannot tear the value. */
uint64_t IRAM_ATTR readCounter(uint32_t counter)
{
    s_reads.fetch_add(1, std::memory_order_relaxed);
    systimer_ll_counter_snapshot(&SYSTIMER, counter);
    uint32_t spins = 0;
    while (!systimer_ll_is_counter_value_valid(&SYSTIMER, counter)) {
        ++spins;
    }
    if (spins != 0) {
        s_snapshotSpins.fetch_add(spins, std::memory_order_relaxed);
        if (spins >= kSnapshotSlowSpins) {
            s_snapshotSlowReads.fetch_add(1, std::memory_order_relaxed);
        }
        uint32_t maxSpins = s_maxSnapshotSpins.load(std::memory_order_relaxed);
        if (spins > maxSpins) {
            s_maxSnapshotSpins.store(spins, std::memory_order_relaxed);
        }
    }
    uint32_t low   = systimer_ll_get_counter_value_low(&SYSTIMER, counter);
    uint32_t high  = 0;
    uint32_t again = 0;
    uint32_t loops = 0;
    do {
        again = low;
        high  = systimer_ll_get_counter_value_high(&SYSTIMER, counter);
        low   = systimer_ll_get_counter_value_low(&SYSTIMER, counter);
        ++loops;
    } while (low != again);
    s_lowHighLoops.fetch_add(loops, std::memory_order_relaxed);
    if (loops > 1) {
        s_slowReads.fetch_add(1, std::memory_order_relaxed);
    }
    uint32_t max = s_maxLowHighLoops.load(std::memory_order_relaxed);
    if (loops > max) {
        s_maxLowHighLoops.store(loops, std::memory_order_relaxed);
    }
    return (static_cast<uint64_t>(high) << 32) | low;
}

uint64_t IRAM_ATTR ticks()
{
    return readCounter(kMonoCounter) + s_offsetTicks;
}

}  // namespace

int64_t IRAM_ATTR nowNs()
{
    /* Before reading, not after: the wait for the latch inside ticks() would
     * spin here, in the handler, if the counter were not running. */
    if (!s_live.load(std::memory_order_relaxed)) {
        return esp_timer_get_time() * 1000;
    }
    const int64_t now = static_cast<int64_t>(ticks());
    const int64_t us  = now / kTicksPerUs;
    /* The ticks that do not make a microsecond still carry 62.5 ns each. */
    return us * 1000 + (now % kTicksPerUs) * 1000 / kTicksPerUs;
}

bool stats(Stats *out)
{
    if (out == nullptr) {
        return false;
    }
    out->reads             = s_reads.load(std::memory_order_relaxed);
    out->snapshotSpins     = s_snapshotSpins.load(std::memory_order_relaxed);
    out->maxSnapshotSpins  = s_maxSnapshotSpins.load(std::memory_order_relaxed);
    out->snapshotSlowReads = s_snapshotSlowReads.load(std::memory_order_relaxed);
    out->lowHighLoops      = s_lowHighLoops.load(std::memory_order_relaxed);
    out->slowReads         = s_slowReads.load(std::memory_order_relaxed);
    out->maxLowHighLoops   = s_maxLowHighLoops.load(std::memory_order_relaxed);
    return s_live.load(std::memory_order_relaxed);
}

void resetStats()
{
    s_reads.store(0, std::memory_order_relaxed);
    s_snapshotSpins.store(0, std::memory_order_relaxed);
    s_maxSnapshotSpins.store(0, std::memory_order_relaxed);
    s_snapshotSlowReads.store(0, std::memory_order_relaxed);
    s_lowHighLoops.store(0, std::memory_order_relaxed);
    s_slowReads.store(0, std::memory_order_relaxed);
    s_maxLowHighLoops.store(0, std::memory_order_relaxed);
}

bool begin()
{
    /* A wrong divisor would scale every edge, and the servo would answer with a
     * rate error no crystal has. Compare the counter with esp_timer over 20 ms
     * before the first edge is stamped. */
    const uint64_t counter0 = readCounter(SYSTIMER_COUNTER_ESPTIMER);
    const uint64_t counter1 = readCounter(SYSTIMER_COUNTER_OS_TICK);
    s_offsetTicks           = counter0 - counter1;
    const int64_t ticksBefore = static_cast<int64_t>(ticks());
    const int64_t usBefore    = esp_timer_get_time();
    vTaskDelay(pdMS_TO_TICKS(20));
    const int64_t ticksAfter = static_cast<int64_t>(ticks());
    const int64_t usAfter    = esp_timer_get_time();

    const int64_t deltaTicks = ticksAfter - ticksBefore;
    const int64_t deltaUs    = usAfter - usBefore;
    const int64_t expected   = deltaUs * kTicksPerUs;
    const int64_t error =
        deltaTicks > expected ? deltaTicks - expected : expected - deltaTicks;
    /* One percent: the delay is not exact, and four reads sit between the two
     * samples. */
    const bool ok = deltaUs > 0 && deltaTicks > 0 && error * 100 <= expected;

    s_live.store(ok, std::memory_order_relaxed);
    if (ok) {
        ESP_LOGI(TAG, "mono: %lld ticks in %lld us -- the edge stamp is 62.5 ns",
                 static_cast<long long>(deltaTicks), static_cast<long long>(deltaUs));
    } else {
        ESP_LOGE(TAG,
                 "mono: %lld ticks in %lld us, not %lld a us -- the edge stamp stays "
                 "on esp_timer's microseconds",
                 static_cast<long long>(deltaTicks), static_cast<long long>(deltaUs),
                 static_cast<long long>(kTicksPerUs));
    }
    return ok;
}

}  // namespace mono
