/* The mono counter at the resolution a PPS edge needs: a dedicated GPTimer
 * clocked from PLL_F80M, aligned once to esp_timer's epoch. It has no snapshot
 * register shared with the system timer, so another core cannot perturb it. */
#include "gps/mono.h"

#include <atomic>

#include "esp_log.h"
#include "driver/gptimer.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

namespace mono {
namespace {

constexpr const char *TAG = "mono";

/* The timer runs at 40 MHz from PLL_F80M; one tick is 25 ns. */
constexpr int64_t kTickNs = 25;

std::atomic<bool> s_live{false};
gptimer_handle_t s_timer = nullptr;
int64_t s_offsetNs = 0;
std::atomic<uint32_t> s_reads{0};
std::atomic<uint32_t> s_snapshotSpins{0};
std::atomic<uint32_t> s_maxSnapshotSpins{0};
std::atomic<uint32_t> s_snapshotSlowReads{0};
std::atomic<uint32_t> s_lowHighLoops{0};
std::atomic<uint32_t> s_slowReads{0};
std::atomic<uint32_t> s_maxLowHighLoops{0};

/* The counter is a dedicated GPTimer on PLL_F80M. It has no snapshot register
 * shared with esp_timer, so no other core can perturb the edge read. */
int64_t ticksNs()
{
    if (s_timer == nullptr) {
        return -1;
    }
    unsigned long long raw = 0;
    if (gptimer_get_raw_count(s_timer, &raw) != ESP_OK) {
        return -1;
    }
    return s_offsetNs + static_cast<int64_t>(raw) * kTickNs;
}

}  // namespace

int64_t IRAM_ATTR nowNs()
{
    s_reads.fetch_add(1, std::memory_order_relaxed);
    if (!s_live.load(std::memory_order_relaxed)) {
        return esp_timer_get_time() * 1000;
    }
    const int64_t now = ticksNs();
    if (now < 0) {
        return esp_timer_get_time() * 1000;
    }
    return now;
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
    gptimer_config_t config = {};
    config.clk_src          = GPTIMER_CLK_SRC_PLL_F80M;
    config.direction        = GPTIMER_COUNT_UP;
    config.resolution_hz    = 40000000;
    esp_err_t err           = gptimer_new_timer(&config, &s_timer);
    if (err == ESP_OK) {
        err = gptimer_enable(s_timer);
    }
    if (err == ESP_OK) {
        err = gptimer_start(s_timer);
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "mono GPTimer unavailable: %s", esp_err_to_name(err));
        if (s_timer != nullptr) {
            gptimer_disable(s_timer);
            gptimer_del_timer(s_timer);
            s_timer = nullptr;
        }
        s_live.store(false, std::memory_order_relaxed);
        return false;
    }

    unsigned long long raw = 0;
    (void)gptimer_get_raw_count(s_timer, &raw);
    const int64_t us = esp_timer_get_time();
    s_offsetNs       = us * 1000 - static_cast<int64_t>(raw) * kTickNs;
    s_reads.store(0, std::memory_order_relaxed);

    const int64_t rawBefore = static_cast<int64_t>(raw);
    const int64_t usBefore  = us;
    vTaskDelay(pdMS_TO_TICKS(20));
    unsigned long long rawAfter = 0;
    const int64_t usAfter       = esp_timer_get_time();
    (void)gptimer_get_raw_count(s_timer, &rawAfter);
    const int64_t deltaRaw = static_cast<int64_t>(rawAfter) - rawBefore;
    const int64_t deltaUs  = usAfter - usBefore;
    const int64_t expected = deltaUs * 1000 / kTickNs;
    const int64_t error    = deltaRaw > expected ? deltaRaw - expected : expected - deltaRaw;
    const bool ok = deltaUs > 0 && deltaRaw > 0 && error * 100 <= expected;
    s_live.store(ok, std::memory_order_relaxed);
    if (ok) {
        ESP_LOGI(TAG, "mono: GPTimer XTAL %lld ticks in %lld us, 25 ns tick",
                 static_cast<long long>(deltaRaw), static_cast<long long>(deltaUs));
    } else {
        ESP_LOGE(TAG, "mono: GPTimer rate check failed: %lld ticks in %lld us",
                 static_cast<long long>(deltaRaw), static_cast<long long>(deltaUs));
    }
    return ok;
}

}  // namespace mono
