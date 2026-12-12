/* The GPS task's heartbeat, and the supervisor that watches it from another
 * task. The judgement itself is inline in watchdog.h so the host test can state
 * the thresholds. */
#include "app/watchdog.h"

#include <atomic>

#include "esp_log.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

namespace watchdog {

namespace {

constexpr const char *kTag = "watchdog";

std::atomic<uint32_t> s_beats{0};
int64_t               s_lastChangeUs = 0;
uint32_t              s_lastBeats    = 0;
bool                  s_logged       = false;
int64_t               s_stuckUs      = 0;

}  // namespace

void heartbeat()
{
    s_beats.fetch_add(1, std::memory_order_relaxed);
}

/* Every task, into the log, so the next hang says who was waiting on what
 * without needing the console. */
void dumpTasks()
{
    static char buf[1400];
    vTaskList(buf);
    ESP_LOGE(kTag, "task list at the hang:\n%s", buf);
}

int64_t stuckUs()
{
    return s_stuckUs;
}

/* Called from a task that is not the GPS one. Cheap: a load and a compare. */
void check(const int64_t nowUs)
{
    const uint32_t beats = s_beats.load(std::memory_order_relaxed);
    if (beats != 0 && beats != s_lastBeats) {
        s_lastBeats    = beats;
        s_lastChangeUs = nowUs;
        s_logged       = false;
        s_stuckUs      = 0;
        return;
    }
    if (s_lastChangeUs == 0) {
        /* Count from the first check, not from a zero timestamp. */
        s_lastChangeUs = nowUs;
    }
    const Verdict v = judge(beats, s_lastBeats, nowUs, s_lastChangeUs, s_logged);
    s_stuckUs       = v.stuck ? v.silentUs : 0;
    if (v.log) {
        s_logged = true;
        ESP_LOGE(kTag, "gps task silent for %lld s: its loop has stopped",
                 static_cast<long long>(v.silentUs / 1000000));
        dumpTasks();
    }
    if (v.reboot) {
        /* What the operator did by hand, three times. Serving the upstream at
         * stratum 3 for ever is worse than a restart. */
        ESP_LOGE(kTag, "gps task gone for %lld s: restarting",
                 static_cast<long long>(v.silentUs / 1000000));
        vTaskDelay(pdMS_TO_TICKS(200));
        esp_restart();
    }
}

}  // namespace watchdog
