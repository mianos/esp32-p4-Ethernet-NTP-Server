#include "gps/floor_persist.h"
#include "gps/pps_latency.h"

#include <atomic>
#include <cstdint>
#include <cstring>
#include <inttypes.h>

#include "app/cores.h"
#include "driver/gpio_etm.h"
#include "driver/gptimer.h"
#include "driver/gptimer_etm.h"
#include "esp_etm.h"
#include "esp_attr.h"
#include "esp_log.h"
#include "esp_cpu.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs.h"
#include "sdkconfig.h"

namespace pps_latency {
namespace {

constexpr const char *TAG = "pps_latency";

/* Half of PLL_F80M, because the P4's timer prescaler cannot divide by one: 80 MHz
 * asserts in timer_ll_set_clock_prescale. The tick is derived, so changing the
 * resolution cannot leave every latency 2x wrong with no compiler complaint. */
constexpr uint32_t kResolutionHz = 40000000;
constexpr int64_t  kTickNs       = 1000000000LL / kResolutionHz;
static_assert(kTickNs * kResolutionHz == 1000000000LL, "the timer's tick must divide a second");

/* An interrupt that took longer than this did not merely wait behind a masked
 * stretch, so the capture belongs to an earlier edge or none at all. */
constexpr int64_t kMaxPlausibleNs = 100000;

/* How much slower than its fastest a read may be before it cannot be
 * placed: 500 ns at the configured CPU frequency. The cycle brackets
 * time the read alone, so this is not a margin on a bracket span. */
constexpr uint32_t kStallCycles =
    static_cast<uint32_t>(CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ) * 500 / 1000;

/* Upper edges of the buckets, in ns. The sixth bucket is unbounded. */
/* In DRAM: the handler reads it, and .rodata is in flash, gone while OTA writes. */
DRAM_ATTR constexpr int64_t kBucketNs[] = {1000, 2000, 5000, 10000, 20000};
constexpr int               kBuckets    = 6;

/* Those floors are the fixed path, which a reboot cannot change, so the lowest
 * one a boot sees is kept in NVS and seeded at the next begin(). Zero is what a
 * missing key reads back as, and a floor past the plausibility gate above is a
 * stall, not a path. Its own namespace: never printed by `config`, never reset
 * with one. */
constexpr const char *kNvsNamespace = "pps";
constexpr const char *kNvsStampKey  = "stamp_floor";
constexpr const char *kNvsPhcKey    = "phc_floor";
constexpr int64_t     kFloorMinNs   = 1;
/* An edge this close to the floor is evidence that the floor is a property of
 * the path and not one lucky capture. The floors are thousands of ns, so a band
 * this wide is still a plateau. When a floor may be written is
 * floor_persist.h's, one tested gate each. */
constexpr int64_t kFloorBandNs = floor_persist::kBandNs;
/* A boot whose own best stays this far above the saved floor is on a slower path
 * than the one that was saved; said once, and only after enough edges to be
 * sure it is not a cold start. */
constexpr int64_t  kFloorRiseNs    = 2000;
constexpr uint32_t kFloorRiseEdges = 300;
constexpr uint32_t kPersistStack   = 4096;
/* On the work core, where the page erase costs nothing to the edge. */
constexpr UBaseType_t kPersistPriority = 1;

gptimer_handle_t         s_timer;
esp_etm_channel_handle_t s_channel;
esp_etm_event_handle_t   s_event;
esp_etm_task_handle_t    s_task;

/* The ISR is the only writer. It brackets a whole update with an odd then an
 * even sequence, because the 64-bit fields are not atomic on RV32 and readers
 * run on the other core. */
std::atomic<uint32_t> s_seq{0};
/* s_timer exists from the first setup step, but an edge read before the capture
 * is wired would record a bogus zero as the floor. */
std::atomic<bool> s_live{false};
uint32_t          s_edges;
uint32_t          s_unmatched;
int64_t           s_lastStampUs;
int64_t           s_lastNs = -1;
int64_t           s_minNs  = INT64_MAX;
int64_t           s_maxNs;
uint32_t          s_hist[kBuckets];

/* Handler-only state: the three reads of this edge and the least each interval
 * has been. The least edge-to-read figures are the floor the correction is
 * measured from, so a normal edge moves by tens of ns, not by the floor.
 * The cycle brackets time each read alone, beside its GPTimer span. */
uint64_t s_cap;
uint64_t s_read[3];
uint32_t s_cycleMonoStart;
uint32_t s_cycleMonoEnd;
uint32_t s_cyclePhcStart;
uint32_t s_cyclePhcEnd;
uint32_t s_minMonoCycles = UINT32_MAX;
uint32_t s_minPhcCycles  = UINT32_MAX;
uint32_t s_lastMonoCycles;
uint32_t s_lastPhcCycles;
uint32_t s_maxMonoCycles;
uint32_t s_maxPhcCycles;
int64_t  s_minStampAtNs   = INT64_MAX;
int64_t  s_minPhcAtNs     = INT64_MAX;
int64_t  s_minStampSpanNs = INT64_MAX;
int64_t  s_minPhcSpanNs   = INT64_MAX;
int64_t  s_lastStampTrimNs;
int64_t  s_lastPhcLateNs;
int64_t  s_lastPhcReadNs;
std::atomic<uint32_t> s_dropped{0};
std::atomic<uint32_t> s_stampStalls{0};
std::atomic<uint32_t> s_phcStalls{0};
int64_t s_lastStampSpanNs;
int64_t s_lastPhcSpanNs;
int64_t s_lastStampStallSpanNs;
int64_t s_lastPhcStallSpanNs;
int64_t s_maxStampSpanNs;
int64_t s_maxPhcSpanNs;
int64_t s_phcReadMinNs = INT64_MAX;
int64_t s_phcReadMaxNs;
uint32_t s_phcReadHist[kBuckets];

/* The floors a previous boot saved and this one started from, and this boot's
 * own best before that seed. Handler-only; stats() publishes them. */
int64_t s_bootStampAtNs;
int64_t s_bootPhcAtNs;
int64_t s_seenStampAtNs = INT64_MAX;
int64_t s_seenPhcAtNs   = INT64_MAX;
bool    s_seeded;
/* How many edges have landed within kFloorBandNs of each floor. Handler-only;
 * it is what says the floor may be saved. */
uint32_t s_stampBand;
uint32_t s_phcBand;

/* What NVS holds as far as this boot knows, and whether a write is in flight.
 * 32 bits, so a task can read them without a lock; a floor is thousands of ns. */
std::atomic<int32_t>  s_savedStampNs{0};
std::atomic<int32_t>  s_savedPhcNs{0};
std::atomic<uint32_t> s_writes{0};
std::atomic<int64_t>  s_lastPersistUs{0};
std::atomic<bool>     s_persisting{false};
int32_t               s_pendingStampNs;
int32_t               s_pendingPhcNs;
unsigned              s_pendingWhich = 0; /* the floors the verdict named */
bool                  s_riseChecked;

void teardown()
{
    if (s_channel != nullptr) {
        esp_etm_channel_disable(s_channel);
        esp_etm_del_channel(s_channel);
        s_channel = nullptr;
    }
    if (s_timer != nullptr) {
        gptimer_stop(s_timer);
        gptimer_disable(s_timer);
    }
    if (s_task != nullptr) {
        esp_etm_del_task(s_task);
        s_task = nullptr;
    }
    if (s_event != nullptr) {
        esp_etm_del_event(s_event);
        s_event = nullptr;
    }
    if (s_timer != nullptr) {
        gptimer_del_timer(s_timer);
        s_timer = nullptr;
    }
}

/* Seeded at begin(), before the handler runs, so the first edge is corrected
 * against the path a previous boot measured instead of against nothing. */
void loadFloors()
{
    nvs_handle_t handle = 0;
    esp_err_t    err    = nvs_open(kNvsNamespace, NVS_READONLY, &handle);
    if (err == ESP_ERR_NVS_NOT_FOUND) {
        return; /* nothing saved yet: the first edges learn the floors */
    }
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "open '%s': %s", kNvsNamespace, esp_err_to_name(err));
        return;
    }

    int64_t         stamp    = 0;
    int64_t         phc      = 0;
    const esp_err_t stampErr = nvs_get_i64(handle, kNvsStampKey, &stamp);
    const esp_err_t phcErr   = nvs_get_i64(handle, kNvsPhcKey, &phc);
    nvs_close(handle);

    if (stampErr == ESP_OK && stamp >= kFloorMinNs && stamp <= kMaxPlausibleNs) {
        s_bootStampAtNs = stamp;
        s_minStampAtNs  = stamp;
    }
    if (phcErr == ESP_OK && phc >= kFloorMinNs && phc <= kMaxPlausibleNs) {
        s_bootPhcAtNs = phc;
        s_minPhcAtNs  = phc;
    }

    s_savedStampNs.store(static_cast<int32_t>(s_bootStampAtNs));
    s_savedPhcNs.store(static_cast<int32_t>(s_bootPhcAtNs));
    s_seeded = s_bootStampAtNs != 0 || s_bootPhcAtNs != 0;
    if (s_seeded) {
        ESP_LOGI(TAG, "floors from NVS: stamp %lld ns, phc %lld ns",
                 static_cast<long long>(s_bootStampAtNs),
                 static_cast<long long>(s_bootPhcAtNs));
    }
}

/* Its own task: an NVS commit erases a page, and the task that feeds the
 * decoder must not be waiting on that when the next UBX frame lands. */
void persistTaskEntry(void *)
{
    const int64_t stamp = s_pendingStampNs;
    const int64_t phc   = s_pendingPhcNs;
    const bool    doStamp = (s_pendingWhich & floor_persist::kStamp) != 0;
    const bool    doPhc   = (s_pendingWhich & floor_persist::kPhc) != 0;

    nvs_handle_t handle = 0;
    esp_err_t    err    = nvs_open(kNvsNamespace, NVS_READWRITE, &handle);
    if (err == ESP_OK) {
        if (doStamp) {
            err = nvs_set_i64(handle, kNvsStampKey, stamp);
        }
        if (err == ESP_OK && doPhc) {
            err = nvs_set_i64(handle, kNvsPhcKey, phc);
        }
        if (err == ESP_OK) {
            err = nvs_commit(handle);
        }
        nvs_close(handle);
    }

    s_lastPersistUs.store(esp_timer_get_time());
    if (err == ESP_OK) {
        if (doStamp) {
            s_savedStampNs.store(static_cast<int32_t>(stamp));
        }
        if (doPhc) {
            s_savedPhcNs.store(static_cast<int32_t>(phc));
        }
        s_writes.fetch_add(1);
        ESP_LOGI(TAG, "floors saved: stamp %lld ns, phc %lld ns",
                 static_cast<long long>(doStamp ? stamp : -1),
                 static_cast<long long>(doPhc ? phc : -1));
    } else {
        /* Left pending, and the gap keeps the retry to one a minute. */
        ESP_LOGW(TAG, "save floors: %s", esp_err_to_name(err));
    }

    s_persisting.store(false);
    vTaskDelete(nullptr);
}

}  // namespace

esp_err_t begin(const int pin)
{
    if (s_timer != nullptr) {
        return ESP_OK;
    }

    gptimer_config_t timer = {};
    timer.clk_src          = GPTIMER_CLK_SRC_PLL_F80M;
    timer.direction        = GPTIMER_COUNT_UP;
    timer.resolution_hz    = kResolutionHz;
    esp_err_t err          = gptimer_new_timer(&timer, &s_timer);

    if (err == ESP_OK) {
        gpio_etm_event_config_t event = {};
        event.edge                    = GPIO_ETM_EVENT_EDGE_POS;
        err                           = gpio_new_etm_event(&event, &s_event);
    }
    if (err == ESP_OK) {
        err = gpio_etm_event_bind_gpio(s_event, pin);
    }
    if (err == ESP_OK) {
        gptimer_etm_task_config_t task = {};
        task.task_type                 = GPTIMER_ETM_TASK_CAPTURE;
        err                            = gptimer_new_etm_task(s_timer, &task, &s_task);
    }
    if (err == ESP_OK) {
        esp_etm_channel_config_t channel = {};
        err                              = esp_etm_new_channel(&channel, &s_channel);
    }
    if (err == ESP_OK) {
        err = esp_etm_channel_connect(s_channel, s_event, s_task);
    }
    /* The timer is started before the channel is enabled, or an edge in between
     * would capture while it is stopped. */
    if (err == ESP_OK) {
        err = gptimer_enable(s_timer);
    }
    if (err == ESP_OK) {
        err = gptimer_start(s_timer);
    }
    if (err == ESP_OK) {
        err = esp_etm_channel_enable(s_channel);
    }
    if (err != ESP_OK) {
        teardown();
        return err;
    }
    /* Before the handler can run: the first edge is corrected against the path
     * a previous boot measured, not against an empty minimum. */
    loadFloors();
    s_live.store(true, std::memory_order_release);

    ESP_LOGI(TAG, "GPIO%d: hardware capture at %" PRIu32 " Hz, latency in %lld ns ticks", pin,
             kResolutionHz, static_cast<long long>(kTickNs));
    return ESP_OK;
}

void IRAM_ATTR beforeStamp()
{
    if (!s_live.load(std::memory_order_acquire)) {
        return;
    }
    /* The captured register first: the raw read is a software capture into that
     * same register and would overwrite it. */
    gptimer_get_captured_count(s_timer, &s_cap);
    gptimer_get_raw_count(s_timer, &s_read[0]);
    /* The cycle bracket starts after the bracket read, so it times
     * only the mono read that follows. */
    s_cycleMonoStart = esp_cpu_get_cycle_count();
}

void IRAM_ATTR afterStamp()
{
    if (s_live.load(std::memory_order_acquire)) {
        s_cycleMonoEnd = esp_cpu_get_cycle_count();
        gptimer_get_raw_count(s_timer, &s_read[1]);
        /* The PHC cycle bracket starts after its bracket read. */
        s_cyclePhcStart = esp_cpu_get_cycle_count();
    }
}

void IRAM_ATTR afterPhc()
{
    if (s_live.load(std::memory_order_acquire)) {
        s_cyclePhcEnd = esp_cpu_get_cycle_count();
        gptimer_get_raw_count(s_timer, &s_read[2]);
    }
}

namespace {

int64_t IRAM_ATTR ticksNs(const uint64_t later, const uint64_t earlier)
{
    return (static_cast<int64_t>(later) - static_cast<int64_t>(earlier)) * kTickNs;
}

void IRAM_ATTR lower(int64_t &least, const int64_t value)
{
    if (value < least) {
        least = value;
    }
}

}  // namespace

Edge IRAM_ATTR finish(const int64_t stampNs)
{
    Edge edge = {stampNs, 0, true};
    if (!s_live.load(std::memory_order_acquire)) {
        return edge;
    }
    const int64_t phcReadNs = ticksNs(s_read[2], s_read[1]);
    const int64_t ns      = ticksNs(s_read[2], s_cap);
    const bool    matched = ns >= 0 && ns <= kMaxPlausibleNs;

    /* What this edge's stamps were corrected by, published below. */
    int64_t stampTrim = 0;
    int64_t phcLate   = 0;

    if (matched) {
        const int64_t stampAtNs   = ticksNs(s_read[0], s_cap);
        const int64_t phcAtNs     = ticksNs(s_read[1], s_cap);
        const int64_t stampSpanNs = ticksNs(s_read[1], s_read[0]);
        const int64_t phcSpanNs   = ticksNs(s_read[2], s_read[1]);
        lower(s_minStampAtNs, stampAtNs);
        lower(s_minPhcAtNs, phcAtNs);
        lower(s_minStampSpanNs, stampSpanNs);
        lower(s_minPhcSpanNs, phcSpanNs);
        /* What this boot reaches on its own, for the stale-floor warning. */
        lower(s_seenStampAtNs, stampAtNs);
        lower(s_seenPhcAtNs, phcAtNs);
        /* How often the path has been this fast, so that one lucky capture
         * cannot become the floor every later boot is seeded with. */
        if (stampAtNs - s_minStampAtNs <= kFloorBandNs) {
            ++s_stampBand;
        }
        if (phcAtNs - s_minPhcAtNs <= kFloorBandNs) {
            ++s_phcBand;
        }
        /* The cycle brackets time each read alone. A stretched GPTimer
         * span can be a slow bracket read, not a slow stamp, so only
         * the cycles decide whether the edge is placed. */
        const uint32_t monoCycles = s_cycleMonoEnd - s_cycleMonoStart;
        const uint32_t phcCycles  = s_cyclePhcEnd - s_cyclePhcStart;
        if (monoCycles < s_minMonoCycles) {
            s_minMonoCycles = monoCycles;
        }
        if (phcCycles < s_minPhcCycles) {
            s_minPhcCycles = phcCycles;
        }
        s_lastMonoCycles = monoCycles;
        s_lastPhcCycles  = phcCycles;
        if (monoCycles > s_maxMonoCycles) {
            s_maxMonoCycles = monoCycles;
        }
        if (phcCycles > s_maxPhcCycles) {
            s_maxPhcCycles = phcCycles;
        }
        const bool stampStalled = monoCycles - s_minMonoCycles > kStallCycles;
        const bool phcStalled   = phcCycles - s_minPhcCycles > kStallCycles;
        edge.placed             = !stampStalled && !phcStalled;
        s_lastStampSpanNs       = stampSpanNs;
        s_lastPhcSpanNs         = phcSpanNs;
        if (stampSpanNs > s_maxStampSpanNs) {
            s_maxStampSpanNs = stampSpanNs;
        }
        if (phcSpanNs > s_maxPhcSpanNs) {
            s_maxPhcSpanNs = phcSpanNs;
        }
        if (stampStalled) {
            s_stampStalls.fetch_add(1, std::memory_order_relaxed);
            s_lastStampStallSpanNs = stampSpanNs;
        }
        if (phcStalled) {
            s_phcStalls.fetch_add(1, std::memory_order_relaxed);
            s_lastPhcStallSpanNs = phcSpanNs;
        }
        stampTrim = stampAtNs - s_minStampAtNs;
        phcLate   = phcAtNs - s_minPhcAtNs;
        edge.edgeNs -= stampTrim;
        edge.phcLateNs = phcLate;
    }

    const uint32_t seq = s_seq.load(std::memory_order_relaxed) + 1;
    s_seq.store(seq, std::memory_order_relaxed);
    s_lastStampUs = edge.edgeNs / 1000;
    s_lastStampTrimNs = stampTrim;
    s_lastPhcLateNs   = phcLate;
    s_lastPhcReadNs   = phcReadNs;
    if (phcReadNs < s_phcReadMinNs) {
        s_phcReadMinNs = phcReadNs;
    }
    if (phcReadNs > s_phcReadMaxNs) {
        s_phcReadMaxNs = phcReadNs;
    }
    {
        int bucket = 0;
        while (bucket < kBuckets - 1 && phcReadNs >= kBucketNs[bucket]) {
            ++bucket;
        }
        ++s_phcReadHist[bucket];
    }
    ++s_edges;
    if (!edge.placed) {
        s_dropped.fetch_add(1, std::memory_order_relaxed);
    }
    if (!matched) {
        ++s_unmatched;
        /* Not this edge's figure, so the next lookup must not use it either. */
        s_lastNs = -1;
    } else {
        s_lastNs = ns;
        if (ns < s_minNs) {
            s_minNs = ns;
        }
        if (ns > s_maxNs) {
            s_maxNs = ns;
        }
        int bucket = 0;
        while (bucket < kBuckets - 1 && ns >= kBucketNs[bucket]) {
            ++bucket;
        }
        ++s_hist[bucket];
    }
    s_seq.store(seq + 1, std::memory_order_release);
    return edge;
}

void resetDropped()
{
    s_dropped.store(0, std::memory_order_relaxed);
    s_stampStalls.store(0, std::memory_order_relaxed);
    s_phcStalls.store(0, std::memory_order_relaxed);
}

bool forEdge(const int64_t stampUs, int64_t *ns)
{
    if (!s_live.load(std::memory_order_acquire) || ns == nullptr) {
        return false;
    }
    for (;;) {
        const uint32_t before = s_seq.load(std::memory_order_acquire);
        if ((before & 1u) != 0) {
            continue;
        }
        const bool    match = s_lastNs >= 0 && s_lastStampUs == stampUs;
        const int64_t value = s_lastNs;
        if (s_seq.load(std::memory_order_acquire) == before) {
            if (match) {
                *ns = value;
            }
            return match;
        }
    }
}

bool stats(Stats *out)
{
    if (!s_live.load(std::memory_order_acquire) || out == nullptr) {
        return false;
    }
    for (;;) {
        const uint32_t before = s_seq.load(std::memory_order_acquire);
        if ((before & 1u) != 0) {
            continue;
        }
        Stats copy     = {};
        copy.edges     = s_edges;
        copy.unmatched = s_unmatched;
        copy.dropped   = s_dropped.load(std::memory_order_relaxed);
        copy.stampStalls = s_stampStalls.load(std::memory_order_relaxed);
        copy.phcStalls   = s_phcStalls.load(std::memory_order_relaxed);
        copy.lastNs    = s_lastNs;
        copy.minNs     = s_minNs == INT64_MAX ? 0 : s_minNs;
        copy.maxNs     = s_maxNs;
        copy.stampFloorNs    = s_minStampAtNs == INT64_MAX ? 0 : s_minStampAtNs;
        copy.phcFloorNs      = s_minPhcAtNs == INT64_MAX ? 0 : s_minPhcAtNs;
        copy.lastStampTrimNs = s_lastStampTrimNs;
        copy.lastPhcLateNs   = s_lastPhcLateNs;
        copy.lastPhcReadNs   = s_lastPhcReadNs;
        copy.lastStampSpanNs = s_lastStampSpanNs;
        copy.lastPhcSpanNs   = s_lastPhcSpanNs;
        copy.minStampSpanNs  = s_minStampSpanNs == INT64_MAX ? 0 : s_minStampSpanNs;
        copy.minPhcSpanNs    = s_minPhcSpanNs == INT64_MAX ? 0 : s_minPhcSpanNs;
        copy.lastStampStallSpanNs = s_lastStampStallSpanNs;
        copy.lastPhcStallSpanNs   = s_lastPhcStallSpanNs;
        copy.maxStampSpanNs       = s_maxStampSpanNs;
        copy.maxPhcSpanNs         = s_maxPhcSpanNs;
        copy.lastMonoCycles       = s_lastMonoCycles;
        copy.minMonoCycles        = s_minMonoCycles == UINT32_MAX ? 0 : s_minMonoCycles;
        copy.maxMonoCycles        = s_maxMonoCycles;
        copy.lastPhcCycles        = s_lastPhcCycles;
        copy.minPhcCycles         = s_minPhcCycles == UINT32_MAX ? 0 : s_minPhcCycles;
        copy.maxPhcCycles         = s_maxPhcCycles;
        copy.phcReadMinNs    = s_phcReadMinNs == INT64_MAX ? 0 : s_phcReadMinNs;
        copy.phcReadMaxNs    = s_phcReadMaxNs;
        std::memcpy(copy.phcReadHist, s_phcReadHist, sizeof copy.phcReadHist);
        copy.storedStampNs   = s_savedStampNs.load(std::memory_order_relaxed);
        copy.storedPhcNs     = s_savedPhcNs.load(std::memory_order_relaxed);
        copy.seedStampNs     = s_bootStampAtNs;
        copy.seedPhcNs       = s_bootPhcAtNs;
        copy.stampBand       = s_stampBand;
        copy.phcBand         = s_phcBand;
        copy.seenStampNs     = s_seenStampAtNs == INT64_MAX ? 0 : s_seenStampAtNs;
        copy.seenPhcNs       = s_seenPhcAtNs == INT64_MAX ? 0 : s_seenPhcAtNs;
        copy.seeded          = s_seeded;
        copy.writes          = s_writes.load(std::memory_order_relaxed);
        std::memcpy(copy.hist, s_hist, sizeof copy.hist);
        if (s_seq.load(std::memory_order_acquire) == before) {
            *out = copy;
            return true;
        }
    }
}

void service()
{
    Stats probe = {};
    if (!stats(&probe)) {
        return;
    }

    /* A boot whose own best stays well above the saved floor is on a slower path
     * than the one that was saved, and the saved figure would then bias served
     * time. Said once; nothing is adjusted behind the operator's back. */
    if (!s_riseChecked && s_bootStampAtNs != 0 && probe.seenStampNs != 0 &&
        probe.edges >= kFloorRiseEdges) {
        s_riseChecked = true;
        if (probe.seenStampNs - s_bootStampAtNs > kFloorRiseNs) {
            ESP_LOGW(TAG, "floor rose: best %lld ns this boot against %lld ns saved",
                     static_cast<long long>(probe.seenStampNs),
                     static_cast<long long>(s_bootStampAtNs));

            /* Corroborated by kFloorRiseEdges edges, so the path moved rather
             * than this boot being unlucky. Replace the seed, or the stale one
             * biases every stamp of this boot and every boot after it. */
            if (floor_persist::stale(probe.seenStampNs, s_bootStampAtNs) &&
                !s_persisting.load()) {
                ESP_LOGW(TAG, "re-seeding the floors to this boot's");
                s_pendingWhich   = floor_persist::kStamp | floor_persist::kPhc;
                s_pendingStampNs = probe.stampFloorNs != 0 ? probe.stampFloorNs
                                                           : probe.seenStampNs;
                s_pendingPhcNs   = probe.phcFloorNs;
                s_persisting.store(true);
                if (xTaskCreatePinnedToCore(persistTaskEntry, "pps_nvs", kPersistStack, nullptr,
                                            kPersistPriority, nullptr, cores::kWork) != pdPASS) {
                    s_persisting.store(false);
                    ESP_LOGW(TAG, "no task to save the floors: left pending");
                }
            }
        }
    }

    /* Nothing measured yet, a write already in flight, a floor seen too few
     * times to be believed, no real improvement, or too soon after the last
     * write: the gates are floor_persist::judge(), where a host test states
     * each one. */
    const int64_t      nowUs = esp_timer_get_time();
    const int64_t      last  = s_lastPersistUs.load();
    floor_persist::Gate gate;
    gate.stampFloorNs = probe.stampFloorNs;
    gate.phcFloorNs   = probe.phcFloorNs;
    gate.savedStampNs = s_savedStampNs.load();
    gate.savedPhcNs   = s_savedPhcNs.load();
    gate.stampBand    = probe.stampBand;
    gate.phcBand      = probe.phcBand;
    gate.edges        = probe.edges;
    gate.wroteBefore  = last != 0;
    gate.sinceSaveUs  = nowUs - last;
    gate.inFlight     = s_persisting.load();
    const floor_persist::Verdict verdict = floor_persist::judge(gate);
    if (!verdict.due()) {
        return;
    }

    /* Only the floors that justified the write. Writing both meant a boot whose
     * PHC floor had got worse still overwrote a better one, as long as the stamp
     * floor had improved -- the case this module exists for. */
    s_pendingWhich    = verdict.which;
    s_pendingStampNs  = (verdict.which & floor_persist::kStamp) ? probe.stampFloorNs : 0;
    s_pendingPhcNs    = (verdict.which & floor_persist::kPhc) ? probe.phcFloorNs : 0;
    s_persisting.store(true);
    if (xTaskCreatePinnedToCore(persistTaskEntry, "pps_nvs", kPersistStack, nullptr,
                                kPersistPriority, nullptr, cores::kWork) != pdPASS) {
        s_persisting.store(false);
        ESP_LOGW(TAG, "no task to save the floors: left pending");
    }
}

}  // namespace pps_latency
