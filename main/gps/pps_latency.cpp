#include "gps/floor_persist.h"
#include "gps/pps_latency.h"
#include "gps/mono.h"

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
 * The cycle bracket times the PHC read alone, beside its GPTimer span. */
uint64_t s_cap;
uint64_t s_read[3];
uint32_t s_cyclePhcStart;
uint32_t s_cyclePhcEnd;
uint32_t s_minPhcCycles  = UINT32_MAX;
uint32_t s_lastPhcCycles;
uint32_t s_maxPhcCycles;
int64_t  s_minStampAtNs   = INT64_MAX;
int64_t  s_minPhcAtNs     = INT64_MAX;
int64_t  s_minStampSpanNs = INT64_MAX;
int64_t  s_minPhcSpanNs   = INT64_MAX;
int64_t  s_lastPhcLateNs;
int64_t  s_lastPhcReadNs;
std::atomic<uint32_t> s_dropped{0};
std::atomic<uint32_t> s_phcStalls{0};
int64_t s_lastStampSpanNs;
int64_t s_lastPhcSpanNs;
int64_t s_lastPhcStallSpanNs;
int64_t s_maxStampSpanNs;
int64_t s_maxPhcSpanNs;
int64_t s_captureOffsetNs = 0;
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

/* A saved floor counts only if the key was read and the value is a plausible
 * path: not a stall, and not the zero a missing key reads back as. */
bool usableFloor(const esp_err_t err, const int64_t value)
{
    return err == ESP_OK && value >= kFloorMinNs && value <= kMaxPlausibleNs;
}

/* Seeded at begin(), before the handler runs, so the first edges are
 * measured against the path a previous boot learned instead of nothing. */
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

    if (usableFloor(stampErr, stamp)) {
        s_bootStampAtNs = stamp;
        s_minStampAtNs  = stamp;
    }
    if (usableFloor(phcErr, phc)) {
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
        /* Left pending; the gap keeps the retry to ten minutes. */
        ESP_LOGW(TAG, "save floors: %s", esp_err_to_name(err));
    }

    s_persisting.store(false);
    vTaskDelete(nullptr);
}

/* Hand the floors to their own task. The pending values are set before the
 * in-flight flag, so the task never reads a half-written request. */
void startPersist(const unsigned which, const int32_t stamp, const int32_t phc)
{
    s_pendingWhich    = which;
    s_pendingStampNs  = stamp;
    s_pendingPhcNs    = phc;
    s_persisting.store(true);
    if (xTaskCreatePinnedToCore(persistTaskEntry, "pps_nvs", kPersistStack, nullptr,
                                kPersistPriority, nullptr, cores::kWork) != pdPASS) {
        s_persisting.store(false);
        ESP_LOGW(TAG, "no task to save the floors: left pending");
    }
}

}  // namespace

/* Map the capture timer onto the mono epoch. The mono read is bracketed by
 * two capture reads and the offset uses their midpoint, so the mono read's
 * own duration does not shift every edge by the same amount. */
bool calibrateOffset()
{
    unsigned long long before = 0;
    unsigned long long after  = 0;
    if (gptimer_get_raw_count(s_timer, &before) != ESP_OK) {
        return false;
    }
    const int64_t monoNow = mono::nowNs();
    if (gptimer_get_raw_count(s_timer, &after) != ESP_OK) {
        return false;
    }
    const int64_t mid = (static_cast<int64_t>(before) + static_cast<int64_t>(after)) / 2;
    s_captureOffsetNs = monoNow - mid * kTickNs;
    return true;
}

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
    /* Before the handler can run: seed from the path a previous boot
     * measured, not from an empty minimum. */
    loadFloors();
    if (!calibrateOffset()) {
        ESP_LOGE(TAG, "capture timer calibration failed; PPS probe stays down");
        teardown();
        return ESP_ERR_INVALID_STATE;
    }
    s_live.store(true, std::memory_order_release);

    ESP_LOGI(TAG, "GPIO%d: hardware capture at %" PRIu32 " Hz, latency in %lld ns ticks", pin,
             kResolutionHz, static_cast<long long>(kTickNs));
    return ESP_OK;
}

void IRAM_ATTR captureEdge()
{
    if (!s_live.load(std::memory_order_acquire)) {
        return;
    }
    /* The captured register first: the raw read is a software capture into that
     * same register and would overwrite it. */
    gptimer_get_captured_count(s_timer, &s_cap);
    gptimer_get_raw_count(s_timer, &s_read[0]);
}

void IRAM_ATTR beforePhc()
{
    if (s_live.load(std::memory_order_acquire)) {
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

void IRAM_ATTR raise(int64_t &greatest, const int64_t value)
{
    if (value > greatest) {
        greatest = value;
    }
}

/* The capture mapped to the mono epoch. One place, so a matched and an
 * unmatched edge cannot drift apart in how they are stamped. */
int64_t IRAM_ATTR captureStampNs()
{
    return s_captureOffsetNs + static_cast<int64_t>(s_cap) * kTickNs;
}

/* Upper-bound buckets: the first edge past the last bound is the last one. */
int IRAM_ATTR bucketIndex(const int64_t value)
{
    int bucket = 0;
    while (bucket < kBuckets - 1 && value >= kBucketNs[bucket]) {
        ++bucket;
    }
    return bucket;
}

/* A sample into a min, a max, and a histogram: the same three updates every
 * measured interval needs. */
void IRAM_ATTR record(int64_t &least, int64_t &greatest, uint32_t *hist,
                      const int64_t value)
{
    lower(least, value);
    raise(greatest, value);
    ++hist[bucketIndex(value)];
}

/* A floor not yet learned reads back as zero, not as its sentinel. */
int64_t sentinel(const int64_t value)
{
    return value == INT64_MAX ? 0 : value;
}

uint32_t sentinel(const uint32_t value)
{
    return value == UINT32_MAX ? 0 : value;
}

}  // namespace

bool running()
{
    return s_live.load(std::memory_order_acquire);
}

Edge IRAM_ATTR finish(bool phcRead, const int64_t fallbackStampNs)
{
    Edge edge = {fallbackStampNs, 0, true};
    if (!s_live.load(std::memory_order_acquire)) {
        return edge;
    }
    const int64_t ns = ticksNs(s_read[2], s_cap);
    const bool    matched = ns >= 0 && ns <= kMaxPlausibleNs;
    edge.edgeNs = captureStampNs();

    int64_t phcLate = 0;
    if (matched) {
        const int64_t stampAtNs   = ticksNs(s_read[0], s_cap);
        const int64_t phcAtNs     = ticksNs(s_read[1], s_cap);
        const int64_t stampSpanNs = ticksNs(s_read[1], s_read[0]);
        const int64_t phcSpanNs   = ticksNs(s_read[2], s_read[1]);
        lower(s_minStampAtNs, stampAtNs);
        lower(s_minStampSpanNs, stampSpanNs);
        lower(s_seenStampAtNs, stampAtNs);
        if (stampAtNs - s_minStampAtNs <= kFloorBandNs) {
            ++s_stampBand;
        }
        s_lastStampSpanNs = stampSpanNs;
        raise(s_maxStampSpanNs, stampSpanNs);
        if (phcRead) {
            const int64_t phcReadNs = phcSpanNs;
            lower(s_minPhcAtNs, phcAtNs);
            lower(s_minPhcSpanNs, phcSpanNs);
            lower(s_seenPhcAtNs, phcAtNs);
            if (phcAtNs - s_minPhcAtNs <= kFloorBandNs) {
                ++s_phcBand;
            }
            s_lastPhcSpanNs = phcSpanNs;
            raise(s_maxPhcSpanNs, phcSpanNs);
            const uint32_t phcCycles = s_cyclePhcEnd - s_cyclePhcStart;
            if (phcCycles < s_minPhcCycles) {
                s_minPhcCycles = phcCycles;
            }
            if (phcCycles > s_maxPhcCycles) {
                s_maxPhcCycles = phcCycles;
            }
            s_lastPhcCycles = phcCycles;
            edge.placed = phcCycles - s_minPhcCycles <= kStallCycles;
            if (!edge.placed) {
                s_phcStalls.fetch_add(1, std::memory_order_relaxed);
                s_lastPhcStallSpanNs = phcSpanNs;
            }
            record(s_phcReadMinNs, s_phcReadMaxNs, s_phcReadHist, phcReadNs);
            s_lastPhcReadNs = phcReadNs;
            phcLate         = phcAtNs - s_minPhcAtNs;
        }
    } else {
        /* A negative capture interval means a newer edge overwrote s_cap;
         * that stamp is not this edge and must not be used. A late ISR with
         * a non-negative capture stays placed here on purpose: the stamp is
         * still the capture, and the anchor's outlier gate (kOutlierNs) is
         * what refuses it. Dropping it here would lose a good edge whenever
         * the ISR merely ran late. */
        if (ns < 0) {
            edge.placed = false;
        }
    }
    edge.phcLateNs = phcLate;

    const uint32_t seq = s_seq.load(std::memory_order_relaxed) + 1;
    s_seq.store(seq, std::memory_order_relaxed);
    s_lastStampUs = edge.edgeNs / 1000;
    s_lastPhcLateNs = phcLate;
    if (!phcRead) {
        s_lastPhcCycles = 0;
        s_lastPhcReadNs = 0;
    }
    ++s_edges;
    if (!matched) {
        ++s_unmatched;
        s_lastNs = -1;
    } else {
        s_lastNs = ns;
        record(s_minNs, s_maxNs, s_hist, ns);
    }
    if (!edge.placed) {
        s_dropped.fetch_add(1, std::memory_order_relaxed);
    }
    s_seq.store(seq + 1, std::memory_order_release);
    return edge;
}

void resetDropped()
{
    s_dropped.store(0, std::memory_order_relaxed);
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
        copy.phcStalls   = s_phcStalls.load(std::memory_order_relaxed);
        copy.lastNs    = s_lastNs;
        copy.minNs     = sentinel(s_minNs);
        copy.maxNs     = s_maxNs;
        copy.stampFloorNs    = sentinel(s_minStampAtNs);
        copy.phcFloorNs      = sentinel(s_minPhcAtNs);
        copy.lastPhcLateNs   = s_lastPhcLateNs;
        copy.lastPhcReadNs   = s_lastPhcReadNs;
        copy.lastStampSpanNs = s_lastStampSpanNs;
        copy.lastPhcSpanNs   = s_lastPhcSpanNs;
        copy.minStampSpanNs  = sentinel(s_minStampSpanNs);
        copy.minPhcSpanNs    = sentinel(s_minPhcSpanNs);
        copy.lastPhcStallSpanNs   = s_lastPhcStallSpanNs;
        copy.maxStampSpanNs       = s_maxStampSpanNs;
        copy.maxPhcSpanNs         = s_maxPhcSpanNs;
        copy.lastPhcCycles        = s_lastPhcCycles;
        copy.minPhcCycles         = sentinel(s_minPhcCycles);
        copy.maxPhcCycles         = s_maxPhcCycles;
        copy.phcReadMinNs    = sentinel(s_phcReadMinNs);
        copy.phcReadMaxNs    = s_phcReadMaxNs;
        std::memcpy(copy.phcReadHist, s_phcReadHist, sizeof copy.phcReadHist);
        copy.storedStampNs   = s_savedStampNs.load(std::memory_order_relaxed);
        copy.storedPhcNs     = s_savedPhcNs.load(std::memory_order_relaxed);
        copy.seedStampNs     = s_bootStampAtNs;
        copy.seedPhcNs       = s_bootPhcAtNs;
        copy.stampBand       = s_stampBand;
        copy.phcBand         = s_phcBand;
        copy.seenStampNs     = sentinel(s_seenStampAtNs);
        copy.seenPhcNs       = sentinel(s_seenPhcAtNs);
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
    const bool stampRose = s_bootStampAtNs != 0 && probe.seenStampNs != 0 &&
                           probe.seenStampNs - s_bootStampAtNs > kFloorRiseNs;
    const bool phcRose = s_bootPhcAtNs != 0 && probe.seenPhcNs != 0 &&
                         probe.seenPhcNs - s_bootPhcAtNs > kFloorRiseNs;
    if (!s_riseChecked && (stampRose || phcRose) && probe.edges >= kFloorRiseEdges) {
        s_riseChecked = true;
        ESP_LOGW(TAG, "floor rose: stamp best %lld ns against %lld ns saved, "
                      "phc best %lld ns against %lld ns saved",
                 static_cast<long long>(probe.seenStampNs),
                 static_cast<long long>(s_bootStampAtNs),
                 static_cast<long long>(probe.seenPhcNs),
                 static_cast<long long>(s_bootPhcAtNs));

        /* Corroborated by kFloorRiseEdges edges, so the path moved rather
         * than this boot being unlucky. Re-seed only the floors that are
         * stale, or the stale one biases every boot after it. */
        unsigned which = 0;
        if (floor_persist::stale(probe.seenStampNs, s_bootStampAtNs)) {
            which |= floor_persist::kStamp;
        }
        if (floor_persist::stale(probe.seenPhcNs, s_bootPhcAtNs)) {
            which |= floor_persist::kPhc;
        }
        if (which != 0 && !s_persisting.load()) {
            ESP_LOGW(TAG, "re-seeding the stale floors to this boot's");
            startPersist(which,
                         (which & floor_persist::kStamp)
                             ? static_cast<int32_t>(probe.seenStampNs)
                             : 0,
                         (which & floor_persist::kPhc)
                             ? static_cast<int32_t>(probe.seenPhcNs)
                             : 0);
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
    startPersist(verdict.which,
                 (verdict.which & floor_persist::kStamp) ? static_cast<int32_t>(probe.stampFloorNs) : 0,
                 (verdict.which & floor_persist::kPhc) ? static_cast<int32_t>(probe.phcFloorNs) : 0);
}

}  // namespace pps_latency
