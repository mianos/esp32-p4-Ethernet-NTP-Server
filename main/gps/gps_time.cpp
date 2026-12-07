#include "gps/gps_internal.h"

#include "gps/mono.h"
#include "gps/pps_latency.h"

using namespace gps_detail;

GpsTime &GpsTime::instance()
{
    static GpsTime gps;
    return gps;
}

void GpsTime::requestAntennaBias(bool on)
{
    m_biasReq = on ? 1 : 0;
}

void GpsTime::requestGnss(uint8_t mask)
{
    m_gnssReqMask = mask;
    m_gnssReq     = true;
}

void GpsTime::requestSurvey(bool start, uint32_t durS, uint32_t accMm)
{
    m_svinDurS  = durS;
    m_svinAccMm = accMm;
    m_svinCmd   = start ? 1 : 2;
}

void GpsTime::requestFixPosition()
{
    m_svinCmd = 3;
}

void GpsTime::requestAntDelay()
{
    m_tp5Cmd = true;
}

/* Bench setting, not persisted. */
void GpsTime::requestPulseMs(uint32_t ms)
{
    m_pulseMs = ms;
    m_tp5Cmd  = true;
}

/* Bench setting, not persisted; 1000000 is 1 Hz. */
void GpsTime::requestPeriodUs(uint32_t us)
{
    m_periodUs = us;
    m_tp5Cmd   = true;
}

void GpsTime::requestBaud(uint32_t baud, bool moduleToo)
{
    m_baudReq       = baud;
    m_baudReqModule = moduleToo;
}

void GpsTime::requestDefaults()
{
    m_defaultsReq = true;
}

void GpsTime::requestReset(bool cold, bool hardware, bool powerCycle)
{
    m_resetCold  = cold;
    m_resetHard  = hardware;
    m_resetPower = powerCycle;
    m_resetReq   = true;
}

void IRAM_ATTR GpsTime::recordEdge(const int64_t edgeNs, const int64_t edgePhcNs)
{
    const int64_t nowUs = edgeNs / 1000;
    /* m_edgeSeq is odd while these words change; readEdge() retries on it. */
    m_edgeSeq.fetch_add(1, std::memory_order_release);
    m_lastEdgeUs = nowUs;

    portENTER_CRITICAL_ISR(&m_mux);
    /* The POST /gps/pps test drops edges here, so holdover runs the real path. */
    if (nowUs >= m_ppsSuppressUntilUs &&
        (m_ppsCount == 0 || nowUs - m_ppsMonoUs >= kMinEdgeSpacingUs)) {
        m_ppsMonoUs = nowUs;
        m_ppsMonoNs = edgeNs;
        if (edgePhcNs != 0) {
            m_ppsPtpNs = edgePhcNs;
        }
        ++m_ppsCount;
    }
    portEXIT_CRITICAL_ISR(&m_mux);
    m_edgeSeq.fetch_add(1, std::memory_order_release);
}

/* The GPIO edge handler, in use while kCaptureEdge is off. The stamp is the
 * systimer read at 62.5 ns; pps_latency takes the interrupt wait back out. */
void IRAM_ATTR GpsTime::ppsIsr(void *arg)
{
    auto *self = static_cast<GpsTime *>(arg);
    /* The systimer and the PHC are both register reads, so this runs with
     * the flash cache off during an OTA write. */
    pps_latency::beforeStamp();
    const int64_t stampNs = mono::nowNs();
    pps_latency::afterStamp();

    /* Read before taking m_mux, which the other core may be holding, and
     * timed: the 1588 counter is reached over MDIO, so the read itself
     * takes microseconds and the counter latches inside it. */
    const int64_t phcIn   = mono::nowNs();
    const int64_t edgePhcNs = ptp::hardware() ? ptp::nowNs() : 0;
    const int64_t phcOut  = mono::nowNs();
    pps_latency::afterPhc();

    /* Core 1 is occasionally held off for 2-10 us. A wait before a read is
     * subtracted; a stall inside one cannot be placed, so the edge is dropped. */
    const pps_latency::Edge edge = pps_latency::finish(stampNs, phcOut - phcIn);
    if (!edge.placed) {
        return;
    }
    self->recordEdge(edge.edgeNs, edgePhcNs != 0 ? edgePhcNs - edge.phcLateNs : 0);
}

/* The MCPWM capture handler (kCaptureEdge). The edge tick is latched by
 * hardware; the stamp is mono now, less the ticks since the edge as read from
 * the group's PWM timer. */
bool IRAM_ATTR GpsTime::ppsCapIsr(mcpwm_cap_channel_handle_t,
                                  const mcpwm_capture_event_data_t *edge, void *arg)
{
    auto         *self = static_cast<GpsTime *>(arg);
    const int64_t atNs = mono::nowNs();

    /* See ppsIsr. */
    const int64_t edgePhcNs = ptp::hardware() ? ptp::nowNs() : 0;

    /* A software catch re-enters this handler moments after the edge. */
    if (self->m_lastEdgeUs >= 0 && atNs / 1000 - self->m_lastEdgeUs <
                                      kSoftCatchWindowUs) {
        return false;
    }

    int64_t edgeNs = atNs;
    if (self->m_capNowValid && self->m_capHz != 0) {
        /* Signed difference, so the counter may wrap. */
        const uint32_t now =
            mcpwm_ll_timer_get_count_value(MCPWM_LL_GET_HW(kCapGroup), kCapNowTimer);
        const int32_t ticks = static_cast<int32_t>(now - edge->cap_value);
        if (ticks >= 0 && ticks <= kMaxCatchTicks) {
            edgeNs -= static_cast<int64_t>(ticks) * 1000000000LL / self->m_capHz;
        }
    }

    self->recordEdge(edgeNs, edgePhcNs);
    return false;
}

void GpsTime::taskEntry(void *arg)
{
    static_cast<GpsTime *>(arg)->task();
}

esp_err_t GpsTime::beginEdge()
{
    /* Runs on the timing core: the GPIO driver binds its interrupt to the core
     * that enables the first pin. */
    gpio_config_t pps = {};
    pps.pin_bit_mask  = 1ull << kPpsPin;
    pps.mode          = GPIO_MODE_INPUT;
    pps.pull_up_en    = GPIO_PULLUP_DISABLE;
    /* Pulled down for an unconnected pin; the module drives it push-pull. */
    pps.pull_down_en = GPIO_PULLDOWN_ENABLE;
    pps.intr_type    = GPIO_INTR_POSEDGE;
    esp_err_t err    = gpio_config(&pps);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "GPIO%d: %s -- no PPS", static_cast<int>(kPpsPin), esp_err_to_name(err));
        return err;
    }

    err = kCaptureEdge ? beginCapture() : ESP_ERR_NOT_SUPPORTED;
    if (err != ESP_OK) {
        if (kCaptureEdge) {
            ESP_LOGW(TAG, "MCPWM capture unavailable (%s): falling back to an interrupt stamp",
                     esp_err_to_name(err));
        }
        /* Without the probe the edge still works, uncorrected. */
        const esp_err_t probe = pps_latency::begin(kPpsPin);
        if (probe != ESP_OK) {
            ESP_LOGW(TAG, "PPS latency probe unavailable: %s", esp_err_to_name(probe));
        }
        err = beginInterruptEdge();
    }
    return err;
}

/* An interrupt binds to the core that installs it. esp_ipc cannot do this (the
 * GPIO driver makes its own IPC call and would deadlock), so a short-lived task
 * pinned to the timing core does. */
esp_err_t GpsTime::beginEdgeOnTimingCore()
{
    struct Call {
        GpsTime          *self;
        TaskHandle_t      waiter;
        esp_err_t         err;
        std::atomic<bool> done;
    } call{this, xTaskGetCurrentTaskHandle(), ESP_FAIL, false};

    const auto run = [](void *arg) {
        auto *const        c      = static_cast<Call *>(arg);
        const TaskHandle_t waiter = c->waiter;
        c->err                    = c->self->beginEdge();
        /* `c` is on the waiter's stack and may be gone after this store. */
        c->done.store(true, std::memory_order_release);
        xTaskNotifyGive(waiter);
        vTaskDelete(nullptr);
    };
    /* Room for the latency probe's timer and ETM setup. */
    if (xTaskCreatePinnedToCore(run, "pps_bind", 6144, &call, kTaskPriority, nullptr,
                                cores::kTiming) != pdPASS) {
        return ESP_ERR_NO_MEM;
    }
    /* Ignore notifications from elsewhere. */
    while (!call.done.load(std::memory_order_acquire)) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    }
    return call.err;
}

/* GPIO interrupt at level 3, above the UART and Ethernet handlers so it nests
 * over them, and in IRAM so it runs with the flash cache off. */
esp_err_t GpsTime::beginInterruptEdge()
{
    esp_err_t err = gpio_install_isr_service(ESP_INTR_FLAG_IRAM | ESP_INTR_FLAG_LEVEL3);
    if (err == ESP_ERR_INVALID_STATE) {
        ESP_LOGW(TAG, "GPIO ISR service already installed: the PPS handler may not be in IRAM");
        err = ESP_OK;
    }
    if (err == ESP_OK) {
        err = gpio_isr_handler_add(kPpsPin, &GpsTime::ppsIsr, this);
    }
    if (err == ESP_OK) {
        ESP_LOGI(TAG, "PPS edge: GPIO interrupt on core %d (stamp on entry)",
                 static_cast<int>(xPortGetCoreID()));
    }
    return err;
}

/* MCPWM capture. CONFIG_MCPWM_ISR_CACHE_SAFE and CONFIG_MCPWM_CTRL_FUNC_IN_IRAM
 * (sdkconfig.defaults) keep it working with the flash cache off. */
esp_err_t GpsTime::beginCapture()
{
    mcpwm_capture_timer_config_t timerConfig = {};
    timerConfig.group_id                     = 0;
    timerConfig.clk_src                      = MCPWM_CAPTURE_CLK_SRC_DEFAULT;
    esp_err_t err                            = mcpwm_new_capture_timer(&timerConfig, &m_capTimer);
    if (err != ESP_OK) {
        return err;
    }

    mcpwm_capture_channel_config_t channelConfig = {};
    channelConfig.gpio_num                       = kPpsPin;
    channelConfig.prescale                       = 1;
    channelConfig.flags.pos_edge                 = 1;
    channelConfig.flags.neg_edge                 = 0;

    err = mcpwm_new_capture_channel(m_capTimer, &channelConfig, &m_capChannel);
    if (err != ESP_OK) {
        return err;
    }

    mcpwm_capture_event_callbacks_t callbacks = {};
    callbacks.on_cap                          = &GpsTime::ppsCapIsr;
    err = mcpwm_capture_channel_register_event_callbacks(m_capChannel, &callbacks, this);
    if (err != ESP_OK) {
        return err;
    }
    err = mcpwm_capture_channel_enable(m_capChannel);
    if (err != ESP_OK) {
        return err;
    }
    err = mcpwm_capture_timer_enable(m_capTimer);
    if (err != ESP_OK) {
        return err;
    }
    err = mcpwm_capture_timer_start(m_capTimer);
    if (err != ESP_OK) {
        return err;
    }

    /* The capture timer cannot be read, so a PWM timer in the same group is the
     * "now" end, once checked to count at the same rate. */
    mcpwm_ll_timer_set_count_mode(MCPWM_LL_GET_HW(kCapGroup), kCapNowTimer,
                                  MCPWM_TIMER_COUNT_MODE_UP);
    mcpwm_ll_timer_set_start_stop_command(MCPWM_LL_GET_HW(kCapGroup), kCapNowTimer,
                                          MCPWM_TIMER_START_NO_STOP);

    err = mcpwm_capture_timer_get_resolution(m_capTimer, &m_capHz);
    if (err != ESP_OK || m_capHz == 0) {
        ESP_LOGW(TAG, "capture resolution unknown: the stamp falls back to the interrupt time");
        m_capHz = 0;
    } else {
        ESP_LOGI(TAG,
                 "PPS edge: MCPWM capture at %lu Hz (%.1f ns a tick, latched at the edge, "
                 "no ISR latency)",
                 static_cast<unsigned long>(m_capHz), 1e9 / static_cast<double>(m_capHz));
    }

    /* Compare the two counters over 10 ms; on a mismatch only the interrupt
     * time is used. */
    uint32_t capFirst = 0, capLast = 0, nowFirst = 0, nowLast = 0;
    bool     sampled = false;
    if (mcpwm_capture_channel_trigger_soft_catch(m_capChannel) == ESP_OK &&
        mcpwm_capture_get_latched_value(m_capChannel, &capFirst) == ESP_OK) {
        nowFirst = mcpwm_ll_timer_get_count_value(MCPWM_LL_GET_HW(kCapGroup), kCapNowTimer);
        vTaskDelay(pdMS_TO_TICKS(10));
        if (mcpwm_capture_channel_trigger_soft_catch(m_capChannel) == ESP_OK &&
            mcpwm_capture_get_latched_value(m_capChannel, &capLast) == ESP_OK) {
            nowLast = mcpwm_ll_timer_get_count_value(MCPWM_LL_GET_HW(kCapGroup), kCapNowTimer);
            sampled = true;
        }
    }
    if (sampled) {
        const int32_t capRate = static_cast<int32_t>(capLast - capFirst);
        const int32_t nowRate = static_cast<int32_t>(nowLast - nowFirst);
        if (capRate > 0 && nowRate > 0) {
            const double ratio = static_cast<double>(nowRate) / static_cast<double>(capRate);
            m_capNowValid      = ratio > 0.99 && ratio < 1.01;
            ESP_LOGI(TAG, "capture counter vs group timer: %.4f%s", ratio,
                     m_capNowValid ? "" : " -- sub-microsecond stamp disabled");
        }
    }
    return ESP_OK;
}

esp_err_t GpsTime::begin()
{
    if (m_begun) {
        return ESP_OK;
    }

    /* Confirm the edge stamp's tick before the first one is taken. */
    mono::begin();

    /* Start at the rate the receiver was last heard on; it keeps its saved rate
     * across a power cut. */
    const std::string stored = Settings::instance().gpsBaud();
    m_preferredIndex         = 0;
    for (int i = 0; i < static_cast<int>(sizeof(kBauds) / sizeof(kBauds[0])); ++i) {
        if (stored == std::to_string(kBauds[i])) {
            m_preferredIndex = i;
            break;
        }
    }
    m_baudIndex = m_preferredIndex;

    uart_config_t config       = {};
    config.baud_rate           = static_cast<int>(kBauds[m_preferredIndex]);
    config.data_bits           = UART_DATA_8_BITS;
    config.parity              = UART_PARITY_DISABLE;
    config.stop_bits           = UART_STOP_BITS_1;
    config.flow_ctrl           = UART_HW_FLOWCTRL_DISABLE;
    config.rx_flow_ctrl_thresh = 0;
    config.source_clk          = UART_SCLK_DEFAULT;

    esp_err_t err = uart_driver_install(kUart, 1024, 256, 0, nullptr, 0);
    if (err == ESP_OK) {
        err = uart_param_config(kUart, &config);
    }
    if (err == ESP_OK) {
        err = uart_set_pin(kUart, kTxPin, kRxPin, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "UART%d: %s -- no GPS", kUart, esp_err_to_name(err));
        return err;
    }

    err = beginEdgeOnTimingCore();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "PPS edge on GPIO%d: %s", static_cast<int>(kPpsPin), esp_err_to_name(err));
        return err;
    }

    if (xTaskCreatePinnedToCore(&GpsTime::taskEntry, "gps", kTaskStack, this, kTaskPriority,
                                nullptr, cores::kWork) != pdPASS) {
        ESP_LOGE(TAG, "cannot start the GPS task");
        return ESP_ERR_NO_MEM;
    }

    /* Bias drive is active low and starts off; the sense pin has a board
     * pull-up. */
    gpio_config_t bias = {};
    bias.pin_bit_mask  = (1ULL << kAntDrivePin) | (1ULL << kAntSensePin);
    bias.mode          = GPIO_MODE_INPUT_OUTPUT;
    bias.pull_up_en    = GPIO_PULLUP_ENABLE;
    bias.pull_down_en  = GPIO_PULLDOWN_DISABLE;
    bias.intr_type     = GPIO_INTR_DISABLE;
    if (gpio_config(&bias) != ESP_OK) {
        ESP_LOGW(TAG, "cannot claim GPIO%d/%d for the bias switch", kAntDrivePin, kAntSensePin);
    } else {
        gpio_set_direction(static_cast<gpio_num_t>(kAntDrivePin), GPIO_MODE_OUTPUT);
        gpio_set_direction(static_cast<gpio_num_t>(kAntSensePin), GPIO_MODE_INPUT);
        gpio_set_level(static_cast<gpio_num_t>(kAntDrivePin), 1); /* off until the module is up */
        ESP_LOGI(TAG, "antenna bias on GPIO%d (active low), short sense on GPIO%d", kAntDrivePin,
                 kAntSensePin);
    }

    if (xTaskCreatePinnedToCore(&GpsTime::bridgeTaskEntry, "gpsbridge", 4096, this, 3, nullptr,
                                cores::kWork) != pdPASS) {
        ESP_LOGW(TAG, "no bridge task: u-center passthrough unavailable");
    }

    m_decoder.listen(this);
    m_begun       = true;
    m_baud        = kBauds[m_preferredIndex];
    m_nextScanUs  = esp_timer_get_time() + kFirstRateUs;
    m_nextCheckUs = esp_timer_get_time() + 1000000;

    /* If TIM-TP has not appeared 3 s in, its enable is resent on its own so the
     * ACK or NAK can be attributed to it. */
    m_timTpProbeAtUs = esp_timer_get_time() + 3000000;
    m_nextHwUs       = esp_timer_get_time() + 2000000;
    m_warmRetryAtUs  = esp_timer_get_time() + 10000000;

    ESP_LOGI(TAG, "UART%d %u 8N1 (esp TX %d -> module RX, esp RX %d <- module TX), PPS on GPIO%d",
             kUart, static_cast<unsigned>(m_baud), kTxPin, kRxPin, static_cast<int>(kPpsPin));
    return ESP_OK;
}

void GpsTime::task()
{
    /* Configure first: a receiver in factory NMEA mode fills the line. */
    configureModule();
    restoreTimeMode();

    /* Antenna bias only after configuration. */
    vTaskDelay(pdMS_TO_TICKS(1500));
    applyBias(true);
    ESP_LOGI(TAG, "antenna bias on");

    for (;;) {
        /* One pass. Each step keeps its own deadline in a member and returns
         * at once when that deadline has not come, so this order is the only
         * precedence there is: the line is read first, then what the deadlines,
         * the HTTP requests and the receiver's own state say is due. */
        pumpRx();

        const int64_t nowUs = esp_timer_get_time();
        publishIfDue(nowUs);
        pollTimTp(nowUs);
        watchRxSilence(nowUs);
        watchPoorSeconds(nowUs);
        scanBaudIfDue(nowUs);
        secondHousekeeping(nowUs);
        applyBaudRequest(nowUs);
        applyBaudRevert(nowUs);

        /* Requests from HTTP, carried out here so one task owns the
         * UART. */
        applyBiasRequest();
        applyGnssRequest();
        applySurveyRequest();
        applyTp5Request();
        retryNakedConfig(nowUs);
        reconfigureIfDue(nowUs);
        assertHold(nowUs);
        applyDefaultsRequest();
        applyResetRequest();
        senseAntennaShort(nowUs);
        pollMonHw(nowUs);
        probeTimTpEnable(nowUs);
    }
}

void GpsTime::dropPhcAnchor()
{
    m_edgeSeq.fetch_add(1, std::memory_order_release);
    portENTER_CRITICAL(&m_mux);
    m_anchorPhcNs = 0;
    m_ppsPtpNs    = 0;
    portEXIT_CRITICAL(&m_mux);
    m_edgeSeq.fetch_add(1, std::memory_order_release);
}

uint32_t GpsTime::suppressPps(uint32_t seconds)
{
    const int64_t until =
        seconds == 0 ? 0 : esp_timer_get_time() + static_cast<int64_t>(seconds) * 1000000;

    portENTER_CRITICAL(&m_mux);
    m_ppsSuppressUntilUs = until;
    portEXIT_CRITICAL(&m_mux);

    if (seconds == 0) {
        ESP_LOGW(TAG, "PPS edges counted again: the holdover test is over");
        return 0;
    }

    const Status st = status();
    ESP_LOGW(TAG,
             "PPS edges ignored for %u s at the request of POST /gps/pps: the holdover from "
             "here is deliberate, and %s",
             static_cast<unsigned>(seconds),
             st.rateSamples >= kRateMinSamples ? "the servo is carrying it"
                                               : "with no rate yet it demotes in 3 s");
    return seconds;
}
