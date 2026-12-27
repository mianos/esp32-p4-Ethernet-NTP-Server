#include "app/watchdog.h"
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

void GpsTime::pauseFor(uint32_t seconds)
{
    m_pauseUntilUs.store(esp_timer_get_time() + static_cast<int64_t>(seconds) * 1000000);
}

void GpsTime::requestGnss(uint8_t mask)
{
    m_gnssReqMask = mask;
    m_gnssReq.store(true, std::memory_order_release);
}

void GpsTime::requestSurvey(bool start, uint32_t durS, uint32_t accMm)
{
    m_svinDurS  = durS;
    m_svinAccMm = accMm;
    m_svinCmd.store(start ? time_mode::kSurvey : time_mode::kStop,
                    std::memory_order_release);
}

void GpsTime::requestFixPosition()
{
    m_svinCmd.store(time_mode::kFixed, std::memory_order_release);
}

void GpsTime::requestAntDelay()
{
    m_tp5Cmd.store(true, std::memory_order_release);
}

/* Bench setting, not persisted. */
void GpsTime::requestPulseMs(uint32_t ms)
{
    m_pulseMs = ms;
    m_tp5Cmd.store(true, std::memory_order_release);
}

/* Bench setting, not persisted; 1000000 is 1 Hz. */
void GpsTime::requestPeriodUs(uint32_t us)
{
    m_periodUs = us;
    m_tp5Cmd.store(true, std::memory_order_release);
}

void GpsTime::requestBaud(uint32_t baud, bool moduleToo)
{
    /* The module flag is written first: m_baudReq is the publish. */
    m_baudReqModule = moduleToo;
    m_baudReq.store(baud, std::memory_order_release);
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
    } else if (nowUs >= m_ppsSuppressUntilUs && m_ppsCount != 0) {
        /* Inside the spacing window of the last accepted edge: counted, so a
         * pulse the ESP dropped is not mistaken for a pulse the module skipped.
         * The POST /gps/pps suppression above is a test hook and is not counted. */
        m_ppsSpacingDropped.fetch_add(1, std::memory_order_relaxed);
    }
    portEXIT_CRITICAL_ISR(&m_mux);
    m_edgeSeq.fetch_add(1, std::memory_order_release);
}

/* The GPIO edge handler. The edge time is the ETM capture; the PHC read is
 * cycle-bracketed so its wait can be removed without dropping a good edge. */
void IRAM_ATTR GpsTime::ppsIsr(void *arg)
{
    auto *self = static_cast<GpsTime *>(arg);
    /* The handler is in IRAM, so it runs with the flash cache off. */
    /* A down probe falls back to an uncorrected mono stamp, so the PPS path
     * still works. The normal path reads no mono timer. */
    const bool    probeUp  = pps_latency::running();
    const int64_t fallback = probeUp ? 0 : mono::nowNs();
    pps_latency::captureEdge();
    pps_latency::beforePhc();

    /* The edge time comes from the ETM capture mapped to mono with the
     * calibrated timer offset; no mono GPTimer read is taken here. The PHC
     * read sits between its own GPTimer span and cycle bracket. */
    const bool    phcRead   = ptp::hardware();
    const int64_t edgePhcNs = phcRead ? ptp::nowNs() : 0;
    pps_latency::afterPhc();

    const pps_latency::Edge edge = pps_latency::finish(phcRead, fallback);
    if (!edge.placed) {
        return;
    }
    self->recordEdge(edge.edgeNs, edgePhcNs != 0 ? edgePhcNs - edge.phcLateNs : 0);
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

    /* The edge is stamped in the GPIO interrupt. An MCPWM capture path used to
     * sit behind a kCaptureEdge constant that was always false, so half the
     * file was compiled and unreachable. */
    /* Without the probe the edge still works, uncorrected. */
    const esp_err_t probe = pps_latency::begin(kPpsPin);
    if (probe != ESP_OK) {
        ESP_LOGW(TAG, "PPS latency probe unavailable: %s", esp_err_to_name(probe));
    }
    return beginInterruptEdge();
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
        ESP_LOGI(TAG, "PPS edge: GPIO interrupt on core %d (hardware capture)",
                 static_cast<int>(xPortGetCoreID()));
    }
    return err;
}

esp_err_t GpsTime::begin()
{
    if (m_begun) {
        return ESP_OK;
    }

    /* Confirm the fallback edge stamp's tick before the first one is taken. */
    if (!mono::begin()) {
        ESP_LOGW(TAG, "mono timer unavailable; PPS falls back to esp_timer");
    }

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
        /* A paused task is alive but not beating, which is the state the
         * supervisor is meant to catch. */
        const int64_t pausedTo = m_pauseUntilUs.load();
        if (pausedTo != 0) {
            if (esp_timer_get_time() < pausedTo) {
                vTaskDelay(pdMS_TO_TICKS(200));
                continue;
            }
            m_pauseUntilUs.store(0);
        }
        /* Beaten before anything else, so a step that blocks is visible as a
         * heartbeat that stopped. The judge is in app/watchdog.h. */
        watchdog::heartbeat();
        /* One pass. Each step keeps its own deadline in a member and returns
         * at once when that deadline has not come, so this order is the only
         * precedence. The line is read first, then what the deadlines, the
         * HTTP requests and the receiver's own state say is due. */
        pumpRx();

        const int64_t nowUs = esp_timer_get_time();
        publishIfDue(nowUs);
        pollTimTp(nowUs);
        watchRxSilence(nowUs);
        watchPoorSeconds(nowUs);
        scanBaudIfDue(nowUs);
        checkStream(nowUs);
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
        maybeSendTimeAid(nowUs);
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
