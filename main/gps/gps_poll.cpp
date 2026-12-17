/* The GPS task's loop, one step at a time.
 *
 * task() was a single for(;;) of 496 lines and twenty-one blocks, so the order
 * of the blocks was the only record of what happens when: a baud request and a
 * reset request looked equally urgent, and a return added to a new block was
 * invisible among the ones around it. Each block is now a function named for
 * what it does, and task() is the list of them in the order they run.
 *
 * The bodies are the code that was there, moved; the only change is that the
 * loop's nowUs is a parameter. Every step keeps its own deadline in a member and
 * returns at once when that deadline has not come, so the call order in task()
 * is the only precedence there is.
 */
#include "gps/gps_internal.h"

#include "gps/mono.h"
#include "gps/pps_latency.h"
#include "gps/time_mode.h"
#include "gps/time_aid.h"

using namespace gps_detail;

void GpsTime::pumpRx()
{
    /* While u-center is attached the bridge holds the port and reads it itself,
     * handing every frame it decodes back through relayFrame(), so the clock's
     * handlers keep running. The rest of the loop carries on. */
    if (m_bridgeActive) {
        vTaskDelay(pdMS_TO_TICKS(50));
    } else {
        const int got = uart_read_bytes(kUart, m_rxBuf, sizeof(m_rxBuf), pdMS_TO_TICKS(100));
        m_decoder.feed(std::span(m_rxBuf, static_cast<std::size_t>(got > 0 ? got : 0)));
    }
}

void GpsTime::publishIfDue(const int64_t nowUs)
{
    /* Published after a NAV-PVT, well clear of the next edge, or on a timer
     * when no frames arrive. */
    if (m_statusDue || nowUs - m_statusPublishedUs >= 1100000) {
        publishStatus();
        /* Cheap: it writes only when this boot has learned a lower floor. */
        pps_latency::service();
    }
}

void GpsTime::pollTimTp(const int64_t nowUs)
{
    /* TIM-TP is polled each second, in both class spellings, because the
     * configured rate is not honoured. In fixed mode this receiver was seen
     * to send no TIM-TP at all. */
    if (m_timTpCfg == 1 && nowUs - m_timTpPolledUs >= 1000000) {
        m_timTpPolledUs = nowUs;
        sendUbx(0x0D, 0x01, nullptr, 0);
        sendUbx(0x01, 0x27, nullptr, 0);
    }
}

void GpsTime::watchRxSilence(const int64_t nowUs)
{
    /* Silence re-arms the baud scan, except while a bridge client holds the
     * port. */
    if (!m_bridgeActive && m_frameSeen && m_lastFrameUs != 0 &&
        nowUs - m_lastFrameUs > kFrameSilenceUs) {
        const int64_t gapUs = nowUs - m_lastFrameUs;
        m_frameSeen         = false;
        m_lastFrameUs       = 0;
        ++m_rescans;
        /* Reset the decoder (a stuck frame is the likelier cause) and give
         * the current rate a full first-rate turn before moving. */
        m_decoder.reset();
        m_silentSinceUs = nowUs;
        m_nextScanUs    = nowUs + kFirstRateUs;
        ESP_LOGW(TAG, "no frames for %lld ms: rescanning the baud rate",
                 static_cast<long long>(gapUs / 1000));
    }
}

/* The receiver can stop transmitting and keep pulsing. Its PPS is a separate
 * pin, so that is visible here, and the fix is to programme it again rather than
 * to change our own rate: the baud scan assumes a rate mismatch, and this is a
 * module that is running and quiet.
 *
 * Found on 2026-12-12: a cold start left the box deaf for seven hours. fix and
 * sats read 5 and 16 the whole time, because they were the last values decoded
 * before the line went quiet. */
void GpsTime::checkStream(const int64_t nowUs)
{
    /* Both counters, not a flag: the baud scan clears m_frameSeen when it takes
     * over a silence, and the watchdog used to be armed by the same flag, so it
     * never fired in the case it exists for. */
    /* Before any return: whatever the gate is, this says so. */
    if (nowUs - m_streamDiagUs > 30000000) {
        m_streamDiagUs = nowUs;
        ESP_LOGW(TAG, "stream: age %lld ms, frames %u, bridge %d, tries %u, recoveries %u",
                 static_cast<long long>(m_streamAtUs == 0 ? -1 : (nowUs - m_streamAtUs) / 1000),
                 static_cast<unsigned>(m_decoder.frames()), m_bridgeActive ? 1 : 0,
                 static_cast<unsigned>(m_recoverTries), static_cast<unsigned>(m_streamRecoveries));
    }
    const uint32_t frames = m_decoder.frames();
    if (frames != m_framesSeen) {
        m_framesSeen   = frames;
        m_streamAtUs   = nowUs;
        m_recoverTries = 0;
    }
    if (m_bridgeActive || m_streamAtUs == 0) {
        return;
    }
    if (nowUs - m_streamAtUs < kStreamQuietUs) {
        return;
    }
    /* No PPS condition here. Requiring the edges to be fresh assumed a module
     * that is running and quiet, and a cold start can stop both -- so the gate
     * that says "this is a receiver fault" was the gate that stopped it
     * recovering. An off module costs at most kRecoverMaxTries write-only
     * frames, which is what the cap is for. */
    if (m_recoverTries >= kRecoverMaxTries || nowUs - m_lastRecoverUs < kRecoverRetryUs) {
        return;
    }
    m_lastRecoverUs = nowUs;
    ++m_recoverTries;
    ++m_streamRecoveries;
    recoverStream(nowUs);
}

void GpsTime::recoverStream(const int64_t nowUs)
{
    const uint32_t configured = m_baud;
    ESP_LOGW(TAG, "no frames for %lld ms with PPS arriving: re-initialising the receiver",
             static_cast<long long>((nowUs - m_streamAtUs) / 1000));

    /* One of two things happened. It is listening at our rate and has stopped
     * talking, or it reset itself and came back at the factory 9600. CFG-PRT at
     * a rate nothing is listening to is ignored, so both are tried. */
    sendCfgPrt(configured);
    uart_wait_tx_done(kUart, pdMS_TO_TICKS(50));
    if (configured != 9600) {
        uart_set_baudrate(kUart, 9600);
        const int8_t prt = sendCfgPrt(configured);
        uart_wait_tx_done(kUart, pdMS_TO_TICKS(50));
        uart_set_baudrate(kUart, configured);
        if (prt == 1) {
            ESP_LOGW(TAG, "receiver answered at 9600: it had reset to the factory rate");
        }
    }

    /* A frame cut short in the decoder would swallow the first bytes of the
     * answer to the re-configuration. */
    m_decoder.reset();
    m_frameSeen = false;
    configureModule();
}

void GpsTime::watchPoorSeconds(const int64_t nowUs)
{
    /* Six poor seconds in a row count as silence, so a wrong rate that
     * parses the odd frame does not hold the scan. */
    if (m_secStartUs == 0) {
        m_secStartUs = nowUs;
    } else if (nowUs - m_secStartUs >= 1000000) {
        /* Counted during configuration too: a working rate answers it with
         * ACKs. Not while a bridge client holds the port: the receiver is
         * sending what that client asked for, and a quiet second there must not
         * declare the rate poor and rescan it out from under the session. */
        if (!m_bridgeActive) {
            if (m_secFrames < kMinFramesPerSec) {
                if (m_poorSecs < 255) {
                    ++m_poorSecs;
                }
                if (m_poorSecs >= 6) {
                    m_frameSeen = false;
                    m_poorSecs  = 0;
                    m_decoder.reset();
                    /* Reached only with m_secFrames below 1, so it is always
                     * zero: say what happened rather than multiply it. */
                    ESP_LOGW(TAG, "no frames for 6 s at %u baud: rescanning",
                             static_cast<unsigned>(m_baud));
                }
            } else {
                m_poorSecs = 0;
            }
        }
        m_secFrames  = 0;
        m_secStartUs = nowUs;
    }
}

void GpsTime::scanBaudIfDue(const int64_t nowUs)
{
    if (!m_frameSeen && nowUs >= m_nextScanUs) {
        advanceBaud();
        m_nextScanUs = nowUs + (m_baudIndex == m_preferredIndex ? kFirstRateUs : kScanAfterUs);
    }
}

void GpsTime::secondHousekeeping(const int64_t nowUs)
{
    if (nowUs >= m_nextCheckUs) {
        logLockChange();
        m_nextCheckUs = nowUs + 1000000;

        /* With no frames, sample the RX pin: no transitions is a wiring
         * fault, transitions without frames a rate or framing one. */
        if (!m_frameSeen) {
            int edges = 0;
            int last  = gpio_get_level(static_cast<gpio_num_t>(kRxPin));
            for (int i = 0; i < 400; ++i) {
                const int now = gpio_get_level(static_cast<gpio_num_t>(kRxPin));
                if (now != last) {
                    ++edges;
                    last = now;
                }
                esp_rom_delay_us(500);
            }
            ESP_LOGW(TAG,
                     "GPIO%d idle probe at %u baud: %d transitions in 200 ms "
                     "(level %d)",
                     kRxPin, static_cast<unsigned>(m_baud), edges, last);
        }
    }
}

void GpsTime::applyBaudRequest(const int64_t nowUs)
{
    const uint32_t baudWant = m_baudReq.exchange(0, std::memory_order_acquire);
    if (baudWant != 0) {
        const uint32_t want   = baudWant;
        const bool     module = m_baudReqModule;
        m_baudReqModule       = false;
        if (module) {
            /* Change the receiver first, keeping the old rate to restore if
             * frames do not resume. */
            m_baudPrev = m_baud;
            /* This module took up to 8.7 s to answer at a new rate. */
            m_baudRevertAtUs    = esp_timer_get_time() + 4 * kFrameSilenceUs;
            m_baudRevertPending = true;
            uart_wait_tx_done(kUart, pdMS_TO_TICKS(50));
            /* This module does not ACK CFG-PRT even when it accepts the
             * change, so only a NAK stops it. */
            const int8_t prt = sendCfgPrt(want);
            if (prt == 0) {
                ESP_LOGW(TAG, "CFG-PRT rejected: rate unchanged");
            } else {
                /* CFG-PRT takes effect as the receiver parses it, so the module
                 * is already at `want`. The host has to follow BEFORE the save:
                 * a CFG-CFG sent at the old rate reaches a port now listening at
                 * the new one, is never decoded, and the module keeps whatever
                 * IO section it had -- the save used to be lost on every
                 * change, and the old comment ("saving before the port change
                 * lands stores the old rate") described the right hazard and
                 * then waited instead of moving the host. */
                uart_wait_tx_done(kUart, pdMS_TO_TICKS(100));
                uart_set_baudrate(kUart, want);
                m_baud = want;
                esp_rom_delay_us(200000);
                const int8_t saved = saveCfgIo();
                ESP_LOGW(TAG, "port set to %u and %s", static_cast<unsigned>(want),
                         saved == 1   ? "saved"
                         : saved == 0 ? "save REJECTED"
                                      : "save unanswered");
            }
            uart_wait_tx_done(kUart, pdMS_TO_TICKS(100));
        }
        uart_set_baudrate(kUart, want);
        m_baud      = want;
        m_frameSeen = false;
        ++m_rescans;
        /* Stay on the new rate until the revert deadline, or a first-rate
         * turn when only the host moved. */
        m_decoder.reset();
        m_nextScanUs = module ? m_baudRevertAtUs : nowUs + kFirstRateUs;
        for (int i = 0; i < static_cast<int>(sizeof(kBauds) / sizeof(kBauds[0])); ++i) {
            if (kBauds[i] == want) {
                m_baudIndex = i;
            }
        }
        if (module) {
            ESP_LOGW(TAG,
                     "receiver and host set to %u baud; reverting to %u if frames do not "
                     "resume",
                     static_cast<unsigned>(want), static_cast<unsigned>(m_baudPrev));
        } else {
            ESP_LOGW(TAG, "host side set to %u baud alone: the scan will find the receiver",
                     static_cast<unsigned>(want));
        }
    }
}

void GpsTime::applyBaudRevert(const int64_t nowUs)
{
    /* Frames at the new rate: the change took. Otherwise, at the deadline,
     * the old rate is written back once the scan finds the receiver. */
    if (m_baudRevertPending && m_frameSeen) {
        m_baudRevertPending = false;
    }
    if (m_baudRevertPending && nowUs >= m_baudRevertAtUs) {
        m_baudRevertPending = false;
        m_baudRevertTo      = m_baudPrev;
        ESP_LOGW(TAG, "no frames at %u baud: reverting to %u", static_cast<unsigned>(m_baud),
                 static_cast<unsigned>(m_baudPrev));
    }
    if (m_baudRevertTo != 0 && m_frameSeen) {
        const uint32_t back = m_baudRevertTo;
        m_baudRevertTo      = 0;
        uart_wait_tx_done(kUart, pdMS_TO_TICKS(50));
        /* Saved, since the failed rate was saved too. */
        if (sendCfgPrt(back) != 0) {
            /* Same ordering as the forward change: the receiver is at `back`
             * as soon as it parses the CFG-PRT, so the host moves first and the
             * save follows at the rate both ends now share. */
            uart_wait_tx_done(kUart, pdMS_TO_TICKS(100));
            uart_set_baudrate(kUart, back);
            m_baud = back;
            esp_rom_delay_us(200000);
            saveCfgIo();
        }
        uart_wait_tx_done(kUart, pdMS_TO_TICKS(100));
        uart_set_baudrate(kUart, back);
        m_baud              = back;
        m_baudRevertPending = false;
        ESP_LOGW(TAG, "reverted to %u baud", static_cast<unsigned>(back));
    }
}

void GpsTime::applyBiasRequest()
{
    if (m_biasReq >= 0) {
        const bool on    = m_biasReq == 1;
        const bool wasOn = m_antBiasOn;
        m_biasReq        = -1;
        /* Supply control bit on or off, with the same word configureModule()
         * sends: bit 2 (OCD) is the one this receiver NAKs the whole message
         * for, so setting it here meant the request was always refused and the
         * module never changed -- only the local GPIO did. */
        const uint8_t cfg[4] = {static_cast<uint8_t>(on ? 0x0B : 0x0A), 0x00, 20, 27};
        const int8_t  br     = sendAndWait(0x06, 0x13, cfg, sizeof(cfg));
        /* The pin does the switching. */
        m_antLatched   = false;
        m_shortSamples = 0;
        applyBias(on);
        ESP_LOGW(TAG, "antenna bias %s on request (module said %s)", on ? "ON" : "OFF",
                 br == 1   ? "accepted"
                 : br == 0 ? "refused"
                           : "nothing");
        sendUbx(0x0A, 0x09, nullptr, 0); /* re-read the supervisor at once */

        /* After bias off -> on the receiver did not recover its front end
         * (no satellites, pegged AGC) until reset; a hardware reset keeps
         * the almanac. */
        if (on && !wasOn) {
            m_resetReq   = true;
            m_resetHard  = true;
            m_resetCold  = false;
            m_resetPower = false;
            ESP_LOGW(TAG, "hardware reset queued to re-initialise the front end");
        }
    }
}

void GpsTime::applyGnssRequest()
{
    if (m_gnssReq.exchange(false, std::memory_order_acquire)) {
        m_gnssMask = m_gnssReqMask;
        /* A mask change restarts acquisition, so reconfigure everything. */
        ESP_LOGW(TAG, "constellation mask 0x%02x requested", static_cast<unsigned>(m_gnssMask));
        configureModule();
    }
}

void GpsTime::applySurveyRequest()
{
    const uint8_t cmd = m_svinCmd.exchange(0, std::memory_order_acquire);
    if (cmd == 0) {
        return;
    }

    /* The mean lives in RAM and a reboot empties it; the position last locked
     * is in NVS, so adopt that rather than refuse -- refusing made "fix" a dead
     * end after any reset, while the documented way back to a hold is exactly
     * this. */
    time_mode::Inputs in;
    in.cmd        = cmd;
    in.durS       = m_svinDurS;
    in.accLimitMm = m_svinAccMm;
    in.meanVarMm2 = m_svinAcc;
    for (int i = 0; i < 3; ++i) {
        in.mean[i] = m_svinMean[i];
    }
    in.haveMean = !(m_svinMean[0] == 0 && m_svinMean[1] == 0 && m_svinMean[2] == 0);
    if (cmd == time_mode::kFixed && !in.haveMean && !m_fixedValid && adoptStoredFix()) {
        ESP_LOGW(TAG, "no survey mean: position hold re-adopted from NVS");
    }
    /* Read after the adoption above, which is what fills them. */
    for (int i = 0; i < 3; ++i) {
        in.fixedMean[i] = m_fixedMean[i];
    }
    in.fixedAccMm    = m_fixedAcc;
    in.haveStoredFix = m_fixedValid;
    /* build() answers mode 0 for this, so nothing below records a hold. */
    if (cmd == time_mode::kFixed && !in.haveMean && !in.haveStoredFix) {
        ESP_LOGW(TAG, "nothing to lock: no survey mean and no held position, "
                      "position left moving");
    }

    /* CFG-TMODE2 (0x06 0x3D): this is an M8 at protocol 22, where TMODE3 is
     * ACKed but does nothing. Status comes from TIM-SVIN. */
    const time_mode::Request req = time_mode::build(in);
    const int8_t             r   = sendAndWait(0x06, 0x3D, req.payload, sizeof(req.payload));
    if (r != 1) {
        ESP_LOGW(TAG, "CFG-TMODE2 %s: time mode unchanged", r == 0 ? "rejected" : "unanswered");
        return;
    }
    recordTimeMode(cmd, req);
    logTimeMode(cmd, req);
}

/* What the receiver now is, and what has to survive a reboot: the mode and
 * position that went out, not the command that was asked for. A "fix" with no
 * position to hold leaves the receiver moving, and recording it as fixed left
 * m_holdWanted true behind a hold that does not exist, which assertHold() and
 * the dispersion rule both act on. */
void GpsTime::recordTimeMode(uint8_t cmd, const time_mode::Request &req)
{
    m_tmode      = req.mode;
    m_holdWanted = req.held;
    if (cmd == time_mode::kSurvey) {
        /* Copied out of the volatile members for std::format. */
        const auto hours = static_cast<uint32_t>(m_svinDurS / 3600);
        const auto accMm = static_cast<uint32_t>(m_svinAccMm);
        Settings::instance().setGpsSurvey(std::format("{},{}", hours, accMm));
    }
    if (req.held) {
        if (req.fromMean) {
            portENTER_CRITICAL(&m_mux);
            m_holdValidated = m_svinValid;
            portEXIT_CRITICAL(&m_mux);
        }
        Settings::instance().setGpsFixedPos(
            std::format("{},{},{},{},{}", req.ecef[0], req.ecef[1], req.ecef[2],
                        /* mm, not the variance */ req.accMm, m_holdValidated ? 1 : 0));
    }
    saveTimeMode();
    m_svinAtUs = 0;
}

/* The log line for what happened, which is the only record an operator has of a
 * command that changed nothing. */
void GpsTime::logTimeMode(uint8_t cmd, const time_mode::Request &req)
{
    const auto limitMm = static_cast<unsigned>(m_svinAccMm);
    if (cmd == time_mode::kSurvey) {
        ESP_LOGW(TAG, "survey-in started: %u s minimum, %u mm limit",
                 static_cast<unsigned>(req.minDurS), limitMm);
        /* A limit below the current scatter will not be met. */
        if (m_svinAcc != 0 && isqrt(m_svinAcc) > limitMm) {
            ESP_LOGW(TAG,
                     "  the limit is tighter than this site scatters (%u mm now): "
                     "expect it to run the full duration",
                     static_cast<unsigned>(isqrt(m_svinAcc)));
        }
    } else if (req.held) {
        /* Centimetres, which is what the field carries; the line this replaces
         * said mm, and printed the survey mean even when NVS's hold went out. */
        ESP_LOGW(TAG, "position locked fixed at %d %d %d cm", req.ecef[0], req.ecef[1],
                 req.ecef[2]);
        /* Also reported as hold_validated in /gps/info. */
        if (req.fromMean && !m_holdValidated) {
            ESP_LOGW(TAG,
                     "  the survey had NOT met its own limit (%u mm needed, "
                     "%u mm measured): locked unvalidated",
                     limitMm, static_cast<unsigned>(isqrt(m_svinAcc)));
        } else if (!req.fromMean && !m_holdValidated) {
            ESP_LOGW(TAG, "  the stored hold is unvalidated: its survey never met its limit");
        }
    } else {
        ESP_LOGW(TAG, "time mode cleared: back to a moving position");
    }
}

void GpsTime::applyTp5Request()
{
    /* A delay change re-sends CFG-TP5 only, and clears the rate window: the
     * phase step would otherwise be fitted as a rate error and undone. */
    if (m_tp5Cmd.exchange(false, std::memory_order_acquire)) {
        const int8_t r = sendTp5();
        m_tp5Acked     = r == 1;
        m_tp5Naked     = r == 0;
        if (r == 1) {
            m_rateCount         = 0;
            m_rateNext          = 0;
            m_rateLogged        = false;
            m_lastRateOffsetSet = false;
        } else {
            ESP_LOGW(TAG, "CFG-TP5 delay change %s", r == 0 ? "rejected" : "unanswered");
        }
    }
}

void GpsTime::retryNakedConfig(const int64_t nowUs)
{
    /* Retry NAKed CFG-ANT and TIM-TP enables up to three times, 10 s apart:
     * the boot burst can reach the receiver before it is ready. */
    if (m_warmRetries < 3 && nowUs >= m_warmRetryAtUs && (m_antCfgNaked || m_timTpNaked)) {
        ++m_warmRetries;
        m_warmRetryAtUs = nowUs + 10000000;
        if (m_antCfgNaked) {
            const uint8_t cfg[4] = {0x0B, 0x00, 20, 27};
            const int8_t  br     = sendAndWait(0x06, 0x13, cfg, sizeof(cfg));
            if (br >= 0) {
                m_antCfgNaked = br == 0;
                m_antCfgAcked = br == 1;
                ESP_LOGW(TAG, "CFG-ANT retry %u: %s", m_warmRetries,
                         br == 1 ? "accepted now the receiver is up" : "still refused");
            }
        }
        if (m_timTpNaked && m_timTpCount == 0) {
            const int8_t br = sendAndWait(0x06, 0x01, kTimTpEnable, sizeof(kTimTpEnable));
            if (br >= 0) {
                m_timTpNaked = br == 0;
                m_timTpAcked = br == 1;
                ESP_LOGW(TAG, "TIM-TP retry %u: %s", m_warmRetries,
                         br == 1 ? "accepted now the receiver is up" : "still refused");
            }
        }
    }
}

void GpsTime::reconfigureIfDue(const int64_t nowUs)
{
    if (m_reconfigAtUs != 0 && nowUs >= m_reconfigAtUs) {
        if (m_bridgeActive && !m_reconfigForce) {
            /* Do not overwrite a bridge client's configuration; detaching
             * re-arms this. */
            m_reconfigAtUs = 0;
        } else {
            const bool forced = m_reconfigForce;
            m_reconfigAtUs    = 0;
            m_reconfigForce   = false;
            m_skipAdopt       = forced;
            configureModule();
            m_skipAdopt = false;
            if (forced) {
                /* A reset cleared the time mode; restore the hold without
                 * asking the still-booting module. */
                reassertFix();
            }
        }
    }
}

void GpsTime::assertHold(const int64_t nowUs)
{
    /* Re-assert the hold while settings still say "fixed" and no survey is
     * running. Wait for a fix and live edges first: TMODE2 restarts the
     * pulse generator. */
    if (m_holdAssertAtUs != 0 && m_tmode == 2 && !m_svinActive) {
        /* Already holding. */
        m_holdAssertAtUs = 0;
    } else if (m_holdWanted && m_tmode != 2 && m_holdAssertAtUs != 0 && !m_svinActive &&
               Settings::instance().gpsTimeMode() == "fixed") {
        const bool ready = m_fixType >= 2 && m_satCount >= 4 && m_lastEdgeUs > 0 &&
                           nowUs - m_lastEdgeUs < 3000000;
        if (nowUs < m_holdAssertAtUs) {
            /* Not due yet. */
        } else if (!ready) {
            m_holdAssertAtUs = nowUs + kHoldRetryUs;
        } else if (sendFixedPosition()) {
            m_holdAssertAtUs = 0;
            m_holdRetryUs    = 0;
            ESP_LOGW(TAG, "position hold asserted at the receiver");
        } else {
            m_holdRetryUs    = std::min(m_holdRetryUs * 2, kHoldRetryMaxUs);
            m_holdAssertAtUs = nowUs + m_holdRetryUs;
            ESP_LOGW(TAG, "receiver refused the position hold: next try in %lld s",
                     static_cast<long long>(m_holdRetryUs / 1000000));
        }
    }
}

void GpsTime::maybeSendTimeAid(const int64_t nowUs)
{
    if (m_timeAidSent || m_bridgeActive || nowUs < m_timeAidNotBeforeUs) {
        return;
    }
    /* The receiver has to be up: a frame this recent says it is listening. */
    if (!m_frameSeen || m_lastFrameUs == 0 || nowUs - m_lastFrameUs > kTimeAidFrameUs) {
        return;
    }
    /* Its own NAV-PVT time is better than any aid. */
    if (nowUs < m_timeValidUntilUs) {
        return;
    }
    /* Only a fresh upstream sync. time() alone could be a clock left over
     * from before the reset. */
    if (!ClockSource::instance().upstreamLocked()) {
        return;
    }
    struct timespec ts = {};
    if (clock_gettime(CLOCK_REALTIME, &ts) != 0 || ts.tv_sec < time_aid::kPlausibleEpochS) {
        return;
    }
    uint8_t aid[time_aid::kPayloadBytes];
    if (!time_aid::buildUtc(ts.tv_sec, static_cast<uint32_t>(ts.tv_nsec), aid)) {
        return;
    }
    sendUbx(time_aid::kClass, time_aid::kId, aid, sizeof(aid));
    m_timeAidSent = true;
    ++m_timeAids;
    ESP_LOGW(TAG, "time aid sent to the receiver from the upstream clock (%s, accuracy %u s)",
             isoTimestamp(ts.tv_sec).c_str(), static_cast<unsigned>(time_aid::kAccuracyS));
}

void GpsTime::applyDefaultsRequest()
{
    if (m_defaultsReq) {
        m_defaultsReq = false;
        /* CFG-CFG, clearMask 0x1F, saveMask 0, loadMask 0. Per the M8
         * protocol spec, clearMask resets the saved (non-volatile)
         * configuration to defaults and loadMask is what would copy it to
         * RAM, so this leaves the running configuration as it is. */
        const uint8_t cfg[12] = {0x1F, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0};
        ESP_LOGW(TAG, "receiver configuration cleared to defaults");
        sendUbx(0x06, 0x09, cfg, sizeof(cfg));
        /* Re-apply and re-save the working rate, which the clear removed from
         * the saved configuration. */
        requestBaud(m_baud, true);
        /* Forced, so the message set is re-sent even with a bridge client. */
        m_reconfigForce = true;
        m_reconfigAtUs  = esp_timer_get_time() + 3000000;
    }
}

void GpsTime::applyResetRequest()
{
    if (m_resetReq) {
        m_resetReq = false;
        /* CFG-RST. Hot keeps the almanac; cold clears it. */
        const bool cold  = m_resetCold;
        const bool hard  = m_resetHard;
        const bool power = m_resetPower;
        m_resetHard      = false;
        m_resetPower     = false;
        /* resetMode: 0x00 hardware reset, 0x02 software reset (GNSS only),
         * 0x04 hardware reset after shutdown. The hardware resets reload the
         * saved configuration and lose the message set, so it is re-sent. */
        const uint8_t mode   = power ? 0x04 : hard ? 0x00 : 0x02;
        const uint8_t rst[4] = {static_cast<uint8_t>(cold ? 0xFF : 0x00),
                                static_cast<uint8_t>(cold ? 0xFF : 0x00), mode, 0x00};
        ESP_LOGW(TAG, "receiver %s%s start requested",
                 power  ? "POWER-CYCLE "
                 : hard ? "HARDWARE "
                        : "",
                 cold ? "cold" : "hot");
        if (hard || power) {
            /* Forced, as for the clear above. */
            m_reconfigForce = true;
            m_reconfigAtUs  = esp_timer_get_time() + 3000000;
        }
        sendUbx(0x06, 0x04, rst, sizeof(rst));
        /* A reset forgets the receiver's own time. Offer the upstream clock
         * again once it has restarted and is talking. */
        m_timeAidSent        = false;
        m_timeAidNotBeforeUs = esp_timer_get_time() + kTimeAidSettleUs;
    }
}

void GpsTime::senseAntennaShort(const int64_t nowUs)
{
    /* Short sense at 4 Hz: three shorted reads in a row cut the bias and
     * latch it off. */
    if (nowUs >= m_nextSenseUs) {
        m_nextSenseUs   = nowUs + 250000;
        const int level = gpio_get_level(static_cast<gpio_num_t>(kAntSensePin));
        if (level != m_senseLogged) {
            m_senseLogged = level;
            ESP_LOGI(TAG, "antenna sense GPIO%d reads %d", kAntSensePin, level);
        }
        /* SCS1_N is active low: a short pulls it down. */
        if (m_antBiasOn && !m_antLatched && level == 0) {
            if (++m_shortSamples >= 3) {
                m_antShort   = true;
                m_antLatched = true;
                applyBias(false);
                ESP_LOGW(TAG, "antenna SHORT: bias cut and latched off");
            }
        } else if (level != 0) {
            m_shortSamples = 0;
            m_antShort     = false;
        }
    }
}

void GpsTime::pollMonHw(const int64_t nowUs)
{
    /* Poll MON-HW every 2 s. */
    if (!m_bridgeActive && nowUs >= m_nextHwUs) {
        sendUbx(0x0A, 0x09, nullptr, 0);
        m_nextHwUs = nowUs + 2000000;
    }
}

void GpsTime::probeTimTpEnable(const int64_t nowUs)
{
    if (!m_timTpProbed && m_timTpCount == 0 && nowUs >= m_timTpProbeAtUs) {
        m_timTpProbed   = true;
        const int8_t pr = sendAndWait(0x06, 0x01, kTimTpEnable, sizeof(kTimTpEnable));
        if (pr == 0) {
            m_timTpNaked = true;
            m_timTpAcked = false;
        } else if (pr == 1) {
            m_timTpAcked = true;
        }
    }
}
