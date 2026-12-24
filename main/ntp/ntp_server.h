/*
 * The NTP responder: UDP/123, one dual-stack socket, basic and interleaved
 * modes, and mode 6 control. The time and stratum come from a TimeRef: the
 * upstream SNTP clock (stratum 3, the default) or the GPS/PPS reference
 * (stratum 1), chosen by Settings::timeSource.
 *
 *   locked      the TimeRef's stratum, leap from the reference, its refid
 *   not locked  stratum 16, leap indicator 3, refid "INIT"
 */
#pragma once

#include <atomic>
#include <cstdint>
#include <ctime>
#include <memory>
#include <string>

#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "ntp/client_table.h"
#include "ntp/ntp_control.h"
#include "ntp/tx_lag.h"
#include "clock/time_ref.h"

/* Forward-declared to keep lwIP out of this header. */
struct sockaddr_storage;

/* The upstream SNTP clock as a TimeRef; locked only while its last sync is
 * recent. */
std::unique_ptr<TimeRef> makeUpstreamTimeRef();

/* The TimeRef Settings::timeSource() names, re-read on every call so a config
 * change applies at once. */
std::unique_ptr<TimeRef> makeTimeRef();

class NtpServer {
public:
    static NtpServer &instance();

    /* Bind :123 and start the task. Idempotent; a no-op while serveNtp is off.
     * Called once there is an address. */
    esp_err_t begin();

    /* serveNtp changed under a running device: start or stop accordingly. */
    esp_err_t applySettings();

    /* The DSCP value the replies carry. */
    uint8_t dscp() const { return m_dscp.load(std::memory_order_relaxed); }

    bool running() const { return m_running.load(std::memory_order_relaxed); }

    /* True while client-mode requests should be consumed by the receive hook.
     * The hook checks this per frame; the responder task sets it from the
     * setting on begin and on every config apply. */
    bool fastPathActive() const
    {
        return m_running.load(std::memory_order_relaxed) &&
               m_fastPath.load(std::memory_order_relaxed);
    }

    /* Wake the responder after a fast-path push or a socket-path frame. Safe
     * from the EMAC receive task; a no-op before the task exists. */
    void wake();

    /* Count a client-mode request accepted or dropped by the receive hook. */
    void noteFastIngress(bool enqueued);

    /* Fast-path ring drops since boot. */
    uint32_t fastDrops() const { return m_fastDrops.load(std::memory_order_relaxed); }

    /* Live hot-table reads. The table lock makes the copy one cut. */
    size_t clientsRead(client_table::Entry *out, size_t max, uint32_t nowS,
                       client_table::Meta &meta)
    {
        return m_client_table->readEntries(out, max, nowS, meta);
    }
    void clientsMeta(uint32_t nowS, client_table::Meta &meta)
    {
        m_client_table->readMeta(nowS, meta);
    }

    /* A page of sequenced table-change events. `since` is the consumer's
     * cursor and doubles as the acknowledgement that clears older events. */
    size_t clientsEvents(uint64_t since, client_table::Event *out, size_t max,
                         client_table::EventMeta &meta)
    {
        return m_client_table->eventsSince(since, out, max, meta);
    }

    /* Counters for /healthz. `requests` is every datagram that arrived, so it
     * is answered + kod + dropped + mode 6, and it can differ from `answered`. */
    uint32_t requests() const { return m_requests.load(std::memory_order_relaxed); }
    /* Requests that could be interleaved (non-zero origin, receive differing
     * from transmit), and those whose origin matched a saved receive stamp. */
    uint32_t interleavedTried() const { return m_ilTry.load(std::memory_order_relaxed); }
    /* Replies sent through sendto() that went out with a non-zero TxLag
     * correction added. Zero while the raw 1588 path is used, and zero while
     * TxLag has no measurement or is disabled. */
    uint32_t txCorrected() const { return m_txCorrected.load(std::memory_order_relaxed); }
    uint32_t interleavedHit() const { return m_ilHit.load(std::memory_order_relaxed); }
    uint32_t interleavedSaved() const { return m_ilSaved.load(std::memory_order_relaxed); }
    /* Requests whose header was not a client-mode v1-v4 request of 48+ bytes, and
     * those the rate limiter dropped. Both are also in `dropped`. */
    uint32_t malformed() const { return m_malformed.load(std::memory_order_relaxed); }
    uint32_t limited() const { return m_limited.load(std::memory_order_relaxed); }
    /* Requests that declared version 4. */
    uint32_t version4() const { return m_v4.load(std::memory_order_relaxed); }
    /* TxLag's correction and spread; zero until measured. */
    double txLagUs() const { return TxLag::instance().lagUs(); }
    double txScatterUs() const { return TxLag::instance().scatterUs(); }

    struct Counters {
        uint32_t answered    = 0;  /* cumulative */
        uint32_t kod         = 0;  /* cumulative KoD replies */
        uint32_t dropped     = 0;  /* cumulative: malformed, or rate-limited */
        double   perMinute   = 0;  /* answered per minute, last window */
        double   lastServedS = -1; /* since the last answered request */
        uint8_t  clients     = 0;  /* distinct sources in the recent window */
    };
    Counters counters() const;

    /* Per-request timings in the responder task, cumulative since boot.
     * `total` includes the receive-stamp conversion, the reference reads,
     * the reply build and the send. Averages are microseconds per answered
     * or KoD reply; maxima catch scheduling or transmit spikes. */
    struct Profile {
        uint64_t count        = 0;
        uint32_t totalAvgUs   = 0;
        uint32_t refAvgUs     = 0;
        uint32_t buildAvgUs   = 0;
        uint32_t sendAvgUs    = 0;
        uint32_t totalMaxUs   = 0;
        uint32_t sendMaxUs    = 0;
    };
    Profile profile() const;

    /* What a reply would claim right now (also what /healthz reports). */
    TimeReference reference() const;

    /* Root delay and dispersion a reply would carry now, in us, before 16.16
     * rounding. */
    struct RootFigures {
        double delayUs      = 0.0;
        double dispersionUs = 0.0;
    };
    RootFigures wireRootFigures() const;

private:
    static constexpr const char *TAG = "ntp_server";

    NtpServer() = default;

    /* Task body: receive, decide, answer. Exits when m_running goes false. */
    void serveLoop();

    /* Set IP_TOS for the socket and the value the raw path reads. */
    void setSocketDscp(int sock, uint8_t dscpValue);

    /* The device facts for a mode 6 reply. */
    void        fillControlFacts(ControlFacts &facts, const TimeReference &ref) const;
    static void taskEntry(void *arg);

    /* Per-client, per-minute extremes of (our receive stamp - client transmit
     * stamp), for ServePath. Responder task only. */
    struct ServePathSlot {
        uint32_t addr   = 0;
        uint32_t count  = 0;
        int64_t  minNs  = 0;
        int64_t  maxNs  = 0;
        int64_t  lastUs = 0;
    };
    static constexpr int kServeSlots          = 6;
    ServePathSlot        m_serve[kServeSlots] = {};
    /* ServePath sample outcomes: kept, wrong family, zero origin, out of
     * range. */
    uint32_t m_serveWhy[4]   = {};
    int64_t  m_serveReportUs = 0;
    void     recordServePath(const sockaddr_storage &from, const struct timespec &received,
                             const uint8_t *origin);
    void     reportServePath(int64_t nowUs);

    /* The hot table and change queue are the largest objects here (~953 KiB:
     * 8,000 x 104 B table plus 1,000 x 144 B queue), so they are allocated
     * once by makeClientTable(), which prefers PSRAM. Everything below stays
     * in internal SRAM. */
    static client_table::ClientTable *makeClientTable();

    std::unique_ptr<TimeRef> m_ref;
    client_table::ClientTable *m_client_table = makeClientTable();
    std::atomic<bool>        m_running{false};
    std::atomic<bool>        m_fastPath{false};
    std::atomic<uint8_t>     m_dscp{0};
    std::atomic<uint32_t>    m_requests{0};
    std::atomic<uint32_t>    m_answered{0};
    std::atomic<uint32_t>    m_kod{0};
    std::atomic<uint32_t>    m_dropped{0};
    std::atomic<uint32_t>    m_control{0};
    std::atomic<uint32_t>    m_ilTry{0};
    std::atomic<uint32_t>    m_txCorrected{0};
    std::atomic<uint32_t>    m_ilHit{0};
    std::atomic<uint32_t>    m_ilSaved{0};
    std::atomic<uint32_t>    m_malformed{0};
    std::atomic<uint32_t>    m_limited{0};
    std::atomic<uint32_t>    m_v4{0};
    std::atomic<uint32_t>    m_fastDrops{0};
    std::atomic<uint64_t>    m_profCount{0};
    std::atomic<uint64_t>    m_profTotalUs{0};
    std::atomic<uint64_t>    m_profRefUs{0};
    std::atomic<uint64_t>    m_profBuildUs{0};
    std::atomic<uint64_t>    m_profSendUs{0};
    std::atomic<uint32_t>    m_profMaxTotalUs{0};
    std::atomic<uint32_t>    m_profMaxSendUs{0};
    std::atomic<uint32_t>    m_ratePerMin{0};
    std::atomic<int64_t>     m_lastServedUs{-1};
    std::atomic<uint8_t>     m_clients{0};
    /* Recent source hashes, for the client count. Responder task only. */
    static constexpr uint8_t kRecentSources           = 16;
    uint32_t                 m_recent[kRecentSources] = {};
    uint8_t                  m_recentAt               = 0;
    std::atomic<TaskHandle_t> m_task                  = nullptr;
    int                      m_sock                   = -1;
};
