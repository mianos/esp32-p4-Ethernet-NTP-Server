/* Compiles this file's ESP_LOGD lines in. The runtime log level lives in app/console.cpp. */
#define LOG_LOCAL_LEVEL ESP_LOG_DEBUG

#include "ntp/ntp_server.h"

#include "app/cores.h"

#include "ptp/ptp.h"

#include "app/watchdog.h"
#include "clock/clock_source.h"
#include "ntp/fastpath.h"
#include "ntp/ntp_control.h"
#include "ntp/request.h"

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <new>
#include <optional>
#include <string>

#include "esp_app_desc.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_random.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "lwip/inet.h"
#include "lwip/ip6_addr.h"
#include "lwip/sockets.h"
#include "sdkconfig.h"

#include "gps/gps_time.h"
#include "gps/leap.h"
#include "clock/ntp_time.h"
#include "ntp/serve_path.h"
#include "ntp/median.h"
#include "ntp/tx_lag.h"
#include "app/settings.h"
#include "app/text.h"

namespace {

/* Shape of the conversation */

constexpr int    kPort        = 123;
constexpr size_t kPacketBytes = 48; /* NTPv4 header, no MAC */
/* Send replies as raw frames on the 1588 path when the request was hardware
 * stamped; otherwise, or when false, through sendto(). */
constexpr bool     kRawSend          = true;
constexpr uint32_t kReceiveTimeoutMs = 1000; /* socket timeout; the task waits on notify */
constexpr uint32_t kReportEveryMs    = 60000;
/* Guard the task handle against wake() racing the final vTaskDelete(). */
portMUX_TYPE s_taskMux = portMUX_INITIALIZER_UNLOCKED;
/* Idle wait; the receive hook wakes the task for every NTP frame it sees. This
 * also polls mode 6 and checks the watchdog when no notification arrives. */
constexpr uint32_t kServicePollMs = 20;
/* Mode 6 copies a GpsTime::Status by value and uses request and reply buffers
 * of about 0.5 and 1.3 KB; 4096 overflowed. */
constexpr int kTaskStack = 12288;
/* The socket path sits just under lwIP (18), as before. The fast path runs
 * at the same 17 now. It is pinned to core 1, while the EMAC receive task,
 * lwIP and the GPS task (all 18) run on core 0. pps_bind (18) still wins
 * core 1 when a pulse arrives. */
constexpr UBaseType_t kSocketTaskPriority = 17;
constexpr UBaseType_t kFastTaskPriority   = 17;

constexpr size_t kStampBytes     = 8;
constexpr size_t kOriginOffset   = 24;
constexpr size_t kReceiveOffset  = 32;
constexpr size_t kTransmitOffset = 40;

/* Protocol constants */

/* Seconds between 1900-01-01 and 1970-01-01. */
constexpr uint32_t kNtpUnixDelta = 2208988800u;

constexpr uint8_t kModeServer  = 4;
constexpr uint8_t kModeControl = 6; /* ntpq: read-only, see ntp_control.cpp */

constexpr uint8_t kStratumUnlocked = 16; /* "unsynchronised": ignore this server */

/* 2^-20 s, about 1 us. */
constexpr uint8_t kPrecision = 0xEC;

/* Stratum while the upstream is the reference. lwIP's SNTP client does not
 * expose the upstream's stratum, so this assumes a stratum 2 upstream. */
constexpr uint8_t kStratumFromUpstream = 3;

constexpr uint32_t kRefIdRate = (static_cast<uint32_t>('R') << 24) | ('A' << 16) | ('T' << 8) | 'E';

/* Upstream root delay, 16.16: lwIP does not expose the round trip, so 1 ms is
 * assumed. Dispersion starts there and grows with age (rootUncertainty()). */
constexpr uint32_t kRootDelay = 65; /* 1 ms */

/* Dispersion growth since the last upstream sync: 15 ppm, 54 ms an hour. */
constexpr double kDispersionPpm = 15.0;

/* Rate limiting policy.
 * A token bucket per source address: a burst of 16 (a few manual sntp runs),
 * then one every 2 s, then one KoD RATE a second, then silence. Eight sources
 * are tracked, and the least recently seen is recycled. */

constexpr int      kBucketDepth    = 16;
constexpr uint32_t kRefillEveryMs  = 2000;
constexpr int      kBucketSlots    = 8;
constexpr uint32_t kKodIntervalMs  = 1000;
constexpr size_t   kAddressKeySize = 16;

enum class Action { Answer, Kod, Drop };

/* FNV-1a. One copy: this and the client counter both used to have their own,
 * with the offset basis and prime spelled twice. */
uint32_t fnv1a(const void *data, std::size_t n)
{
    const auto *p = static_cast<const uint8_t *>(data);
    uint32_t    h = 2166136261u;
    for (std::size_t i = 0; i < n; ++i) {
        h ^= p[i];
        h *= 16777619u;
    }
    return h;
}

/* Wire format helpers */

void store32(uint8_t *out, uint32_t value)
{
    out[0] = static_cast<uint8_t>(value >> 24);
    out[1] = static_cast<uint8_t>(value >> 16);
    out[2] = static_cast<uint8_t>(value >> 8);
    out[3] = static_cast<uint8_t>(value);
}

uint32_t load32(const uint8_t *in)
{
    return (static_cast<uint32_t>(in[0]) << 24) | (static_cast<uint32_t>(in[1]) << 16) |
           (static_cast<uint32_t>(in[2]) << 8) | static_cast<uint32_t>(in[3]);
}

/* An NTP timestamp as Unix ns, or 0 for an empty field. */
int64_t stampToNs(const uint8_t *stamp)
{
    const uint32_t seconds = load32(stamp);
    if (seconds == 0) {
        return 0;
    }
    const uint64_t fraction = load32(stamp + 4);
    return (static_cast<int64_t>(seconds) - static_cast<int64_t>(kNtpUnixDelta)) * 1000000000 +
           static_cast<int64_t>((fraction * 1000000000ull) >> 32);
}

/* 32-bit seconds since 1900 and a 32-bit fraction; the era is implied. */
void writeTimestamp(uint8_t *out, const struct timespec &ts)
{
    const uint32_t seconds = static_cast<uint32_t>(static_cast<int64_t>(ts.tv_sec) +
                                                   static_cast<int64_t>(kNtpUnixDelta));
    const uint32_t fraction =
        static_cast<uint32_t>((static_cast<uint64_t>(ts.tv_nsec) << 32) / 1000000000ull);
    store32(out, seconds);
    store32(out + 4, fraction);
}

void writeTimestamp(uint8_t *out, time_t when)
{
    struct timespec ts = {};
    ts.tv_sec          = when;
    writeTimestamp(out, ts);
}

/* 16.16 fixed point (about 15 us per bit), rounded up so a small figure is
 * never sent as zero. */
uint32_t toFixed(double seconds)
{
    const double fixed = std::ceil(seconds * 65536.0);
    if (fixed <= 0.0) {
        return 0;
    }
    return fixed >= 65535.0 ? 0xFFFFu : static_cast<uint32_t>(fixed);
}

/* The reference's own figures when it states them (GPS), otherwise the
 * upstream defaults above. */
struct RootUncertainty {
    double delayS      = 0.0;
    double dispersionS = 0.0;
};

RootUncertainty rootUncertainty(const TimeReference &ref, time_t now)
{
    if (ref.dispersionNs != 0) {
        return {static_cast<double>(ref.rootDelayNs) * 1e-9,
                static_cast<double>(ref.dispersionNs) * 1e-9};
    }

    const double    lanS = static_cast<double>(kRootDelay) / 65536.0;
    RootUncertainty figures{lanS, lanS};
    if (ref.lastSync != 0 && now > ref.lastSync) {
        figures.dispersionS += static_cast<double>(now - ref.lastSync) * kDispersionPpm * 1e-6;
    }
    return figures;
}

/* The source address as a 16-byte key; v4-mapped addresses are not
 * normalised. */
void addressKey(const sockaddr_storage &src, uint8_t out[kAddressKeySize])
{
    std::memset(out, 0, kAddressKeySize);
    if (src.ss_family == AF_INET) {
        const auto *v4 = reinterpret_cast<const sockaddr_in *>(&src);
        std::memcpy(out, &v4->sin_addr, 4);
#if CONFIG_LWIP_IPV6
    } else if (src.ss_family == AF_INET6) {
        const auto *v6 = reinterpret_cast<const sockaddr_in6 *>(&src);
        std::memcpy(out, &v6->sin6_addr, 16);
#endif
    }
}

/* "192.0.2.50:123" or "[2001:db8::1]:123", for the log only. */
std::string sourceText(const sockaddr_storage &src)
{
    if (src.ss_family == AF_INET) {
        const auto    *v4 = reinterpret_cast<const sockaddr_in *>(&src);
        const uint8_t *b  = reinterpret_cast<const uint8_t *>(&v4->sin_addr);
        return std::format("{}.{}.{}.{}:{}", b[0], b[1], b[2], b[3], ntohs(v4->sin_port));
    }
#if CONFIG_LWIP_IPV6
    if (src.ss_family == AF_INET6) {
        const auto *v6 = reinterpret_cast<const sockaddr_in6 *>(&src);
        ip6_addr_t  lwip{};
        std::memcpy(lwip.addr, &v6->sin6_addr, sizeof(lwip.addr));
        char addr[IP6ADDR_STRLEN_MAX] = {};
        ip6addr_ntoa_r(&lwip, addr, sizeof(addr));
        return std::format("[{}]:{}", addr, ntohs(v6->sin6_port));
    }
#endif
    return "?";
}

client_table::Address clientAddress(const sockaddr_storage &src)
{
    client_table::Address out{};
    if (src.ss_family == AF_INET) {
        const auto *v4 = reinterpret_cast<const sockaddr_in *>(&src);
        out.family    = 4;
        std::memcpy(out.bytes, &v4->sin_addr, 4);
        return out;
    }
#if CONFIG_LWIP_IPV6
    if (src.ss_family == AF_INET6) {
        const auto    *v6 = reinterpret_cast<const sockaddr_in6 *>(&src);
        const uint8_t *a  = v6->sin6_addr.s6_addr;
        bool           mapped = true;
        for (int i = 0; i < 10; ++i) {
            if (a[i] != 0) {
                mapped = false;
                break;
            }
        }
        if (mapped && a[10] == 0xff && a[11] == 0xff) {
            out.family = 4;
            std::memcpy(out.bytes, a + 12, 4);
        } else {
            out.family = 6;
            std::memcpy(out.bytes, a, 16);
        }
    }
#endif
    return out;
}

/* Interleaved mode (RFC 9769).
 *
 * An interleaved request carries, as its origin, the receive timestamp of our
 * previous reply; the answer carries that reply's measured transmit timestamp.
 * Pairs are kept per IP address (not port), as wire octets, for one round trip;
 * a client that misses gets a basic reply. */
constexpr size_t   kPairSlots    = 24;
constexpr uint32_t kPairMaxAgeMs = 120000; /* a client polling slower than this starts again */
constexpr size_t   kPairBytes    = 8;

struct SavedPair {
    uint8_t  key[kAddressKeySize] = {};
    uint8_t  receive[kPairBytes]  = {}; /* the T2 that went out, which is the cookie */
    uint8_t  transmit[kPairBytes] = {}; /* the same reply's T3, as measured */
    uint32_t atMs                 = 0;
    bool     used                 = false;
};

bool isZeroStamp(const uint8_t stamp[kPairBytes])
{
    return std::all_of(stamp, stamp + kPairBytes, [](uint8_t b) { return b == 0; });
}

/* Add one fraction unit (~0.23 ns). */
void bumpFraction(uint8_t stamp[kPairBytes])
{
    for (int i = static_cast<int>(kPairBytes) - 1; i >= 4; --i) {
        if (++stamp[i] != 0) {
            return;
        }
    }
}

/* Keyed by the receive timestamp, which an interleaved client echoes; a basic
 * client echoes the transmit timestamp. */
class Interleaved {
public:
    /* True if `origin` names a reply sent to this address; a match is used
     * once, as the RFC requires. */
    bool take(const sockaddr_storage &from, const uint8_t origin[kPairBytes],
              uint8_t transmitOut[kPairBytes], uint32_t nowMs)
    {
        uint8_t key[kAddressKeySize];
        addressKey(from, key);

        for (SavedPair &slot : m_slots) {
            if (!slot.used || nowMs - slot.atMs > kPairMaxAgeMs) {
                continue;
            }
            if (std::memcmp(slot.key, key, kAddressKeySize) != 0 ||
                std::memcmp(slot.receive, origin, kPairBytes) != 0) {
                continue;
            }
            std::memcpy(transmitOut, slot.transmit, kPairBytes);
            slot.used = false;
            return true;
        }
        return false;
    }

    /* Every answered request saves its pair, so a client can switch modes. */
    void save(const sockaddr_storage &from, const uint8_t receive[kPairBytes],
              const uint8_t transmit[kPairBytes], uint32_t nowMs)
    {
        SavedPair *victim = nullptr;
        for (SavedPair &slot : m_slots) {
            if (!slot.used) {
                victim = &slot;
                break;
            }
        }
        if (victim == nullptr) {
            victim = &m_slots[m_next];
            m_next = (m_next + 1) % kPairSlots;
        }
        ++m_saved;
        addressKey(from, victim->key);
        std::memcpy(victim->receive, receive, kPairBytes);
        std::memcpy(victim->transmit, transmit, kPairBytes);
        victim->atMs = nowMs;
        victim->used = true;
    }

    SavedPair m_slots[kPairSlots];
    uint32_t  m_saved = 0;
    size_t    m_next  = 0;
};

/* Rate limiting implementation: the RateLimiter class. */
class RateLimiter {
public:
    Action check(const sockaddr_storage &src, uint32_t nowMs)
    {
        uint8_t key[kAddressKeySize];
        addressKey(src, key);

        Bucket *slot = find(key);
        if (slot == nullptr) {
            slot = recycle();
            std::memcpy(slot->key, key, sizeof(key));
            slot->tokens       = kBucketDepth;
            slot->lastRefillMs = nowMs;
            slot->lastKodMs    = 0;
        }
        slot->lastSeenMs = nowMs;

        const uint32_t elapsed = nowMs - slot->lastRefillMs;
        if (elapsed >= kRefillEveryMs) {
            const uint32_t gained = elapsed / kRefillEveryMs;
            slot->tokens = std::min<int>(kBucketDepth, slot->tokens + static_cast<int>(gained));
            slot->lastRefillMs += gained * kRefillEveryMs;
        }

        if (slot->tokens > 0) {
            --slot->tokens;
            return Action::Answer;
        }
        /* Over the limit: one KoD a second, otherwise silence. */
        if (slot->lastKodMs == 0 || (nowMs - slot->lastKodMs) >= kKodIntervalMs) {
            slot->lastKodMs = nowMs;
            return Action::Kod;
        }
        return Action::Drop;
    }

private:
    struct Bucket {
        uint8_t  key[kAddressKeySize] = {};
        int      tokens               = 0;
        bool     used                 = false;
        uint32_t lastRefillMs         = 0;
        uint32_t lastKodMs            = 0;
        uint32_t lastSeenMs           = 0;
    };

    Bucket *find(const uint8_t key[kAddressKeySize])
    {
        for (Bucket &slot : m_slots) {
            if (slot.used && std::memcmp(slot.key, key, kAddressKeySize) == 0) {
                return &slot;
            }
        }
        return nullptr;
    }

    /* An unused slot, else the least recently seen. */
    Bucket *recycle()
    {
        Bucket *oldest = &m_slots[0];
        for (Bucket &slot : m_slots) {
            if (!slot.used) {
                slot.used = true;
                return &slot;
            }
            if (slot.lastSeenMs < oldest->lastSeenMs) {
                oldest = &slot;
            }
        }
        return oldest;
    }

    Bucket m_slots[kBucketSlots];
};

struct Request {
    uint8_t version               = 0;
    uint8_t mode                  = 0;
    uint8_t poll                  = 0;
    uint8_t origin[kStampBytes]   = {}; /* the client's cookie, echoed or matched */
    uint8_t receive[kStampBytes]  = {}; /* the client's own previous arrival time */
    uint8_t transmit[kStampBytes] = {};
};

using ParseResult = ntp_request::ParseResult;
static_assert(kPacketBytes == static_cast<size_t>(ntp_request::kHeaderBytes),
              "NTP header size disagrees with request.h");

/* A client-mode (3) request of version 1 through 4 and at least 48 bytes.
 * Legacy v1/v2 clients share this header and are answered in their version.
 * Other modes are not answered (mode 6 is handled before this). Extension
 * fields are ignored. The rejection reason comes back so the client table can
 * keep a breakdown instead of one opaque malformed counter. */
ParseResult parseRequest(const uint8_t *packet, int len, Request &req)
{
    const uint8_t     first  = len > 0 ? packet[0] : 0;
    const ParseResult parsed = ntp_request::classify(len, first);
    if (parsed != ParseResult::Ok) {
        return parsed;
    }

    req.version = static_cast<uint8_t>((first >> 3) & 0x07);
    req.mode    = static_cast<uint8_t>(first & 0x07);

    /* Echoed, as RFC 5905 requires. */
    req.poll = packet[2];
    std::memcpy(req.origin, packet + kOriginOffset, kStampBytes);
    std::memcpy(req.receive, packet + kReceiveOffset, kStampBytes);
    std::memcpy(req.transmit, packet + kTransmitOffset, kStampBytes);
    return ParseResult::Ok;
}

/* Always 48 bytes, never more than the request. A non-null `savedTransmit`
 * (the previous reply's measured transmit, as wire octets) makes it an
 * interleaved reply. */
void buildReply(uint8_t *out, const Request &req, const TimeReference &ref, bool kod,
                const struct timespec &received, const struct timespec &transmitted,
                const uint8_t *savedTransmit = nullptr)
{
    const uint8_t stratum = kod ? 0 : ref.stratum;
    /* Which of the four indicators this reply carries is decided in gps/leap.h,
     * so the JSON on /healthz reports the same number by the same code. */
    const uint8_t  leap  = leap::forReply(ref.locked, ref.leap, kod);
    const uint32_t refId = kod ? kRefIdRate : ref.refId;

    const RootUncertainty uncertainty = rootUncertainty(ref, received.tv_sec);
    const uint32_t        delay       = toFixed(uncertainty.delayS);
    const uint32_t        dispersion  = toFixed(uncertainty.dispersionS);

    /* The request's version, as RFC 5905 asks. */
    out[0] = static_cast<uint8_t>((leap << 6) | ((req.version & 0x07) << 3) | kModeServer);
    out[1] = stratum;
    out[2] = req.poll;
    out[3] = kPrecision;
    store32(out + 4, delay);
    store32(out + 8, dispersion);
    store32(out + 12, refId);

    /* Zero reference timestamp when never synchronised (RFC 5905 7.3). */
    if (ref.lastSync != 0) {
        writeTimestamp(out + 16, ref.lastSync);
    } else {
        store32(out + 16, 0);
        store32(out + 20, 0);
    }
    /* Origin: the request's transmit, byte for byte (even zero); an
     * interleaved reply echoes its receive field instead. */
    std::memcpy(out + kOriginOffset, savedTransmit != nullptr ? req.receive : req.transmit,
                kStampBytes);
    writeTimestamp(out + kReceiveOffset, received);
    if (savedTransmit != nullptr) {
        std::memcpy(out + kTransmitOffset, savedTransmit, kStampBytes);
    } else {
        writeTimestamp(out + kTransmitOffset, transmitted);
    }
}

/* The upstream SNTP clock as a TimeRef. */
class UpstreamTimeRef : public TimeRef {
public:
    TimeReference reference() const override
    {
        NtpTime &ntp = NtpTime::instance();

        TimeReference ref;
        ref.lastSync = ntp.lastSync();
        /* Locked means a recent sync (ClockSource holds the window, shared with
         * the arbiter). The SNTP reach register is not used: it flaps on one
         * lost poll, and is empty after POST /ntp/sync. */
        ref.locked = ClockSource::instance().upstreamLocked();
        if (!ref.locked) {
            ref.stratum = kStratumUnlocked;
            ref.refId   = kRefIdInit;
            return ref;
        }
        ref.stratum = kStratumFromUpstream;
        ref.refId   = upstreamRefId();
        return ref;
    }

    void now(struct timespec &ts) const override
    {
        /* The system clock, which SNTP sets. */
        clock_gettime(CLOCK_REALTIME, &ts);
    }

    /* No counter here: the system clock is already the served time. */
    bool fromCounter(int64_t, struct timespec &) const override { return false; }

    std::string describe() const override
    {
        const std::optional<std::string> name = NtpTime::instance().upstreamName();
        return name ? "upstream " + *name : std::string("no upstream");
    }

private:
    static bool parseDottedQuad(const std::string &text, uint32_t &out)
    {
        unsigned a = 0, b = 0, c = 0, d = 0;
        /* Exactly four fields. */
        if (!text::getList(text, '.', a, b, c, d)) {
            return false;
        }
        if (a > 255 || b > 255 || c > 255 || d > 255) {
            return false;
        }
        out = (a << 24) | (b << 16) | (c << 8) | d;
        return true;
    }

    /* Above stratum 1 the refid is the upstream's IPv4 address. lwIP does not
     * expose the resolved address of a hostname, so a stable FNV-1a of the name
     * is used instead; the field is only used for loop detection. */
    static uint32_t upstreamRefId()
    {
        const std::optional<std::string> name = NtpTime::instance().upstreamName();
        if (!name) {
            return kRefIdInit;
        }

        uint32_t quad = 0;
        if (parseDottedQuad(*name, quad)) {
            return quad;
        }

        return fnv1a(name->data(), name->size());
    }
};

}  // namespace

/* Whether the upstream is the reference served, for replies and mode 6 alike.
 * Under "auto" it is only once ClockSource has handed over to it. */
bool servingUpstream()
{
    switch (Settings::instance().timeSource()) {
    case Settings::TimeSource::Gps:    return false;
    case Settings::TimeSource::Auto:   return ClockSource::instance().owner() == ClockOwner::Upstream;
    case Settings::TimeSource::Dhcp:
    case Settings::TimeSource::Static:
    case Settings::TimeSource::Off:    return true;
    }
    return true;
}

/* Forwards each call to the TimeRef currently selected, so a settings change
 * never swaps the object the responder holds. */
class SelectedTimeRef : public TimeRef {
public:
    TimeReference reference() const override { return active().reference(); }

    void now(struct timespec &ts) const override { active().now(ts); }

    bool fromCounter(int64_t counterNs, struct timespec &ts) const override
    {
        return active().fromCounter(counterNs, ts);
    }

    std::string describe() const override { return active().describe(); }

private:
    static TimeRef &active()
    {
        static const std::unique_ptr<TimeRef> upstream = makeUpstreamTimeRef();
        static const std::unique_ptr<TimeRef> gps      = makeGpsTimeRef();
        return servingUpstream() ? *upstream : *gps;
    }
};

std::unique_ptr<TimeRef> makeUpstreamTimeRef()
{
    return std::unique_ptr<TimeRef>(new UpstreamTimeRef());
}

std::unique_ptr<TimeRef> makeTimeRef()
{
    return std::unique_ptr<TimeRef>(new SelectedTimeRef());
}

NtpServer &NtpServer::instance()
{
    static NtpServer server;
    return server;
}

/* One allocation for the life of the boot. The table is touched only from
 * task context on the work core, under its own locks; nothing DMA or an ISR
 * reads it. PSRAM is cacheable, so the same code runs either way. */
client_table::ClientTable *NtpServer::makeClientTable()
{
    constexpr size_t kSize = sizeof(client_table::ClientTable);
#if CONFIG_SPIRAM
    void *mem = heap_caps_aligned_alloc(alignof(client_table::ClientTable), kSize,
                                        MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (mem != nullptr) {
        ESP_LOGI(TAG, "client table in PSRAM (%u bytes)", static_cast<unsigned>(kSize));
        return new (mem) client_table::ClientTable();
    }
    ESP_LOGW(TAG, "no PSRAM for the client table; using internal SRAM");
#endif
    ESP_LOGI(TAG, "client table in internal SRAM (%u bytes)", static_cast<unsigned>(kSize));
    return new client_table::ClientTable();
}

void NtpServer::taskEntry(void *arg)
{
    static_cast<NtpServer *>(arg)->serveLoop();
}

void NtpServer::wake()
{
    portENTER_CRITICAL(&s_taskMux);
    TaskHandle_t task = m_task.load(std::memory_order_relaxed);
    if (task != nullptr) {
        xTaskNotifyGive(task);
    }
    portEXIT_CRITICAL(&s_taskMux);
}

void NtpServer::noteFastIngress(const bool enqueued)
{
    m_requests.fetch_add(1, std::memory_order_relaxed);
    if (!enqueued) {
        m_dropped.fetch_add(1, std::memory_order_relaxed);
        m_fastDrops.fetch_add(1, std::memory_order_relaxed);
    }
}

esp_err_t NtpServer::begin()
{
    if (m_running.load(std::memory_order_relaxed)) {
        return ESP_OK;
    }
    if (m_task.load(std::memory_order_relaxed) != nullptr) {
        /* Still stopping; the next lease retries. */
        ESP_LOGW(TAG, "responder task is still stopping");
        return ESP_ERR_INVALID_STATE;
    }
    if (m_sock >= 0) {
        /* Left by a stop that timed out. */
        close(m_sock);
        m_sock = -1;
    }
    if (!Settings::instance().serveNtp()) {
        ESP_LOGI(TAG, "not serving: serveNtp is off");
        return ESP_OK;
    }

#if CONFIG_LWIP_IPV6
    /* One AF_INET6 socket with v6only off accepts IPv4 as v4-mapped addresses. */
    const int family = AF_INET6;
#else
    const int family = AF_INET;
#endif

    const int sock = socket(family, SOCK_DGRAM, IPPROTO_UDP);
    if (sock < 0) {
        ESP_LOGE(TAG, "socket: errno %d", errno);
        return ESP_FAIL;
    }
    setSocketDscp(sock, Settings::instance().dscp());

    /* Wake regularly to notice serveNtp going off and to report. */
    struct timeval timeout = {};
    timeout.tv_sec         = kReceiveTimeoutMs / 1000;
    timeout.tv_usec        = static_cast<long>(kReceiveTimeoutMs % 1000) * 1000;
    if (setsockopt(sock, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout)) != 0) {
        ESP_LOGW(TAG, "SO_RCVTIMEO: errno %d", errno);
    }

#if CONFIG_LWIP_IPV6
    const int v6only = 0;
    if (setsockopt(sock, IPPROTO_IPV6, IPV6_V6ONLY, &v6only, sizeof(v6only)) != 0) {
        /* Not fatal, but IPv4 clients will not be answered. */
        ESP_LOGW(TAG, "IPV6_V6ONLY=0 failed (errno %d): no IPv4 clients", errno);
    }
    sockaddr_in6 addr = {};
    addr.sin6_family  = AF_INET6;
    addr.sin6_port    = htons(kPort);
    addr.sin6_addr    = in6addr_any;
#else
    sockaddr_in addr     = {};
    addr.sin_family      = AF_INET;
    addr.sin_port        = htons(kPort);
    addr.sin_addr.s_addr = htonl(INADDR_ANY);
#endif

    if (bind(sock, reinterpret_cast<const sockaddr *>(&addr), sizeof(addr)) != 0) {
        ESP_LOGE(TAG, "bind udp/%d: errno %d", kPort, errno);
        close(sock);
        return ESP_FAIL;
    }

    if (!m_ref) {
        m_ref = makeTimeRef();
    }
    m_client_table->reset(static_cast<uint32_t>(esp_random()));

    m_sock = sock;
    const bool fast = Settings::instance().ntpFastPath();
    m_fastPath.store(fast, std::memory_order_relaxed);
    ntp_fastpath::clear();
    m_running.store(true, std::memory_order_relaxed);
    TaskHandle_t task = nullptr;
    if (xTaskCreatePinnedToCore(&NtpServer::taskEntry, "ntp_serve", kTaskStack, this,
                                fast ? kFastTaskPriority : kSocketTaskPriority, &task,
                                cores::kTiming) != pdPASS) {
        m_running.store(false, std::memory_order_relaxed);
        m_sock = -1;
        close(sock);
        m_task.store(nullptr, std::memory_order_relaxed);
        ESP_LOGE(TAG, "cannot start the responder task");
        return ESP_ERR_NO_MEM;
    }
    m_task.store(task, std::memory_order_relaxed);

    /* Not fatal: only the sendto() path's correction is lost. */
    if (TxLag::instance().begin() != ESP_OK) {
        ESP_LOGW(TAG, "no transmit-lag probe: reply stamps stay uncorrected");
    }

    const TimeReference ref = m_ref->reference();
    ESP_LOGI(TAG, "serving on udp/%d (%s), reference: %s, stratum %u%s", kPort,
#if CONFIG_LWIP_IPV6
             "dual-stack",
#else
             "IPv4",
#endif
             m_ref->describe().c_str(), ref.stratum,
             ref.locked ? "" : " (not locked: advertising stratum 16)");
    return ESP_OK;
}

void NtpServer::setSocketDscp(const int sock, const uint8_t dscpValue)
{
    m_dscp.store(dscpValue, std::memory_order_relaxed);
    if (sock < 0) {
        return;
    }
    const int tos = static_cast<int>(dscpValue) << 2;
    if (setsockopt(sock, IPPROTO_IP, IP_TOS, &tos, sizeof(tos)) != 0) {
        ESP_LOGW(TAG, "IP_TOS %u: errno %d", static_cast<unsigned>(dscpValue), errno);
    }
}

esp_err_t NtpServer::applySettings()
{
    const uint8_t dscpValue = Settings::instance().dscp();
    const bool fast = Settings::instance().ntpFastPath();
    m_fastPath.store(fast, std::memory_order_relaxed);
    if (const TaskHandle_t task = m_task.load(std::memory_order_relaxed); task != nullptr) {
        vTaskPrioritySet(task, fast ? kFastTaskPriority : kSocketTaskPriority);
    }
    if (Settings::instance().serveNtp()) {
        if (m_running.load(std::memory_order_relaxed)) {
            const uint8_t before = m_dscp.load(std::memory_order_relaxed);
            setSocketDscp(m_sock, dscpValue);
            if (before != dscpValue) {
                ESP_LOGI(TAG, "reply DSCP now %u", static_cast<unsigned>(dscpValue));
            }
            return ESP_OK;
        }
        return begin();
    }

    if (!m_running.exchange(false, std::memory_order_relaxed)) {
        return ESP_OK;
    }
    ESP_LOGW(TAG, "serveNtp is off: stopping the responder");
    /* Wait for the task (it wakes every second) before closing the socket. */
    const int sock = m_sock;
    for (int i = 0; i < 30 && m_task.load(std::memory_order_relaxed) != nullptr; ++i) {
        vTaskDelay(pdMS_TO_TICKS(100));
    }
    if (m_task.load(std::memory_order_relaxed) != nullptr) {
        /* Leave the socket for the next begin() to close. */
        ESP_LOGW(TAG, "responder task has not stopped yet");
        return ESP_ERR_TIMEOUT;
    }
    ntp_fastpath::clear();
    m_sock = -1;
    if (sock >= 0) {
        close(sock);
    }
    return ESP_OK;
}

TimeReference NtpServer::reference() const
{
    return m_ref ? m_ref->reference() : TimeReference{};
}

NtpServer::Counters NtpServer::counters() const
{
    Counters c;
    c.answered               = m_answered.load(std::memory_order_relaxed);
    c.kod                    = m_kod.load(std::memory_order_relaxed);
    c.dropped                = m_dropped.load(std::memory_order_relaxed);
    c.perMinute              = static_cast<double>(m_ratePerMin.load(std::memory_order_relaxed));
    const int64_t lastServed = m_lastServedUs.load(std::memory_order_relaxed);
    if (lastServed >= 0) {
        c.lastServedS = static_cast<double>(esp_timer_get_time() - lastServed) / 1e6;
    }
    c.clients = m_clients.load(std::memory_order_relaxed);
    return c;
}

NtpServer::Profile NtpServer::profile() const
{
    Profile p;
    p.count = m_profCount.load(std::memory_order_relaxed);
    if (p.count != 0) {
        p.totalAvgUs = static_cast<uint32_t>(m_profTotalUs.load(std::memory_order_relaxed) /
                                             p.count);
        p.refAvgUs   = static_cast<uint32_t>(m_profRefUs.load(std::memory_order_relaxed) /
                                           p.count);
        p.buildAvgUs = static_cast<uint32_t>(m_profBuildUs.load(std::memory_order_relaxed) /
                                             p.count);
        p.sendAvgUs  = static_cast<uint32_t>(m_profSendUs.load(std::memory_order_relaxed) /
                                            p.count);
    }
    p.totalMaxUs = m_profMaxTotalUs.load(std::memory_order_relaxed);
    p.sendMaxUs  = m_profMaxSendUs.load(std::memory_order_relaxed);
    return p;
}

NtpServer::RootFigures NtpServer::wireRootFigures() const
{
    const RootUncertainty uncertainty = rootUncertainty(reference(), std::time(nullptr));
    return {uncertainty.delayS * 1e6, uncertainty.dispersionS * 1e6};
}

void NtpServer::fillControlFacts(ControlFacts &facts, const TimeReference &ref) const
{
    facts.upstream = servingUpstream();
    if (facts.upstream) {
        if (const std::optional<std::string> name = NtpTime::instance().upstreamName()) {
            facts.peer = *name;
        }
    } else {
        /* ntpd's address for a GPS reference clock. */
        facts.peer = "127.127.20.0";
    }
    facts.leap     = ref.leap;
    facts.locked   = ref.locked;
    facts.stratum  = ref.stratum;
    facts.refId    = ref.refId;
    facts.lastSync = ref.lastSync;

    /* The same figures as the reply. */
    const RootUncertainty uncertainty = rootUncertainty(ref, std::time(nullptr));
    facts.rootDelayNs                 = static_cast<int64_t>(uncertainty.delayS * 1e9);
    facts.dispersionNs                = static_cast<int64_t>(uncertainty.dispersionS * 1e9);

    const GpsTime::Status gps = GpsTime::instance().status();
    /* The receiver's offset and jitter describe the receiver. Against the
     * upstream association they would be reported as the peer's, so they are
     * left at zero when the upstream is what is being served. */
    if (!facts.upstream) {
        facts.jitterNs = gps.jitterNs;
        facts.offsetNs = gps.offsetNs;
    }

    facts.answered        = m_answered.load(std::memory_order_relaxed);
    facts.kod             = m_kod.load(std::memory_order_relaxed);
    facts.dropped         = m_dropped.load(std::memory_order_relaxed);
    facts.malformed       = m_malformed.load(std::memory_order_relaxed);
    facts.limited         = m_limited.load(std::memory_order_relaxed);
    facts.v4              = m_v4.load(std::memory_order_relaxed);
    facts.requests        = m_requests.load(std::memory_order_relaxed);
    facts.controlRequests = m_control.load(std::memory_order_relaxed);
    facts.uptimeS         = esp_timer_get_time() / 1000000;
    if (const esp_app_desc_t *desc = esp_app_get_description()) {
        facts.version = desc->version;
    }
}

void NtpServer::recordServePath(const sockaddr_storage &from, const struct timespec &received,
                                const uint8_t *origin)
{
    const int64_t nowUs = esp_timer_get_time();

    uint32_t       addr = 0;
    bool           ok   = true;
    const uint8_t *b    = nullptr;
    if (from.ss_family == AF_INET) {
        addr = reinterpret_cast<const sockaddr_in *>(&from)->sin_addr.s_addr;
    } else if (from.ss_family == AF_INET6) {
        b                 = reinterpret_cast<const sockaddr_in6 *>(&from)->sin6_addr.s6_addr;
        const bool mapped = b[10] == 0xFF && b[11] == 0xFF;
        for (int i = 0; i < 10 && mapped; ++i) {
            if (b[i] != 0) {
                ok = false;
            }
        }
        if (mapped && ok) {
            std::memcpy(&addr, b + 12, sizeof(addr));
        } else {
            ok = false;
        }
    } else {
        ok = false;
    }
    if (!ok) {
        ++m_serveWhy[1];
        reportServePath(nowUs);
        return;
    }

    const int64_t clientNs = stampToNs(origin);
    if (clientNs == 0) {
        ++m_serveWhy[2];
        reportServePath(nowUs);
        return;
    }
    const int64_t delta =
        (static_cast<int64_t>(received.tv_sec) * 1000000000 + received.tv_nsec) - clientNs;
    if (delta < -1000000000 || delta > 1000000000) {
        ++m_serveWhy[3];
        reportServePath(nowUs);
        return;
    }
    ++m_serveWhy[0];

    ServePathSlot *slot   = nullptr;
    ServePathSlot *oldest = &m_serve[0];
    for (auto &s : m_serve) {
        if (s.addr == addr) {
            slot = &s;
            break;
        }
        if (s.lastUs < oldest->lastUs) {
            oldest = &s;
        }
    }
    if (slot == nullptr) {
        slot        = oldest;
        slot->addr  = addr;
        slot->count = 0;
    }
    if (slot->count == 0) {
        slot->minNs = delta;
        slot->maxNs = delta;
    } else {
        slot->minNs = std::min(slot->minNs, delta);
        slot->maxNs = std::max(slot->maxNs, delta);
    }
    ++slot->count;
    slot->lastUs = nowUs;

    reportServePath(nowUs);
}

void NtpServer::reportServePath(int64_t nowUs)
{
    if (nowUs - m_serveReportUs < 60000000) {
        return;
    }
    m_serveReportUs = nowUs;
    ESP_LOGD(TAG, "servepath kept %u family %u origin-zero %u out-of-range %u",
             static_cast<unsigned>(m_serveWhy[0]), static_cast<unsigned>(m_serveWhy[1]),
             static_cast<unsigned>(m_serveWhy[2]), static_cast<unsigned>(m_serveWhy[3]));
    m_serveWhy[0] = m_serveWhy[1] = m_serveWhy[2] = m_serveWhy[3] = 0;
    /* The median client's half-range, so one noisy client does not set the
     * claim. */
    int64_t  halves[kServeSlots] = {};
    int      clients             = 0;
    uint32_t samples             = 0;
    for (auto &s : m_serve) {
        if (s.count == 0) {
            continue;
        }
        const uint8_t *ip     = reinterpret_cast<const uint8_t *>(&s.addr);
        const int64_t  halfNs = (s.maxNs - s.minNs) / 2;
        ESP_LOGD(TAG, "servepath %u.%u.%u.%u n %u half %.1f us centre %.1f us", ip[0], ip[1], ip[2],
                 ip[3], static_cast<unsigned>(s.count), static_cast<double>(halfNs) / 1000.0,
                 static_cast<double>(s.minNs + s.maxNs) / 2000.0);
        halves[clients++] = halfNs;
        samples += s.count;
        s.count = 0;
    }
    if (clients == 0) {
        return;
    }
    order::sort(halves, clients);
    /* Lower middle for an even count: half the range, and either middle gives
     * the same range to within one sample. */
    ServePath::instance().observe(halves[(clients - 1) / 2], samples);
}

void NtpServer::serveLoop()
{
    /* By value: m_sock may belong to a successor by the time this exits. */
    const int   sock = m_sock;
    RateLimiter limiter;
    Interleaved pairs;
    uint32_t    answered = 0, kodSent = 0, dropped = 0;      /* cumulative */
    uint32_t    winAnswered = 0, winKod = 0, winDropped = 0; /* since report */
    uint32_t    reportAt  = pdTICKS_TO_MS(xTaskGetTickCount()) + kReportEveryMs;
    uint32_t    profAt    = pdTICKS_TO_MS(xTaskGetTickCount()) + 1000;
    bool        firstSeen = false;
    bool        toldStamp = false;

    uint64_t profTotalUs = 0, profRefUs = 0, profBuildUs = 0, profSendUs = 0;
    uint32_t profCount = 0, profMaxTotalUs = 0, profMaxSendUs = 0;
    const auto bumpMax = [](std::atomic<uint32_t> &slot, uint32_t value) {
        uint32_t seen = slot.load(std::memory_order_relaxed);
        while (seen < value &&
               !slot.compare_exchange_weak(seen, value, std::memory_order_relaxed)) {
        }
    };
    const auto publishProfile = [&]() {
        if (profCount == 0) {
            return;
        }
        m_profCount.fetch_add(profCount, std::memory_order_relaxed);
        m_profTotalUs.fetch_add(profTotalUs, std::memory_order_relaxed);
        m_profRefUs.fetch_add(profRefUs, std::memory_order_relaxed);
        m_profBuildUs.fetch_add(profBuildUs, std::memory_order_relaxed);
        m_profSendUs.fetch_add(profSendUs, std::memory_order_relaxed);
        bumpMax(m_profMaxTotalUs, profMaxTotalUs);
        bumpMax(m_profMaxSendUs, profMaxSendUs);
        profTotalUs = profRefUs = profBuildUs = profSendUs = 0;
        profCount = profMaxTotalUs = profMaxSendUs = 0;
    };

    /* Distinct source addresses (not ports) over the last kRecentSources
     * answers. */
    const auto recordSource = [this](const sockaddr_storage &addr) {
        uint32_t h = 0;
        if (addr.ss_family == AF_INET) {
            const auto *in = reinterpret_cast<const sockaddr_in *>(&addr);
            h = fnv1a(&in->sin_addr, sizeof(in->sin_addr));
        } else if (addr.ss_family == AF_INET6) {
            const auto *in6 = reinterpret_cast<const sockaddr_in6 *>(&addr);
            h = fnv1a(in6->sin6_addr.s6_addr, 16);
        } else {
            return;
        }
        m_recent[m_recentAt++ % kRecentSources] = h;

        uint8_t distinct = 0;
        for (uint8_t i = 0; i < kRecentSources; ++i) {
            if (m_recent[i] == 0) {
                continue;
            }
            bool seen = false;
            for (uint8_t j = 0; j < i && !seen; ++j) {
                seen = m_recent[j] == m_recent[i];
            }
            if (!seen) {
                ++distinct;
            }
        }
        m_clients.store(distinct, std::memory_order_relaxed);
    };

    /* One client-mode request, whether it came from the fast ring or the
     * socket. Both are handled by this task, so the limiter and the
     * interleaved pairs need no lock. */
    const auto serveClient = [&](const uint8_t *packet, int len, const sockaddr_storage &from,
                                 socklen_t fromLen, const uint8_t *peer, size_t peerLen,
                                 uint16_t peerPort, const ptp::Rx &hwRx, bool hardware,
                                 const struct timespec &received, uint32_t nowMs,
                                 uint32_t rxRefUs, const TimeReference *preRef) {
        /* Turbo is the load-test mode: answer every well-formed request, with
         * no limiter, no client telemetry and no profiling. It trades the
         * management views for throughput. */
        const bool turbo = Settings::instance().ntpTurbo();
        const int64_t        profStart = turbo ? 0 : esp_timer_get_time();
        int64_t              profRef   = static_cast<int64_t>(rxRefUs);
        Request              req;
        const client_table::Address caddr =
            turbo ? client_table::Address{} : clientAddress(from);
        const bool                   haveClient = caddr.family != 0;
        const uint32_t               clientNowS = nowMs / 1000;
        const ParseResult parsed = parseRequest(packet, len, req);
        if (parsed != ParseResult::Ok) {
            ++dropped;
            ++winDropped;
            m_dropped.fetch_add(1, std::memory_order_relaxed);
            m_malformed.fetch_add(1, std::memory_order_relaxed);
            if (haveClient) {
                client_table::MalformedSample sample;
                sample.reason = parsed == ParseResult::Short
                                    ? client_table::MalformedReason::Short
                                : parsed == ParseResult::BadVersion
                                    ? client_table::MalformedReason::Version
                                    : client_table::MalformedReason::Mode;
                sample.len = len;
                sample.b0  = len > 0 ? packet[0] : 0;
                for (int i = 0; i < 4 && i < len; ++i) {
                    sample.head[i] = packet[i];
                }
                m_client_table->observe(caddr, client_table::Outcome::Malformed, 0, 0, clientNowS,
                                        &sample);
            }
            return;
        }
        if (req.version == 4) {
            m_v4.fetch_add(1, std::memory_order_relaxed);
        }
        const Action action = turbo ? Action::Answer : limiter.check(from, nowMs);
        if (action == Action::Drop) {
            ++dropped;
            ++winDropped;
            m_dropped.fetch_add(1, std::memory_order_relaxed);
            m_limited.fetch_add(1, std::memory_order_relaxed);
            if (haveClient) {
                m_client_table->observe(caddr, client_table::Outcome::Limited, req.version, req.poll,
                                         clientNowS);
            }
            return;
        }

        const bool kod = action == Action::Kod;

        /* For ServePath: the client's send time is the request's transmit
         * field. */
        if (!kod && !turbo) {
            recordServePath(from, received, req.transmit);
        }

        const int64_t       refStart    = turbo ? 0 : esp_timer_get_time();
        /* The fast drain loop hands in one reference for the whole pass; the
         * claim fields barely move between requests. */
        const TimeReference ref         = preRef != nullptr ? *preRef : m_ref->reference();
        struct timespec     transmitted = {};
        m_ref->now(transmitted);
        if (!turbo) {
            profRef += esp_timer_get_time() - refStart;
        }
        /* On the sendto() path, move the transmit stamp later by the
         * measured send delay. Not on the raw path, which is much faster than
         * sendto(). */
        const int64_t txLagNs = hardware ? 0 : TxLag::instance().lagNs();
        if (txLagNs != 0) {
            transmitted.tv_nsec += txLagNs;
            while (transmitted.tv_nsec >= 1000000000L) {
                transmitted.tv_nsec -= 1000000000L;
                ++transmitted.tv_sec;
            }
        }

        uint8_t receiveStamp[kStampBytes] = {};
        uint8_t liveStamp[kStampBytes]    = {};
        writeTimestamp(receiveStamp, received);
        writeTimestamp(liveStamp, transmitted);

        uint8_t savedTransmit[kStampBytes] = {};
        bool    interleavedMode            = false;
        /* A zero origin, or receive equal to transmit, is a basic request. */
        const bool mayInterleave =
            !kod && !turbo && !isZeroStamp(req.origin) &&
            std::memcmp(req.receive, req.transmit, kStampBytes) != 0;
        if (mayInterleave) {
            m_ilTry.fetch_add(1, std::memory_order_relaxed);
            interleavedMode = pairs.take(from, req.origin, savedTransmit, nowMs);
            if (interleavedMode) {
                m_ilHit.fetch_add(1, std::memory_order_relaxed);
            }
        }

        uint8_t reply[kPacketBytes] = {};
        buildReply(reply, req, ref, kod, received, transmitted,
                   interleavedMode ? savedTransmit : nullptr);
        /* Receive and transmit must differ in a basic reply, or the client
         * cannot tell the modes apart (RFC 9769 section 2). */
        if (!interleavedMode && std::memcmp(receiveStamp, liveStamp, kStampBytes) == 0) {
            bumpFraction(liveStamp);
            std::memcpy(reply + kTransmitOffset, liveStamp, kStampBytes);
        }

        /* Raw frame when the request was hardware stamped. Its own transmit
         * field is the software stamp taken before the send (uncorrected on
         * this path); the hardware stamp is saved for an interleaved client's
         * next request. */
        int64_t       measuredTx                 = 0;
        uint8_t       measuredStamp[kStampBytes] = {};
        const int64_t replySent                  = turbo ? 0 : esp_timer_get_time();
        int           replyRc                    = -1;
        int64_t       profSend                   = 0;
        if (kRawSend && hardware &&
            ptp::sendUdp(peer, peerLen, peerPort, hwRx.mac, reply, sizeof(reply),
                         mayInterleave ? &measuredTx : nullptr,
                         m_dscp.load(std::memory_order_relaxed))) {
            replyRc = static_cast<int>(sizeof(reply));
        } else {
            replyRc = sendto(sock, reply, sizeof(reply), 0,
                             reinterpret_cast<const sockaddr *>(&from), fromLen);
        }
        const int64_t replyDone = turbo ? 0 : esp_timer_get_time();
        const int64_t replyCost = (replyDone - replySent) * 1000;
        profSend                = replyDone - replySent;
        if (replyRc < 0) {
            ESP_LOGW(TAG, "sendto: errno %d", errno);
            if (haveClient) {
                m_client_table->observe(caddr, client_table::Outcome::Failed, req.version, req.poll,
                                         clientNowS);
            }
        } else if (kod) {
            ++kodSent;
            ++winKod;
            m_kod.store(kodSent, std::memory_order_relaxed);
            if (haveClient) {
                m_client_table->observe(caddr, client_table::Outcome::Kod, req.version, req.poll,
                                         clientNowS);
            }
        } else {
            /* The measured transmit stamp is counter time too, and is mapped
             * the same way -- it is taken after the send, so converting it
             * with an offset sampled before the frame was built moved it by
             * the build. */
            bool haveMeasured = false;
            if (measuredTx != 0) {
                const int64_t   refMeasured = esp_timer_get_time();
                struct timespec measured    = {};
                if (m_ref->fromCounter(measuredTx, measured)) {
                    writeTimestamp(measuredStamp, measured);
                    haveMeasured = true;
                }
                profRef += esp_timer_get_time() - refMeasured;
            }
            if (!turbo) {
                pairs.save(from, receiveStamp, haveMeasured ? measuredStamp : liveStamp, nowMs);
                TxLag::instance().recordReply(replyCost);
            }
            ++answered;
            ++winAnswered;
            m_answered.store(answered, std::memory_order_relaxed);
            if (haveClient) {
                m_client_table->observe(caddr, client_table::Outcome::Answered, req.version, req.poll,
                                         clientNowS);
            }
            /* Counted only where the correction reached the wire: a zero lag
             * adds nothing, and an interleaved reply sends the measured stamp
             * instead of `transmitted`. */
            if (txLagNs != 0 && !interleavedMode) {
                m_txCorrected.fetch_add(1, std::memory_order_relaxed);
            }
            m_lastServedUs.store(esp_timer_get_time(), std::memory_order_relaxed);
            if (!turbo) {
                recordSource(from);
            }
            if (!firstSeen) {
                firstSeen = true;
                ESP_LOGI(TAG, "first request from %s: stratum %u%s", sourceText(from).c_str(),
                         ref.stratum, ref.locked ? "" : " (not locked)");
            }
        }
        if (replyRc >= 0 && !turbo) {
            const int64_t total = esp_timer_get_time() - profStart +
                                  static_cast<int64_t>(rxRefUs);
            int64_t build = total - profRef - profSend;
            if (build < 0) {
                build = 0;
            }
            ++profCount;
            profTotalUs += static_cast<uint64_t>(total);
            profRefUs += static_cast<uint64_t>(profRef);
            profBuildUs += static_cast<uint64_t>(build);
            profSendUs += static_cast<uint64_t>(profSend);
            const uint32_t total32 = static_cast<uint32_t>(total);
            const uint32_t send32  = static_cast<uint32_t>(profSend);
            if (total32 > profMaxTotalUs) {
                profMaxTotalUs = total32;
            }
            if (send32 > profMaxSendUs) {
                profMaxSendUs = send32;
            }
        }
    };

    while (m_running.load(std::memory_order_relaxed)) {
        /* This task is the supervisor: the GPS task beats, this checks. It has
         * to be a task that does not block on the GPS one, and serving never
         * does. */
        watchdog::check(esp_timer_get_time());
        bool work = false;

        /* Drain the fast ring. The receive hook copies only client-mode
         * requests into it and frees the EMAC buffer. */
        bool        haveBatchRef = false;
        TimeReference batchRef   = {};
        for (;;) {
            ntp_fastpath::Request fr;
            if (!ntp_fastpath::pop(fr)) {
                break;
            }
            if (!haveBatchRef) {
                batchRef   = m_ref->reference();
                haveBatchRef = true;
            }

            sockaddr_storage from    = {};
            socklen_t        fromLen = 0;
            uint8_t          peer[16] = {};
            size_t           peerLen  = 0;
            const uint16_t   peerPort = fr.port;
            if (fr.addrLen == 4) {
                /* The socket loop normalises IPv4 to the v4-mapped form, and
                 * the limiter, pairs and source log all key on that form. */
                sockaddr_in6 v6 = {};
                v6.sin6_family  = AF_INET6;
                v6.sin6_port    = htons(fr.port);
                v6.sin6_addr.s6_addr[10] = 0xff;
                v6.sin6_addr.s6_addr[11] = 0xff;
                std::memcpy(&v6.sin6_addr.s6_addr[12], fr.addr, 4);
                std::memcpy(&from, &v6, sizeof(v6));
                fromLen = sizeof(v6);
                std::memcpy(peer, fr.addr, 4);
                peerLen = 4;
            } else if (fr.addrLen == 16) {
                sockaddr_in6 v6 = {};
                v6.sin6_family  = AF_INET6;
                v6.sin6_port    = htons(fr.port);
                std::memcpy(v6.sin6_addr.s6_addr, fr.addr, 16);
                std::memcpy(&from, &v6, sizeof(v6));
                fromLen = sizeof(v6);
                std::memcpy(peer, fr.addr, 16);
                peerLen = 16;
            } else {
                continue;
            }

            ptp::Rx hwRx = {};
            hwRx.ns      = fr.rxNs;
            std::memcpy(hwRx.mac, fr.mac, 6);
            struct timespec received = {};
            const int64_t   rxStart  = esp_timer_get_time();
            const bool      hardware =
                fr.hardware != 0 && m_ref->fromCounter(fr.rxNs, received);
            if (!hardware) {
                m_ref->now(received);
            }
            const uint32_t rxRefUs =
                static_cast<uint32_t>(esp_timer_get_time() - rxStart);

            const uint32_t nowMs = pdTICKS_TO_MS(xTaskGetTickCount());
            serveClient(fr.packet, static_cast<int>(ntp_fastpath::kRequestBytes), from, fromLen,
                        peer, peerLen, peerPort, hwRx, hardware, received, nowMs, rxRefUs,
                        &batchRef);
            work = true;
            if (!m_running.load(std::memory_order_relaxed)) {
                break;
            }
        }

        /* Drain the socket. Fast-path client requests are already gone; mode 6,
         * malformed and non-client packets, and client requests when the
         * fast-path feature is off, arrive here. */
        for (;;) {
            sockaddr_storage from    = {};
            socklen_t        fromLen = sizeof(from);

            /* Big enough for a full mode 6 request (header plus up to 468
             * octets of names) and for requests with extension fields. */
            uint8_t   packet[12 + kControlChunk + 3] = {};
            const int len = recvfrom(sock, packet, sizeof(packet), MSG_DONTWAIT,
                                     reinterpret_cast<sockaddr *>(&from), &fromLen);
            if (len < 0) {
                if (errno != EAGAIN && errno != EWOULDBLOCK) {
                    ESP_LOGW(TAG, "recvfrom: errno %d", errno);
                }
                break;
            }

            /* A v4 packet on this dual-stack socket comes back as an AF_INET
             * sockaddr, and sendto() on an AF_INET6 socket rejects it with
             * errno 118. The hardware-stamped replies hide it: they go out as
             * raw frames. Mode 6 always uses sendto(), so `ntpq` over IPv4
             * got silence, and the software-stamp fallback would have lost
             * every v4 reply the same way. Rewritten v4-mapped here, so one
             * form reaches every send and key. */
            if (from.ss_family == AF_INET) {
                const auto  *in4 = reinterpret_cast<const sockaddr_in *>(&from);
                sockaddr_in6 v6  = {};
                v6.sin6_family   = AF_INET6;
                v6.sin6_port     = in4->sin_port;
                v6.sin6_addr.s6_addr[10] = 0xFF;
                v6.sin6_addr.s6_addr[11] = 0xFF;
                std::memcpy(&v6.sin6_addr.s6_addr[12], &in4->sin_addr, 4);
                std::memcpy(&from, &v6, sizeof(v6));
                fromLen = sizeof(v6);
            }

            /* The MAC's arrival stamp if there is one; otherwise the time is
             * read after recvfrom(), which includes the stack and scheduling
             * delay. */
            uint8_t  peer[16] = {};
            size_t   peerLen  = 0;
            uint16_t peerPort = 0;
            if (from.ss_family == AF_INET) {
                std::memcpy(peer, &reinterpret_cast<const sockaddr_in *>(&from)->sin_addr, 4);
                peerLen  = 4;
                peerPort = ntohs(reinterpret_cast<const sockaddr_in *>(&from)->sin_port);
            } else if (from.ss_family == AF_INET6) {
                /* Unwrap ::ffff:a.b.c.d to match the address the frame carried. */
                const auto    *v6     = reinterpret_cast<const sockaddr_in6 *>(&from);
                const uint8_t *a      = reinterpret_cast<const uint8_t *>(&v6->sin6_addr);
                bool           mapped = true;
                for (int i = 0; i < 10; ++i) {
                    if (a[i] != 0) {
                        mapped = false;
                        break;
                    }
                }
                if (mapped && a[10] == 0xff && a[11] == 0xff) {
                    std::memcpy(peer, a + 12, 4);
                    peerLen = 4;
                } else {
                    std::memcpy(peer, a, 16);
                    peerLen = 16;
                }
                peerPort = ntohs(v6->sin6_port);
            }
            ptp::Rx    hwRx = {};
            const bool hardware = peerLen != 0 && ptp::takeRx(peer, peerLen, peerPort, &hwRx);

            if (!toldStamp) {
                toldStamp = true;
                ESP_LOGD(TAG, "arrival stamp: %s family %d peerLen %u port %u peer0 %02x%02x",
                         hardware ? "hardware" : "software", static_cast<int>(from.ss_family),
                         static_cast<unsigned>(peerLen), static_cast<unsigned>(peerPort), peer[0],
                         peer[1]);
            }

            struct timespec received = {};
            const int64_t   rxStart  = esp_timer_get_time();
            /* The MAC's stamp is counter time, and the reference maps that to
             * served time off the anchor it already holds. Deriving the offset
             * per packet instead, by reading the served clock and then the
             * counter again and subtracting, costs the interval between those
             * reads. It lands in every T2, early by it and always in the same
             * direction. */
            if (!(hardware && m_ref->fromCounter(hwRx.ns, received))) {
                m_ref->now(received);
            }
            const uint32_t rxRefUs =
                static_cast<uint32_t>(esp_timer_get_time() - rxStart);

            const uint32_t nowMs = pdTICKS_TO_MS(xTaskGetTickCount());

            /* Every datagram that arrived, whatever happens to it next. Answered,
             * KoD, dropped and mode 6 all count here, so this is the only total
             * that matches what a client sees on the wire. */
            m_requests.fetch_add(1, std::memory_order_relaxed);
            const client_table::Address caddr     = clientAddress(from);
            const bool                   haveClient = caddr.family != 0;
            const uint32_t               clientNowS = nowMs / 1000;

            if ((packet[0] & 0x07) == kModeControl &&
                limiter.check(from, nowMs) != Action::Answer) {
                /* Mode 6 is rate limited too (a small request gets a large
                 * answer); over the limit it is dropped, since ntpq does not
                 * expect a KoD. */
                ++dropped;
                ++winDropped;
                m_dropped.fetch_add(1, std::memory_order_relaxed);
                m_limited.fetch_add(1, std::memory_order_relaxed);
                if (haveClient) {
                    m_client_table->observe(caddr, client_table::Outcome::Limited, 0, 0, clientNowS);
                }
            } else if ((packet[0] & 0x07) == kModeControl) {
                const TimeReference ref = m_ref->reference();
                ControlFacts        facts;
                fillControlFacts(facts, ref);
                m_control.fetch_add(1, std::memory_order_relaxed);
                if (haveClient) {
                    m_client_table->observe(caddr, client_table::Outcome::Control, 0, 0, clientNowS);
                }

                /* Fragments are sent back to back; ntpq gives up on holes. */
                uint8_t  control[kControlReplyBytes] = {};
                uint16_t total                       = 0;
                uint16_t offset                      = 0;
                for (int fragment = 0; fragment < 8; ++fragment) {
                    const size_t controlLen = buildControlReply(
                        control, sizeof(control), packet, static_cast<size_t>(len), facts, offset,
                        total);
                    if (controlLen == 0 ||
                        sendto(sock, control, controlLen, 0,
                               reinterpret_cast<const sockaddr *>(&from), fromLen) < 0) {
                        if (controlLen != 0) {
                            ESP_LOGW(TAG, "sendto (control): errno %d", errno);
                        }
                        break;
                    }
                    offset = static_cast<uint16_t>(
                        offset + std::min<size_t>(kControlChunk, total - offset));
                    if (offset >= total) {
                        break;
                    }
                }
            } else {
                serveClient(packet, len, from, fromLen, peer, peerLen, peerPort, hwRx, hardware,
                            received, nowMs, rxRefUs, nullptr);
            }
            work = true;
            if (!m_running.load(std::memory_order_relaxed)) {
                break;
            }
        }

        const uint32_t nowMs = pdTICKS_TO_MS(xTaskGetTickCount());
        if (static_cast<int32_t>(nowMs - profAt) >= 0) {
            publishProfile();
            profAt = nowMs + 1000;
        }

        if (static_cast<int32_t>(nowMs - reportAt) >= 0) {
            /* Publish the completed window's rate before clearing it. */
            m_ratePerMin.store((winAnswered * 60000u) / kReportEveryMs,
                               std::memory_order_relaxed);
            if (winAnswered != 0 || winKod != 0 || winDropped != 0) {
                ESP_LOGD(TAG, "answered %u, KoD %u, dropped %u in the last %u s", winAnswered,
                         winKod, winDropped, kReportEveryMs / 1000);
            }
            m_ilSaved.store(pairs.m_saved, std::memory_order_relaxed);
            winAnswered = winKod = winDropped = 0;
            reportAt    = nowMs + kReportEveryMs;
        }

        if (!work) {
            /* The receive hook notifies on every NTP frame it sees. The timeout
             * wakes for mode 6 or a setting change that could not notify. */
            ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(kServicePollMs));
        }
    }

    /* applySettings() closes the socket once the handle is cleared. */
    portENTER_CRITICAL(&s_taskMux);
    m_task.store(nullptr, std::memory_order_relaxed);
    portEXIT_CRITICAL(&s_taskMux);
    ESP_LOGI(TAG, "responder stopped");
    vTaskDelete(nullptr);
}
