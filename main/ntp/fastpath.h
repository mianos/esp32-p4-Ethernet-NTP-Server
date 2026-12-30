/*
 * The UDP/123 fast path, between the EMAC receive hook and the responder task.
 *
 * Only a client-mode request of version 1 through 4 addressed to our MAC is
 * copied into the ring. Everything else is passed to lwIP unchanged. The ring has one
 * producer (the EMAC receive task) and one consumer (the responder task).
 * It never allocates and drops the newcomer when full.
 */
#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstring>

namespace ntp_fastpath {

constexpr size_t kRequestBytes = 48;
/* Deep enough to ride out a 10k/s flood while the responder catches up.
 * 1024 entries at 88 bytes is about 88 KiB of internal SRAM. */
constexpr size_t kQueueDepth   = 1024;

struct Request {
    uint8_t  packet[kRequestBytes] = {};
    uint8_t  addr[16]              = {}; /* source IP, 4 or 16 bytes */
    uint8_t  mac[6]                = {}; /* source MAC, for the raw reply */
    uint8_t  addrLen               = 0;
    uint8_t  hardware              = 0; /* rxNs came from the MAC */
    uint16_t port                  = 0; /* source UDP port, host order */
    int64_t  rxNs                  = 0; /* hardware receive stamp, if hardware */
};

struct Counters {
    uint32_t pushed   = 0;
    uint32_t popped   = 0;
    uint32_t dropped  = 0;
    uint32_t maxDepth = 0;
};

struct Ring {
    std::atomic<uint32_t> head{0};
    std::atomic<uint32_t> tail{0};
    std::atomic<uint32_t> pushed{0};
    std::atomic<uint32_t> popped{0};
    std::atomic<uint32_t> dropped{0};
    std::atomic<uint32_t> maxDepth{0};
    Request entries[kQueueDepth] = {};
};

inline Ring &ring()
{
    static Ring storage;
    return storage;
}

inline uint16_t readBe16(const uint8_t *p)
{
    return static_cast<uint16_t>((p[0] << 8) | p[1]);
}

/* Consumer side. */
inline bool pop(Request &out)
{
    Ring    &r = ring();
    uint32_t t = r.tail.load(std::memory_order_relaxed);
    const uint32_t h = r.head.load(std::memory_order_acquire);
    if (t == h) {
        return false;
    }
    out = r.entries[t & (kQueueDepth - 1)];
    r.tail.store(t + 1, std::memory_order_release);
    r.popped.fetch_add(1, std::memory_order_relaxed);
    return true;
}

inline bool push(const Request &request)
{
    Ring    &r = ring();
    const uint32_t h = r.head.load(std::memory_order_relaxed);
    const uint32_t t = r.tail.load(std::memory_order_acquire);
    if (h - t == kQueueDepth) {
        r.dropped.fetch_add(1, std::memory_order_relaxed);
        return false;
    }
    r.entries[h & (kQueueDepth - 1)] = request;
    r.head.store(h + 1, std::memory_order_release);
    r.pushed.fetch_add(1, std::memory_order_relaxed);
    const uint32_t depth = h + 1 - t;
    uint32_t       seen  = r.maxDepth.load(std::memory_order_relaxed);
    while (seen < depth &&
           !r.maxDepth.compare_exchange_weak(seen, depth, std::memory_order_relaxed)) {
    }
    return true;
}

inline uint32_t depth()
{
    Ring &r = ring();
    return r.head.load(std::memory_order_acquire) - r.tail.load(std::memory_order_acquire);
}

inline bool empty()
{
    return depth() == 0;
}

/* Drop queued work without touching the cumulative counters. Call only when
 * the producer is stopped and the consumer is not running. */
inline void clear()
{
    Ring &r = ring();
    r.head.store(0, std::memory_order_relaxed);
    r.tail.store(0, std::memory_order_relaxed);
}

inline Counters counters()
{
    Ring &r = ring();
    return {r.pushed.load(std::memory_order_relaxed), r.popped.load(std::memory_order_relaxed),
            r.dropped.load(std::memory_order_relaxed), r.maxDepth.load(std::memory_order_relaxed)};
}

/* Test helper. Call only while nothing is pushing or popping. */
inline void reset()
{
    Ring &r  = ring();
    r.head.store(0, std::memory_order_relaxed);
    r.tail.store(0, std::memory_order_relaxed);
    r.pushed.store(0, std::memory_order_relaxed);
    r.popped.store(0, std::memory_order_relaxed);
    r.dropped.store(0, std::memory_order_relaxed);
    r.maxDepth.store(0, std::memory_order_relaxed);
}

/*
 * Return true for a client-mode v1-v4 request addressed to our MAC. The UDP
 * destination port must be 123. `udp123` is set for any well-formed UDP/123
 * frame, including mode 6 and packets for other MACs, so the caller can wake
 * the socket path and record its receive stamp.
 */
inline bool classify(const uint8_t *frame, size_t len, const uint8_t ownMac[6], int64_t rxNs,
                     bool haveStamp, Request &out, bool *udp123)
{
    if (udp123 != nullptr) {
        *udp123 = false;
    }
    if (frame == nullptr || ownMac == nullptr || len < 14) {
        return false;
    }
    out = Request{};
    const uint16_t type = readBe16(frame + 12);

    const uint8_t *ntp = nullptr;
    if (type == 0x0800) {
        if (len < 14 + 20 + 8 || frame[14] < 0x45) {
            return false;
        }
        const uint8_t *ip    = frame + 14;
        const size_t   ihl   = static_cast<size_t>(ip[0] & 0x0f) * 4;
        if (ihl < 20 || len < 14 + ihl + 8 || ip[9] != 17) {
            return false;
        }
        const uint16_t total = readBe16(ip + 2);
        const uint16_t frag  = readBe16(ip + 6);
        if ((frag & 0x3fff) != 0 || total < static_cast<uint16_t>(ihl + 8 + kRequestBytes)) {
            return false;
        }
        const uint8_t *udp = frame + 14 + ihl;
        if (readBe16(udp + 2) != 123) {
            return false;
        }
        if (udp123 != nullptr) {
            *udp123 = true;
        }
        if (readBe16(udp + 4) < 8 + kRequestBytes || len < 14 + ihl + 8 + kRequestBytes) {
            return false;
        }
        ntp         = udp + 8;
        out.port    = readBe16(udp);
        out.addrLen = 4;
        std::memcpy(out.addr, ip + 12, 4);
        std::memcpy(out.mac, frame + 6, 6);
    } else if (type == 0x86dd) {
        if (len < 14 + 40 + 8 || frame[20] != 17) {
            return false;
        }
        const uint8_t *ip  = frame + 14;
        const uint8_t *udp = frame + 54;
        if (readBe16(udp + 2) != 123) {
            return false;
        }
        if (udp123 != nullptr) {
            *udp123 = true;
        }
        if (readBe16(udp + 4) < 8 + kRequestBytes || len < 54 + 8 + kRequestBytes) {
            return false;
        }
        ntp         = udp + 8;
        out.port    = readBe16(udp);
        out.addrLen = 16;
        std::memcpy(out.addr, ip + 8, 16);
        std::memcpy(out.mac, frame + 6, 6);
    } else {
        return false;
    }

    if (std::memcmp(frame, ownMac, 6) != 0) {
        return false;
    }
    const uint8_t version = static_cast<uint8_t>((ntp[0] >> 3) & 0x07);
    const uint8_t mode    = static_cast<uint8_t>(ntp[0] & 0x07);
    if (version < 1 || version > 4 || mode != 3) {
        return false;
    }

    std::memcpy(out.packet, ntp, kRequestBytes);
    out.hardware = haveStamp ? 1 : 0;
    out.rxNs     = rxNs;
    return true;
}

}  // namespace ntp_fastpath
