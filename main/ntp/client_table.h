/* Bounded client telemetry for the NTP responder.
 *
 * The fast path must stay small: this table is updated by the responder task,
 * which already has the source address in hand. It never allocates, never
 * touches flash and never locks the HTTP task. A snapshot is copied into one of
 * two buffers once a second; HTTP reads whichever buffer was published last.
 *
 * The table holds the recent/hot sources, not every source ever seen. A small
 * HLL answers "how many distinct sources" when evictions start, and a ring of
 * new-client events gives the viewer an optional catch-up path without turning
 * per-request logging into the source of truth.
 */
#pragma once

#include <atomic>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>

namespace client_table {

constexpr size_t   kSlots       = 256;
constexpr size_t   kProbe       = 4;   /* linear probes before evicting LRU */
constexpr uint32_t kWindowS     = 300; /* current/recent window */
constexpr size_t   kEventSlots  = 64;
constexpr size_t   kHllRegisters = 256;
constexpr size_t   kHllBins     = 5;   /* one-minute bins; union of last five */

enum class Outcome : uint8_t {
    Answered,
    Kod,
    Limited,
    Malformed,
    Failed,
    Control,
};

struct Address {
    uint8_t family = 0; /* 4 or 6 */
    uint8_t bytes[16] = {};
};

inline bool addressEqual(const Address &a, const Address &b)
{
    if (a.family != b.family) {
        return false;
    }
    if (a.family == 4) {
        return std::memcmp(a.bytes, b.bytes, 4) == 0;
    }
    return a.family == 6 && std::memcmp(a.bytes, b.bytes, 16) == 0;
}

inline uint64_t fnv1a64(const Address &a)
{
    uint64_t h = 1469598103934665603ULL;
    h ^= a.family;
    h *= 1099511628211ULL;
    const size_t n = a.family == 4 ? 4 : 16;
    for (size_t i = 0; i < n; ++i) {
        h ^= a.bytes[i];
        h *= 1099511628211ULL;
    }
    return h;
}

/* FNV alone leaves the low bits of sequential addresses correlated; HLL and
 * the probe index both read low bits, so finish with a SplitMix64 avalanche. */
inline uint64_t hashAddress(const Address &a)
{
    uint64_t h = fnv1a64(a);
    h ^= h >> 30;
    h *= 0xbf58476d1ce4e5b9ULL;
    h ^= h >> 27;
    h *= 0x94d049bb133111ebULL;
    h ^= h >> 31;
    return h;
}

struct Entry {
    uint8_t  used = 0;
    Address  addr;
    uint32_t first_s = 0;
    uint32_t last_s = 0;
    uint32_t minute = 0;
    uint32_t minute_requests = 0;
    uint32_t requests = 0;
    uint32_t answered = 0;
    uint32_t kod = 0;
    uint32_t limited = 0;
    uint32_t malformed = 0;
    uint32_t failed = 0;
    uint32_t control = 0;
    uint32_t v3 = 0;
    uint32_t v4 = 0;
    uint8_t  last_poll = 0;
};

struct Totals {
    uint32_t requests = 0;
    uint32_t answered = 0;
    uint32_t kod = 0;
    uint32_t limited = 0;
    uint32_t malformed = 0;
    uint32_t failed = 0;
    uint32_t control = 0;
};

struct NewClient {
    uint64_t seq = 0;
    Address  addr;
    uint32_t seen_s = 0;
};

struct Snapshot {
    uint32_t epoch = 0;
    uint64_t seq = 0;
    uint32_t uptime_s = 0;
    uint16_t tracked = 0;
    uint16_t active = 0;
    uint32_t distinct = 0;
    uint32_t evictions = 0;
    Totals   totals;
    uint32_t event_total = 0;
    uint32_t event_dropped = 0;
    uint64_t event_last_seq = 0;
    uint64_t event_oldest_seq = 0;

    Entry     entries[kSlots];
    NewClient events[kEventSlots];
};

static_assert(sizeof(Address) <= 18, "Address is stored in every table slot");
static_assert(sizeof(Entry) <= 80, "client table grew past its slot budget");
static_assert(sizeof(Snapshot) <= 24576, "snapshot double buffer is too large");

/* HyperLogLog with five one-minute registers. The estimate is for the last
 * five minutes and is deliberately approximate; the hot table remains exact
 * for its entries. Error at 256 registers is about 6.5%. */
class DistinctHll {
public:
    void clear()
    {
        std::memset(m_regs, 0, sizeof(m_regs));
        std::memset(m_minute, 0, sizeof(m_minute));
    }

    void observe(const Address &addr, uint32_t nowS)
    {
        const uint32_t minute = nowS / 60;
        const size_t   bin    = minute % kHllBins;
        if (m_minute[bin] != minute) {
            m_minute[bin] = minute;
            std::memset(m_regs[bin], 0, kHllRegisters);
        }
        const uint64_t h = hashAddress(addr);
        const size_t   reg = static_cast<size_t>(h & (kHllRegisters - 1));
        const uint64_t w   = h >> 8;
        /* h >> 8 leaves eight leading zero bits in a 64-bit word; remove them
         * before counting, or every register would start at rank 9. */
        const uint8_t  rank =
            w == 0 ? static_cast<uint8_t>(57) : static_cast<uint8_t>(__builtin_clzll(w) - 8 + 1);
        if (rank > m_regs[bin][reg]) {
            m_regs[bin][reg] = rank;
        }
    }

    uint32_t estimate(uint32_t nowS) const
    {
        uint8_t merged[kHllRegisters] = {};
        const int32_t current = static_cast<int32_t>(nowS / 60);
        for (size_t bin = 0; bin < kHllBins; ++bin) {
            const int32_t age = current - static_cast<int32_t>(m_minute[bin]);
            if (age < 0 || age >= static_cast<int32_t>(kHllBins)) {
                continue;
            }
            for (size_t i = 0; i < kHllRegisters; ++i) {
                if (m_regs[bin][i] > merged[i]) {
                    merged[i] = m_regs[bin][i];
                }
            }
        }

        const double m = static_cast<double>(kHllRegisters);
        double       sum = 0.0;
        uint32_t     zero = 0;
        for (size_t i = 0; i < kHllRegisters; ++i) {
            sum += std::pow(2.0, -static_cast<double>(merged[i]));
            if (merged[i] == 0) {
                ++zero;
            }
        }
        const double alpha = 0.7213 / (1.0 + 1.079 / m);
        double       estimate = alpha * m * m / sum;
        if (estimate <= 2.5 * m && zero > 0) {
            estimate = m * std::log(m / static_cast<double>(zero));
        }
        if (estimate < 0.0) {
            return 0;
        }
        if (estimate > 4294967295.0) {
            return 0xFFFFFFFFu;
        }
        return static_cast<uint32_t>(estimate + 0.5);
    }

private:
    uint8_t  m_regs[kHllBins][kHllRegisters] = {};
    uint32_t m_minute[kHllBins] = {};
};

class ClientTable {
public:
    ClientTable()
    {
        reset(0);
    }

    /* New boot / responder restart. Zero the table and publish an empty
     * snapshot; the epoch lets a poller tell a restart from a quiet period. */
    void reset(uint32_t epoch)
    {
        std::memset(static_cast<void *>(m_entries), 0, sizeof(m_entries));
        m_totals = {};
        m_seq = 0;
        m_epoch = epoch;
        m_evictions = 0;
        m_event_head = 0;
        m_event_total = 0;
        m_event_dropped = 0;
        m_event_last_seq = 0;
        std::memset(static_cast<void *>(m_events), 0, sizeof(m_events));
        m_hll.clear();

        std::memset(static_cast<void *>(m_pub), 0, sizeof(m_pub));
        Snapshot &s = m_pub[0];
        s.epoch = epoch;
        m_pub_index.store(0, std::memory_order_release);
    }

    uint32_t epoch() const { return m_epoch; }
    uint64_t seq() const { return m_seq; }

    void observe(const Address &addr, Outcome outcome, uint8_t version, uint8_t poll, uint32_t nowS)
    {
        if (addr.family != 4 && addr.family != 6) {
            return;
        }
        bool  isNew = false;
        Entry *e = findOrInsert(addr, nowS, isNew);
        if (e == nullptr) {
            return;
        }

        ++m_seq;
        if (isNew) {
            m_events[m_event_head % kEventSlots] = NewClient{m_seq, addr, nowS};
            ++m_event_head;
            ++m_event_total;
            if (m_event_total > kEventSlots) {
                ++m_event_dropped;
            }
            m_event_last_seq = m_seq;
        }

        e->last_s = nowS;
        if (e->requests == 0) {
            e->first_s = nowS;
        }
        ++e->requests;
        const uint32_t minute = nowS / 60;
        if (e->minute != minute) {
            e->minute = minute;
            e->minute_requests = 0;
        }
        ++e->minute_requests;
        if (version == 3 || version == 4) {
            if (version == 3) {
                ++e->v3;
            } else {
                ++e->v4;
            }
            e->last_poll = poll;
        }

        ++m_totals.requests;
        switch (outcome) {
        case Outcome::Answered:  ++e->answered;  ++m_totals.answered;  break;
        case Outcome::Kod:       ++e->kod;       ++m_totals.kod;       break;
        case Outcome::Limited:   ++e->limited;   ++m_totals.limited;   break;
        case Outcome::Malformed: ++e->malformed; ++m_totals.malformed; break;
        case Outcome::Failed:    ++e->failed;    ++m_totals.failed;    break;
        case Outcome::Control:   ++e->control;   ++m_totals.control;   break;
        }
        m_hll.observe(addr, nowS);
    }

    /* Called once a second by the responder. The newest complete snapshot is
     * what HTTP reads; a reader holding the previous buffer is safe because
     * the next publish writes the other one. */
    void publish(uint32_t nowS)
    {
        const uint8_t next = static_cast<uint8_t>(1 - m_pub_index.load(std::memory_order_relaxed));
        Snapshot &s = m_pub[next];
        std::memset(static_cast<void *>(&s), 0, sizeof(s));
        s.epoch = m_epoch;
        s.seq = m_seq;
        s.uptime_s = nowS;
        s.distinct = m_hll.estimate(nowS);
        s.evictions = m_evictions;
        s.totals = m_totals;
        s.event_total = m_event_total;
        s.event_dropped = m_event_dropped;
        s.event_last_seq = m_event_last_seq;

        uint32_t tracked = 0;
        uint32_t active = 0;
        for (size_t i = 0; i < kSlots; ++i) {
            if (!m_entries[i].used) {
                continue;
            }
            s.entries[i] = m_entries[i];
            ++tracked;
            if (nowS >= m_entries[i].last_s && nowS - m_entries[i].last_s <= kWindowS) {
                ++active;
            }
        }
        s.tracked = static_cast<uint16_t>(tracked);
        s.active = static_cast<uint16_t>(active);

        const uint32_t inRing = m_event_total < kEventSlots ? m_event_total : kEventSlots;
        for (size_t i = 0; i < kEventSlots; ++i) {
            s.events[i] = m_events[i];
        }
        if (inRing > 0) {
            const uint32_t oldest = (m_event_total - inRing) % kEventSlots;
            s.event_oldest_seq = m_events[oldest].seq;
        }
        m_pub_index.store(next, std::memory_order_release);
    }

    const Snapshot *latest() const
    {
        return &m_pub[m_pub_index.load(std::memory_order_acquire)];
    }

    uint32_t evictions() const { return m_evictions; }
    uint64_t eventLastSeq() const { return m_event_last_seq; }

private:
    Entry *findOrInsert(const Address &addr, uint32_t nowS, bool &isNew)
    {
        const size_t base = static_cast<size_t>(hashAddress(addr) & (kSlots - 1));
        size_t empty = kSlots;
        size_t victim = kSlots;
        uint32_t oldest = 0xFFFFFFFFu;

        for (size_t i = 0; i < kProbe; ++i) {
            const size_t idx = (base + i) & (kSlots - 1);
            Entry &e = m_entries[idx];
            if (!e.used) {
                if (empty == kSlots) {
                    empty = idx;
                }
                continue;
            }
            if (addressEqual(e.addr, addr)) {
                isNew = false;
                return &e;
            }
            if (e.last_s < oldest) {
                oldest = e.last_s;
                victim = idx;
            }
        }

        size_t idx = empty;
        if (idx == kSlots) {
            if (victim == kSlots) {
                return nullptr;
            }
            idx = victim;
            ++m_evictions;
        }
        Entry &e = m_entries[idx];
        std::memset(static_cast<void *>(&e), 0, sizeof(e));
        e.used = 1;
        e.addr = addr;
        e.first_s = nowS;
        e.last_s = nowS;
        (void)empty;
        isNew = true;
        return &e;
    }

    Entry       m_entries[kSlots] = {};
    Totals      m_totals = {};
    uint64_t    m_seq = 0;
    uint32_t    m_epoch = 0;
    uint32_t    m_evictions = 0;
    NewClient   m_events[kEventSlots] = {};
    uint32_t    m_event_head = 0;
    uint32_t    m_event_total = 0;
    uint32_t    m_event_dropped = 0;
    uint64_t    m_event_last_seq = 0;
    DistinctHll m_hll;
    Snapshot    m_pub[2] = {};
    std::atomic<uint8_t> m_pub_index{0};
};

}  // namespace client_table
