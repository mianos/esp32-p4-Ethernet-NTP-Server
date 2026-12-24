/* Bounded client telemetry for the NTP responder.
 *
 * The fast path must stay small: this table is updated by the responder task,
 * which already has the source address in hand. It never allocates and never
 * touches flash. There is no published snapshot copy. /clients copies the live
 * table under its short table lock on demand, and /clients/events reads the
 * sequenced change queue.
 *
 * The table holds the recent/hot sources, not every source ever seen. A small
 * HLL answers "how many distinct sources" when evictions start, and a ring of
 * new-client events gives the viewer an optional catch-up path without turning
 * per-request logging into the source of truth.
 *
 * The table is the largest object the firmware keeps. NtpServer allocates the
 * whole of it once from PSRAM, so the table can be wider than the queue: the
 * queue only needs one pending event per source that changed since the last
 * acknowledged poll, and the table holds history.
 */
#pragma once

#include <atomic>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>

namespace client_table {

constexpr size_t   kSlots       = 8000; /* table entries; live in PSRAM */
constexpr size_t   kProbe       = 4;   /* linear probes before evicting LRU */
constexpr uint32_t kWindowS     = 300; /* current/recent window */
/* peak_minute rolls over at this block boundary. A lifetime high-water
 * mark kept a source that burst once flagged as bursty until eviction. */
constexpr uint32_t kPeakBlockMin = 5;
constexpr size_t   kEventSlots  = 1000; /* sequenced change queue; one per source */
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

/* Why parseRequest() rejected a packet. Kept per entry so the viewer can
 * show what a malformed client actually sent instead of one opaque count. */
enum class MalformedReason : uint8_t {
    Short,   /* fewer than 48 bytes */
    Version, /* legacy v1 non-client mode, or version outside 1-4 */
    Mode,    /* version 2-4, but mode is not client (3) */
};

/* What the responder saw for one rejected packet. */
struct MalformedSample {
    MalformedReason reason = MalformedReason::Short;
    int             len    = 0;
    uint8_t         b0     = 0; /* first byte: LI, version, mode; 0 when len == 0 */
    uint8_t         head[4] = {}; /* first four wire bytes, zero-filled */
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
    uint32_t peak_minute = 0; /* busiest minute in the current kPeakBlockMin block */
    /* Malformed detail, so a rejected packet is a breakdown rather than one
     * opaque counter. Sixteen-bit reason counts saturate; the total
     * `malformed` above stays 32-bit. */
    uint32_t malformed_shapes[2] = {}; /* bit (version * 8 + mode), 0..63 */
    uint16_t malformed_short = 0;      /* fewer than 48 bytes */
    uint16_t malformed_v1 = 0;         /* legacy v1 in a non-client mode */
    uint16_t malformed_version = 0;    /* version outside 1-4 */
    uint16_t malformed_mode = 0;       /* version 2-4, mode != client */
    uint16_t last_malformed_len = 0;   /* clamped to 0xffff */
    uint8_t  last_malformed_b0 = 0;    /* first byte: LI, version, mode */
    uint8_t  last_malformed_head[4] = {}; /* first four wire bytes, zero-filled */
    uint8_t  last_poll = 0;   /* most recent valid poll exponent */
    uint8_t  poll_min = 0;    /* smallest poll exponent seen */
    uint8_t  poll_max = 0;    /* largest poll exponent seen */
    uint8_t  poll_seen = 0;   /* an accepted version 1-4 request set the range */
};

struct Totals {
    uint32_t requests = 0;
    uint32_t answered = 0;
    uint32_t kod = 0;
    uint32_t limited = 0;
    uint32_t malformed = 0;
    uint32_t malformed_short = 0;
    uint32_t malformed_v1 = 0;
    uint32_t malformed_version = 0;
    uint32_t malformed_mode = 0;
    uint32_t failed = 0;
    uint32_t control = 0;
};

/* Fold one rejected packet into an entry and the totals. */
inline void recordMalformed(Entry &e, Totals &totals, const MalformedSample &m)
{
    e.last_malformed_len = m.len < 0 ? 0
                          : (m.len > 0xffff ? 0xffff : static_cast<uint16_t>(m.len));
    e.last_malformed_b0 = m.b0;
    std::memcpy(e.last_malformed_head, m.head, sizeof(e.last_malformed_head));
    const auto bump16 = [](uint16_t &value) {
        if (value != 0xffffu) {
            ++value;
        }
    };
    switch (m.reason) {
    case MalformedReason::Short:
        bump16(e.malformed_short);
        ++totals.malformed_short;
        break;
    case MalformedReason::Version: {
        const uint8_t version = static_cast<uint8_t>((m.b0 >> 3) & 0x07);
        if (version == 1) {
            bump16(e.malformed_v1);
            ++totals.malformed_v1;
        } else {
            bump16(e.malformed_version);
            ++totals.malformed_version;
        }
        break;
    }
    case MalformedReason::Mode:
        bump16(e.malformed_mode);
        ++totals.malformed_mode;
        break;
    }
    if (m.reason != MalformedReason::Short) {
        const uint8_t version = static_cast<uint8_t>((m.b0 >> 3) & 0x07);
        const uint8_t mode    = static_cast<uint8_t>(m.b0 & 0x07);
        const uint8_t bit     = static_cast<uint8_t>(version * 8 + mode);
        e.malformed_shapes[bit / 32] |= (1u << (bit % 32));
    }
}

/* One observation, carrying the complete entry state after it. The consumer
 * replaces its copy of this source, so replaying an event is idempotent. If
 * the observation evicted another source to make room, that source is named
 * here and is removed before the upsert is applied. */
struct Event {
    uint64_t seq = 0;        /* latest observation represented by this event */
    uint64_t first_seq = 0;  /* first observation folded into it */
    uint32_t updates = 0;    /* observations folded, 1 for an uncoalesced event */
    uint8_t  has_evicted = 0;
    Address  evicted;
    Entry    entry;
};

struct EventMeta {
    uint64_t oldest_seq = 0;
    uint64_t last_seq = 0;
    uint64_t next_seq = 0;
    uint64_t coalesced = 0;  /* observations folded into existing queue events */
    uint32_t dropped = 0;
    uint32_t remaining = 0;
    bool     gap = false;
};

/* Live table metadata, read under the table lock. There is no published
 * snapshot copy; /clients reads the current table on demand and /clients/events
 * streams the change queue. */
struct Meta {
    uint32_t epoch = 0;
    uint64_t seq = 0;
    uint32_t uptime_s = 0;
    uint32_t tracked = 0;
    uint32_t active = 0;
    uint32_t distinct = 0;
    uint32_t evictions = 0;
    uint32_t event_dropped = 0;
    uint64_t event_coalesced = 0;
    Totals   totals;
};

static_assert(kWindowS == kPeakBlockMin * 60, "peak block is the window in minutes");
static_assert(sizeof(Address) <= 18, "Address is stored in every table slot");
static_assert(sizeof(Entry) <= 104, "client table grew past its slot budget");
static_assert(sizeof(Event) <= 144, "change event grew past its slot budget");
/* The table and the queue are one PSRAM allocation made at boot. Keep them a
 * small slice of the 32 MB pool, and keep the table at least as wide as the
 * queue. The queue may be narrower: an overflow is reported in `dropped`. */
static_assert(kEventSlots <= kSlots, "queue wider than the table makes no sense");
static_assert(sizeof(Entry) * kSlots + sizeof(Event) * kEventSlots <= 1024u * 1024u,
              "client table and queue grew past their PSRAM budget");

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

    /* New boot / responder restart. Zero the table and queue; the epoch lets a
     * poller tell a restart from a quiet period. */
    void reset(uint32_t epoch)
    {
        lockTable();
        std::memset(static_cast<void *>(m_entries), 0, sizeof(m_entries));
        m_totals = {};
        m_seq = 0;
        m_epoch = epoch;
        m_evictions = 0;
        lockEvents();
        m_event_head = 0;
        m_event_count = 0;
        m_event_dropped = 0;
        m_event_dropped_seq = 0;
        m_event_coalesced = 0;
        m_event_last_seq = 0;
        std::memset(static_cast<void *>(m_event_queue), 0, sizeof(m_event_queue));
        unlockEvents();
        m_hll.clear();
        unlockTable();
    }

    uint32_t epoch() const { return m_epoch; }
    uint64_t seq() const { return m_seq; }

    void observe(const Address &addr, Outcome outcome, uint8_t version, uint8_t poll,
                 uint32_t nowS, const MalformedSample *malformed = nullptr)
    {
        if (addr.family != 4 && addr.family != 6) {
            return;
        }
        lockTable();
        bool    isNew   = false;
        Address evicted = {};
        Entry  *e       = findOrInsert(addr, nowS, isNew, evicted);
        if (e == nullptr) {
            unlockTable();
            return;
        }

        ++m_seq;
        e->last_s = nowS;
        if (e->requests == 0) {
            e->first_s = nowS;
        }
        ++e->requests;
        const uint32_t minute = nowS / 60;
        if (e->minute != minute) {
            if (e->minute / kPeakBlockMin != minute / kPeakBlockMin) {
                e->peak_minute = 0;
            }
            e->minute = minute;
            e->minute_requests = 0;
        }
        ++e->minute_requests;
        if (e->minute_requests > e->peak_minute) {
            e->peak_minute = e->minute_requests;
        }
        if (version >= 1 && version <= 4) {
            if (version == 3) {
                ++e->v3;
            } else if (version == 4) {
                ++e->v4;
            }
            e->last_poll = poll;
            if (!e->poll_seen) {
                e->poll_seen = 1;
                e->poll_min  = poll;
                e->poll_max  = poll;
            } else {
                if (poll < e->poll_min) {
                    e->poll_min = poll;
                }
                if (poll > e->poll_max) {
                    e->poll_max = poll;
                }
            }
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
        if (outcome == Outcome::Malformed && malformed != nullptr) {
            recordMalformed(*e, m_totals, *malformed);
        }
        m_hll.observe(addr, nowS);
        pushEvent(m_seq, *e, evicted.family != 0, evicted);
        unlockTable();
    }

    /* Consumer cursor operation. `since` is the last sequence the caller has
     * processed: events at or below it are cleared, then the next page of
     * events is copied out with their sequences. The copy is done before the
     * queue lock is released, so the caller may serialise it at leisure. */
    size_t eventsSince(uint64_t since, Event *out, size_t max, EventMeta &meta)
    {
        if (out == nullptr || max == 0) {
            meta = {};
            return 0;
        }
        lockEvents();
        const uint64_t latest = m_event_last_seq;

        /* The consumer's cursor is the acknowledgement. Reuse those slots. */
        while (m_event_count > 0 && m_event_queue[m_event_head].seq <= since) {
            m_event_head = (m_event_head + 1) % kEventSlots;
            --m_event_count;
        }
        const uint64_t oldest = m_event_count > 0 ? m_event_queue[m_event_head].seq : 0;

        meta.oldest_seq = oldest;
        meta.last_seq = latest;
        meta.coalesced = m_event_coalesced;
        meta.dropped = static_cast<uint32_t>(m_event_dropped);
        /* Coalescing removes intermediate events and evictions remove the
         * victim's old event, so sequence gaps are normal. A gap is real only
         * when an unacknowledged event was overwritten or the cursor is past
         * the latest event. */
        meta.gap = (latest == 0 && since != 0) || since > latest ||
                   (m_event_dropped_seq != 0 && since < m_event_dropped_seq);

        size_t outCount = 0;
        while (outCount < max && outCount < m_event_count) {
            out[outCount] = m_event_queue[(m_event_head + outCount) % kEventSlots];
            ++outCount;
        }
        meta.remaining = m_event_count > outCount ? static_cast<uint32_t>(m_event_count - outCount) : 0;
        meta.next_seq = outCount > 0 ? out[outCount - 1].seq : since;
        unlockEvents();
        return outCount;
    }

    /* Copy the used table entries into caller memory and fill the live
     * metadata. The table lock makes the copy one consistent cut and blocks
     * the responder for the memcpy only. The caller sorts and serialises after
     * release. */
    size_t readEntries(Entry *out, size_t max, uint32_t nowS, Meta &meta)
    {
        lockTable();
        meta.epoch = m_epoch;
        meta.seq = m_seq;
        meta.uptime_s = nowS;
        meta.distinct = m_hll.estimate(nowS);
        meta.evictions = m_evictions;
        meta.totals = m_totals;
        uint32_t tracked = 0;
        uint32_t active = 0;
        size_t   copied = 0;
        for (size_t i = 0; i < kSlots; ++i) {
            if (!m_entries[i].used) {
                continue;
            }
            ++tracked;
            if (nowS >= m_entries[i].last_s && nowS - m_entries[i].last_s <= kWindowS) {
                ++active;
            }
            if (out != nullptr && copied < max) {
                out[copied++] = m_entries[i];
            }
        }
        meta.tracked = tracked;
        meta.active = active;
        unlockTable();

        lockEvents();
        meta.event_dropped = static_cast<uint32_t>(m_event_dropped);
        meta.event_coalesced = m_event_coalesced;
        unlockEvents();
        return copied;
    }

    void readMeta(uint32_t nowS, Meta &meta)
    {
        (void)readEntries(nullptr, 0, nowS, meta);
    }

    uint32_t evictions() const { return m_evictions; }
    uint64_t eventLastSeq() const { return m_event_last_seq; }

private:
    void lockTable()
    {
        while (m_table_lock.test_and_set(std::memory_order_acquire)) {
        }
    }
    void unlockTable() { m_table_lock.clear(std::memory_order_release); }

    void lockEvents()
    {
        while (m_event_lock.test_and_set(std::memory_order_acquire)) {
        }
    }
    void unlockEvents() { m_event_lock.clear(std::memory_order_release); }

    void pushEvent(uint64_t seq, const Entry &entry, bool hasEvicted, const Address &evicted)
    {
        lockEvents();
        const auto removeAt = [&](uint32_t position) {
            for (uint32_t i = position; i + 1 < m_event_count; ++i) {
                m_event_queue[(m_event_head + i) % kEventSlots] =
                    m_event_queue[(m_event_head + i + 1) % kEventSlots];
            }
            --m_event_count;
        };

        uint64_t firstSeq = seq;
        uint32_t updates = 1;
        /* One pending event per source: fold a repeated update into the old
         * event's range and move the result to the tail so queue order follows
         * the latest sequence. */
        for (uint32_t i = 0; i < m_event_count;) {
            Event &existing = m_event_queue[(m_event_head + i) % kEventSlots];
            if (addressEqual(existing.entry.addr, entry.addr)) {
                firstSeq = existing.first_seq;
                updates = existing.updates + 1;
                removeAt(i);
                ++m_event_coalesced;
                break;
            }
            ++i;
        }
        /* An eviction is carried by the new source's event. Drop any pending
         * older copy of the victim so the queue never holds both a stale row
         * and the eviction that replaces it. */
        if (hasEvicted) {
            for (uint32_t i = 0; i < m_event_count;) {
                Event &existing = m_event_queue[(m_event_head + i) % kEventSlots];
                if (addressEqual(existing.entry.addr, evicted)) {
                    removeAt(i);
                } else {
                    ++i;
                }
            }
        }

        if (m_event_count == kEventSlots) {
            const Event &dropped = m_event_queue[m_event_head];
            m_event_dropped_seq = dropped.seq;
            m_event_head = (m_event_head + 1) % kEventSlots;
            --m_event_count;
            ++m_event_dropped;
        }
        Event event = {};
        event.seq = seq;
        event.first_seq = firstSeq;
        event.updates = updates;
        event.has_evicted = hasEvicted ? 1 : 0;
        event.evicted = evicted;
        event.entry = entry;
        m_event_queue[(m_event_head + m_event_count) % kEventSlots] = event;
        ++m_event_count;
        m_event_last_seq = seq;
        unlockEvents();
    }

    Entry *findOrInsert(const Address &addr, uint32_t nowS, bool &isNew, Address &evicted)
    {
        const size_t base = static_cast<size_t>(hashAddress(addr) % kSlots);
        size_t empty = kSlots;
        size_t victim = kSlots;
        uint32_t oldest = 0xFFFFFFFFu;

        for (size_t i = 0; i < kProbe; ++i) {
            const size_t idx = (base + i) % kSlots;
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
            evicted = m_entries[idx].addr;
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
    Event       m_event_queue[kEventSlots] = {};
    uint32_t    m_event_head = 0;
    uint32_t    m_event_count = 0;
    uint64_t    m_event_dropped = 0;
    uint64_t    m_event_dropped_seq = 0;
    uint64_t    m_event_coalesced = 0;
    uint64_t    m_event_last_seq = 0;
    std::atomic_flag m_table_lock = ATOMIC_FLAG_INIT;
    std::atomic_flag m_event_lock = ATOMIC_FLAG_INIT;
    DistinctHll m_hll;
};

}  // namespace client_table
