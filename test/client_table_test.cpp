#include "ntp/client_table.h"

#include <cstdio>
#include <cstring>

namespace {

int checks = 0;
int failed = 0;

void check(const char *name, bool ok)
{
    ++checks;
    if (!ok) {
        ++failed;
        std::printf("FAIL %s\n", name);
    }
}

client_table::Address v4(uint8_t a, uint8_t b, uint8_t c, uint8_t d)
{
    client_table::Address out{};
    out.family   = 4;
    out.bytes[0] = a;
    out.bytes[1] = b;
    out.bytes[2] = c;
    out.bytes[3] = d;
    return out;
}

client_table::Address v6(uint8_t last)
{
    client_table::Address out{};
    out.family    = 6;
    out.bytes[0]  = 0x20;
    out.bytes[1]  = 0x01;
    out.bytes[2]  = 0x0d;
    out.bytes[3]  = 0xb8;
    out.bytes[15] = last;
    return out;
}

client_table::Entry entries[client_table::kSlots];
client_table::Event queued[client_table::kSlots];

const client_table::Entry *find(const client_table::Address &a)
{
    for (const auto &e : entries) {
        if (e.used && client_table::addressEqual(e.addr, a)) {
            return &e;
        }
    }
    return nullptr;
}

}  // namespace

int main()
{
    client_table::ClientTable table;
    client_table::Meta meta;
    table.reset(0x12345678u);
    size_t n = table.readEntries(entries, client_table::kSlots, 123, meta);
    check("reset epoch", meta.epoch == 0x12345678u);
    check("reset starts empty", n == 0 && meta.tracked == 0 && meta.seq == 0 && meta.distinct == 0);

    const auto a = v4(192, 0, 2, 7);
    const auto b = v6(0x42);
    table.observe(a, client_table::Outcome::Answered, 4, 6, 100);
    table.observe(a, client_table::Outcome::Answered, 4, 6, 101);
    table.observe(b, client_table::Outcome::Kod, 3, 10, 110);
    table.observe(a, client_table::Outcome::Limited, 4, 6, 120);
    table.observe(a, client_table::Outcome::Malformed, 0, 0, 121);
    table.observe(a, client_table::Outcome::Failed, 4, 6, 122);
    table.observe(b, client_table::Outcome::Control, 0, 0, 123);
    check("sequence counts observations", table.seq() == 7);
    n = table.readEntries(entries, client_table::kSlots, 123, meta);
    check("live read", meta.seq == 7 && meta.tracked == 2 && meta.active == 2 && n == 2);
    const auto *ea = find(a);
    const auto *eb = find(b);
    check("v4 row present", ea != nullptr && eb != nullptr);
    check("v4 counters", ea && ea->requests == 5 && ea->answered == 2 && ea->limited == 1 &&
                             ea->malformed == 1 && ea->failed == 1 && ea->v4 == 4 &&
                             ea->last_poll == 6);
    check("v3 row counters", eb && eb->requests == 2 && eb->kod == 1 && eb->control == 1 &&
                             eb->v3 == 1 && eb->last_poll == 10);
    check("poll range tracked", ea && ea->poll_min == 6 && ea->poll_max == 6 &&
                                  eb && eb->poll_min == 10 && eb->poll_max == 10);
    check("peak minute tracked", ea && ea->peak_minute == 3 && eb && eb->peak_minute == 1);
    check("totals", meta.totals.requests == 7 && meta.totals.answered == 2 &&
                        meta.totals.kod == 1 && meta.totals.limited == 1 &&
                        meta.totals.malformed == 1 && meta.totals.failed == 1 &&
                        meta.totals.control == 1);
    check("distinct estimate", meta.distinct >= 1 && meta.distinct <= 4);

    client_table::EventMeta emeta;
    size_t got = table.eventsSince(0, queued, 16, emeta);
    check("repeated source coalesced", got == 2 && queued[0].seq == 6 &&
                                             queued[0].first_seq == 1 && queued[0].updates == 5 &&
                                             queued[0].entry.requests == 5 &&
                                             queued[0].entry.answered == 2 && queued[0].entry.v4 == 4);
    check("second source coalesced", queued[1].seq == 7 && queued[1].first_seq == 3 &&
                                           queued[1].updates == 2 && queued[1].entry.requests == 2 &&
                                           queued[1].entry.v3 == 1);
    check("coalescing count", emeta.coalesced == 5 && emeta.last_seq == 7 &&
                                    emeta.oldest_seq == 6 && !emeta.gap && emeta.remaining == 0);
    got = table.eventsSince(6, queued, 16, emeta);
    check("ack clears through cursor", got == 1 && queued[0].seq == 7 && emeta.oldest_seq == 7 &&
                                           emeta.next_seq == 7 && !emeta.gap);
    got = table.eventsSince(7, queued, 16, emeta);
    check("ack all leaves queue empty", got == 0 && emeta.last_seq == 7 && emeta.oldest_seq == 0 &&
                                             !emeta.gap);

    table.reset(0x87654321u);
    n = table.readEntries(entries, client_table::kSlots, 10, meta);
    check("second reset epoch", meta.epoch == 0x87654321u && meta.tracked == 0 && meta.seq == 0);

    /* Fill past the table and check eviction reporting. The queue is narrower
     * than the table, so the unacknowledged overflow is reported as dropped. */
    const unsigned filled = static_cast<unsigned>(client_table::kSlots) + 200;
    for (unsigned i = 0; i < filled; ++i) {
        const auto addr = v4(10, 0, static_cast<uint8_t>(i >> 8), static_cast<uint8_t>(i));
        table.observe(addr, client_table::Outcome::Answered, 4, 6, 950 + (i / 100));
    }
    n = table.readEntries(entries, client_table::kSlots, 1100, meta);
    check("table bounded", meta.tracked <= client_table::kSlots && meta.tracked > 0 && n == meta.tracked);
    check("evictions reported", meta.evictions > 0);
    check("totals survive eviction", meta.totals.requests == filled && meta.totals.answered == filled);
    got = table.eventsSince(0, queued, client_table::kSlots, emeta);
    check("queue holds one event per source", got > 0 && got <= client_table::kEventSlots &&
                                                    emeta.last_seq == filled &&
                                                    emeta.oldest_seq != 0);
    check("queue overflow counted", emeta.dropped > 0 && emeta.dropped <= filled && emeta.gap);
    bool evictRecorded = false;
    for (size_t i = 0; i < got; ++i) {
        if (queued[i].has_evicted != 0 && queued[i].evicted.family == 4) {
            evictRecorded = true;
            break;
        }
    }
    check("eviction named in event", evictRecorded);
    got = table.eventsSince(filled, queued, client_table::kSlots, emeta);
    check("queue clears after ack", got == 0 && emeta.oldest_seq == 0 && !emeta.gap);
    check("hll grows", meta.distinct > 7000 && meta.distinct < 9500);

    /* Heavy repetition of one source is one event, not queue pressure. */
    table.reset(77);
    for (unsigned i = 0; i < 1000; ++i) {
        table.observe(v4(198, 51, 100, 1), client_table::Outcome::Answered, 4, 6, 100 + i);
    }
    got = table.eventsSince(0, queued, client_table::kSlots, emeta);
    check("one source one event", got == 1 && queued[0].seq == 1000 &&
                                        queued[0].first_seq == 1 && queued[0].updates == 1000 &&
                                        emeta.coalesced == 999 && emeta.last_seq == 1000 &&
                                        emeta.oldest_seq == 1000 && !emeta.gap);
    check("coalescing avoids gaps", emeta.dropped == 0 && emeta.remaining == 0);

    /* A distinct set large enough for HLL to matter. */
    table.reset(9);
    for (unsigned i = 0; i < 400; ++i) {
        const auto addr = v4(203, 0, static_cast<uint8_t>(i >> 8), static_cast<uint8_t>(i));
        table.observe(addr, client_table::Outcome::Answered, 4, 6, 1000);
    }
    n = table.readEntries(entries, client_table::kSlots, 1000, meta);
    check("hll estimate reasonable", meta.distinct >= 300 && meta.distinct <= 520);
    check("active window", meta.tracked > 200 && meta.active == meta.tracked && n == meta.tracked);

    /* Poll exponent range covers valid poll fields only and peak counts all. */
    {
        client_table::ClientTable pollTable;
        pollTable.reset(5);
        const auto c = v4(198, 51, 100, 2);
        pollTable.observe(c, client_table::Outcome::Answered, 4, 6, 600);
        pollTable.observe(c, client_table::Outcome::Answered, 4, 4, 610);
        pollTable.observe(c, client_table::Outcome::Malformed, 0, 0, 620);
        pollTable.observe(c, client_table::Outcome::Answered, 3, 8, 630);
        pollTable.observe(c, client_table::Outcome::Answered, 4, 5, 640);
        client_table::Entry pollEntries[4];
        client_table::Meta pollMeta;
        const size_t pn = pollTable.readEntries(pollEntries, 4, 700, pollMeta);
        check("poll range and peak", pn == 1 && pollEntries[0].poll_min == 4 &&
                                         pollEntries[0].poll_max == 8 &&
                                         pollEntries[0].last_poll == 5 &&
                                         pollEntries[0].v4 == 3 && pollEntries[0].v3 == 1 &&
                                         pollEntries[0].peak_minute == 5);
        /* The block boundary drops the old peak; minute 15 starts block 3. */
        pollTable.observe(c, client_table::Outcome::Answered, 4, 5, 900);
        const size_t pn2 = pollTable.readEntries(pollEntries, 4, 950, pollMeta);
        check("peak resets in next block", pn2 == 1 && pollEntries[0].peak_minute == 1);
    }

    /* Malformed breakdown rides in the entry and the totals. */
    {
        client_table::ClientTable malTable;
        malTable.reset(6);
        const auto c = v4(198, 51, 100, 3);
        client_table::MalformedSample legacy;
        legacy.reason = client_table::MalformedReason::Version;
        legacy.len    = 48;
        legacy.b0     = 0x08;
        legacy.head[0] = 0x08;
        malTable.observe(c, client_table::Outcome::Malformed, 0, 0, 1000, &legacy);
        malTable.observe(c, client_table::Outcome::Malformed, 0, 0, 1001, &legacy);
        client_table::MalformedSample v2;
        v2.reason = client_table::MalformedReason::Version;
        v2.len    = 48;
        v2.b0     = 0x12; /* version 2, mode 2 */
        v2.head[0] = 0x12;
        malTable.observe(c, client_table::Outcome::Malformed, 0, 0, 1002, &v2);
        client_table::MalformedSample mode;
        mode.reason = client_table::MalformedReason::Mode;
        mode.len    = 48;
        mode.b0     = 0x19; /* version 3, mode 1 */
        mode.head[0] = 0x19;
        malTable.observe(c, client_table::Outcome::Malformed, 0, 0, 1003, &mode);
        client_table::MalformedSample shortPacket;
        shortPacket.reason = client_table::MalformedReason::Short;
        shortPacket.len    = 12;
        shortPacket.b0     = 0x23;
        shortPacket.head[0] = 0x23;
        malTable.observe(c, client_table::Outcome::Malformed, 0, 0, 1004, &shortPacket);
        client_table::Entry malEntries[2];
        client_table::Meta malMeta;
        const size_t mn = malTable.readEntries(malEntries, 2, 1100, malMeta);
        check("malformed total kept", mn == 1 && malEntries[0].malformed == 5);
        check("malformed reasons split", malEntries[0].malformed_v1 == 2 &&
                                             malEntries[0].malformed_version == 1 &&
                                             malEntries[0].malformed_mode == 1 &&
                                             malEntries[0].malformed_short == 1);
        check("malformed shapes recorded",
              (malEntries[0].malformed_shapes[0] & (1u << (1 * 8 + 0))) != 0 &&
              (malEntries[0].malformed_shapes[0] & (1u << (2 * 8 + 2))) != 0 &&
              (malEntries[0].malformed_shapes[0] & (1u << (3 * 8 + 1))) != 0 &&
              (malEntries[0].malformed_shapes[0] & (1u << (3 * 8 + 3))) == 0);
        check("malformed last sample", malEntries[0].last_malformed_len == 12 &&
                                           malEntries[0].last_malformed_b0 == 0x23 &&
                                           malEntries[0].last_malformed_head[0] == 0x23 &&
                                           malEntries[0].last_malformed_head[1] == 0);
        check("malformed totals split", malMeta.totals.malformed == 5 &&
                                            malMeta.totals.malformed_v1 == 2 &&
                                            malMeta.totals.malformed_version == 1 &&
                                            malMeta.totals.malformed_mode == 1 &&
                                            malMeta.totals.malformed_short == 1);
    }

    std::printf("%d checks, %d failed\n", checks, failed);
    return failed == 0 ? 0 : 1;
}
