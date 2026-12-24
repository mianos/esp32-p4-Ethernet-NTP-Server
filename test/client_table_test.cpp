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

const client_table::Entry *find(const client_table::Snapshot &s, const client_table::Address &a)
{
    for (const auto &e : s.entries) {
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
    table.reset(0x12345678u);
    const client_table::Snapshot *s = table.latest();
    check("reset publishes epoch", s != nullptr && s->epoch == 0x12345678u);
    check("reset starts empty", s->tracked == 0 && s->seq == 0 && s->distinct == 0);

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
    table.publish(123);
    s = table.latest();
    check("published sequence", s->seq == 7 && s->tracked == 2 && s->active == 2);
    const auto *ea = find(*s, a);
    const auto *eb = find(*s, b);
    check("v4 row present", ea != nullptr && eb != nullptr);
    check("v4 counters", ea && ea->requests == 5 && ea->answered == 2 && ea->limited == 1 &&
                             ea->malformed == 1 && ea->failed == 1 && ea->v4 == 4 &&
                             ea->last_poll == 6);
    check("v3 row counters", eb && eb->requests == 2 && eb->kod == 1 && eb->control == 1 &&
                             eb->v3 == 1 && eb->last_poll == 10);
    check("totals", s->totals.requests == 7 && s->totals.answered == 2 && s->totals.kod == 1 &&
                        s->totals.limited == 1 && s->totals.malformed == 1 && s->totals.failed == 1 &&
                        s->totals.control == 1);
    check("distinct estimate", s->distinct >= 1 && s->distinct <= 4);

    client_table::Event event[16];
    client_table::EventMeta meta;
    size_t got = table.eventsSince(0, event, 16, meta);
    check("repeated source coalesced", got == 2 && event[0].seq == 6 && event[0].first_seq == 1 &&
                                             event[0].updates == 5 && event[0].entry.requests == 5 &&
                                             event[0].entry.answered == 2 && event[0].entry.v4 == 4);
    check("second source coalesced", event[1].seq == 7 && event[1].first_seq == 3 &&
                                           event[1].updates == 2 && event[1].entry.requests == 2 &&
                                           event[1].entry.v3 == 1);
    check("coalescing count", meta.coalesced == 5 && meta.last_seq == 7 && meta.oldest_seq == 6 &&
                                    !meta.gap && meta.remaining == 0);
    /* Acknowledging through 6 clears the first source and returns the other. */
    got = table.eventsSince(6, event, 16, meta);
    check("ack clears through cursor", got == 1 && event[0].seq == 7 && meta.oldest_seq == 7 &&
                                           meta.next_seq == 7 && !meta.gap);
    got = table.eventsSince(7, event, 16, meta);
    check("ack all leaves queue empty", got == 0 && meta.last_seq == 7 && meta.oldest_seq == 0 &&
                                             !meta.gap);

    /* A reset must look like a new epoch, not a quiet table. */
    table.reset(0x87654321u);
    s = table.latest();
    check("second reset epoch", s->epoch == 0x87654321u && s->tracked == 0 && s->seq == 0);

    /* Fill past capacity and check bounded memory, eviction reporting and the
     * event ring staying bounded. */
    for (unsigned i = 0; i < 600; ++i) {
        const auto addr = v4(10, 0, static_cast<uint8_t>(i >> 8), static_cast<uint8_t>(i));
        table.observe(addr, client_table::Outcome::Answered, 4, 6, 950 + (i / 10));
    }
    table.publish(1000);
    s = table.latest();
    check("table bounded", s->tracked <= client_table::kSlots && s->tracked > 0);
    check("evictions reported", s->evictions > 0);
    check("totals survive eviction", s->totals.requests == 600 && s->totals.answered == 600);
    static client_table::Event queued[512];
    got = table.eventsSince(0, queued, 512, meta);
    check("queue holds one event per source", got > 0 && got <= client_table::kSlots &&
                                                    meta.last_seq == 600 && meta.dropped == 0 &&
                                                    !meta.gap && meta.oldest_seq != 0);
    bool evictRecorded = false;
    for (size_t i = 0; i < got; ++i) {
        if (queued[i].has_evicted != 0 && queued[i].evicted.family == 4) {
            evictRecorded = true;
            break;
        }
    }
    check("eviction named in event", evictRecorded);
    got = table.eventsSince(600, queued, 512, meta);
    check("queue clears after ack", got == 0 && meta.oldest_seq == 0 && meta.dropped == 0);
    check("hll grows", s->distinct > 300 && s->distinct < 900);

    /* Heavy repetition of one source is one event, not queue pressure. */
    table.reset(77);
    for (unsigned i = 0; i < 1000; ++i) {
        table.observe(v4(198, 51, 100, 1), client_table::Outcome::Answered, 4, 6, 100 + i);
    }
    got = table.eventsSince(0, queued, 512, meta);
    check("one source one event", got == 1 && queued[0].seq == 1000 &&
                                        queued[0].first_seq == 1 && queued[0].updates == 1000 &&
                                        meta.coalesced == 999 && meta.last_seq == 1000 &&
                                        meta.oldest_seq == 1000 && !meta.gap);
    check("coalescing avoids gaps", meta.dropped == 0 && meta.remaining == 0);

    /* A distinct set large enough for HLL to matter. */
    table.reset(9);
    for (unsigned i = 0; i < 400; ++i) {
        const auto addr = v4(203, 0, static_cast<uint8_t>(i >> 8), static_cast<uint8_t>(i));
        table.observe(addr, client_table::Outcome::Answered, 4, 6, 1000);
    }
    table.publish(1000);
    s = table.latest();
    check("hll estimate reasonable", s->distinct >= 300 && s->distinct <= 520);
    check("active window", s->tracked > 200 && s->active == s->tracked);

    std::printf("%d checks, %d failed\n", checks, failed);
    return failed == 0 ? 0 : 1;
}
