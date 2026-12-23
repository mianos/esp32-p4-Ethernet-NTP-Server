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
    check("events count", s->event_total == 2 && s->event_dropped == 0 && s->event_last_seq == 3);
    check("event oldest", s->event_oldest_seq == 1 && s->events[0].seq == 1 &&
                              client_table::addressEqual(s->events[0].addr, a));
    check("distinct estimate", s->distinct >= 1 && s->distinct <= 4);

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
    check("events bounded", s->event_total == 600 && s->event_dropped > 0);
    check("event ring oldest set", s->event_oldest_seq != 0);
    check("totals survive eviction", s->totals.requests == 600 && s->totals.answered == 600);
    check("hll grows", s->distinct > 300 && s->distinct < 900);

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
