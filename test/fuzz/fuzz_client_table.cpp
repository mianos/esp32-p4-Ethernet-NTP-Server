// ASan/UBSan harness for main/ntp/client_table.h and app/text.h.
#include <cstdio>
#include <cstdint>
#include <cstring>
#include <memory>
#include <string>
#include <vector>

#include "ntp/client_table.h"
#include "app/text.h"

static uint64_t s = 0xfeedface12345678ULL;
static uint32_t rnd()
{
    s ^= s >> 12;
    s ^= s << 25;
    s ^= s >> 27;
    return static_cast<uint32_t>((s * 0x2545F4914F6CDD1DULL) >> 32);
}
static uint32_t rndn(uint32_t n) { return n == 0 ? 0 : rnd() % n; }

int main()
{
    auto table = std::make_unique<client_table::ClientTable>();
    client_table::Event ev[64];
    client_table::Meta meta;
    client_table::EventMeta emeta;
    std::vector<client_table::Entry> entries(200);
    uint32_t now = 0;
    long long cases = 0;

    for (int iter = 0; iter < 1000000; ++iter) {
        if ((iter % 10000) == 0) now += rndn(400);
        client_table::Address a;
        a.family = (rndn(8) == 0) ? static_cast<uint8_t>(rnd()) : (rndn(2) ? 4 : 6);
        for (auto &b : a.bytes) b = static_cast<uint8_t>(rnd());
        // Keep a small address pool so the table sees hits, evictions and coalescing.
        if ((iter & 1) == 0) { a.family = 4; a.bytes[0] = 10; a.bytes[1] = 0; a.bytes[2] = rndn(4); a.bytes[3] = rndn(8); }
        if ((iter % 500) == 0) { a.family = 6; for (auto &b : a.bytes) b = static_cast<uint8_t>(rnd()); }

        client_table::Outcome outcome = static_cast<client_table::Outcome>(rndn(6));
        client_table::MalformedSample ms;
        ms.reason = static_cast<client_table::MalformedReason>(rndn(3));
        ms.len = static_cast<int>(rnd()) - 100;
        ms.b0 = static_cast<uint8_t>(rnd());
        for (auto &b : ms.head) b = static_cast<uint8_t>(rnd());
        if (rndn(2)) {
            table->observe(a, outcome, static_cast<uint8_t>(rndn(8)), static_cast<uint8_t>(rnd()),
                           now + rndn(10), (outcome == client_table::Outcome::Malformed) ? &ms : nullptr);
        } else {
            table->observe(a, outcome, static_cast<uint8_t>(rndn(8)), static_cast<uint8_t>(rnd()),
                           now + rndn(10));
        }
        ++cases;

        if ((iter % 97) == 0) {
            uint64_t since = (rndn(3) == 0) ? rnd() : table->eventLastSeq() - rndn(300);
            size_t got = table->eventsSince(since, ev, 1 + rndn(64), emeta);
            if (got > 64) { std::printf("events oversize\n"); return 2; }
            size_t copied = table->readEntries(entries.data(), rndn(entries.size() + 1), now, meta);
            if (copied > entries.size()) { std::printf("entries oversize\n"); return 3; }
            table->readMeta(now, meta);
        }
        if ((iter % 20000) == 0) table->reset(static_cast<uint32_t>(rnd()));
    }

    // text parse fuzz
    for (int iter = 0; iter < 1000000; ++iter) {
        size_t len = rndn(64);
        std::string t(len, '\0');
        for (auto &c : t) c = static_cast<char>(rnd());
        if ((iter & 3) == 0) {
            const char *seeds[] = {"", "-1", "12x", "  12", "18446744073709551615",
                                   "999999999999999999999999", "1,2,3", "1,2,3,4,5,6,7,8,9"};
            t = seeds[rndn(sizeof(seeds) / sizeof(seeds[0]))];
        }
        unsigned u = 0; int i = 0; long long ll = 0; uint64_t q = 0;
        (void)text::toNumber<unsigned>(t);
        (void)text::toNumber<int>(t);
        (void)text::toNumber<uint64_t>(t);
        (void)text::getList(t, ',', u, i, ll);
        (void)text::getList(t, ',', q);
        char buf[16];
        text::put(buf, "{}", t);
        if (buf[sizeof(buf) - 1] != '\0' && std::strlen(buf) > sizeof(buf) - 1) {
            std::printf("put overrun\n"); return 4;
        }
    }

    std::printf("client_table/text: %lld observations + fuzz, no overflow\n", cases);
    return 0;
}
