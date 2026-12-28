// Standalone ASan/UBSan fuzz harness for main/ntp/ntp_control.cpp.
#include <cstdio>
#include <cstdint>
#include <cstring>
#include <string>
#include <vector>

#include "ntp/ntp_control.h"

static uint64_t s = 0x123456789abcdefULL;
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
    ControlFacts facts;
    facts.version = "v1.3.1-test";
    facts.upstream = true;
    facts.peer = "203.0.113.9";

    uint64_t replies = 0;
    long long cases = 0;

    // Random requests, lengths, caps, offsets, and facts (including long strings).
    for (int iter = 0; iter < 1500000; ++iter) {
        size_t len = rndn(1200);
        if ((iter & 15) == 0) {
            static const size_t edge[] = {0, 1, 11, 12, 13, 14, 15, 16, 17, 18, 19, 20, 21,
                                          480, 481, 482, 483, 1024, 1280, 1292, 1295};
            len = edge[rndn(sizeof(edge) / sizeof(edge[0]))];
        }
        std::vector<uint8_t> req(len);
        for (auto &b : req) b = static_cast<uint8_t>(rnd());
        if (len >= 12 && (iter & 1)) {
            // Make plausible: version 1-4, op 1-4, random assoc, claimed.
            uint8_t v = static_cast<uint8_t>(1 + rndn(4));
            uint8_t op = static_cast<uint8_t>(1 + rndn(4));
            req[0] = static_cast<uint8_t>(v << 3);
            req[1] = op;
            if (rndn(8) == 0) req[1] |= 0x80;
            uint16_t claimed = static_cast<uint16_t>(rndn(700));
            if (rndn(4) == 0) claimed = 0;
            req[10] = claimed >> 8;
            req[11] = claimed & 0xff;
            uint16_t assoc = (rndn(3) == 0) ? 1 : static_cast<uint16_t>(rndn(4));
            req[6] = assoc >> 8;
            req[7] = assoc & 0xff;
            // Data field: sometimes a plausible comma list, sometimes random bytes.
            if (len > 12 && rndn(2)) {
                const char *names[] = {"version", "refid", "ss_received", "ss_received_r",
                                       "srcadr", "junk", "offset", "flash,reach", "filtdelay",
                                       "ss_ver1client", "bcastdelay", "rec"};
                const char *n = names[rndn(sizeof(names) / sizeof(names[0]))];
                size_t nl = std::strlen(n);
                if (12 + nl < len) std::memcpy(&req[12], n, nl);
                if (12 + nl < len && rndn(2)) req[12 + nl] = ',';
            }
        }

        size_t cap = 0;
        if ((iter & 3) == 0) cap = rndn(1500);
        else if ((iter & 3) == 1) cap = kControlReplyBytes;
        else cap = 12 + rndn(1400);
        std::vector<uint8_t> out(cap + 8, 0xAA);

        ControlFacts f = facts;
        if (rndn(8) == 0) f.version = "a-very-long-version-string-that-exceeds-any-normal-length-1234567890";
        if (rndn(8) == 0) f.peer = std::string(200, 'x');
        if (rndn(8) == 0) f.peer.clear();
        if (rndn(8) == 0) f.version = nullptr;
        f.upstream = (rnd() & 1) != 0;
        f.locked = (rnd() & 1) != 0;
        f.stratum = static_cast<uint8_t>(rndn(18));
        f.leap = static_cast<uint8_t>(rndn(4));
        f.refId = rnd();
        f.lastSync = static_cast<time_t>(rnd());
        f.rootDelayNs = static_cast<int64_t>(rnd()) << 20;
        f.dispersionNs = static_cast<int64_t>(rnd()) << 20;
        f.jitterNs = static_cast<int64_t>(rnd()) << 20;
        f.offsetNs = static_cast<int64_t>(rnd()) << 20;
        f.requests = rnd(); f.answered = rnd(); f.kod = rnd(); f.dropped = rnd();
        f.malformed = rnd(); f.limited = rnd(); f.v4 = rnd(); f.controlRequests = rnd();
        f.uptimeS = static_cast<int64_t>(rnd());

        uint16_t offset = (rndn(4) == 0) ? static_cast<uint16_t>(rnd())
                                         : static_cast<uint16_t>(rndn(1500));
        uint16_t total = static_cast<uint16_t>(rnd());
        size_t n = buildControlReply(out.data(), cap, req.data(), len, f, offset, total);
        if (n > cap) {
            std::printf("OVERSIZE returned %zu > cap %zu\n", n, cap);
            return 2;
        }
        // Sentinel after cap (8 bytes) must not be touched.
        for (size_t i = cap; i < cap + 8; ++i) {
            if (out[i] != 0xAA) {
                std::printf("WRITE PAST CAP at %zu (cap %zu, n %zu)\n", i, cap, n);
                return 3;
            }
        }
        replies += n != 0;
        ++cases;
    }

    // Structured fragmentation sweep as the responder calls it.
    for (int iter = 0; iter < 200000; ++iter) {
        size_t len = 12 + rndn(500);
        std::vector<uint8_t> req(len, 0);
        req[0] = static_cast<uint8_t>((1 + rndn(4)) << 3);
        req[1] = static_cast<uint8_t>(1 + rndn(4));
        if (len > 12) req[12] = 'x';
        facts.locked = (iter & 1) != 0;
        facts.upstream = (iter & 2) != 0;
        std::vector<uint8_t> out(kControlReplyBytes + 16, 0x55);
        uint16_t total = 0, offset = 0;
        for (int fragment = 0; fragment < 8; ++fragment) {
            size_t n = buildControlReply(out.data(), kControlReplyBytes, req.data(), len, facts,
                                         offset, total);
            if (n > kControlReplyBytes) { std::printf("OVERSIZE frag\n"); return 4; }
            if (n == 0) break;
            for (size_t i = kControlReplyBytes; i < out.size(); ++i) {
                if (out[i] != 0x55) { std::printf("WRITE PAST CAP frag\n"); return 5; }
            }
            offset = static_cast<uint16_t>(offset
                   + (kControlChunk < (size_t)(total - offset) ? kControlChunk : (total - offset)));
            if (offset >= total) break;
        }
        ++cases;
    }

    // Null request and degenerate caps.
    {
        uint8_t small[16] = {};
        uint16_t total = 0;
        for (size_t cap = 0; cap < 20; ++cap) {
            uint8_t out[40];
            std::memset(out, 0x77, sizeof(out));
            (void)buildControlReply(out, cap, small, sizeof(small), facts, 0, total);
            for (size_t i = cap; i < sizeof(out); ++i) {
                if (out[i] != 0x77) { std::printf("WRITE PAST small cap %zu at %zu\n", cap, i); return 6; }
            }
        }
        (void)buildControlReply(nullptr, 100, nullptr, 0, facts, 0, total);
    }

    std::printf("control: %lld cases, %llu non-empty replies, no overflow\n", cases,
                static_cast<unsigned long long>(replies));
    return 0;
}
