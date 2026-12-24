// Standalone ASan/UBSan fuzz harness for main/ntp/fastpath.h and request.h.
#include <cstdio>
#include <cstdint>
#include <cstring>
#include <vector>

#include "ntp/fastpath.h"
#include "ntp/request.h"

static uint64_t s = 0x9e3779b97f4a7c15ULL;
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
    const uint8_t own[6] = {0x02, 0x00, 0x00, 0x11, 0x22, 0x33};
    ntp_fastpath::Request out;
    bool udp123 = false;
    uint64_t hits = 0, udpHits = 0;
    long long cases = 0;

    // 1. Fully random frames of all lengths, including lengths around boundaries.
    for (int iter = 0; iter < 2000000; ++iter) {
        size_t len = rndn(300);
        if ((iter & 15) == 0) {
            static const size_t edge[] = {0, 1, 5, 13, 14, 15, 20, 33, 34, 41, 42, 54, 55,
                                          61, 62, 63, 101, 102, 103, 114, 125, 126, 127,
                                          240, 241, 255, 256, 512};
            len = edge[rndn(sizeof(edge) / sizeof(edge[0]))];
        }
        std::vector<uint8_t> buf(len);
        for (auto &b : buf) b = static_cast<uint8_t>(rnd());
        // Frequently make it look like IPv4 or IPv6 UDP 123 to get past early returns.
        if (len >= 14) {
            const uint8_t t = rndn(3);
            if (t == 0) { buf[12] = 0x08; buf[13] = 0x00; }
            else if (t == 1) { buf[12] = 0x86; buf[13] = 0xdd; }
        }
        if (len > 23 && (iter & 1)) { buf[14] = static_cast<uint8_t>(0x40 | (rndn(16))); buf[23] = 17; }
        if (len > 30) { buf[24] = 0; buf[25] = 123; } // sometimes dport 123 at ihl=10
        if (!buf.empty()) std::memcpy(buf.data(), own, len < 6 ? len : 6);
        out = ntp_fastpath::Request{};
        bool ok = ntp_fastpath::classify(buf.data(), len, own, static_cast<int64_t>(rnd()) << 32,
                                         (iter & 1) != 0, out, &udp123);
        hits += ok;
        udpHits += udp123;
        ++cases;
        ntp_request::ParseResult r = ntp_request::classify(static_cast<int>(len),
                                                           len ? buf[0] : 0);
        (void)r;
    }

    // 2. Structured IPv4/IPv6 UDP/123 frames with every ihl/len/port/version/mode.
    for (int iter = 0; iter < 1000000; ++iter) {
        const bool v6 = (iter & 1) != 0;
        size_t len = 63 + rndn(400);
        if ((iter & 7) == 0) len = 101 + rndn(8);
        std::vector<uint8_t> b(len, 0);
        std::memcpy(b.data(), own, 6);
        if (!v6) {
            b[12] = 0x08; b[13] = 0x00;
            b[14] = static_cast<uint8_t>((rndn(4) == 0 ? rndn(16) : 5) << 4 | (rndn(16)));
            b[14] = static_cast<uint8_t>((rndn(16) << 4) | (rndn(16)));
            if ((iter % 3) == 0) b[14] = 0x45;
            b[23] = (rndn(5) == 0) ? static_cast<uint8_t>(rndn(256)) : 17;
            size_t ihl = (b[14] & 0x0f) * 4;
            uint16_t total = static_cast<uint16_t>(rndn(120));
            if ((iter % 3) == 0) total = static_cast<uint16_t>(len - 14);
            b[16] = total >> 8; b[17] = total & 0xff;
            b[20] = rnd() & 0xff; b[21] = rnd() & 0xff; // flags/frag
            size_t udp = 14 + ihl;
            if (udp + 8 <= len) {
                b[udp] = rnd(); b[udp + 1] = rnd();
                b[udp + 2] = 0; b[udp + 3] = 123;
                if (rndn(4) == 0) b[udp + 3] = static_cast<uint8_t>(rnd());
                uint16_t ulen = static_cast<uint16_t>(8 + rndn(80));
                b[udp + 4] = ulen >> 8; b[udp + 5] = ulen & 0xff;
                if (udp + 8 < len) {
                    uint8_t v = static_cast<uint8_t>(rndn(8));
                    uint8_t m = static_cast<uint8_t>(rndn(8));
                    if ((iter % 3) == 0) { v = 1 + rndn(4); m = 3; }
                    b[udp + 8] = static_cast<uint8_t>((v << 3) | m);
                }
            }
        } else {
            b[12] = 0x86; b[13] = 0xdd;
            b[20] = (rndn(5) == 0) ? static_cast<uint8_t>(rndn(256)) : 17;
            if (len >= 62) {
                b[54] = rnd(); b[55] = rnd();
                b[56] = 0; b[57] = 123;
                if (rndn(4) == 0) b[57] = static_cast<uint8_t>(rnd());
                uint16_t ulen = static_cast<uint16_t>(8 + rndn(80));
                b[58] = ulen >> 8; b[59] = ulen & 0xff;
                if (len > 62) {
                    uint8_t v = static_cast<uint8_t>(rndn(8));
                    uint8_t m = static_cast<uint8_t>(rndn(8));
                    if ((iter % 3) == 0) { v = 1 + rndn(4); m = 3; }
                    b[62] = static_cast<uint8_t>((v << 3) | m);
                }
            }
        }
        out = ntp_fastpath::Request{};
        bool ok = ntp_fastpath::classify(b.data(), len, own, 123456789, true, out, &udp123);
        hits += ok;
        udpHits += udp123;
        ++cases;
    }

    // 3. Null pointer and tiny-buffer paths.
    {
        bool u = true;
        (void)ntp_fastpath::classify(nullptr, 100, own, 0, false, out, &u);
        (void)ntp_fastpath::classify(nullptr, 0, nullptr, 0, false, out, nullptr);
        uint8_t one[1] = {0};
        (void)ntp_fastpath::classify(one, 0, own, 0, false, out, &u);
        (void)ntp_fastpath::classify(one, 1, own, 0, false, out, &u);
    }

    std::printf("fastpath/request: %lld cases, %llu accepted, %llu udp123\n", cases,
                static_cast<unsigned long long>(hits),
                static_cast<unsigned long long>(udpHits));
    return 0;
}
