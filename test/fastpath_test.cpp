#include "ntp/fastpath.h"

#include <cstdio>
#include <cstring>
#include <vector>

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

std::vector<uint8_t> frameFor(bool ipv6, uint8_t ntpByte, uint16_t dport, uint16_t sport,
                              const uint8_t dst[6], uint16_t udpField)
{
    const size_t eth = 14;
    const size_t ip  = ipv6 ? 40 : 20;
    const size_t udp = 8;
    const size_t ntp = ntp_fastpath::kRequestBytes;
    std::vector<uint8_t> f(eth + ip + udp + ntp, 0);
    std::memcpy(f.data(), dst, 6);
    const uint8_t srcMac[6] = {0x02, 0x11, 0x22, 0x33, 0x44, 0x55};
    std::memcpy(f.data() + 6, srcMac, 6);
    f[12] = ipv6 ? 0x86 : 0x08;
    f[13] = ipv6 ? 0xdd : 0x00;
    uint8_t *p = f.data() + eth;
    if (ipv6) {
        p[0] = 0x60;
        p[4] = 0x00;
        p[5] = static_cast<uint8_t>(udp + ntp);
        p[6] = 17;
        p[7] = 64;
        p[8]  = 0xfd;
        p[9]  = 0x00;
        p[10] = 0x00;
        p[11] = 0x99;
        p[23] = 0x01;
        p[24] = 0xfd;
        p[25] = 0x00;
        p[26] = 0x00;
        p[27] = 0x99;
        p[39] = 0x01;
        p += 40;
    } else {
        p[0]  = 0x45;
        const uint16_t total = static_cast<uint16_t>(20 + udp + ntp);
        p[2]  = static_cast<uint8_t>(total >> 8);
        p[3]  = static_cast<uint8_t>(total);
        p[8]  = 64;
        p[9]  = 17;
        p[12] = 192;
        p[13] = 0;
        p[14] = 2;
        p[15] = 1;
        p[16] = 10;
        p[17] = 0;
        p[18] = 0;
        p[19] = 2;
        p += 20;
    }
    p[0] = static_cast<uint8_t>(sport >> 8);
    p[1] = static_cast<uint8_t>(sport);
    p[2] = static_cast<uint8_t>(dport >> 8);
    p[3] = static_cast<uint8_t>(dport);
    p[4] = static_cast<uint8_t>(udpField >> 8);
    p[5] = static_cast<uint8_t>(udpField);
    p += 8;
    p[0] = ntpByte;
    return f;
}

}  // namespace

int main()
{
    const uint8_t own[6] = {0x80, 0xf1, 0xb2, 0xdb, 0xe2, 0x28};
    const uint8_t peer[6] = {0x02, 0x11, 0x22, 0x33, 0x44, 0x55};

    ntp_fastpath::Request req;
    bool udp123 = false;

    {
        auto f = frameFor(false, 0x23, 123, 12345, own, 56);
        check("v4 mode 3 classified", ntp_fastpath::classify(f.data(), f.size(), own, 1234567, true,
                                                              req, &udp123));
        check("v4 udp flag", udp123);
        check("v4 length", req.addrLen == 4);
        check("v4 source address", req.addr[0] == 192 && req.addr[3] == 1);
        check("v4 source port", req.port == 12345);
        check("v4 source mac", req.mac[5] == 0x55);
        check("v4 timestamp", req.hardware == 1 && req.rxNs == 1234567);
        check("v4 request bytes", req.packet[0] == 0x23);
    }
    {
        auto f = frameFor(true, 0x23, 123, 54321, own, 56);
        check("v6 mode 3 classified", ntp_fastpath::classify(f.data(), f.size(), own, 42, false, req,
                                                              &udp123));
        check("v6 address length", req.addrLen == 16);
        check("v6 source port", req.port == 54321);
        check("v6 stamp absent", req.hardware == 0);
    }
    {
        auto f = frameFor(false, 0x26, 123, 12345, own, 56);
        udp123 = false;
        check("mode 6 passed", !ntp_fastpath::classify(f.data(), f.size(), own, 0, true, req, &udp123));
        check("mode 6 udp flag", udp123);
    }
    {
        auto f = frameFor(false, 0x23, 123, 12345, peer, 56);
        udp123 = false;
        check("other mac passed",
              !ntp_fastpath::classify(f.data(), f.size(), own, 0, true, req, &udp123));
        check("other mac udp flag", udp123);
    }
    {
        auto f = frameFor(false, 0x23, 124, 12345, own, 56);
        udp123 = false;
        check("other port passed",
              !ntp_fastpath::classify(f.data(), f.size(), own, 0, true, req, &udp123));
        check("other port udp flag", !udp123);
    }
    {
        auto f = frameFor(false, 0x23, 123, 12345, own, 20);
        udp123 = false;
        check("short udp passed",
              !ntp_fastpath::classify(f.data(), f.size(), own, 0, true, req, &udp123));
        check("short udp flag", udp123);
    }
    {
        auto f = frameFor(false, 0x1b, 123, 12345, own, 56);
        check("v3 mode 3 classified",
              ntp_fastpath::classify(f.data(), f.size(), own, 0, true, req, &udp123));
    }
    {
        auto f = frameFor(false, 0x0b, 123, 12345, own, 56);
        check("v1 mode 3 classified",
              ntp_fastpath::classify(f.data(), f.size(), own, 0, true, req, &udp123));
    }
    {
        auto f = frameFor(false, 0x13, 123, 12345, own, 56);
        check("v2 mode 3 classified",
              ntp_fastpath::classify(f.data(), f.size(), own, 0, true, req, &udp123));
    }
    {
        auto f = frameFor(false, 0x08, 123, 12345, own, 56);
        check("v1 mode 0 passed",
              !ntp_fastpath::classify(f.data(), f.size(), own, 0, true, req, &udp123));
    }
    {
        auto f = frameFor(false, 0x27, 123, 12345, own, 56);
        check("mode 7 passed", !ntp_fastpath::classify(f.data(), f.size(), own, 0, true, req, &udp123));
    }
    {
        ntp_fastpath::reset();
        ntp_fastpath::Request r{};
        r.addrLen = 4;
        for (uint32_t i = 0; i < ntp_fastpath::kQueueDepth; ++i) {
            r.packet[0] = static_cast<uint8_t>(i);
            check("ring push", ntp_fastpath::push(r));
        }
        check("ring full depth", ntp_fastpath::depth() == ntp_fastpath::kQueueDepth);
        check("ring full drop", !ntp_fastpath::push(r));
        auto c = ntp_fastpath::counters();
        check("ring dropped count", c.dropped == 1 && c.pushed == ntp_fastpath::kQueueDepth);
        check("ring max depth", c.maxDepth == ntp_fastpath::kQueueDepth);
        for (uint32_t i = 0; i < ntp_fastpath::kQueueDepth; ++i) {
            ntp_fastpath::Request out;
            check("ring pop", ntp_fastpath::pop(out));
            check("ring order", out.packet[0] == static_cast<uint8_t>(i));
        }
        check("ring empty", ntp_fastpath::empty());
        check("ring empty pop", !ntp_fastpath::pop(r));
        r.packet[0] = 0xaa;
        check("ring wrap push", ntp_fastpath::push(r));
        ntp_fastpath::Request out;
        check("ring wrap pop", ntp_fastpath::pop(out) && out.packet[0] == 0xaa);
        ntp_fastpath::reset();
    }

    std::printf("fastpath: %d checks, %d failed\n", checks, failed);
    return failed == 0 ? 0 : 1;
}
