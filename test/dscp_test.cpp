/* Host tests for the DSCP bit positions in the IPv4 TOS byte and the IPv6
 * Traffic Class byte.
 *
 *     ./test/run.sh
 */
#include <cstdio>

#include "net/dscp.h"

namespace {

int gChecks = 0;
int gFailed = 0;

void expectEq(const char *what, long want, long got, int line)
{
    ++gChecks;
    if (want != got) {
        ++gFailed;
        std::printf("  FAIL %s:%d  %s: want %ld, got %ld\n", __FILE__, line, what, want, got);
    }
}

#define EXPECT(what, want, got) \
    expectEq((what), static_cast<long>(want), static_cast<long>(got), __LINE__)

void testIpv4()
{
    EXPECT("best effort", 0x00, dscp::ipv4Tos(0));
    EXPECT("EF 46", 0xB8, dscp::ipv4Tos(46));
    EXPECT("CS6 48", 0xC0, dscp::ipv4Tos(48));
    EXPECT("all six bits", 0xFC, dscp::ipv4Tos(63));
    EXPECT("six bits only", 0x00, dscp::ipv4Tos(64));
}

void testIpv6()
{
    uint8_t ip[2] = {0x60, 0x00};
    dscp::markIpv6(ip, 0);
    EXPECT("best effort byte 0", 0x60, ip[0]);
    EXPECT("best effort byte 1", 0x00, ip[1]);

    dscp::markIpv6(ip, 46);
    EXPECT("EF traffic class high", 0x6B, ip[0]);
    EXPECT("EF traffic class low", 0x80, ip[1]);

    dscp::markIpv6(ip, 48);
    EXPECT("CS6 traffic class high", 0x6C, ip[0]);
    EXPECT("CS6 traffic class low", 0x00, ip[1]);

    ip[0] = 0x60;
    ip[1] = 0x05; /* flow label low nibble */
    dscp::markIpv6(ip, 46);
    EXPECT("flow label kept", 0x85, ip[1]);
}

} // namespace

int main()
{
    testIpv4();
    testIpv6();
    std::printf("%d checks, %d failed\n", gChecks, gFailed);
    return gFailed == 0 ? 0 : 1;
}
