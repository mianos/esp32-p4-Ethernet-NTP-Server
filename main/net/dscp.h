/* The Differentiated Services Code Point in the IP header. IPv4 puts it in
 * the top six bits of the TOS byte, IPv6 in the top six bits of the Traffic
 * Class byte. ECN is the low two bits and is left at zero here. Plain values
 * only, so test/dscp_test.cpp can check the bit positions on a host. */
#pragma once

#include <cstdint>

namespace dscp {

constexpr uint8_t kMax = 63;

/* The IPv4 TOS byte for a DSCP value, ECN zero. */
inline uint8_t ipv4Tos(uint8_t value)
{
    return static_cast<uint8_t>((value & kMax) << 2);
}

/* Set the Traffic Class in an IPv6 header, keeping the version and the low
 * nibble of the flow label. The caller builds the frame, so the flow label is
 * zero, but the helper does not depend on that. */
inline void markIpv6(uint8_t *ip, uint8_t value)
{
    const uint8_t tc = ipv4Tos(value);
    ip[0]            = static_cast<uint8_t>((6u << 4) | (tc >> 4));
    ip[1]            = static_cast<uint8_t>((ip[1] & 0x0f) | ((tc & 0x0f) << 4));
}

} // namespace dscp
