#pragma once
#include <cstdint>
namespace dscp {
inline uint8_t ipv4Tos(uint8_t v) { return static_cast<uint8_t>((v & 63) << 2); }
inline void markIpv6(uint8_t *ip, uint8_t v) { uint8_t tc = ipv4Tos(v); ip[0] = static_cast<uint8_t>((6u << 4) | (tc >> 4)); ip[1] = static_cast<uint8_t>((ip[1] & 0x0f) | ((tc & 0x0f) << 4)); }
}
