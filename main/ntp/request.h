/*
 * Request acceptance for the NTP responder, kept as a pure value decision so
 * the host tests call the same rule the firmware uses.
 */
#pragma once

#include <cstdint>

namespace ntp_request {

constexpr int kHeaderBytes = 48;
constexpr uint8_t kModeClient = 3;

enum class ParseResult : uint8_t {
    Ok,
    Short,
    BadVersion,
    BadMode,
};

/* A client-mode (3) request of version 1-4 and at least 48 bytes.
 * Versions 1 and 2 share the 48-byte header and are legacy NTP/SNTP clients,
 * answered in the request's version. Version 1 in another mode stays in the
 * legacy bucket, the common case being the reserved mode 0 (0x08), whose stack
 * never set a client mode. Versions outside 1-4 are bad versions, a non-client
 * mode in versions 2-4 a wrong mode; mode 6 is handled before this. */
constexpr ParseResult classify(int len, uint8_t firstByte)
{
    if (len < kHeaderBytes) {
        return ParseResult::Short;
    }
    const uint8_t version = static_cast<uint8_t>((firstByte >> 3) & 0x07);
    const uint8_t mode    = static_cast<uint8_t>(firstByte & 0x07);
    if (version < 1 || version > 4) {
        return ParseResult::BadVersion;
    }
    if (mode != kModeClient) {
        return version == 1 ? ParseResult::BadVersion : ParseResult::BadMode;
    }
    return ParseResult::Ok;
}

}  // namespace ntp_request
