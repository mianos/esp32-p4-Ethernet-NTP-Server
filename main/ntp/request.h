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

/* A client-mode (3) request of version 1 through 4 and at least 48 bytes.
 * Versions 1 and 2 share the 48-byte header and are legacy NTP/SNTP clients,
 * so they are answered in the request's version instead of being rejected.
 * Version 1 in any other mode stays in the legacy bucket: the common case is
 * the reserved mode 0 (0x08), whose client stack never set a client mode.
 * Other versions outside 1-4 are bad versions, and a non-client mode in
 * versions 2-4 is a wrong mode. Mode 6 is handled before this. */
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
