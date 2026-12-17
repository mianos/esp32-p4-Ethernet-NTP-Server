/* UBX-MGA-INI-TIME_UTC: the host's UTC offered to the receiver as a starting
 * point after a cold or warm start. The receiver still gets its own time from
 * the satellites; this only narrows the search for them.
 *
 * Class 0x13, id 0x40, payload type 0x10, 24 bytes, from the u-blox M8
 * protocol description. Plain values only, so time_aid_test.cpp can exercise
 * the builder on a host. */
#pragma once

#include <cstddef>
#include <cstdint>
#include <cstring>
#include <ctime>

#include "app/text.h"

namespace time_aid {

constexpr uint8_t     kClass        = 0x13;
constexpr uint8_t     kId           = 0x40;
constexpr uint8_t     kTypeUtc      = 0x10;
constexpr std::size_t kPayloadBytes = 24;

/* The aid comes from the system clock after an upstream sync. One second
 * covers the SNTP path, the UART transfer and the receiver's receipt delay.
 * Claiming less than we know would be worse than a coarse aid. */
constexpr uint16_t kAccuracyS = 1;

/* 0x80 means the number of leap seconds is unknown, as the u-blox examples
 * send it. NAV-TIMELS has not arrived yet, so there is nothing to claim. */
constexpr uint8_t kLeapUnknown = 0x80;

/* Earlier than any clock this box can produce. A host that has not synced
 * carries 1970, and aiding the receiver with that would make it worse. */
constexpr time_t kPlausibleEpochS = 1577836800; /* 2020-01-01 UTC */

/* Build the 24-byte payload for a UTC instant. `nanosecond` is the offset
 * into the second. False, leaving `out` untouched, when the instant cannot
 * be represented in the message. */
inline bool buildUtc(time_t utc, uint32_t nanosecond, uint8_t *out)
{
    if (out == nullptr || nanosecond >= 1000000000u) {
        return false;
    }
    struct tm tm = {};
    if (gmtime_r(&utc, &tm) == nullptr) {
        return false;
    }
    const unsigned year = static_cast<unsigned>(tm.tm_year + 1900);
    if (year < 1980 || year > 65535 || tm.tm_mon < 0 || tm.tm_mon > 11) {
        return false;
    }
    std::uint8_t payload[kPayloadBytes] = {};
    payload[0] = kTypeUtc;
    payload[1] = 0; /* version */
    payload[2] = 0; /* ref: no EXTINT pulse, the time is on receipt */
    payload[3] = kLeapUnknown;
    text::putLe(payload + 4, static_cast<uint16_t>(year));
    payload[6]  = static_cast<uint8_t>(tm.tm_mon + 1);
    payload[7]  = static_cast<uint8_t>(tm.tm_mday);
    payload[8]  = static_cast<uint8_t>(tm.tm_hour);
    payload[9]  = static_cast<uint8_t>(tm.tm_min);
    payload[10] = static_cast<uint8_t>(tm.tm_sec);
    /* 11 reserved1; 12-15 ns; 16-17 tAccS; 18-19 reserved2; 20-23 tAccNs. */
    text::putLe(payload + 12, nanosecond);
    text::putLe(payload + 16, kAccuracyS);
    text::putLe(payload + 20, static_cast<uint32_t>(0));
    std::memcpy(out, payload, kPayloadBytes);
    return true;
}

} // namespace time_aid
