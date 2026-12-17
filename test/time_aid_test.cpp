/* Host tests for the UBX-MGA-INI-TIME_UTC payload: the fields of a known
 * instant, and the inputs the receiver should never see.
 *
 *     ./test/run.sh
 */
#include <cstdio>
#include <cstring>

#include "gps/time_aid.h"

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

void testKnownInstant()
{
    /* 2023-11-14 22:13:20 UTC. */
    const time_t utc = 1700000000;
    uint8_t      out[time_aid::kPayloadBytes];
    std::memset(out, 0xA5, sizeof(out));
    EXPECT("builds", 1, time_aid::buildUtc(utc, 123456789, out));
    EXPECT("type UTC", 0x10, out[0]);
    EXPECT("version", 0, out[1]);
    EXPECT("ref", 0, out[2]);
    EXPECT("leap unknown", 0x80, out[3]);
    EXPECT("year low", 0xE7, out[4]); /* 2023 */
    EXPECT("year high", 0x07, out[5]);
    EXPECT("month", 11, out[6]);
    EXPECT("day", 14, out[7]);
    EXPECT("hour", 22, out[8]);
    EXPECT("minute", 13, out[9]);
    EXPECT("second", 20, out[10]);
    EXPECT("reserved1", 0, out[11]);
    EXPECT("ns byte 0", 0x15, out[12]);
    EXPECT("ns byte 1", 0xCD, out[13]);
    EXPECT("ns byte 2", 0x5B, out[14]);
    EXPECT("ns byte 3", 0x07, out[15]);
    EXPECT("accuracy seconds", 1, out[16]);
    EXPECT("accuracy seconds high", 0, out[17]);
    EXPECT("reserved2 a", 0, out[18]);
    EXPECT("reserved2 b", 0, out[19]);
    EXPECT("accuracy ns", 0, out[20]);
    EXPECT("accuracy ns high", 0, out[23]);
}

void testRejections()
{
    uint8_t out[time_aid::kPayloadBytes];
    std::memset(out, 0xA5, sizeof(out));
    EXPECT("ns above one second", 0, time_aid::buildUtc(1700000000, 1000000000u, out));
    EXPECT("untouched on ns", 0xA5, out[0]);
    EXPECT("null output", 0, time_aid::buildUtc(1700000000, 0, nullptr));
    std::memset(out, 0xA5, sizeof(out));
    EXPECT("year before 1980", 0, time_aid::buildUtc(0, 0, out));
    EXPECT("untouched on year", 0xA5, out[0]);
    EXPECT("plausible epoch is 2020", 1577836800, time_aid::kPlausibleEpochS);
}

void testLeapDay()
{
    /* 2024-02-29 12:00:00 UTC. */
    uint8_t out[time_aid::kPayloadBytes];
    EXPECT("leap day builds", 1, time_aid::buildUtc(1709208000, 0, out));
    EXPECT("leap year", 2024, static_cast<unsigned>(out[4]) | (static_cast<unsigned>(out[5]) << 8));
    EXPECT("leap month", 2, out[6]);
    EXPECT("leap day", 29, out[7]);
    EXPECT("leap hour", 12, out[8]);
}

} // namespace

int main()
{
    testKnownInstant();
    testRejections();
    testLeapDay();
    std::printf("%d checks, %d failed\n", gChecks, gFailed);
    return gFailed == 0 ? 0 : 1;
}
