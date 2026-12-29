/* Host tests for the 1588 counter read: the read-around rule, the ns
 * assembly, and the retry bound.
 *
 * This compiles main/ptp/phc_read.h itself -- not a twin of it -- and drives it
 * with a counter the test moves by hand. What matters here is the straddle,
 * which no host can produce from real registers: a read that lands either side
 * of a second boundary must be refused, and a block that never settles must
 * cost a bounded number of reads rather than spin inside the PPS handler.
 *
 *     ./test/run.sh
 */
#include <cstdint>
#include <cstdio>

#include "ptp/phc_read.h"

namespace {

int         gChecks = 0;
int         gFailed = 0;
constexpr int kStepNs = 40; /* The counter's real increment, per ptp.cpp. */

void expectEq(const char *what, long long want, long long got, int line)
{
    ++gChecks;
    if (want != got) {
        ++gFailed;
        std::printf("  FAIL %s:%d  %s: want %lld, got %lld\n", __FILE__, line, what, want, got);
    }
}

#define EXPECT(what, want, got) \
    expectEq((what), static_cast<long long>(want), static_cast<long long>(got), __LINE__)

/* A counter that advances only where the test says. Every accessor call is one
 * register read, and boundaryAt names the call at which the second wraps, so a
 * straddle is built by choosing that index. */
struct FakePhc {
    uint32_t sec        = 1700000000;
    uint32_t ns         = 0;
    int      calls      = 0;
    int      boundaryAt = -1;

    uint32_t seconds()
    {
        step();
        return sec;
    }

    uint32_t nanoseconds()
    {
        step();
        return ns;
    }

    void step()
    {
        if (calls == boundaryAt) {
            ns += kStepNs;
            if (ns >= 1000000000u) {
                ns  = 0;
                ++sec;
            }
        }
        ++calls;
    }
};

/* A block whose seconds move on every read, so no read is ever stable. */
struct MovingPhc {
    uint32_t sec   = 100;
    uint32_t ns    = 500;
    int      calls = 0;

    uint32_t seconds()
    {
        ++calls;
        return sec++;
    }

    uint32_t nanoseconds()
    {
        ++calls;
        return ns;
    }
};

/* Read 1: nothing moves, so one pass of three reads is the whole story. */
void testCleanRead()
{
    FakePhc phc;
    phc.ns = 123456800; /* A multiple of the 40 ns step. */
    const int64_t got = phc::readWithRetry(
        [&phc] { return phc.seconds(); }, [&phc] { return phc.nanoseconds(); });
    EXPECT("a clean read returns its own pair", phc::assembleNs(phc.sec, phc.ns), got);
    EXPECT("a clean read touched the counter three times", 3, phc.calls);
    EXPECT("a clean read keeps the nanoseconds", got % 1000000000LL, 123456800LL);
}

/* The boundary lands between the first seconds read and the sub-second read.
 * The pair straddles, so the read must be refused and taken again. */
void testStraddleBeforeNanoseconds()
{
    FakePhc phc;
    phc.ns         = 999999960; /* One step short of the wrap. */
    phc.boundaryAt = 1;
    const int64_t got = phc::readWithRetry(
        [&phc] { return phc.seconds(); }, [&phc] { return phc.nanoseconds(); });
    EXPECT("a straddle before the sub-second read retries", true, phc.calls > 3);
    EXPECT("a straddle before the sub-second read lands on the new second", 6, phc.calls);
    EXPECT("a straddle before the sub-second read is never a second early",
           phc.sec * 1000000000LL, got);
}

/* The boundary lands after the sub-second read. The pair that was read was
 * consistent, but the loop cannot know that, so it retries and lands clean. */
void testStraddleAfterNanoseconds()
{
    FakePhc phc;
    phc.ns         = 999999960;
    phc.boundaryAt = 2;
    const int64_t got = phc::readWithRetry(
        [&phc] { return phc.seconds(); }, [&phc] { return phc.nanoseconds(); });
    EXPECT("a straddle after the sub-second read retries", true, phc.calls > 3);
    EXPECT("a straddle after the sub-second read lands on the new second", 6, phc.calls);
    EXPECT("a straddle after the sub-second read is never a second early",
           phc.sec * 1000000000LL, got);
}

/* The boundary lands on the very first read, before anything is sampled. That
 * is harmless: the first read already sees the new second. */
void testBoundaryOnTheFirstRead()
{
    FakePhc phc;
    phc.ns         = 999999960;
    phc.boundaryAt = 0;
    const int64_t got = phc::readWithRetry(
        [&phc] { return phc.seconds(); }, [&phc] { return phc.nanoseconds(); });
    EXPECT("a boundary on the first read still takes three accesses", 3, phc.calls);
    EXPECT("a boundary on the first read returns the new second",
           phc.sec * 1000000000LL, got);
}

/* The seconds field wraps at 2^32, about 136 years from the epoch. */
void testSecondsFieldWrap()
{
    FakePhc phc;
    phc.sec        = 0xFFFFFFFFu;
    phc.ns         = 999999960;
    phc.boundaryAt = 1;
    const int64_t got = phc::readWithRetry(
        [&phc] { return phc.seconds(); }, [&phc] { return phc.nanoseconds(); });
    EXPECT("the seconds field wraps to zero", 0u, phc.sec);
    EXPECT("a read across the seconds wrap is zero", 0LL, got);
}

/* A block that never settles must cost kAttempts reads, not spin forever. */
void testBoundIsRespected()
{
    MovingPhc phc;
    const int64_t got = phc::readWithRetry(
        [&phc] { return phc.seconds(); }, [&phc] { return phc.nanoseconds(); });
    EXPECT("a block that never settles stops at the bound",
           phc::kAttempts * 3, phc.calls);
    EXPECT("a bounded read returns its last sample", phc::assembleNs(130, 500), got);
}

void testAssemble()
{
    EXPECT("the epoch reads zero", 0LL, phc::assembleNs(0, 0));
    EXPECT("a second and a fraction join", 1700000000999999960LL,
           phc::assembleNs(1700000000u, 999999960u));
    EXPECT("the largest seconds fit int64", 4294967295000000000LL,
           phc::assembleNs(0xFFFFFFFFu, 0u));
    EXPECT("the nanoseconds stay below a second", 41LL,
           phc::assembleNs(1, 41) % 1000000000LL);
}

void testStable()
{
    EXPECT("an unchanged second is stable", true, phc::stable(7, 7));
    EXPECT("a moved second is not", false, phc::stable(7, 8));
    EXPECT("a wrapped second is not", false, phc::stable(0xFFFFFFFFu, 0u));
}

} // namespace

int main()
{
    testCleanRead();
    testStraddleBeforeNanoseconds();
    testStraddleAfterNanoseconds();
    testBoundaryOnTheFirstRead();
    testSecondsFieldWrap();
    testBoundIsRespected();
    testAssemble();
    testStable();

    std::printf("%d checks, %d failed\n", gChecks, gFailed);
    return gFailed == 0 ? 0 : 1;
}