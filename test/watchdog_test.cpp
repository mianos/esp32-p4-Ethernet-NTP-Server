/* Host tests for the GPS task supervisor: when a stopped heartbeat is logged,
 * and when it is worth a reboot.
 *
 * The failure these thresholds exist for is in docs/outage-test.md: the GPS
 * task blocked on a non-recursive mutex and never came back, and the box served
 * the upstream at stratum 3 for seven hours.
 *
 *     ./test/run.sh
 */
#include <cstdio>

#include "app/watchdog.h"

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

void testHealthy()
{
    /* Beats moving: nothing to say, nothing to do. */
    const watchdog::Verdict v = watchdog::judge(50, 49, 60000000, 59000000, false);
    EXPECT("healthy is not stuck", 0, v.stuck);
    EXPECT("healthy does not log", 0, v.log);
    EXPECT("healthy does not reboot", 0, v.reboot);
}

void testFirstLog()
{
    /* Still beating stops, 31 s in: log once. */
    const watchdog::Verdict v =
        watchdog::judge(7, 7, 60000000, 60000000 - 31000000, false);
    EXPECT("31 s silent is stuck", 1, v.stuck);
    EXPECT("31 s silent logs", 1, v.log);
    EXPECT("31 s silent does not reboot", 0, v.reboot);
    EXPECT("silence is reported", 31, v.silentUs / 1000000);

    /* Logged already: no second line until it recovers and stops again. */
    const watchdog::Verdict again =
        watchdog::judge(7, 7, 60000000, 60000000 - 31000000, true);
    EXPECT("logged once only", 0, again.log);
}

void testReboot()
{
    const watchdog::Verdict v =
        watchdog::judge(3, 3, 200000000, 200000000 - 121000000, true);
    EXPECT("121 s silent reboots", 1, v.reboot);
    EXPECT("121 s silent is stuck", 1, v.stuck);
    /* Just under the line. */
    EXPECT("119 s silent does not reboot", 0,
           watchdog::judge(3, 3, 200000000, 200000000 - 119000000, true).reboot);
}

void testNeverStarted()
{
    /* No beat at all: the task may still be starting. */
    EXPECT("no beat early is not stuck", 0, watchdog::judge(0, 0, 30000000, 0, false).stuck);
    /* Past the grace, it is a task that never ran. */
    const watchdog::Verdict v = watchdog::judge(0, 0, 200000000, 0, false);
    EXPECT("no beat after the grace is stuck", 1, v.stuck);
    EXPECT("no beat after the grace logs", 1, v.log);
}

}  // namespace

int main()
{
    testHealthy();
    testFirstLog();
    testReboot();
    testNeverStarted();

    std::printf("%d checks, %d failed\n", gChecks, gFailed);
    return gFailed == 0 ? 0 : 1;
}
