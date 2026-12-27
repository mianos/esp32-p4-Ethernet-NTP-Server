/* Host tests for the PPS floor persistence gate: when a floor this boot measured
 * may replace the one in NVS.
 *
 * This compiles main/gps/floor_persist.h itself -- not a twin of it -- because
 * the gate's failure mode is silent: a boot on a slower path that saves its own
 * worse floor poisons every later boot's seed, and the time it costs is
 * microseconds that nothing on the board can see. That happened for real (a
 * reboot 400 ns worse overwrote the floor within a second), so the numbers here
 * are the ones from that bench run.
 *
 *     ./test/run.sh
 */
#include <cstdint>
#include <cstdio>

#include "gps/floor_persist.h"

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

/* The verified state of the board: NVS holds 2650 stamp / 4525 PHC, and a boot
 * that measures the same floors corroborated by every edge. */
floor_persist::Gate settled(int64_t seenStamp = 2650, int64_t seenPhc = 4525)
{
    floor_persist::Gate g;
    g.stampFloorNs = seenStamp;
    g.phcFloorNs   = seenPhc;
    g.savedStampNs = 2650;
    g.savedPhcNs   = 4525;
    g.stampBand    = 120;
    g.phcBand      = 140;
    g.edges        = 36000;
    return g;
}

bool due(const floor_persist::Gate &g)
{
    return floor_persist::judge(g).due();
}

/* Nothing in NVS yet: whatever this boot measures is worth saving, and this is
 * the path that seeds a fresh board. */
void testFirstWrite()
{
    floor_persist::Gate g;
    g.stampFloorNs = 2650;
    g.phcFloorNs   = 4525;
    g.stampBand    = floor_persist::kCorroborate;
    g.phcBand      = floor_persist::kCorroborate;
    g.edges        = floor_persist::kSettleEdges;
    const auto v   = floor_persist::judge(g);
    EXPECT("a fresh board saves both floors", 3, v.which);
    EXPECT("a fresh board is due now, not after the gap", true, v.due());
}

/* The regression that started this: the same floors, steady. Nothing to write,
 * however long the boot runs. */
void testSteady()
{
    EXPECT("the same floor is not written again", false, due(settled()));
    EXPECT("a floor 25 ns worse is not written", false, due(settled(2675, 4550)));
    EXPECT("a floor 400 ns worse is not written", false, due(settled(3050, 4925)));
    /* The PHC alone walking backwards must not save either. */
    EXPECT("a worse PHC floor alone is not written", false, due(settled(2650, 4900)));
}

/* Only a real improvement: the floor is a running minimum, so without the
 * epsilon a nanosecond found at any hour would rewrite NVS for nothing. */
void testImprovement()
{
    EXPECT("50 ns better is the threshold", true, due(settled(2600, 4525)));
    EXPECT("49 ns better is not", false, due(settled(2601, 4525)));
    EXPECT("51 ns better is", true, due(settled(2599, 4525)));
    EXPECT("a much better floor is", true, due(settled(2100, 4000)));

    /* Which floor justified it, so a log can say which path moved. */
    EXPECT("the stamp alone sets the stamp bit", floor_persist::kStamp,
           floor_persist::judge(settled(2600, 4525)).which);
    EXPECT("the PHC alone sets the PHC bit", floor_persist::kPhc,
           floor_persist::judge(settled(2650, 4475)).which);
    EXPECT("both moved sets both bits", 3, floor_persist::judge(settled(2600, 4475)).which);
}

/* A boot has to have measured the path before it may replace the seed: the seed
 * came from NVS, and thirty edges is where a boot's own floor starts to mean
 * something. */
void testSettle()
{
    auto g    = settled(2600, 4475);
    g.edges   = floor_persist::kSettleEdges - 1;
    EXPECT("29 edges is too early to write", false, due(g));
    g.edges = floor_persist::kSettleEdges;
    EXPECT("30 edges is enough", true, due(g));

    /* A floor no other edge agrees with is one lucky capture, not a path. */
    auto band       = settled(2600, 4475);
    band.stampBand  = floor_persist::kCorroborate - 1;
    EXPECT("2 corroborating edges holds back only the stamp bit",
           floor_persist::kPhc, floor_persist::judge(band).which);
    band.stampBand  = floor_persist::kCorroborate;
    EXPECT("3 corroborating edges is enough", true, due(band));
    band.phcBand    = floor_persist::kCorroborate - 1;
    EXPECT("an uncorroborated PHC floor holds back only the PHC bit",
           floor_persist::kStamp, floor_persist::judge(band).which);
    band.phcBand = 0;
    EXPECT("no edge near the PHC floor holds back only the PHC bit",
           floor_persist::kStamp, floor_persist::judge(band).which);
}

/* Nothing measured, or a write already running: the gate stays shut, and a
 * second write cannot be started on top of the first. */
void testNotReady()
{
    auto zero      = settled(2600, 4475);
    zero.stampFloorNs = 0;
    EXPECT("no stamp floor holds back only the stamp bit",
           floor_persist::kPhc, floor_persist::judge(zero).which);

    auto zeroPhc   = settled(2600, 4475);
    zeroPhc.phcFloorNs = 0;
    EXPECT("no PHC floor holds back only the PHC bit",
           floor_persist::kStamp, floor_persist::judge(zeroPhc).which);

    auto busy  = settled(2600, 4475);
    busy.inFlight = true;
    EXPECT("a write in flight blocks another", false, due(busy));
}

/* One write every ten minutes at most: a path still walking down is bounded, and
 * ten minutes still passes a real change on promptly. */
void testGap()
{
    auto g        = settled(2100, 4000);
    g.wroteBefore = true;
    g.sinceSaveUs = floor_persist::kGapUs - 1;
    EXPECT("just inside the gap is not written", false, due(g));
    g.sinceSaveUs = floor_persist::kGapUs;
    EXPECT("the gap elapsed is written", true, due(g));
    /* No write yet, so there is no gap to respect. */
    g.wroteBefore = false;
    g.sinceSaveUs = 0;
    EXPECT("no previous write means no wait", true, due(g));
}

/* A missing key reads back as zero, so a floor with nothing to improve on is
 * worth writing at once, on its own if the other key is present. */
void testMissingKey()
{
    auto g       = settled(2650, 4525);
    g.savedPhcNs = 0;
    EXPECT("a missing PHC key is worth writing", floor_persist::kPhc,
           floor_persist::judge(g).which);

    auto both         = settled(2675, 4550);
    both.savedStampNs = 0;
    both.savedPhcNs   = 0;
    EXPECT("both keys missing writes both floors", 3, floor_persist::judge(both).which);
}

/* A saved floor far above what this boot corroborates is stale, not better: the
 * path moved. Without this the seed biased every stamp of every later boot, and
 * the only signal was a warning. */
void testStale()
{
    EXPECT("a floor above the seed is not stale on its own", 0,
           floor_persist::stale(2650, 2600));
    EXPECT("a rise past kStaleNs is stale", 1, floor_persist::stale(3200, 2600));
    EXPECT("a lower floor is an improvement, not stale", 0, floor_persist::stale(2500, 2600));
    EXPECT("no saved floor cannot be stale", 0, floor_persist::stale(3200, 0));
    EXPECT("an unmeasured floor is not stale", 0, floor_persist::stale(0, 2600));
}

} // namespace

int main()
{
    testFirstWrite();
    testSteady();
    testImprovement();
    testSettle();
    testNotReady();
    testGap();
    testMissingKey();
    testStale();

    std::printf("%d checks, %d failed\n", gChecks, gFailed);
    return gFailed == 0 ? 0 : 1;
}
