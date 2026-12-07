/* Host tests for the CFG-TMODE2 the survey command sends: which mode, which
 * position it carries, and the bytes at the offsets the receiver reads.
 *
 * These compile main/gps/time_mode.h itself -- not a twin of it -- because the
 * cases here are the ones this box has actually been through: the survey's mean
 * in ECEF centimetres with its variance in mm^2, a position adopted from NVS
 * after a reboot, and a "fix" asked for when there is neither. The last one
 * used to send mode 0 to the receiver and record a hold of (0,0,0) anyway; the
 * hold-assert step reads that record, so the bytes and the mode have to agree.
 *
 *     ./test/run.sh
 */
#include <cstdint>
#include <cstdio>

#include "gps/time_mode.h"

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

/* Bytes at `off`, through the same reader the UBX parser uses. */
uint32_t u32(const time_mode::Request &req, int off)
{
    return text::getLe<uint32_t>(req.payload + off);
}

int32_t i32(const time_mode::Request &req, int off)
{
    return text::getLe<int32_t>(req.payload + off);
}

/* The record this box carries: a survey mean in ECEF centimetres, with the
 * variance (mm^2) a legacy record kept where the accuracy goes -- 6762477 is
 * 2600 mm, 2.6 m. */
time_mode::Inputs surveyed()
{
    time_mode::Inputs in;
    in.haveMean   = true;
    in.mean[0]    = -464289925;
    in.mean[1]    = 255243016;
    in.mean[2]    = -353910813;
    in.meanVarMm2 = 6762477;
    in.durS       = 28800;
    in.accLimitMm = 3000;
    return in;
}

void testSurvey()
{
    time_mode::Inputs in         = surveyed();
    in.cmd                       = time_mode::kSurvey;
    const time_mode::Request req = time_mode::build(in);

    EXPECT("survey-in mode", 1, req.mode);
    EXPECT("survey-in mode byte", 1, req.payload[0]);
    EXPECT("survey-in holds nothing", false, req.held);
    EXPECT("eight hours at offset 20", 28800, u32(req, 20));
    EXPECT("limit at offset 24", 3000, u32(req, 24));
    /* A survey has no position to carry and no accuracy of its own to state. */
    EXPECT("survey-in sends no position", 0, i32(req, 4));
    EXPECT("survey-in sends no position z", 0, i32(req, 12));
    EXPECT("survey-in states no accuracy", 0, u32(req, 16));
    /* Reserved bytes between the mode and the position. */
    EXPECT("reserved byte 1", 0, req.payload[1]);
    EXPECT("reserved byte 3", 0, req.payload[3]);
}

void testFixedFromMean()
{
    time_mode::Inputs in         = surveyed();
    in.cmd                       = time_mode::kFixed;
    const time_mode::Request req = time_mode::build(in);

    EXPECT("fixed mode", 2, req.mode);
    EXPECT("fixed mode byte", 2, req.payload[0]);
    EXPECT("fixed holds a position", true, req.held);
    EXPECT("fixed came from the mean", true, req.fromMean);
    /* Centimetres, as TIM-SVIN reports them: a cm value sent as mm would put
     * the receiver 10x out. */
    EXPECT("position x at offset 4", -464289925, i32(req, 4));
    EXPECT("position y at offset 8", 255243016, i32(req, 8));
    EXPECT("position z at offset 12", -353910813, i32(req, 12));
    /* The variance is mm^2 and the field is mm: 6762477 must not go out. */
    EXPECT("accuracy at offset 16 is the root", 2600, u32(req, 16));
    EXPECT("accuracy reported", 2600, req.accMm);
    EXPECT("fixed sends no survey duration", 0, u32(req, 20));
    EXPECT("fixed sends no survey limit", 0, u32(req, 24));
    /* What the operator is told. */
    EXPECT("reported x", -464289925, req.ecef[0]);
    EXPECT("reported z", -353910813, req.ecef[2]);
}

void testFixedFromStoredHold()
{
    /* After a reboot the mean is gone and the hold comes from NVS. */
    time_mode::Inputs in         = surveyed();
    in.cmd                       = time_mode::kFixed;
    in.haveMean                  = false;
    in.haveStoredFix             = true;
    in.fixedMean[0]              = -464289900;
    in.fixedMean[1]              = 255243000;
    in.fixedMean[2]              = -353910800;
    in.fixedAccMm                = 7000;
    const time_mode::Request req = time_mode::build(in);

    EXPECT("stored mode", 2, req.mode);
    EXPECT("stored holds a position", true, req.held);
    EXPECT("stored did not come from the mean", false, req.fromMean);
    EXPECT("stored x", -464289900, i32(req, 4));
    EXPECT("stored z", -353910800, i32(req, 12));
    /* NVS keeps the accuracy in mm, so it goes out as it is. */
    EXPECT("stored accuracy", 7000, u32(req, 16));
    EXPECT("stored reported accuracy", 7000, req.accMm);
}

void testMeanWinsOverStored()
{
    /* Both available: the mean is this boot's measurement, so it wins. */
    time_mode::Inputs in         = surveyed();
    in.cmd                       = time_mode::kFixed;
    in.haveStoredFix             = true;
    in.fixedMean[0]              = 1;
    in.fixedAccMm                = 7000;
    const time_mode::Request req = time_mode::build(in);

    EXPECT("mean wins", true, req.fromMean);
    EXPECT("mean's position wins", -464289925, i32(req, 4));
    EXPECT("mean's accuracy wins", 2600, u32(req, 16));
}

void testNothingToLock()
{
    /* "Fix" with no mean and no stored hold: mode 0, and nothing recorded as
     * held, because nothing was. */
    time_mode::Inputs in;
    in.cmd                       = time_mode::kFixed;
    const time_mode::Request req = time_mode::build(in);

    EXPECT("nothing to lock is moving", 0, req.mode);
    EXPECT("nothing to lock sends mode 0", 0, req.payload[0]);
    EXPECT("nothing to lock holds nothing", false, req.held);
    EXPECT("nothing to lock sends no position", 0, i32(req, 4));
    EXPECT("nothing to lock states no accuracy", 0, u32(req, 16));
}

void testStop()
{
    time_mode::Inputs in         = surveyed();
    in.cmd                       = time_mode::kStop;
    const time_mode::Request req = time_mode::build(in);

    EXPECT("stop is mode 0", 0, req.mode);
    EXPECT("stop holds nothing", false, req.held);
    EXPECT("stop sends no position", 0, i32(req, 4));
    /* Even with a mean in hand: a stop is a stop. */
    EXPECT("stop states no accuracy", 0, u32(req, 16));
    EXPECT("stop sends no duration", 0, u32(req, 20));
}

void testVarianceTrap()
{
    /* The field takes the root of the variance: 9000000 mm^2 is 3000 mm of
     * accuracy, and a variance passed through as if it were millimetres reads
     * as a position 3000 m out. */
    time_mode::Inputs in         = surveyed();
    in.cmd                       = time_mode::kFixed;
    in.meanVarMm2                = 9000000;
    const time_mode::Request req = time_mode::build(in);
    EXPECT("9000000 mm^2 is 3000 mm", 3000, u32(req, 16));

    time_mode::Inputs tight = surveyed();
    tight.cmd               = time_mode::kFixed;
    tight.meanVarMm2        = 3025; /* (55 mm)^2 */
    const time_mode::Request t = time_mode::build(tight);
    EXPECT("3025 mm^2 is 55 mm", 55, u32(t, 16));

    /* A survey that has not converged reports no variance yet. */
    time_mode::Inputs fresh     = surveyed();
    fresh.cmd                   = time_mode::kFixed;
    fresh.meanVarMm2            = 0;
    const time_mode::Request f  = time_mode::build(fresh);
    EXPECT("no variance is no accuracy", 0, u32(f, 16));
}

}  // namespace

int main()
{
    testSurvey();
    testFixedFromMean();
    testFixedFromStoredHold();
    testMeanWinsOverStored();
    testNothingToLock();
    testStop();
    testVarianceTrap();

    if (gFailed == 0) {
        std::printf("time_mode: %d checks passed\n", gChecks);
        return 0;
    }
    std::printf("time_mode: %d of %d checks failed\n", gFailed, gChecks);
    return 1;
}
