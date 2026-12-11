/* CFG-TMODE2 (0x06 0x3D): what the receiver should do with the pulse's
 * position, and the 28 bytes that ask for it.
 *
 * Three things can be asked for: survey the position, hold one, or stop
 * holding. A hold needs a position and there are two sources -- the mean the
 * survey measured, which lives in RAM, and the hold NVS kept across reboots --
 * and the mean wins where both exist because it is the fresh measurement. With
 * neither, the request is mode 0: a receiver asked to hold a position it was
 * never given is what left the clock 10 ms out once.
 *
 * build() answers what was actually asked for, not what the command hoped to
 * do. cmd == kFixed with nothing to lock comes back as mode 0, so the caller
 * records a moving receiver rather than a hold it never sent -- recording the
 * command left m_tmode at 2 and m_holdWanted at true with no position behind
 * either, which the hold-assert step and the dispersion rule both believe.
 *
 * The offsets are the message's: mode, then the ECEF position at 4 in
 * centimetres, the accuracy at 16, and the survey's limits at 20 (minimum
 * duration, s) and 24 (accuracy limit). The flags stay zero: ECEF, not LLA.
 * The trailing reserved bytes are not sent; the receiver accepts the shorter
 * frame.
 *
 * Both accuracy figures go out as the plain millimetre number, as they always
 * have. u-blox publishes these two fields in 0.1 mm, so if that reading is
 * right they understate the error tenfold: left alone here to keep this a
 * refactor, and called out because it is a metrology decision rather than a
 * formatting one.
 *
 * Plain values, no ESP-IDF and no state, so test/time_mode_test.cpp can check
 * the bytes on a host. The caller owns the members and the wire. */
#pragma once

#include <cstdint>

#include "app/text.h"
#include "gps/isqrt.h"

namespace time_mode {

constexpr int kPayload = 28;

/* m_svinCmd's values, as requestSurvey() and requestFixPosition() set them. A
 * stop is 2, which is no mode of its own: it comes out as mode 0. */
constexpr uint8_t kSurvey = 1;
constexpr uint8_t kStop   = 2;
constexpr uint8_t kFixed  = 3;

struct Inputs {
    uint8_t  cmd           = 0;
    bool     haveMean      = false;
    int32_t  mean[3]       = {};     /* ECEF cm, as TIM-SVIN reported it */
    uint32_t meanVarMm2    = 0;      /* that mean's variance, mm^2 */
    bool     haveStoredFix = false;  /* NVS holds a position worth holding */
    int32_t  fixedMean[3]  = {};     /* ECEF cm */
    uint32_t fixedAccMm    = 0;
    uint32_t durS          = 0;      /* survey-in's minimum duration */
    uint32_t accLimitMm    = 0;      /* survey-in's accuracy limit */
};

/* What went out, for the caller to record and report. */
struct Request {
    uint8_t  payload[kPayload] = {};
    uint8_t  mode              = 0;      /* 0 moving, 1 surveying, 2 fixed */
    bool     held              = false;  /* a position went out */
    bool     fromMean          = false;  /* ...and it was the survey's, not NVS's */
    int32_t  ecef[3]           = {};     /* ...this position, cm */
    uint32_t accMm             = 0;      /* ...its accuracy, mm */
    uint32_t minDurS           = 0;
    uint32_t accLimitMm        = 0;
};

inline Request build(const Inputs &in)
{
    Request req;
    if (in.cmd == kSurvey) {
        req.mode       = 1;
        req.minDurS    = in.durS;
        req.accLimitMm = in.accLimitMm;
    } else if (in.cmd == kFixed && (in.haveMean || in.haveStoredFix)) {
        req.mode     = 2;
        req.held     = true;
        req.fromMean = in.haveMean;
        /* mm, from the variance: sending the variance as an accuracy put a
         * 2.6 m position into the receiver as 6.7 km. */
        req.accMm = in.haveMean ? isqrt(in.meanVarMm2) : in.fixedAccMm;
        for (int i = 0; i < 3; ++i) {
            req.ecef[i] = in.haveMean ? in.mean[i] : in.fixedMean[i];
        }
    }
    req.payload[0] = req.mode;
    for (int i = 0; i < 3; ++i) {
        text::putLe(req.payload + 4 + 4 * i, req.ecef[i]);
    }
    text::putLe(req.payload + 16, req.accMm);
    text::putLe(req.payload + 20, req.minDurS);
    text::putLe(req.payload + 24, req.accLimitMm);
    return req;
}

}  // namespace time_mode
