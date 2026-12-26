/* Watchdog for the GPS task. The GPS task can block on a non-recursive mutex
 * inside the upstream-to-GPS handover and never return. The box keeps serving
 * stratum 3, and `fix` and `satellites` keep their last values, so every
 * surface says healthy. */

/* A watchdog inside the GPS task cannot catch the task blocking, which is the
 * failure that matters. The task beats; anything else checks. */

/* A heartbeat that stops means the task is gone, and the only recovery from
 * outside is a reboot. Plain counters in, a verdict out, so the host test can
 * state the thresholds (test/watchdog_test.cpp). */
#pragma once

#include <cstdint>

namespace watchdog {

/* A loop pass must happen far more often than this, even during a baud scan:
 * the longest blocking path in the task is a receiver re-configuration of a few
 * seconds. */
constexpr int64_t kLogAfterUs    = 30000000;  /* 30 s: say so, and dump tasks */
constexpr int64_t kRebootAfterUs = 120000000; /* 120 s: the task is not coming back */
/* Before the first beat, allow for the task start and the boot sequence. */
constexpr int64_t kStartupGraceUs = 180000000;

struct Verdict {
    bool    stuck  = false; /* the heartbeat has stopped */
    bool    log    = false; /* log once when it first stops */
    bool    reboot = false; /* long enough that only a restart recovers it */
    int64_t silentUs = 0;   /* since the last beat, or since boot before one */
};

/* Call from the GPS task's loop. */
void heartbeat();

/* Call from any other task that runs often. Restarts the box when the heartbeat
 * has stopped for kRebootAfterUs. */
void check(int64_t nowUs);

/* How long the heartbeat has been still, in microseconds; 0 while it moves. */
int64_t stuckUs();

/* `nowUs` is monotonic. `beats` is the task's counter. */
inline Verdict judge(uint32_t beats, uint32_t lastBeats, int64_t nowUs, int64_t lastChangeUs,
                     bool logged)
{
    Verdict v;
    if (beats == 0) {
        /* No beat yet: a task that has not started, or has never run its loop. */
        v.silentUs = nowUs;
        if (nowUs > kStartupGraceUs) {
            v.stuck  = true;
            v.log    = !logged;
            v.reboot = nowUs > kStartupGraceUs + kRebootAfterUs;
        }
        return v;
    }
    if (beats != lastBeats) {
        return v;
    }
    v.silentUs = nowUs - lastChangeUs;
    if (v.silentUs > kLogAfterUs) {
        v.stuck = true;
        v.log   = !logged;
    }
    v.reboot = v.silentUs > kRebootAfterUs;
    return v;
}

}  // namespace watchdog
