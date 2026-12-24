#pragma once

/* Core 1 runs the PPS interrupt and the NTP responder. Keeping the responder
 * off the HTTP/lwIP core removes the management tail from its replies. The
 * other tasks and their driver interrupts run on core 0 (an interrupt belongs
 * to the core that installs it). IDF still runs its tick, idle task and
 * flash-write IPC on core 1. */
namespace cores {
constexpr int kTiming = 1;
constexpr int kWork   = 0;
}  // namespace cores
