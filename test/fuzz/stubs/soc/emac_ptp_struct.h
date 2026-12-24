#pragma once
#include <cstdint>
struct {
    struct { volatile uint32_t ts_sub_seconds; } sys_nanosec;
    struct { volatile uint32_t ts_second; } sys_seconds;
} inline EMAC_PTP;
