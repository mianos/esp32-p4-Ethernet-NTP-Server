#pragma once
#include <cstdint>
struct {
    struct { uint32_t val; } dmastatus;
    struct { uint32_t val; } dmaoperation_mode;
    uint32_t dmatxcurrdesc;
} inline EMAC_DMA;
