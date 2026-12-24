#pragma once
#include <cstdint>
namespace leap { inline uint8_t taiMinusUtc(int gpsMinusUtc) { return static_cast<uint8_t>(gpsMinusUtc + 19); } }
