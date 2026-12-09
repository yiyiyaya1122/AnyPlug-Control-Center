#pragma once

#include <algorithm>
#include <cstdint>
#include <utility>

namespace rgi_gripper_cpp {

inline uint16_t u16(int x) { return static_cast<uint16_t>(x & 0xFFFF); }

inline int16_t to_s16(uint16_t u)
{
  u &= 0xFFFF;
  return static_cast<int16_t>(u);
}

inline uint16_t s16_to_u16(int s) { return static_cast<uint16_t>(static_cast<int16_t>(s)); }

inline std::pair<uint16_t, uint16_t> encode_abs_deg(int deg)
{
  int high = deg / 32768;
  int low = deg - high * 32768;

  if (high < -160) {
    high = -160;
    low = -32768;
  }
  if (high > 160) {
    high = 160;
    low = 32767;
  }
  low = std::clamp(low, -32768, 32767);

  return {s16_to_u16(low), s16_to_u16(high)};
}

inline int decode_abs_deg(uint16_t low_u16, uint16_t high_u16)
{
  int low = to_s16(low_u16);
  int high = to_s16(high_u16);
  return low + high * 32768;
}

}  // namespace rgi_gripper_cpp
