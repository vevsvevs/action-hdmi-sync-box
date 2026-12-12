#pragma once

#include <cstdint>

namespace esphome::syncbox {

// The target and error are both in quarters of one 8-bit RGB code.
inline uint8_t dither_strip_quarters(uint16_t target, int8_t &error) {
  const int value = target + error;
  const int level = (value + 2) / 4;
  error = static_cast<int8_t>(value - level * 4);
  return static_cast<uint8_t>(level);
}

}  // namespace esphome::syncbox
