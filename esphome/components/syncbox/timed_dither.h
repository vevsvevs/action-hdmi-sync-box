#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace esphome::syncbox {

class TimedDither {
 public:
  uint8_t next(float target, float elapsed_us, float period_us) {
    // Error is measured in RGB code × microseconds. Even an unchanged code
    // contributes for the entire time the strip held it.
    const float limit = 2.0f * period_us;
    this->error_ = std::clamp(this->error_ + this->held_delta_ * elapsed_us, -limit, limit);
    const int lower = static_cast<int>(target);
    const int upper = lower + (target > lower);
    const int level = std::clamp(static_cast<int>(std::floor(target + this->error_ / period_us + 0.5f)),
                                 lower, upper);
    this->held_delta_ = target - level;
    return static_cast<uint8_t>(level);
  }

 private:
  float error_{0.0f};
  float held_delta_{0.0f};
};

}  // namespace esphome::syncbox
