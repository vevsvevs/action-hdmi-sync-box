#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace esphome::syncbox {

class FrameCadence {
 public:
  void observe(uint32_t now) {
    this->elapsed_ = now - this->last_;
    this->last_ = now;
    if (!this->started_ || this->elapsed_ > 1000000U) {
      this->started_ = true;
      this->elapsed_ = this->period_ = 0;
      this->count_ = this->next_ = 0;
      return;
    }
    // Packets drained in one burst do not describe the sender's cadence.
    if (this->elapsed_ < 2000U)
      return;
    this->intervals_[this->next_] = this->elapsed_;
    this->next_ = (this->next_ + 1U) % this->intervals_.size();
    this->count_ = std::min(this->count_ + 1U, this->intervals_.size());
    auto sorted = this->intervals_;
    std::sort(sorted.begin(), sorted.begin() + this->count_);
    this->period_ = (sorted[(this->count_ - 1U) / 2U] + sorted[this->count_ / 2U]) / 2U;
  }

  uint32_t period() const { return this->period_; }

  float new_frame_weight(float smoothing) const {
    if (smoothing == 0.0f || this->period_ == 0)
      return 1.0f;
    return 1.0f - powf(smoothing, static_cast<float>(this->elapsed_) / this->period_);
  }

 private:
  std::array<uint32_t, 5> intervals_{};
  size_t count_{0}, next_{0};
  uint32_t last_{0}, elapsed_{0}, period_{0};
  bool started_{false};
};

// RGB targets retain eight fractional bits until the dither step.
class StripInterpolation {
 public:
  void reserve(size_t channels) {
    this->from_.reserve(channels);
    this->to_.reserve(channels);
  }

  void reset() {
    this->to_.clear();
    this->duration_ = 0;
  }

  void retarget(std::vector<uint16_t> &target, uint32_t now, uint32_t duration) {
    if (duration == 0 || target.size() != this->to_.size()) {
      this->duration_ = 0;
      this->to_.swap(target);
    } else if (target != this->to_) {
      const auto fraction = this->progress(now);
      this->from_.resize(target.size());
      for (size_t i = 0; i < target.size(); ++i)
        this->from_[i] = this->level(i, fraction);
      this->to_.swap(target);
      this->start_ = now;
      this->duration_ = duration;
    }
  }

  uint32_t progress(uint32_t now) {
    const uint32_t elapsed = now - this->start_;
    if (elapsed >= this->duration_) {
      this->duration_ = 0;
      return SCALE;
    }
    return elapsed * SCALE / this->duration_;
  }

  uint16_t level(size_t i, uint32_t fraction) const {
    if (fraction == SCALE)
      return this->to_[i];
    return (this->from_[i] * (SCALE - fraction) + this->to_[i] * fraction + SCALE / 2) / SCALE;
  }

  size_t size() const { return this->to_.size(); }

 private:
  static constexpr uint32_t SCALE = 4096;
  std::vector<uint16_t> from_, to_;
  uint32_t start_{0}, duration_{0};
};

}  // namespace esphome::syncbox
