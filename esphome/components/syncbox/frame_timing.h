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
    if (this->update_time_(now) && this->elapsed_ >= 2000U)
      this->record_period_(this->elapsed_);
  }

  void observe_udp(uint32_t now, uint32_t packets) {
    if (!this->update_time_(now)) {
      this->udp_window_start_ = now;
      return;
    }
    // Socket reads can bunch or split arrivals. Use throughput across several
    // frames, keeping the count even when only the last packet is rendered.
    this->udp_window_packets_ += packets;
    const uint32_t span = now - this->udp_window_start_;
    if (span < UDP_WINDOW_US)
      return;
    this->record_period_((span + this->udp_window_packets_ / 2U) / this->udp_window_packets_);
    this->udp_window_start_ = now;
    this->udp_window_packets_ = 0;
  }

  uint32_t period() const { return this->period_; }

  float smoothing_weight_ms(float time_constant_ms) const {
    if (time_constant_ms == 0.0f || !this->have_interval_)
      return 1.0f;
    return -expm1f(-static_cast<float>(this->elapsed_) / (time_constant_ms * 1000.0f));
  }

  // Used by configurations that still specify a fraction per typical frame.
  float new_frame_weight(float smoothing) const {
    if (smoothing == 0.0f || this->period_ == 0)
      return 1.0f;
    return 1.0f - powf(smoothing, static_cast<float>(this->elapsed_) / this->period_);
  }

 private:
  static constexpr uint32_t UDP_WINDOW_US = 200000U;

  bool update_time_(uint32_t now) {
    this->elapsed_ = now - this->last_;
    this->last_ = now;
    if (!this->started_ || this->elapsed_ > 1000000U) {
      this->started_ = true;
      this->have_interval_ = false;
      this->elapsed_ = this->period_ = 0;
      this->count_ = this->next_ = 0;
      this->udp_window_packets_ = 0;
      return false;
    }
    this->have_interval_ = true;
    return true;
  }

  void record_period_(uint32_t period) {
    this->intervals_[this->next_] = period;
    this->next_ = (this->next_ + 1U) % this->intervals_.size();
    this->count_ = std::min(this->count_ + 1U, this->intervals_.size());
    auto sorted = this->intervals_;
    std::sort(sorted.begin(), sorted.begin() + this->count_);
    this->period_ = (sorted[(this->count_ - 1U) / 2U] + sorted[this->count_ / 2U]) / 2U;
  }

  std::array<uint32_t, 5> intervals_{};
  size_t count_{0}, next_{0};
  uint32_t last_{0}, elapsed_{0}, period_{0};
  uint32_t udp_window_start_{0}, udp_window_packets_{0};
  bool started_{false}, have_interval_{false};
};

class SceneCutDetector {
 public:
  void reserve(size_t channels) { this->previous_.reserve(channels); }

  bool observe(const std::vector<float> &rgb, bool source_changed) {
    const size_t zones = rgb.size() / 3;
    const bool comparable = !source_changed && zones != 0 && rgb.size() == this->previous_.size();
    size_t changed_zones = 0;
    if (comparable) {
      for (size_t i = 0; i < zones * 3; i += 3) {
        const float delta = std::max({std::abs(rgb[i] - this->previous_[i]),
                                      std::abs(rgb[i + 1] - this->previous_[i + 1]),
                                      std::abs(rgb[i + 2] - this->previous_[i + 2])});
        changed_zones += delta >= CHANNEL_STEP;
      }
    }
    this->previous_ = rgb;
    // A cut affects at least 60% of the zones. A moving highlight usually
    // changes only the zones near its leading and trailing edges.
    return comparable && changed_zones * 5 >= zones * 3;
  }

 private:
  static constexpr float CHANNEL_STEP = 40.0f;  // Out of 255, before strip brightness.
  std::vector<float> previous_;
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
