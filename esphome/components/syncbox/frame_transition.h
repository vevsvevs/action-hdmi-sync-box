#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace esphome::syncbox {

class FrameCadence {
 public:
  static constexpr uint32_t MAX_PERIOD_US = 120000;

  explicit FrameCadence(uint32_t nominal_us) : nominal_us_(nominal_us), period_us_(nominal_us) {}

  void observe(uint32_t now_us) {
    const uint32_t elapsed = now_us - this->last_frame_us_;
    this->last_frame_us_ = now_us;
    if (!this->seen_frame_ || elapsed > 500000) {
      this->period_us_ = this->nominal_us_;
      this->measured_ = false;
    } else if (elapsed >= 2000) {
      const auto sample = std::min(elapsed, MAX_PERIOD_US);
      this->period_us_ = this->measured_ ? (3 * this->period_us_ + sample) / 4 : sample;
      this->measured_ = true;
    }
    this->seen_frame_ = true;
  }

  uint32_t period_us() const { return this->period_us_; }
  uint32_t transition_us(uint8_t percent) const { return this->period_us_ * percent / 100; }

 private:
  const uint32_t nominal_us_;
  uint32_t period_us_;
  uint32_t last_frame_us_{0};
  bool seen_frame_{false}, measured_{false};
};

// The filter gives each input frame a target. A separate linear ramp can
// present that target at the strip's own cadence, before integer quantization.
class FrameTransition {
 public:
  void setup(size_t channels) {
    this->target_.resize(channels);
    this->start_.resize(channels);
    this->output_.resize(channels);
  }

  void reset(const float *rgb, uint32_t now_us) {
    std::copy_n(rgb, this->target_.size(), this->target_.begin());
    this->duration_us_ = 0;
    this->last_sample_us_ = now_us;
    this->filter_pending_ = false;
  }

  bool needs_held_sample(uint32_t now_us, uint32_t period_us) const {
    return this->filter_pending_ && now_us - this->last_sample_us_ >= period_us;
  }

  void retarget(const float *rgb, uint32_t now_us, uint32_t smoothing_us, uint32_t duration_us) {
    const uint32_t elapsed_us = now_us - this->last_sample_us_;
    this->last_sample_us_ = now_us;
    this->filter_pending_ = false;
    const float alpha = smoothing_us == 0 ? 1.0f : 1.0f - std::exp(-static_cast<float>(elapsed_us) / smoothing_us);
    const float progress = this->progress_(now_us);
    bool changed = false;
    for (size_t i = 0; i < this->target_.size(); ++i) {
      const float previous = this->target_[i];
      this->output_[i] = this->channel_at_(i, progress);
      const float filtered = previous + (rgb[i] - previous) * alpha;
      const float target = smoothing_us == 0 || std::abs(filtered - rgb[i]) < 0.001f ? rgb[i] : filtered;
      changed |= target != previous;
      this->filter_pending_ |= target != rgb[i];
      this->target_[i] = target;
    }
    // A repeat packet must not stretch a transition that is already in progress.
    if (!changed)
      return;
    this->start_.swap(this->output_);
    this->started_us_ = now_us;
    this->duration_us_ = duration_us;
  }

  const float *render(uint32_t now_us, bool interpolate) {
    const float progress = interpolate ? this->progress_(now_us) : 1.0f;
    if (progress >= 1.0f) {
      this->duration_us_ = 0;
      return this->target_.data();
    }
    for (size_t i = 0; i < this->target_.size(); ++i)
      this->output_[i] = this->channel_at_(i, progress);
    return this->output_.data();
  }

 private:
  float progress_(uint32_t now_us) const {
    const uint32_t elapsed = now_us - this->started_us_;
    return elapsed < this->duration_us_ ? static_cast<float>(elapsed) / this->duration_us_ : 1.0f;
  }

  float channel_at_(size_t i, float t) const {
    return t < 1.0f ? this->start_[i] + (this->target_[i] - this->start_[i]) * t : this->target_[i];
  }

  std::vector<float> target_, start_, output_;
  uint32_t started_us_{0}, duration_us_{0}, last_sample_us_{0};
  bool filter_pending_{false};
};

}  // namespace esphome::syncbox
