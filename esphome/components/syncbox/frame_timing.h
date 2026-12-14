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

struct UdpReceiveWindow {
  uint32_t period_us{0};
  uint32_t packets{0}, batches{0}, coalesced{0}, max_batch{0};
  uint32_t late_gaps{0}, late_then_batch{0}, late_with_poll_gap{0};
  uint32_t max_rx_gap_us{0}, max_poll_gap_us{0}, silence_us{0};
};

class UdpReceiveStats {
 public:
  void observe(uint32_t now, uint32_t packets, uint32_t period) {
    if (!this->started_) {
      this->started_ = true;
      this->window_start_us_ = this->last_poll_us_ = this->last_packet_us_ = now;
    }

    const uint32_t poll_gap = now - this->last_poll_us_;
    this->last_poll_us_ = now;
    this->window_.max_poll_gap_us = std::max(this->window_.max_poll_gap_us, poll_gap);
    this->max_poll_since_packet_us_ = std::max(this->max_poll_since_packet_us_, poll_gap);
    if (period != 0)
      this->window_.period_us = period;
    if (packets == 0)
      return;

    const uint32_t rx_gap = now - this->last_packet_us_;
    this->last_packet_us_ = now;
    this->window_.packets += packets;
    this->window_.max_batch = std::max(this->window_.max_batch, packets);
    this->window_.max_rx_gap_us = std::max(this->window_.max_rx_gap_us, rx_gap);
    if (packets > 1) {
      ++this->window_.batches;
      this->window_.coalesced += packets - 1;
    }
    // UDP RAW has no sequence number or send time. These are socket-read gaps,
    // with an indication of whether infrequent polling coincided with them.
    if (period != 0 && rx_gap > period + period / 2) {
      ++this->window_.late_gaps;
      this->window_.late_then_batch += packets > 1;
      this->window_.late_with_poll_gap += this->max_poll_since_packet_us_ > period / 2;
    }
    this->max_poll_since_packet_us_ = 0;
  }

  bool take_window(bool active, UdpReceiveWindow &stats) {
    if (!this->started_ || (active && this->last_poll_us_ - this->window_start_us_ < REPORT_INTERVAL_US))
      return false;
    stats = this->window_;
    stats.silence_us = this->last_poll_us_ - this->last_packet_us_;
    if (active) {
      this->window_ = {};
      this->window_start_us_ = this->last_poll_us_;
    } else {
      *this = {};
    }
    return true;
  }

 private:
  static constexpr uint32_t REPORT_INTERVAL_US = 5000000U;
  UdpReceiveWindow window_;
  uint32_t window_start_us_{0}, last_poll_us_{0}, last_packet_us_{0}, max_poll_since_packet_us_{0};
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
