#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>

namespace esphome::syncbox {

// A test sender appends SBX1, three big-endian uint32s, and a zero-based zone
// to an ordinary RGB frame. Untagged UDP RAW continues to use RGB bytes only.
struct UdpTestPacket {
  static constexpr size_t TRAILER_SIZE = 17;
  uint32_t run{0}, sequence{0}, sent_us{0};
  uint8_t zone{0};
  bool local{false};

  bool parse(const uint8_t *trailer, size_t zones) {
    if (std::memcmp(trailer, "SBX1", 4) != 0 || trailer[16] >= zones)
      return false;
    const auto read_u32 = [](const uint8_t *p) {
      return (uint32_t{p[0]} << 24) | (uint32_t{p[1]} << 16) | (uint32_t{p[2]} << 8) | p[3];
    };
    this->run = read_u32(trailer + 4);
    this->sequence = read_u32(trailer + 8);
    this->sent_us = read_u32(trailer + 12);
    this->zone = trailer[16];
    return this->run != 0;
  }

  size_t green_channel() const { return 3U * this->zone + 1U; }
};

inline constexpr uint32_t UDP_TEST_FPS = 60;
inline constexpr uint32_t UDP_TEST_HALF_CYCLE = 2 * UDP_TEST_FPS;
inline constexpr uint32_t UDP_TEST_PATTERN_FRAMES = 8 * UDP_TEST_FPS;
inline constexpr uint32_t UDP_TEST_FRAMES = 2 * UDP_TEST_PATTERN_FRAMES;
inline constexpr uint32_t UDP_TEST_DURATION_US = (UDP_TEST_FRAMES / UDP_TEST_FPS) * 1000000U;

// Keep the samples identical to tools/udp_raw_test.py. The first eight seconds
// pulse three zones; the next eight move a soft-edged spot along the strip.
inline void fill_udp_test_rgb(uint8_t *rgb, size_t zones, uint32_t frame) {
  const int half_cycle = UDP_TEST_HALF_CYCLE;
  const int phase = frame % (2 * UDP_TEST_HALF_CYCLE);
  const int ramp = std::min(phase, 2 * half_cycle - phase);
  const int last_zone = static_cast<int>(zones) - 1;
  const int center_zone = last_zone / 2;
  const int spot_center = last_zone * ramp;
  constexpr int MAX_LEVEL = 160;
  for (size_t zone = 0; zone < zones; ++zone) {
    int level = 0;
    if (frame < UDP_TEST_PATTERN_FRAMES) {
      if (std::abs(static_cast<int>(zone) - center_zone) <= 1)
        level = (MAX_LEVEL * ramp + half_cycle / 2) / half_cycle;
    } else {
      const int distance = std::abs(static_cast<int>(zone) * half_cycle - spot_center);
      level = (MAX_LEVEL * std::max(2 * half_cycle - distance, 0) + half_cycle) / (2 * half_cycle);
    }
    std::memset(rgb + zone * 3, level, 3);
  }
}

struct UdpTestWindow {
  uint32_t packets{0}, plain{0}, seq_gaps{0}, old_seq{0};
  uint32_t max_tx_gap_us{0}, max_rx_gap_us{0}, max_extra_gap_us{0};
  uint32_t targets{0}, max_prepare_us{0};
  float max_raw_step{0}, max_corrected_step{0}, max_smoothed_step{0};
};

class UdpTest {
 public:
  void receive(const UdpTestPacket &packet, uint32_t now_ms, uint32_t poll_us) {
    if (packet.run != this->packet_.run || packet.zone != this->packet_.zone || packet.local != this->packet_.local) {
      *this = {};
      this->packet_ = packet;
      this->window_start_ms_ = now_ms;
      this->last_poll_us_ = poll_us;
    }

    ++this->window_.packets;
    this->last_packet_ms_ = now_ms;
    const uint32_t previous_sequence = this->packet_.sequence;
    if (this->have_sequence_) {
      if (packet.sequence <= previous_sequence) {
        ++this->window_.old_seq;
        return;
      }

      const uint32_t skipped = packet.sequence - previous_sequence - 1U;
      const uint32_t rx_gap = poll_us - this->last_poll_us_;
      this->window_.seq_gaps += skipped;
      this->window_.max_rx_gap_us = std::max(this->window_.max_rx_gap_us, rx_gap);
      if (skipped == 0) {
        const uint32_t tx_gap = packet.sent_us - this->packet_.sent_us;
        this->window_.max_tx_gap_us = std::max(this->window_.max_tx_gap_us, tx_gap);
        if (rx_gap > tx_gap)
          this->window_.max_extra_gap_us = std::max(this->window_.max_extra_gap_us, rx_gap - tx_gap);
      }
    }

    this->packet_ = packet;
    this->last_poll_us_ = poll_us;
    this->have_sequence_ = true;
  }

  bool external_active(uint32_t now_ms) const {
    return this->have_sequence_ && !this->packet_.local && now_ms - this->last_packet_ms_ < 1000U;
  }

  void suppressed_plain_packet() { ++this->window_.plain; }

  void target(float raw, float corrected, float smoothed, uint32_t prepare_us) {
    if (this->have_target_) {
      this->window_.max_raw_step = std::max(this->window_.max_raw_step, std::abs(raw - this->raw_));
      this->window_.max_corrected_step = std::max(this->window_.max_corrected_step, std::abs(corrected - this->corrected_));
      this->window_.max_smoothed_step = std::max(this->window_.max_smoothed_step, std::abs(smoothed - this->smoothed_));
    }
    ++this->window_.targets;
    this->window_.max_prepare_us = std::max(this->window_.max_prepare_us, prepare_us);
    this->raw_ = raw;
    this->corrected_ = corrected;
    this->smoothed_ = smoothed;
    this->have_target_ = true;
  }

  bool take_window(uint32_t now_ms, UdpTestWindow &stats) {
    if (this->window_.packets == 0 ||
        (now_ms - this->window_start_ms_ < 4000U && now_ms - this->last_packet_ms_ < 1000U))
      return false;
    stats = this->window_;
    this->window_ = {};
    this->window_start_ms_ = now_ms;
    return true;
  }

  const UdpTestPacket &packet() const { return this->packet_; }

 private:
  UdpTestPacket packet_;
  UdpTestWindow window_;
  uint32_t window_start_ms_{0}, last_packet_ms_{0}, last_poll_us_{0};
  float raw_{0.0f}, corrected_{0.0f}, smoothed_{0.0f};
  bool have_sequence_{false}, have_target_{false};
};

struct UdpTestStripWindow {
  uint32_t ticks{0}, max_gap_us{0};
  uint16_t max_step{0}, max_mean_error_4{0};
};

// Values and errors are in Q8 RGB units. The four-tick error compares the
// average integer code chosen by dithering with the average fractional target.
class UdpTestStrip {
 public:
  void sample(uint32_t run, uint32_t now, uint16_t level, uint8_t output) {
    if (this->run_ != run) {
      *this = {};
      this->run_ = run;
    }
    if (this->started_) {
      this->window_.max_gap_us = std::max(this->window_.max_gap_us, now - this->last_us_);
      const auto step = static_cast<uint16_t>(std::abs(static_cast<int>(level) - this->last_level_));
      this->window_.max_step = std::max(this->window_.max_step, step);
    }
    ++this->window_.ticks;
    this->last_us_ = now;
    this->last_level_ = level;
    this->started_ = true;

    this->error_sum_ += static_cast<int>(output) * 256 - level;
    if (++this->error_samples_ == 4) {
      const auto mean_error = static_cast<uint16_t>((std::abs(this->error_sum_) + 2) / 4);
      this->window_.max_mean_error_4 = std::max(this->window_.max_mean_error_4, mean_error);
      this->error_sum_ = 0;
      this->error_samples_ = 0;
    }
  }

  UdpTestStripWindow take_window(uint32_t run) {
    if (this->run_ != run)
      return {};
    auto result = this->window_;
    this->window_ = {};
    return result;
  }

 private:
  UdpTestStripWindow window_;
  uint32_t run_{0}, last_us_{0};
  uint16_t last_level_{0};
  int32_t error_sum_{0};
  uint8_t error_samples_{0};
  bool started_{false};
};

}  // namespace esphome::syncbox
