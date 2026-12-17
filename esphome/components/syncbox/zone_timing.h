#pragma once

#ifdef SYNCBOX_TIMING_DIAGNOSTICS

#include "timing_diagnostics.h"

namespace esphome::syncbox {

// Owned by a single renderer. Only track the strongest changing RGB channel
// of each zone for a step from a settled value, never a moving target.
class ZoneTiming {
 public:
  void setup(size_t channels) {
    previous_.resize(channels);
    zones_.resize(channels / 3);
    active_.reserve(zones_.size());
  }

  void reset() {
    for (auto index : active_)
      zones_[index].active = false;
    active_.clear();
    initialized_ = false;
  }

  void target(const TimingDiagnostics::Frame &frame, const std::vector<uint16_t> &levels,
              const StripTransition &transition, const std::vector<uint8_t> &colors, uint32_t ramp, uint32_t tau,
              uint32_t now) {
    if (!frame.video || levels.size() != previous_.size()) {
      reset();
      return;
    }
    const bool comparable = initialized_ && transition.size() == levels.size() && colors.size() == levels.size();
    if (comparable) {
      for (size_t j = active_.size(); j > 0; --j) {
        auto &z = zones_[active_[j - 1]];
        if (levels[z.channel] != z.goal)
          remove_(j - 1);
      }
      for (size_t i = 0; i < levels.size(); i += 3) {
        size_t channel = i;
        int change = 0;
        for (size_t c = i; c < i + 3; ++c) {
          const int delta = std::abs(int(levels[c]) - previous_[c]);
          if (delta > change) {
            channel = c;
            change = delta;
          }
        }
        // A 10% crossing must exceed the one-code dither oscillation.
        if (change < 16 * 256 || zones_[i / 3].active)
          continue;
        const int start = transition.level(channel);
        if (std::abs(start - previous_[channel]) > 256)
          continue;
        auto &z = zones_[i / 3];
        z = {};
        z.active = true;
        z.frame = frame;
        z.render = now - frame.received;
        z.channel = channel;
        z.start = start;
        z.goal = levels[channel];
        z.initial = colors[channel];
        z.ramp = ramp;
        z.tau = tau;
        active_.push_back(i / 3);
      }
    }
    previous_ = levels;
    initialized_ = true;
  }

  void rendered(const StripTransition &transition, uint32_t now) {
    for (auto index : active_) {
      auto &z = zones_[index];
      if (z.first_fraction == MISSING && transition.level(z.channel) != z.start)
        z.first_fraction = now - z.frame.received;
    }
  }

  void sent(TimingDiagnostics &log, const std::vector<uint8_t> &colors, uint32_t now) {
    for (size_t j = active_.size(); j > 0; --j) {
      const auto index = active_[j - 1];
      auto &z = zones_[index];
      const uint32_t elapsed = now - z.frame.received;
      const int direction = z.goal > z.start ? 1 : -1;
      const int delta = direction * (int(colors[z.channel]) - z.initial);
      if (delta > 0 && z.first_output == MISSING)
        z.first_output = elapsed;
      if (delta * 2560 < std::abs(int(z.goal) - z.start))
        continue;
      const uint32_t expected = z.frame.expected10;
      if (elapsed > expected + 10000U) {
        log.record({TimingDiagnostics::ZONE, now, z.frame.id, elapsed - expected,
                    {index, z.channel, z.initial, (z.goal + 128U) / 256U, z.first_fraction, z.first_output,
                     elapsed, expected, z.tau, (z.ramp << 1) | z.frame.cut, z.frame.queued - z.frame.received, z.render}});
      }
      remove_(j - 1);
    }
  }

 private:
  static constexpr uint32_t MISSING = UINT32_MAX;
  struct Zone {
    TimingDiagnostics::Frame frame;
    uint32_t render{0};
    uint32_t first_fraction{MISSING}, first_output{MISSING}, ramp{0}, tau{0};
    uint16_t channel{0}, start{0}, goal{0};
    uint8_t initial{0};
    bool active{false};
  };
  void remove_(size_t pos) {
    zones_[active_[pos]].active = false;
    active_[pos] = active_.back();
    active_.pop_back();
  }
  bool initialized_{false};
  std::vector<Zone> zones_;
  std::vector<uint16_t> previous_, active_;
};

}  // namespace esphome::syncbox

#endif  // SYNCBOX_TIMING_DIAGNOSTICS
