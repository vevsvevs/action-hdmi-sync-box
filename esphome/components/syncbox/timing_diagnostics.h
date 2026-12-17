#pragma once

#ifdef SYNCBOX_TIMING_DIAGNOSTICS

// Included by syncbox.h only in diagnostic builds.
#include <cstdio>
#include "frame_timing.h"
#include "esphome/core/helpers.h"
#include "esphome/core/log.h"

namespace esphome::syncbox {

class TimingDiagnostics {
 public:
  // All timestamps are unsigned microseconds from the same clock. Subtract
  // before converting to milliseconds so a 32-bit wrap is harmless.
  enum Kind : uint8_t { LOOP, UDP, PREP, QUEUE, RENDER, WIRE, ZONE, DMA_TIMEOUT };
  struct Event {
    Kind kind;
    uint32_t at, frame, excess;
    std::array<uint32_t, 12> data{};
    uint32_t count{1};
  };

  void record(Event event) {
    // At most one pending event per kind in each short burst. Copy under
    // the same interrupt lock used by the single-core strip queue.
    const InterruptLock lock;
    for (size_t i = 0; i < size_; ++i) {
      auto &queued = events_[(head_ + i) % events_.size()];
      if (queued.kind != event.kind)
        continue;
      if (event.excess > queued.excess) {
        event.count += queued.count;
        queued = event;
      } else {
        ++queued.count;
      }
      return;
    }
    if (size_ < events_.size()) {
      events_[(head_ + size_) % events_.size()] = event;
      ++size_;
    }
  }

  void flush(uint32_t loop_time, uint32_t (*clock)()) {
    if (loop_time - last_log_ < SYNCBOX_LOG_INTERVAL_US)
      return;
    Event e{};
    {
      const InterruptLock lock;
      if (!size_)
        return;
      e = events_[head_];
      head_ = (head_ + 1) % events_.size();
      --size_;
    }
    const uint32_t now = clock();
    last_log_ = loop_time;
    const auto &d = e.data;
    const char *tag = "syncbox.timing";
    const uint32_t age = now - e.at;
    const float ago = age * 0.001f;
    char prefix[96];
    snprintf(prefix, sizeof(prefix), "f=%u ago=%.1fms n=%u +%.2fms", (unsigned) e.frame, ago,
             (unsigned) e.count, e.excess * 0.001f);
    switch (e.kind) {
      case LOOP:
        ESP_LOGW(tag, "LOOP %s gap=%.2f inside=%.2f outside=%.2f ms stats60=%uus log=%uus renders=%u",
                 prefix, d[0] * 0.001f, d[1] * 0.001f, d[2] * 0.001f, (unsigned) d[3],
                 (unsigned) d[4], (unsigned) d[5]);
        break;
      case UDP:
        ESP_LOGW(tag, "UDP %s expected=%.2f gap=%.2f poll_max=%.2f ms batch=%u empty=%u bad=%u errors=%u errno=%u "
                      "wifi=%s rssi=%d lwip=%s/%.2fms",
                 prefix, d[0] * 0.001f, d[1] * 0.001f, d[2] * 0.001f, (unsigned) d[3], (unsigned) d[4],
                 (unsigned) d[5], (unsigned) d[6], (unsigned) d[7], d[8] == 2 ? "up" : d[8] ? "down" : "?",
                 static_cast<int32_t>(d[9]), d[10] == 3 ? "reject" : d[10] == 2 ? "pending" : d[10] ? "ok" : "none",
                 d[11] * 0.001f);
        break;
      case PREP:
        ESP_LOGW(tag, "PREP %s %s total=%.2f read=%.2f HDMI=%.2f color=%.2f cut=%.2f target=%.2f other=%.2f ms", prefix,
                 d[6] ? "UDP" : "HDMI", d[0] * 0.001f, d[1] * 0.001f, d[2] * 0.001f, d[3] * 0.001f,
                 d[4] * 0.001f, d[5] * 0.001f, d[7] * 0.001f);
        break;
      case QUEUE:
        ESP_LOGW(tag, "QUEUE %s wait=%.2fms replaced=%u", prefix, d[0] * 0.001f, (unsigned) d[1]);
        break;
      case RENDER:
        ESP_LOGW(tag, "RENDER %s tick=%.2f gap=%.2f calc=%.2f ms missed=%u", prefix, d[0] * 0.001f,
                 d[1] * 0.001f, d[2] * 0.001f, (unsigned) d[3]);
        break;
      case WIRE:
        ESP_LOGW(tag, "TX %s total=%.2f expected=%.2f encode=%.2f mutex=%.2f reset=%.2f %s=%.2f fifo=%.2f ms",
                 prefix, d[0] * 0.001f, d[1] * 0.001f, d[2] * 0.001f, d[3] * 0.001f, d[4] * 0.001f,
                 d[7] ? "DMA" : "CPU", d[5] * 0.001f, d[6] * 0.001f);
        break;
      case ZONE:
        ESP_LOGW(tag, "ZONE %s z=%u %c %u->%u ready=%.2f render=%.2f frac=%.2f tx=%.2f t10=%.2f expected=%.2f "
                      "smooth=%.2f interp=%.2f ms cut=%u", prefix, (unsigned) d[0], "RGB"[d[1] % 3],
                 (unsigned) d[2], (unsigned) d[3], d[10] * 0.001f, d[11] * 0.001f, static_cast<int32_t>(d[4]) * 0.001f,
                 static_cast<int32_t>(d[5]) * 0.001f, d[6] * 0.001f, d[7] * 0.001f, d[8] * 0.001f,
                 (d[9] >> 1) * 0.001f, (unsigned) (d[9] & 1));
        break;
      case DMA_TIMEOUT:
        ESP_LOGW(tag, "DMA timeout %s, switching to CPU", prefix);
        break;
    }
  }

  struct Frame {
    uint32_t id{0}, received{0}, queued{0}, expected10{0};
    bool video{false}, cut{false};
  };
  Frame current, pending;  // Main-loop metadata and its locked copy in the strip queue.
  uint32_t loop_start{0}, read_us{0}, hdmi_us{0}, color_us{0}, cut_us{0}, target_start{0};
  uint32_t first_rx{0}, last_rx{0};

  // Only the renderer writes samples. On the single-core BK7238 the main
  // loop can snapshot/reset under the same interrupt lock as the producer.
  struct RenderWindow {
    uint32_t ticks{}, targets{}, missed{}, max_missed{}, max_gap{}, max_calc{};
    uint32_t new_us{}, step_us{}, new_over{}, step_over{}, long_gaps{};
  };
  void sample_render(uint32_t tick, uint32_t gap, uint32_t calc, uint32_t missed, bool target) {
    const InterruptLock lock;
    auto &s = render_;
    render_count_ = render_count_ + 1U;
    ++s.ticks;
    s.missed += missed;
    s.max_missed = std::max(s.max_missed, missed);
    s.max_gap = std::max(s.max_gap, gap);
    s.max_calc = std::max(s.max_calc, calc);
    s.long_gaps += gap > 5000U;
    if (target) {
      ++s.targets;
      s.new_us += calc;
      s.new_over += calc > tick;
    } else {
      s.step_us += calc;
      s.step_over += calc > tick;
    }
  }

  void report_render(uint32_t now, uint32_t sent, bool worker, uint32_t tick) {
    const uint32_t elapsed = now - window_start_;
    if (window_started_ && elapsed < 10000000U)
      return;
    RenderWindow s;
    {
      const InterruptLock lock;
      s = render_;
      render_ = {};
    }
    const uint32_t writes = sent - window_sent_;
    window_sent_ = sent;
    window_start_ = now;
    const bool ready = window_started_;
    window_started_ = true;
    if (!ready || !s.ticks)
      return;
    const float hz = 1000000.0f / elapsed;
    const uint32_t steps = s.ticks - s.targets;
    ESP_LOGI("syncbox.timing", "RENDER %s tick=%uus hz=%.1f tx_hz=%.1f ticks=%u missed=%u max_miss=%u "
             "gap_max=%.2fms gaps_gt5ms=%u calc_max=%uus new=%u avg_new=%uus avg_step=%uus over_new=%u over_step=%u",
             worker ? "worker" : "loop", (unsigned) tick, s.ticks * hz, writes * hz, (unsigned) s.ticks,
             (unsigned) s.missed, (unsigned) s.max_missed, s.max_gap * 0.001f, (unsigned) s.long_gaps,
             (unsigned) s.max_calc, (unsigned) s.targets, (unsigned) (s.targets ? s.new_us / s.targets : 0U),
             (unsigned) (steps ? s.step_us / steps : 0U), (unsigned) s.new_over, (unsigned) s.step_over);
  }

  uint32_t stats60_us{0}, log_us{0}, loop_end{0};

  void begin_loop(uint32_t now, bool active) {
    const uint32_t renders = render_count_;
    if (active && loop_started_ && now - loop_start > 25000U)
      record({LOOP, now, current.id, now - loop_start - 25000U,
              {now - loop_start, loop_end - loop_start, now - loop_end, stats60_us, log_us, renders - loop_renders_}});
    loop_renders_ = renders;
    stats60_us = log_us = 0;
    loop_started_ = active;
    loop_start = now;
    hdmi_us = color_us = cut_us = target_start = 0;
    current.video = false;
  }

  void socket_result(int error);
  void bad_length() { ++udp_.bad; }
  void service_network(uint32_t now);

  void udp_poll(uint32_t start, uint32_t end, uint32_t packets, bool armed, uint32_t timeout_us) {
    read_us = end - start;
    if (!armed) {
      udp_ = {};
      return;
    }
    auto &u = udp_;
    if (u.started) {
      u.max_poll = std::max(u.max_poll, start - u.poll);
      const uint32_t at = packets ? first_rx : end;
      const uint32_t gap = at - u.last;
      if (packets || gap >= timeout_us) {
        if (u.period && gap > u.period + SYNCBOX_UDP_LATE_US) {
          uint32_t state = 0, delay = 0;
#ifdef SYNCBOX_LWIP_PROBE
          if (u.probed) {
            const InterruptLock lock;
            state = probe_state_;
            delay = state == 2 ? at - probe_start_ : probe_delay_;
          }
#endif
          record({UDP, at, current.id + 1, gap - u.period,
                  {u.period, gap, u.max_poll, packets, u.empty, u.bad, u.errors, u.error,
                   wifi_state_, static_cast<uint32_t>(rssi_), state, delay}});
        }
        if (gap >= timeout_us)
          u = {};
      }
    }
    u.poll = start;
    if (!packets)
      return;
    if (!u.started) {
      u.started = true;
      u.window = last_rx;
    } else {
      // Six half-second throughput samples. Count every valid datagram,
      // including those merged into one target. Test gaps before updating.
      u.packets += packets;
      const uint32_t elapsed = last_rx - u.window;
      if (elapsed >= 500000U) {
        u.samples[u.index] = elapsed / u.packets;
        u.index = (u.index + 1) % u.samples.size();
        u.used = std::min(u.used + 1, u.samples.size());
        auto sorted = u.samples;
        std::sort(sorted.begin(), sorted.begin() + u.used);
        u.period = (sorted[(u.used - 1) / 2] + sorted[u.used / 2]) / 2;
        u.window = last_rx;
        u.packets = 0;
      }
    }
    u.last = last_rx;
    u.max_poll = u.empty = u.bad = u.errors = u.error = 0;
    u.probed = false;
  }

  void prepared(uint32_t now, bool udp) {
    const uint32_t total = now - loop_start;
    if (total > 12000U) {
      const uint32_t target = target_start ? now - target_start : 0U;
      const uint32_t stages = read_us + hdmi_us + color_us + cut_us + target;
      record({PREP, now, current.id, total - 12000U,
              {total, read_us, hdmi_us, color_us, cut_us, target, udp, total - std::min(stages, total)}});
    }
  }

  // Wire timestamps are protected by the same mutex as the UART.
  uint32_t wire_id{0}, encode_start{0}, encoded{0}, locked{0};

  void wire_done(uint32_t start, uint32_t send, uint32_t fed, uint32_t end, uint32_t expected, bool dma) {
    const uint32_t total = end - encode_start;
    if (total > expected + 5000U)
      record({WIRE, end, wire_id, total - expected,
              {total, expected, encoded - encode_start, locked - encoded, send - start, fed - send, end - fed, dma}});
  }

  // Ideal 10% crossing for a settled step through a linear ramp and a
  // first-order filter. Only computed on the main task when parameters change.
  uint32_t expected_response(uint32_t ramp, uint32_t tau) {
    if (ramp == last_ramp_ && tau == last_tau_)
      return expected_;
    last_ramp_ = ramp;
    last_tau_ = tau;
    if (!tau)
      return expected_ = ramp / 10;
    if (!ramp)
      return expected_ = static_cast<uint32_t>(0.10536052f * tau);
    float low = 0, high = ramp + 0.106f * tau;
    const float residual = -expm1f(-static_cast<float>(ramp) / tau) * tau;
    for (unsigned i = 0; i < 12; ++i) {
      const float t = (low + high) * 0.5f;
      const float value = t < ramp ? (t + tau * expm1f(-t / tau)) / ramp
                                   : 1.0f - residual * expf((ramp - t) / tau) / ramp;
      if (value < 0.1f)
        low = t;
      else
        high = t;
    }
    return expected_ = static_cast<uint32_t>(high);
  }

 private:
  RenderWindow render_{};
  volatile uint32_t render_count_{0};
  uint32_t loop_renders_{0}, window_start_{0}, window_sent_{0};
  bool window_started_{false};
  struct UdpWindow {
    std::array<uint32_t, 6> samples{};
    size_t index{0}, used{0};
    uint32_t window{0}, packets{0}, poll{0}, last{0}, period{0}, max_poll{0};
    uint32_t empty{0}, bad{0}, errors{0}, error{0};
    bool started{false}, probed{false};
  } udp_;
  uint32_t wifi_sample_{0}, wifi_state_{0};
  int32_t rssi_{0};
#ifdef SYNCBOX_LWIP_PROBE
  // Only one callback may be outstanding, even if the stream times out.
  volatile uint32_t probe_state_{0}, probe_start_{0}, probe_delay_{0};
#endif
  bool loop_started_{false};
  uint32_t last_ramp_{0}, last_tau_{0}, expected_{0};
  std::array<Event, 8> events_{};
  size_t head_{0}, size_{0};
  uint32_t last_log_{0};
};

}  // namespace esphome::syncbox

#endif  // SYNCBOX_TIMING_DIAGNOSTICS
