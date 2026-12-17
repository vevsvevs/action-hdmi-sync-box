#include "syncbox.h"
#include "strip_dither.h"

#ifdef USE_BK72XX

#include <Arduino.h>
#include <algorithm>
#include <cmath>
#ifdef SYNCBOX_TIMING_DIAGNOSTICS
#include <cerrno>
#ifdef USE_WIFI
#include "esphome/components/wifi/wifi_component.h"
#endif
#ifdef SYNCBOX_LWIP_PROBE
#include <lwip/tcpip.h>
#endif
#endif
#include <cstring>

#include "esphome/core/application.h"
#include "esphome/core/log.h"
#ifdef SYNCBOX_SATELLITES
#include "esphome/components/network/util.h"
#endif

extern "C" {
#include "rtos_pub.h"
#include "arm_arch.h"
#if defined(USE_LIBRETINY_VARIANT_BK7238) && CFG_GENERAL_DMA
#include "general_dma.h"
#include "general_dma_pub.h"
#include "semphr.h"
#endif
#if defined(USE_LIBRETINY_VARIANT_BK7238) && !CFG_SUPPORT_BLE
#include "bk_timer.h"
#include "bk_timer_pub.h"
#endif
#ifdef SYNCBOX_VIDEO
#include "spi_pub.h"
// Prototypy jawnie: w nagłówku SDK są pod #if CFG_USE_SPI_DMA_SLAVE.
int bk_spi_slave_dma_init(UINT32 rate, UINT32 mode);
int bk_spi_slave_dma_xfer(struct spi_message *msg);
#endif
}

namespace esphome::syncbox {

#ifdef ESPHOME_LOG_TAG
ESPHOME_LOG_TAG(TAG, "syncbox");
#else
static const char *const TAG = "syncbox";
#endif

// Kodowanie bitów taśmy w UART2 6N1 @ 6,5 Mbaud (1 bajt UART = 1 bit taśmy), jak w fabrycznym firmware.
// Na płytce jest inwerter między P0 a taśmą.
#ifdef SYNCBOX_SATELLITES
static constexpr size_t RAW_MAX_PIXELS = 480;
#endif

static const uint8_t UART_BIT1 = 0x20;  // 6x LOW (923 ns) + 2x HIGH (308 ns)  -> po inwersji "1"
static const uint8_t UART_BIT0 = 0x3E;  // 2x LOW (308 ns) + 6x HIGH (923 ns)  -> po inwersji "0"
static const uint32_t UART_BAUD = 6500000;
static const uint8_t LUM_DARK = 30;
// Rejestr statusu FIFO UART2 (BK7231N/BK7238): UART2_BASE_ADDR 0x0802200 + 4*2, bit 17 = TX FIFO pusty
static const uint32_t UART2_FIFO_STATUS_REG = 0x00802208;
static const uint32_t UART_TX_FIFO_EMPTY_BIT = (1u << 17);
#if defined(USE_LIBRETINY_VARIANT_BK7238) && CFG_GENERAL_DMA
// The SDK uses GDMA 0 for memcpy and the SPI slave uses GDMA 1 and 3.
static constexpr uint32_t STRIP_DMA_CHANNEL = GDMA_CHANNEL_4;
static constexpr uint32_t UART2_FIFO_PORT_REG = 0x0080220C;
static StaticSemaphore_t strip_dma_done_storage;
static SemaphoreHandle_t strip_dma_done = nullptr;
static StaticSemaphore_t strip_wire_mutex_storage;
static SemaphoreHandle_t strip_wire_mutex = nullptr;
static TaskHandle_t strip_worker_task = nullptr;

static void strip_dma_finished(UINT32) {
  BaseType_t higher_priority_task_woken = pdFALSE;
  xSemaphoreGiveFromISR(strip_dma_done, &higher_priority_task_woken);
  if (higher_priority_task_woken != pdFALSE)
    ::vTaskSwitchContext();
}
#endif

// Read the RTOS clock without sharing Arduino micros()'s rollover state
// between the strip task and the ESPHome task.
static uint32_t strip_wire_micros() {
#if defined(USE_LIBRETINY_VARIANT_BK7238) && !CFG_SUPPORT_BLE
  const InterruptLock lock;
  const auto read_counter = []() -> uint32_t {
    REG_WRITE(TIMER0_2_READ_CTL, TIMER0_2_READ_OP_BIT);
    for (unsigned attempt = 0; attempt < 1000; ++attempt) {
      if ((REG_READ(TIMER0_2_READ_CTL) & TIMER0_2_READ_OP_BIT) == 0)
        return REG_READ(TIMER0_2_READ_VALUE);
    }
    return 0U;
  };
  uint32_t tick = xTaskGetTickCountFromISR();
  const bool pending = (REG_READ(TIMER0_2_CTL) & TIMERCTL0_INT_BIT) != 0;
  uint32_t ticks = read_counter();
  if (pending) {
    tick++;
  } else if ((REG_READ(TIMER0_2_CTL) & TIMERCTL0_INT_BIT) != 0) {
    tick++;
    ticks = read_counter();
  }
  return tick * (portTICK_PERIOD_MS * 1000U) + ticks / 26U;
#else
  return micros();
#endif
}

#ifdef SYNCBOX_TIMING_DIAGNOSTICS
void TimingDiagnostics::socket_result(int error) {
  if (error == EAGAIN || error == EWOULDBLOCK) {
    ++udp_.empty;
  } else {
    ++udp_.errors;
    udp_.error = error;
  }
}

void TimingDiagnostics::service_network(uint32_t now) {
  if (!udp_.started)
    return;
#ifdef USE_WIFI
  auto *station = wifi::global_wifi_component;
  if (station != nullptr) {
    const uint32_t state = station->is_connected() ? 2U : 1U;
    if (wifi_state_ != state || now - wifi_sample_ >= 2000000U) {
      wifi_state_ = state;
      wifi_sample_ = now;
      rssi_ = state == 2 ? station->wifi_rssi() : 0;
    }
  }
#endif
#ifdef SYNCBOX_LWIP_PROBE
  // Sample the TCP/IP mailbox once during a growing gap. Never wait here,
  // send packets, log from the callback or queue a second pending probe.
  if (!udp_.period || udp_.probed || now - udp_.last < udp_.period + SYNCBOX_UDP_LATE_US / 2U)
    return;
  const uint32_t started = strip_wire_micros();
  {
    const InterruptLock lock;
    if (probe_state_ == 2 || started - probe_start_ < 100000U)
      return;
    probe_start_ = started;
    probe_delay_ = 0;
    probe_state_ = 2;
    udp_.probed = true;
  }
  const auto status = tcpip_try_callback([](void *ctx) {
    auto *diag = static_cast<TimingDiagnostics *>(ctx);
    const uint32_t completed = strip_wire_micros();
    const InterruptLock lock;
    diag->probe_delay_ = completed - diag->probe_start_;
    diag->probe_state_ = 1;
  }, this);
  if (status != ERR_OK)
    probe_state_ = 3;
#endif
}
#endif

static void wait_strip_uart_fifo() {
  while ((REG_READ(UART2_FIFO_STATUS_REG) & UART_TX_FIFO_EMPTY_BIT) == 0) {
  }
}
#if defined(USE_LIBRETINY_VARIANT_BK7238) && !CFG_SUPPORT_BLE
// Timer 0 serves the RTOS clock and timer 2 is reserved for SDK calibration.
// Timer 1 is available on this build with BLE disabled.
static constexpr uint32_t STRIP_TIMER_CHANNEL = BKTIMER1;
static volatile uint32_t strip_timer_ticks = 0;

static void strip_timer_tick(UINT8) {
  strip_timer_ticks = strip_timer_ticks + 1U;
  BaseType_t higher_priority_task_woken = pdFALSE;
#if CFG_GENERAL_DMA
  if (strip_worker_task != nullptr)
    vTaskNotifyGiveFromISR(strip_worker_task, &higher_priority_task_woken);
#endif
  App.wake_loop_isrsafe(&higher_priority_task_woken);
  if (higher_priority_task_woken != pdFALSE)
    ::vTaskSwitchContext();
}
#endif
// Czarne pasy. Pas to wiersz / kolumna, w ktorej KAZDA komorka jest czarna (najjasniejsza skladowa ponizej LUM_BAR);
// wczesniej liczyla sie srednia jasnosc ponizej 30, wiec ciemna scena albo ciemny pulpit zwijaly kadr do jasnego
// fragmentu na srodku i cala tasma pokazywala jego kolor.
static const uint8_t LUM_BAR = 12;
static const uint8_t CROP_GROW_FRAMES = 3;     // kadr sie powieksza (w pasie pojawil sie obraz): prawie od razu
static const uint8_t CROP_SHRINK_FRAMES = 90;  // kadr sie zmniejsza (nowy pas): dopiero po 1,5 s stalego ukladu
// Doswietlenie ze srodka (w jednostkach tasmy 0..255, po poziomach / balansie / gammie):
static const float MIX_KNEE = 16.0f;         // srodek ciemniejszy niz to nie doswietla wcale
static const float MIX_TAU_US = 200000.0f;   // narastanie doswietlenia (stala czasowa); opadanie natychmiast
static const int MIX_MIN_CELLS = 4;          // najmniejsza glebokosc pasa "srodka"
static const uint8_t SPI_THREAD_PRIORITY = 1;  // numeracja Bekena: natywny priorytet FreeRTOS 8 (opis przy tworzeniu watku)

#ifdef SYNCBOX_VIDEO
static void syncbox_spi_task(void *arg) { static_cast<SyncBox *>(arg)->spi_task_(); }
#endif

// ------------------------------------------------------------------ SyncBox

void SyncBox::setup() {
  if (this->enable_pin_ != nullptr)
    this->enable_pin_->setup();
  // Fabryczny firmware ustawia P24 na 0 przy starcie; pin jest skonfigurowany jako odwrócony,
  // więc "true" = fizycznie LOW = taśma włączona.
  this->set_enable(true);

  Serial2.begin(UART_BAUD, SERIAL_6N1);
  this->setup_strip_dma_();
  this->uart_ready_ = true;
  this->last_tx_end_us_ = strip_wire_micros();
  this->strip_stats_ms_ = millis();

  this->build_sequence_();
  const size_t channels = this->seq_.size() * 3;
  this->raw_rgb_.resize(channels);
  this->raw_packet_.resize(channels + 1);
  this->aux_levels_.resize(channels);
  this->hdmi_levels_.resize(channels);
  this->udp_levels_.resize(channels);
  this->scene_cut_.reserve(channels);
#ifdef SYNCBOX_TIMING_DIAGNOSTICS
#ifndef SYNCBOX_LOOP_RENDER_HZ
  this->worker_zones_.setup(channels);
#endif
  this->fallback_zones_.setup(channels);
#endif
  this->seg_colors_.assign(this->seq_.size(), Color::BLACK);
  this->mix_v_.assign(this->seq_.size(), 0.0f);
  this->mix_d_.assign(this->seq_.size(), 0.0f);
  this->crop_ = Crop{0, 0, (uint8_t) (this->grid_w_ - 1), (uint8_t) (this->grid_h_ - 1)};
  this->pending_crop_ = this->crop_;

  this->rebuild_lut_();

#ifdef SYNCBOX_SATELLITES
  if (this->sat_full_)
    this->full_snap_.resize((size_t) this->grid_w_ * this->grid_h_ * 3);
#endif

#ifdef SYNCBOX_VIDEO
  if (this->video_enabled_) {
    this->rx_buf_ = new uint8_t[this->frame_size_];     // NOLINT
    this->frame_buf_ = new uint8_t[this->frame_size_];  // NOLINT
    memset(this->rx_buf_, 0, this->frame_size_);
    memset(this->frame_buf_, 0, this->frame_size_);

    UINT32 mode = 0;
    if (this->spi_mode_ & 0x01)
      mode |= SPI_CPHA;
    if (this->spi_mode_ & 0x02)
      mode |= SPI_CPOL;
    int r = bk_spi_slave_dma_init(1000000, mode);
    if (r != 0) {
      ESP_LOGE(TAG, "SPI slave DMA init failed (%d)", r);
      this->status_set_warning();
    } else {
      // Priorytet w numeracji Bekena (mniejsza liczba = wazniejszy; natywny FreeRTOS = 9 - liczba). Bylo 6 (natywny 3):
      // ponizej petli glownej ESPHome (natywny 6) i wszystkich zadan Wi-Fi / LwIP (4, 5, 7). Watek musi po kazdej
      // klatce ponownie uzbroic odbior DMA, zanim ESP32 zacznie nastepna (ok. 12 ms przy 8 MHz); gdy petla i zadania
      // Wi-Fi byly zajete nadawaniem, nie dostawal procesora na czas i klatka przychodzila ucieta (ok. 3 % nadanych
      // pakietow, takze samych odpowiedzi ICMP). Teraz jest nad wszystkimi; pracuje ok. 0,1-0,2 ms na klatke.
      OSStatus st = rtos_create_thread((beken_thread_t *) &this->spi_thread_, SPI_THREAD_PRIORITY, "syncbox_spi",
                                       syncbox_spi_task, 4096, this);
      this->spi_started_ = (st == kNoErr);
      if (!this->spi_started_) {
        ESP_LOGE(TAG, "Could not create the SPI thread (%d)", (int) st);
        this->status_set_warning();
      }
    }
  }
#endif
}

void SyncBox::dump_config() {
  ESP_LOGCONFIG(TAG,
                "HDMI Sync Box:\n"
                "  Sides L/T/R/B: %u/%u/%u/%u (total %u), start corner %u, %s\n"
                "  Strip colour order: %u%u%u, reset %u us\n"
                "  Video: %s, SPI mode %u, frame %u B, grid %ux%u, depth %u\n"
                "  Saturation %.2f, video brightness %.2f, letterbox %s",
                this->sides_[0], this->sides_[1], this->sides_[2], this->sides_[3], this->total_segments(),
                this->start_corner_, this->clockwise_ ? "clockwise" : "counter-clockwise",
                this->order_[0], this->order_[1], this->order_[2], (unsigned) this->reset_us_,
                YESNO(this->video_enabled_), this->spi_mode_, this->frame_size_, this->grid_w_, this->grid_h_,
                this->depth_, this->saturation_, this->video_brightness_, YESNO(this->letterbox_));
#ifdef SYNCBOX_LOOP_RENDER_HZ
  ESP_LOGCONFIG(TAG, "  Main loop only, intermediate refresh up to %u Hz, no strip timer/task",
                (unsigned) SYNCBOX_LOOP_RENDER_HZ);
#else
  ESP_LOGCONFIG(TAG, "  Interpolation %s, strip clock %u Hz",
                YESNO(this->interpolation_), this->strip_dither_rate_hz_);
#endif
  if (this->legacy_smoothing_ >= 0.0f) {
    ESP_LOGCONFIG(TAG, "  Smoothing %.2f per input frame (legacy)", this->legacy_smoothing_);
  } else {
    ESP_LOGCONFIG(TAG, "  Smoothing %.0f ms", this->smoothing_ms_);
  }
  ESP_LOGCONFIG(TAG, "  Strip transport: %s", this->strip_dma_ready_ ? "UART2 DMA" : "UART2 CPU");
  LOG_PIN("  Enable pin: ", this->enable_pin_);
  ESP_LOGCONFIG(TAG,
                "  Strip refresh every %u ms\n"
                "  Picture calibration: levels %u..%u, white balance R/G/B %.2f/%.2f/%.2f, gamma %.2f\n"
                "  Inner fill: %.0f %%",
                (unsigned) this->refresh_interval_ms_, this->level_black_, this->level_white_, this->wb_[0],
                this->wb_[1], this->wb_[2], this->video_gamma_, this->inner_mix_ * 100.0f);
  ESP_LOGCONFIG(TAG, "  Dim on dark centre: %.0f %%", this->inner_dim_ * 100.0f);
#ifdef SYNCBOX_VIDEO
  ESP_LOGCONFIG(TAG, "  SPI thread: %s", this->spi_started_ ? "running" : "NOT running");
#endif
#ifdef SYNCBOX_SATELLITES
  ESP_LOGCONFIG(TAG, "  Satellites (UDP RAW): %u, enabled: %s", (unsigned) this->satellites_.size(),
                YESNO(this->satellites_enabled_));
  for (auto &sat : this->satellites_) {
    static const char *const MODES[] = {"average colour", "strip copy", "left side",   "top side",
                                        "right side",    "bottom side",   "whole field",  "room perimeter"};
    ESP_LOGCONFIG(TAG, "    %s: %s, port %u, %s, %u px, brightness %.2f, max %u fps, transition %u ms, gamma %.1f",
                  sat.name.empty() ? "(unnamed)" : sat.name.c_str(),
                  sat.address.c_str(), sat.port,
                  MODES[sat.mode < 8 ? sat.mode : 0], sat.leds, sat.brightness,
                  (unsigned) (1000000 / (sat.min_interval_us ? sat.min_interval_us : 1)),
                  (unsigned) (sat.tau_us / 1000), sat.gamma);
  }
#endif
}

void SyncBox::set_enable(bool on) {
  if (this->enable_pin_ != nullptr)
    this->enable_pin_->digital_write(on);
  this->enabled_ = on;
}

void SyncBox::set_mode(SyncBoxMode mode) {
  if (mode == this->mode_)
    return;
  this->mode_ = mode;
  this->raw_activity_.reset();
  this->udp_cadence_ = {};
}

bool SyncBox::uses_animation() const {
  return this->mode_ == MODE_LIGHT && this->light_ != nullptr && this->light_->is_effect_active();
}

bool SyncBox::uses_manual_light() const {
  return this->mode_ == MODE_LIGHT ? !this->uses_animation() : this->source_ == AmbilightSource::MANUAL;
}

bool SyncBox::uses_output_dithering() const {
  return this->light_->get_dithering() && (!this->uses_manual_light() || this->light_->is_transitioning());
}

const char *SyncBox::get_source() const {
  if (this->light_ == nullptr || !this->light_->is_on())
    return "Off";
  if (this->mode_ != MODE_VIDEO)
    return this->light_->is_effect_active() ? "Effect" : "Light";
  if (this->source_ == AmbilightSource::UDP)
    return "HyperHDR / UDP";
  if (this->source_ == AmbilightSource::HDMI)
    return "HDMI";
  return "Light (Ambilight standby)";
}

void SyncBox::open_raw_socket_(uint32_t now) {
  if (this->raw_open_attempted_ && now - this->raw_retry_ms_ < 5000)
    return;
  this->raw_open_attempted_ = true;
  this->raw_retry_ms_ = now;
  struct sockaddr_storage address {};
  auto *addr = reinterpret_cast<struct sockaddr *>(&address);
  const auto len = socket::set_sockaddr(addr, sizeof(address), "0.0.0.0", this->raw_port_);
  auto sock = socket::socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
  if (!sock || len == 0 || sock->setblocking(false) < 0 || sock->bind(addr, len) < 0) {
    ESP_LOGW(TAG, "Cannot listen for raw RGB UDP on port %u; will retry", this->raw_port_);
    return;
  }
  this->raw_socket_ = std::move(sock);
}

bool SyncBox::poll_raw_(uint32_t now) {
  if (!this->raw_socket_)
    this->open_raw_socket_(now);
  const bool accept = this->mode_ == MODE_VIDEO && this->light_ != nullptr && this->light_->is_requested_on();
  if (accept) {
    const bool was_active = this->raw_activity_.active();
    this->raw_activity_.expire(now, this->raw_timeout_ms_);
    if (was_active && !this->raw_activity_.active())
      this->udp_cadence_ = {};
  } else {
    this->raw_activity_.reset();
  }
#ifdef SYNCBOX_TIMING_DIAGNOSTICS
  const uint32_t poll_start = strip_wire_micros();
#endif
  uint32_t received = 0;

  // An extra byte detects oversize datagrams even when recv truncates them.
  // Limit each pass so UDP cannot monopolize the strip's main loop.
  for (unsigned attempt = 0; this->raw_socket_ && attempt < 12; ++attempt) {
    const auto size = this->raw_socket_->read(this->raw_packet_.data(), this->raw_packet_.size());
    if (size < 0) {
#ifdef SYNCBOX_TIMING_DIAGNOSTICS
      if (accept && received == 0)
        this->timing_.socket_result(errno);
#endif
      break;
    }
    if (!accept || static_cast<size_t>(size) != this->raw_rgb_.size()) {
#ifdef SYNCBOX_TIMING_DIAGNOSTICS
      if (accept && received == 0)
        this->timing_.bad_length();
#endif
      continue;
    }

#ifdef SYNCBOX_TIMING_DIAGNOSTICS
    this->timing_.last_rx = strip_wire_micros();
    if (received == 0)
      this->timing_.first_rx = this->timing_.last_rx;
#endif
    std::copy_n(this->raw_packet_.begin(), this->raw_rgb_.size(), this->raw_rgb_.begin());
    this->raw_activity_.packet(now);
    ++received;
  }
#ifdef SYNCBOX_TIMING_DIAGNOSTICS
  this->timing_.udp_poll(poll_start, strip_wire_micros(), received, accept, this->raw_timeout_ms_ * 1000U);
#endif
  if (received != 0)
    this->udp_cadence_.observe_udp(strip_wire_micros(), received);
  return received != 0;
}

bool SyncBox::update_source_() {
  const auto next = select_ambilight_source(this->mode_ == MODE_VIDEO, this->signal_ && this->hdmi_target_ready_,
                                             this->raw_activity_.active());
  if (next == this->source_)
    return false;

  this->source_ = next;
  this->output_active_ = false;
  if (this->light_ != nullptr && this->light_->is_on())
    this->light_->begin_source_transition(this->uses_animation() ? 0 : this->source_transition_us_);
  return true;
}

void SyncBox::start_strip_timer_(uint32_t period_us) {
#if defined(USE_LIBRETINY_VARIANT_BK7238) && !CFG_SUPPORT_BLE
  const InterruptLock lock;
  // Preserve the prescaler shared with the RTOS timer and leave an occupied channel alone.
  constexpr uint32_t busy_or_prescaled =
      (1U << STRIP_TIMER_CHANNEL) | (TIMERCTLA_CLKDIV_MASK << TIMERCTLA_CLKDIV_POSI);
  if ((REG_READ(TIMER0_2_CTL) & busy_or_prescaled) != 0)
    return;
  timer_param_t config{};
  config.channel = STRIP_TIMER_CHANNEL;
  config.div = 1;
  config.period = period_us;
  config.t_Int_Handler = strip_timer_tick;
  this->strip_timer_running_ = bk_timer_ctrl(CMD_TIMER_INIT_PARAM_US, &config) == BK_TIMER_SUCCESS;
  if (this->strip_timer_running_) {
#if CFG_GENERAL_DMA
    this->strip_worker_enabled_ = strip_worker_task != nullptr && this->strip_dma_ready_;
#endif
    uint32_t channel = STRIP_TIMER_CHANNEL;
    bk_timer_ctrl(CMD_TIMER_UNIT_ENABLE, &channel);
  }
#else
  (void) period_us;
#endif
}

void SyncBox::stop_strip_timer_() {
  this->cancel_strip_queue_();
#if defined(USE_LIBRETINY_VARIANT_BK7238) && !CFG_SUPPORT_BLE
  if (this->strip_timer_running_) {
    uint32_t channel = STRIP_TIMER_CHANNEL;
    bk_timer_ctrl(CMD_TIMER_UNIT_DISABLE, &channel);
    this->strip_timer_running_ = false;
  }
#endif
}

bool SyncBox::update_strip_clock_() {
  if (this->light_ != nullptr)
    this->light_->update_transition_default();
  const bool smooth = this->source_ != AmbilightSource::MANUAL &&
                      (this->legacy_smoothing_ >= 0.0f ? this->legacy_smoothing_ > 0.0f : this->smoothing_ms_ > 0.0f);
  const bool active = this->light_ != nullptr && this->light_->is_on() &&
                      (this->uses_output_dithering() || smooth || this->interpolation_period() != 0);
#ifdef SYNCBOX_LOOP_RENDER_HZ
  constexpr uint32_t rate = SYNCBOX_LOOP_RENDER_HZ;
#else
  const uint32_t rate = this->strip_dither_rate_hz_;
#endif
  const uint32_t period = active ? (1000000U + rate / 2) / rate : 0;
  if (period == this->strip_output_period_us_ && (!this->strip_worker_enabled_ || this->strip_dma_ready_))
    return false;

  this->stop_strip_timer_();
  this->strip_output_period_us_ = period;
  if (period != 0) {
    this->next_output_us_ = micros();
#ifndef SYNCBOX_LOOP_RENDER_HZ
    this->start_strip_timer_(period);
#endif
  }
  return true;
}

bool SyncBox::strip_output_due_(uint32_t now, bool first) {
  if (this->strip_output_period_us_ == 0)
    return true;
#if defined(USE_LIBRETINY_VARIANT_BK7238) && !CFG_SUPPORT_BLE
  if (this->strip_timer_running_) {
    const uint32_t tick = strip_timer_ticks;
    const bool due = first || tick != this->strip_timer_tick_seen_;
    // A delayed loop uses the newest tick once, without replaying missed writes.
    this->strip_timer_tick_seen_ = tick;
    return due;
  }
#endif
  if (static_cast<int32_t>(now - this->next_output_us_) < 0)
    return false;
  const uint32_t period_us = this->strip_output_period_us_;
  this->next_output_us_ += ((now - this->next_output_us_) / period_us + 1) * period_us;
  return true;
}

void SyncBox::render_output_(bool clock_changed) {
  if (this->light_ == nullptr || !this->light_->is_on()) {
    this->output_active_ = false;
    return;
  }

  const uint32_t now = micros();
  const bool first = !this->output_active_;
  const bool force = first || clock_changed;
  if (!this->strip_output_due_(now, force))
    return;
  this->output_active_ = true;

  if (this->uses_animation()) {
    this->light_->render_animation();
    return;
  }

  const auto color = this->light_->normal_color();
  for (size_t i = 0; i < this->aux_levels_.size(); i += 3)
    std::copy(color.begin(), color.end(), this->aux_levels_.begin() + i);
  this->light_->push_video_f(this->aux_levels_.data(), this->seq_.size(), force);
}

uint32_t SyncBox::input_frame_period_() const {
  if (this->source_ == AmbilightSource::HDMI)
    return this->hdmi_cadence_.period();
  return this->source_ == AmbilightSource::UDP ? this->udp_cadence_.period() : 0U;
}

void SyncBox::set_interpolation(bool enabled) {
  if (this->interpolation_ == enabled)
    return;
  this->interpolation_ = enabled;
  if (this->light_ != nullptr && this->source_ != AmbilightSource::MANUAL)
    this->light_->refresh();
}

uint32_t SyncBox::interpolation_period() const {
  const uint32_t period = this->interpolation_ ? this->input_frame_period_() : 0U;
  constexpr uint32_t FAST_CUT_PERIOD_US = 8000U;
  if (this->scene_cut_frame_ && period > FAST_CUT_PERIOD_US)
    return period - static_cast<uint32_t>((period - FAST_CUT_PERIOD_US) * this->cut_boost_ + 0.5f);
  return period;
}

uint32_t SyncBox::output_smoothing_us() const {
  if (this->source_ == AmbilightSource::MANUAL || this->first_video_frame_ || this->legacy_smoothing_ == 0.0f)
    return 0;
  float smoothing_us = this->smoothing_ms_ * 1000.0f;
  if (this->legacy_smoothing_ > 0.0f)
    smoothing_us = -static_cast<float>(this->input_frame_period_()) / logf(this->legacy_smoothing_);
  if (this->scene_cut_frame_)
    smoothing_us *= 1.0f - this->cut_boost_;
  return static_cast<uint32_t>(smoothing_us + 0.5f);
}

void SyncBox::apply_color_tuning_(float &r, float &g, float &b) const {
  if (this->cmix_on_)
    this->apply_cmix_(r, g, b);
  const float gray = (r + g + b) / 3.0f;
  r = clamp(gray + (r - gray) * this->saturation_, 0.0f, 255.0f);
  g = clamp(gray + (g - gray) * this->saturation_, 0.0f, 255.0f);
  b = clamp(gray + (b - gray) * this->saturation_, 0.0f, 255.0f);
}

void SyncBox::prepare_udp_frame_() {
  if (this->lut_dirty_)
    this->rebuild_lut_();
  for (size_t i = 0; i < this->raw_rgb_.size(); i += 3) {
    float r = this->lutf_[0][this->raw_rgb_[i]];
    float g = this->lutf_[1][this->raw_rgb_[i + 1]];
    float b = this->lutf_[2][this->raw_rgb_[i + 2]];
    this->apply_color_tuning_(r, g, b);
    this->udp_levels_[i] = r;
    this->udp_levels_[i + 1] = g;
    this->udp_levels_[i + 2] = b;
  }
}

void SyncBox::publish_video_target_(bool source_changed) {
  if (this->light_ == nullptr || !this->light_->is_on())
    return;
  const bool hdmi = this->source_ == AmbilightSource::HDMI;
  const auto &levels = hdmi ? this->hdmi_levels_ : this->udp_levels_;
  this->first_video_frame_ = source_changed;
#ifdef SYNCBOX_TIMING_DIAGNOSTICS
  const uint32_t cut_start = strip_wire_micros();
#endif
  this->scene_cut_frame_ = this->scene_cut_.observe(levels, source_changed, this->cut_detection_);
#ifdef SYNCBOX_TIMING_DIAGNOSTICS
  this->timing_.target_start = strip_wire_micros();
  this->timing_.cut_us = this->timing_.target_start - cut_start;
  this->timing_.current.cut = this->scene_cut_frame_;
#endif
  for (size_t i = 0; i < levels.size(); ++i)
    this->aux_levels_[i] = levels[i] * this->video_brightness_;
  this->light_->push_video_f(this->aux_levels_.data(), this->seq_.size(), source_changed);
#ifndef SYNCBOX_TIMING_DIAGNOSTICS
  if (this->scene_cut_frame_)
    ESP_LOGI(TAG, "Ambilight cut detected (%s)", hdmi ? "HDMI" : "UDP RAW");
#endif
}

void SyncBox::set_strip_dither_rate(uint16_t hz) {
  this->strip_dither_rate_hz_ = clamp<uint16_t>(hz, 300, 800);
}

void SyncBox::build_sequence_() {
  // Pierścień zgodnie z zegarem, start w lewym dolnym rogu:
  // lewy (dół->góra), górny (lewo->prawo), prawy (góra->dół), dolny (prawo->lewo).
  std::vector<Segment> ring;
  for (uint8_t side = 0; side < 4; side++)
    for (uint8_t i = 0; i < this->sides_[side]; i++)
      ring.push_back(Segment{side, i});
  const int n = ring.size();
  this->seq_.clear();
  if (n == 0)
    return;
  int start = 0;
  switch (this->start_corner_) {
    case 1:  // top_left = początek boku górnego
      start = this->sides_[0];
      break;
    case 2:  // top_right = początek boku prawego
      start = this->sides_[0] + this->sides_[1];
      break;
    case 3:  // bottom_right = początek boku dolnego
      start = this->sides_[0] + this->sides_[1] + this->sides_[2];
      break;
    default:
      start = 0;
  }
  for (int k = 0; k < n; k++) {
    int idx = this->clockwise_ ? (start + k) % n : ((start - 1 - k) % n + n) % n;
    this->seq_.push_back(ring[idx]);
  }
#ifdef SYNCBOX_SATELLITES
  for (uint8_t side = 0; side < 4; side++)
    this->side_pos_[side].assign(this->sides_[side], 0);
  for (size_t i = 0; i < this->seq_.size(); i++)
    this->side_pos_[this->seq_[i].side][this->seq_[i].index] = (uint8_t) i;
#endif
}

void SyncBox::setup_strip_dma_() {
#if defined(USE_LIBRETINY_VARIANT_BK7238) && CFG_GENERAL_DMA
  if ((REG_READ(GENER_DMA4_REG20_CONF) & GDMA_X_DMA_EN) != 0) {
    ESP_LOGW(TAG, "Strip DMA channel is busy; using CPU transmission");
    return;
  }
  strip_dma_done = xSemaphoreCreateBinaryStatic(&strip_dma_done_storage);
  GDMACFG_TPYES_ST config{};
  config.channel = STRIP_DMA_CHANNEL;
  // The encoded frame is word-aligned, with four UART symbols per source word.
  config.srcdat_width = 32;
  config.dstdat_width = 8;
  config.srcptr_incr = 1;
  config.dst_start_addr = reinterpret_cast<void *>(UART2_FIFO_PORT_REG);
  config.src_module = GDMA_X_SRC_DTCM_RD_REQ;
  config.dst_module = GDMA_X_DST_UART2_TX_REQ;
  config.fin_handler = strip_dma_finished;
  gdma_ctrl(CMD_GDMA_CFG_TYPE4, &config);

  GDMA_CFG_ST channel{};
  channel.channel = STRIP_DMA_CHANNEL;
  gdma_ctrl(CMD_GDMA_CFG_WORK_MODE, &channel);
  gdma_ctrl(CMD_GDMA_CFG_SRCADDR_LOOP, &channel);
  this->strip_dma_ready_ = true;
#if !CFG_SUPPORT_BLE && !defined(SYNCBOX_LOOP_RENDER_HZ)
  const size_t strip_channels = this->total_segments() * 3U;
  this->tx_buf_.reserve(strip_channels * 8U);
  this->strip_pending_levels_.reserve(strip_channels);
  this->strip_sent_colors_.reserve(strip_channels);
  this->strip_report_colors_.reserve(strip_channels);
  strip_wire_mutex = xSemaphoreCreateMutexStatic(&strip_wire_mutex_storage);
  const UBaseType_t priority = std::min<UBaseType_t>(uxTaskPriorityGet(nullptr) + 1U, configMAX_PRIORITIES - 1);
  if (xTaskCreate([](void *box) { static_cast<SyncBox *>(box)->strip_worker_loop_(); }, "syncbox_tx", 768, this,
                  priority, &strip_worker_task) != pdPASS)
    ESP_LOGW(TAG, "Could not start strip output task; using main-loop transmission");
#endif
#endif
}

bool SyncBox::write_strip_dma_(const uint8_t *frame, size_t bytes) {
#if defined(USE_LIBRETINY_VARIANT_BK7238) && CFG_GENERAL_DMA
  if (!this->strip_dma_ready_)
    return false;

  GDMA_CFG_ST channel{};
  channel.channel = STRIP_DMA_CHANNEL;
  xSemaphoreTake(strip_dma_done, 0);
  gdma_ctrl(CMD_GDMA_CLR_FIN_INT_STATUS, &channel);
  channel.param = reinterpret_cast<uintptr_t>(frame);
  gdma_ctrl(CMD_GDMA_SET_SRC_START_ADDR, &channel);
  channel.param = bytes;
  gdma_ctrl(CMD_GDMA_SET_TRANS_LENGTH, &channel);
  channel.param = 1;
  gdma_ctrl(CMD_GDMA_SET_DMA_ENABLE, &channel);

  // Keep the frame buffer and power state valid until DMA has fed the UART.
  // The main task sleeps here; interrupts and the other tasks can keep running.
  const uint32_t wire_ms = (bytes * 8000U + UART_BAUD - 1) / UART_BAUD;
  if (xSemaphoreTake(strip_dma_done, pdMS_TO_TICKS(wire_ms + 6U)) == pdTRUE)
    return true;

  const bool transferred = (REG_READ(GENER_DMA4_REG20_CONF) & GDMA_X_DMA_EN) == 0;
  channel.param = 0;
  gdma_ctrl(CMD_GDMA_SET_DMA_ENABLE, &channel);
  gdma_ctrl(CMD_GDMA_CFG_FIN_INT_ENABLE, &channel);
  gdma_ctrl(CMD_GDMA_CLR_FIN_INT_STATUS, &channel);
  this->strip_dma_ready_ = false;
#ifdef SYNCBOX_TIMING_DIAGNOSTICS
  this->timing_.record({TimingDiagnostics::DMA_TIMEOUT, strip_wire_micros(), this->timing_.wire_id, 0});
#else
  ESP_LOGW(TAG, "Strip DMA completion timed out; using CPU transmission");
#endif
  if (transferred)
    return true;

  // A partial frame must end with a complete latch gap before the CPU retries it.
  wait_strip_uart_fifo();
  delayMicroseconds(this->reset_us_ + 3);
#else
  (void) frame;
  (void) bytes;
#endif
  return false;
}

void SyncBox::cancel_strip_queue_() {
  const InterruptLock lock;
  if (!this->strip_worker_enabled_)
    return;
  this->strip_worker_enabled_ = false;
  this->strip_frame_pending_ = false;
  this->strip_frame_force_ = false;
  this->strip_worker_generation_++;
}

void SyncBox::queue_strip_levels(std::vector<uint16_t> &levels, uint32_t interpolation_us, uint32_t smoothing_us,
                                  bool dither, bool force) {
  if (!this->enabled_) {
    this->set_enable(true);
    delayMicroseconds(2000);
  }
#ifdef SYNCBOX_TIMING_DIAGNOSTICS
  TimingDiagnostics::Frame replaced;
  const uint32_t queued_at = strip_wire_micros();
#endif
  {
    const InterruptLock lock;
#ifdef SYNCBOX_TIMING_DIAGNOSTICS
    if (this->strip_frame_pending_)
      replaced = this->timing_.pending;
    this->timing_.pending = this->timing_.current;
    this->timing_.pending.queued = queued_at;
#endif
    this->strip_pending_levels_.swap(levels);
    this->strip_frame_duration_ = interpolation_us;
    this->strip_frame_smoothing_us_ = smoothing_us;
    this->strip_frame_dither_ = dither;
    this->strip_frame_pending_ = true;
    this->strip_frame_force_ |= force;
  }
#ifdef SYNCBOX_TIMING_DIAGNOSTICS
  const uint32_t wait = queued_at - replaced.queued;
  if (replaced.video && wait > 4000U)
    this->timing_.record({TimingDiagnostics::QUEUE, queued_at, replaced.id, wait - 4000U, {wait, 1}});
#endif
}

bool SyncBox::copy_worker_output(std::vector<float> &levels) const {
  const InterruptLock lock;
  if (!this->last_output_from_worker_)
    return false;
  const auto &colors = this->strip_colors_pending_ ? this->strip_sent_colors_ : this->strip_report_colors_;
  if (colors.size() != levels.size())
    return false;
  std::copy(colors.begin(), colors.end(), levels.begin());
  return true;
}

void SyncBox::strip_worker_loop_() {
#if defined(USE_LIBRETINY_VARIANT_BK7238) && CFG_GENERAL_DMA
  std::vector<uint16_t> levels;
  StripTransition transition;
  std::vector<int8_t> errors;
  std::vector<uint8_t> colors, frame, report;
  const size_t channels = this->total_segments() * 3U;
  levels.reserve(channels);
  transition.reserve(channels);
  errors.reserve(channels);
  colors.reserve(channels);
  frame.reserve(channels * 8U);
  report.reserve(channels);
#ifdef SYNCBOX_TIMING_DIAGNOSTICS
  TimingDiagnostics::Frame trace;
  uint32_t previous_tick = 0;
  bool ticking = false;
#endif
  uint32_t generation = 0;
  bool dither = false;

  while (true) {
#ifdef SYNCBOX_TIMING_DIAGNOSTICS
    const auto notifications = ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    uint32_t tick_period = 0;
#else
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
#endif
    bool force = false, retarget = false;
    uint32_t interpolation_us = 0, smoothing_us = 0;
    {
      const InterruptLock lock;
      if (!this->strip_worker_enabled_)
        continue;
#ifdef SYNCBOX_TIMING_DIAGNOSTICS
      tick_period = this->strip_output_period_us_;
#endif
      if (generation != this->strip_worker_generation_) {
#ifdef SYNCBOX_TIMING_DIAGNOSTICS
        ticking = false;
        trace = {};
#endif
        generation = this->strip_worker_generation_;
        transition.reset();
        errors.clear();
      }
      if (this->strip_frame_pending_) {
#ifdef SYNCBOX_TIMING_DIAGNOSTICS
        trace = this->timing_.pending;
#endif
        levels.swap(this->strip_pending_levels_);
        interpolation_us = this->strip_frame_duration_;
        smoothing_us = this->strip_frame_smoothing_us_;
        dither = this->strip_frame_dither_;
        retarget = true;
        this->strip_frame_pending_ = false;
        force = this->strip_frame_force_;
        this->strip_frame_force_ = false;
      }
    }
    const uint32_t now = strip_wire_micros();
#ifdef SYNCBOX_TIMING_DIAGNOSTICS
    const uint32_t gap = ticking ? now - previous_tick : tick_period;
    previous_tick = now;
    if (!ticking)
      this->worker_zones_.reset();
    if (retarget) {
      const uint32_t wait = now - trace.queued;
      if (wait > 4000U)
        this->timing_.record({TimingDiagnostics::QUEUE, now, trace.id, wait - 4000U, {wait, 0}});
      this->worker_zones_.target(trace, levels, transition, colors, interpolation_us, smoothing_us, now);
    }
#endif
    if (retarget)
      transition.retarget(levels, now, interpolation_us, smoothing_us);
    else
      transition.advance(now);
    if (transition.size() == 0)
      continue;
    if (errors.size() != transition.size()) {
      errors.assign(transition.size(), 0);
      colors.assign(transition.size(), 0);
      force = true;
    }
    bool changed = false;
    for (size_t i = 0; i < transition.size(); ++i) {
      const uint8_t level = strip_output_level(transition.level(i), dither, errors[i]);
      changed |= colors[i] != level;
      colors[i] = level;
    }
#ifdef SYNCBOX_TIMING_DIAGNOSTICS
    this->worker_zones_.rendered(transition, now);
    const uint32_t encode_start = strip_wire_micros();
    const uint32_t calc = encode_start - now;
    const uint32_t missed = ticking && notifications ? uint32_t(notifications - 1) : 0U;
    if (tick_period)
      this->timing_.sample_render(tick_period, gap, calc, missed, retarget);
    // Keep individual timestamps only for stalls long enough to affect video.
    if (tick_period && (gap >= 10000U || calc >= 10000U)) {
      const uint32_t excess = std::max(gap, calc) > tick_period ? std::max(gap, calc) - tick_period : 0;
      this->timing_.record({TimingDiagnostics::RENDER, now, trace.id, excess,
                            {tick_period, gap, calc, missed}});
    }
    ticking = true;
#endif
    if (!force && !changed)
      continue;

    this->encode_strip_frame_(colors.data(), colors.size(), frame);
#ifdef SYNCBOX_TIMING_DIAGNOSTICS
    const uint32_t encoded = strip_wire_micros();
#endif
    xSemaphoreTake(strip_wire_mutex, portMAX_DELAY);
    bool current;
    {
      const InterruptLock lock;
      current = this->strip_worker_enabled_ && generation == this->strip_worker_generation_;
    }
    if (current) {
#ifdef SYNCBOX_TIMING_DIAGNOSTICS
      this->timing_.wire_id = trace.id;
      this->timing_.encode_start = encode_start;
      this->timing_.encoded = encoded;
      this->timing_.locked = strip_wire_micros();
#endif
      this->write_strip_frame_(frame.data(), frame.size());
#ifdef SYNCBOX_TIMING_DIAGNOSTICS
      this->worker_zones_.sent(this->timing_, colors, this->last_tx_end_us_);
#endif
      report = colors;
      const InterruptLock lock;
      if (generation == this->strip_worker_generation_) {
        this->strip_sent_colors_.swap(report);
        this->strip_colors_pending_ = true;
        this->last_output_from_worker_ = true;
      }
    }
    xSemaphoreGive(strip_wire_mutex);
  }
#endif
}

void SyncBox::consume_strip_output_() {
  {
    const InterruptLock lock;
    if (!this->strip_colors_pending_)
      return;
    this->strip_sent_colors_.swap(this->strip_report_colors_);
    this->strip_colors_pending_ = false;
  }
  this->publish_strip_colors_(this->strip_report_colors_.data(), this->strip_report_colors_.size() / 3U, true);
}

void SyncBox::encode_strip_frame_(const uint8_t *rgb, size_t channels, std::vector<uint8_t> &frame) const {
  frame.resize(channels * 8U);
  size_t offset = 0;
  for (size_t i = 0; i < channels; i += 3) {
    for (uint8_t channel : this->order_) {
      const uint8_t color = rgb[i + channel];
      for (int bit = 7; bit >= 0; --bit)
        frame[offset++] = (color & (1U << bit)) ? UART_BIT1 : UART_BIT0;
    }
  }
}

void SyncBox::write_strip_frame_(const uint8_t *frame, size_t bytes) {
  const uint32_t start = strip_wire_micros();
  const int32_t since = static_cast<int32_t>(start - this->last_tx_end_us_);
  const uint32_t reset_wait = since < static_cast<int32_t>(this->reset_us_)
                                  ? this->reset_us_ - std::max<int32_t>(since, 0) + 1U
                                  : 0U;
  if (reset_wait)
    delayMicroseconds(reset_wait);

#ifdef SYNCBOX_TIMING_DIAGNOSTICS
  const uint32_t send = strip_wire_micros();
  uint32_t fed;
#endif
  const bool dma = this->write_strip_dma_(frame, bytes);
  if (dma) {
#ifdef SYNCBOX_TIMING_DIAGNOSTICS
    fed = strip_wire_micros();
#endif
    wait_strip_uart_fifo();
  } else {
    const InterruptLock lock;
    Serial2.write(frame, bytes);
#ifdef SYNCBOX_TIMING_DIAGNOSTICS
    fed = strip_wire_micros();
#endif
    wait_strip_uart_fifo();
  }
  delayMicroseconds(3);
  this->last_tx_end_us_ = strip_wire_micros();
  this->last_tx_ms_ = millis();
  this->frames_out_ = this->frames_out_ + 1U;
#ifdef SYNCBOX_TIMING_DIAGNOSTICS
  // UART 6N1 transmits eight bits per encoded byte.
  const uint32_t nominal = (bytes * 8000U + UART_BAUD / 1000U - 1) / (UART_BAUD / 1000U);
  this->timing_.wire_done(start, send, fed, this->last_tx_end_us_, nominal + reset_wait, dma);
#endif
}

void SyncBox::transmit(const uint8_t *rgb, size_t num_leds, bool light_on) {
  if (!this->uart_ready_ || num_leds == 0)
    return;

  this->cancel_strip_queue_();
  {
    const InterruptLock lock;
    this->strip_colors_pending_ = false;
    this->last_output_from_worker_ = false;
  }
  if (!light_on)
    this->output_active_ = false;

  if (light_on && !this->enabled_) {
    this->set_enable(true);
    delayMicroseconds(2000);
  }

#ifdef SYNCBOX_TIMING_DIAGNOSTICS
  const uint32_t encode_start = strip_wire_micros();
#endif
  this->encode_strip_frame_(rgb, num_leds * 3U, this->tx_buf_);
#ifdef SYNCBOX_TIMING_DIAGNOSTICS
  const uint32_t encoded = strip_wire_micros();
#endif
#if defined(USE_LIBRETINY_VARIANT_BK7238) && CFG_GENERAL_DMA
  if (strip_worker_task != nullptr)
    xSemaphoreTake(strip_wire_mutex, portMAX_DELAY);
#endif
#ifdef SYNCBOX_TIMING_DIAGNOSTICS
  this->timing_.wire_id = this->timing_.current.id;
  this->timing_.encode_start = encode_start;
  this->timing_.encoded = encoded;
  this->timing_.locked = strip_wire_micros();
#endif
  this->write_strip_frame_(this->tx_buf_.data(), this->tx_buf_.size());
#if defined(USE_LIBRETINY_VARIANT_BK7238) && CFG_GENERAL_DMA
  if (strip_worker_task != nullptr)
    xSemaphoreGive(strip_wire_mutex);
#endif
  this->publish_strip_colors_(rgb, num_leds, light_on);

  if (!light_on && this->enabled_ && this->enable_follows_light_)
    this->set_enable(false);
}

void SyncBox::publish_strip_colors_(const uint8_t *rgb, size_t num_leds, bool light_on) {
  this->update_average_(rgb, num_leds, light_on);
#ifdef SYNCBOX_SATELLITES
  if (!light_on) {
    this->sat_rgb_.clear();
    this->send_satellites_(rgb, num_leds, false, true);  // czern od razu
  } else if (!this->satellites_.empty()) {
    // Cache the colors for UDP transmission at each receiver's own cadence.
    this->sat_rgb_.assign(rgb, rgb + num_leds * 3);
  }
#endif
}

void SyncBox::loop() {
  const uint32_t now = millis();
#ifdef SYNCBOX_TIMING_DIAGNOSTICS
  auto &timing = this->timing_;
  timing.begin_loop(strip_wire_micros(), this->source_ != AmbilightSource::MANUAL);
#endif
  const bool received_udp_frame = this->poll_raw_(now);
  bool received_hdmi_frame = false;
#ifdef SYNCBOX_VIDEO
  const bool udp_active = this->raw_activity_.active();
  if (this->skip_hdmi_ != udp_active) {
    this->skip_hdmi_ = udp_active;
    this->hdmi_target_ready_ = false;
    this->hdmi_cadence_ = {};
  }
  const uint32_t captures = this->frames_total_;
  const bool spi_activity = captures != this->last_hdmi_count_;
  this->last_hdmi_count_ = captures;
  const bool consumed_hdmi_frame = this->frame_ready_;
  if (consumed_hdmi_frame && !udp_active) {
#ifdef SYNCBOX_TIMING_DIAGNOSTICS
    const uint32_t hdmi_start = strip_wire_micros();
    timing.current.received = this->hdmi_received_us_;
#endif
    received_hdmi_frame = this->process_frame_();
    this->hdmi_target_ready_ = received_hdmi_frame;
#ifdef SYNCBOX_TIMING_DIAGNOSTICS
    timing.hdmi_us = strip_wire_micros() - hdmi_start;
#endif
#ifdef SYNCBOX_SATELLITES
    // Satelita `full` wysyla cale pole pozniej, z konca loop(). Kopia teraz, poki bufor nalezy do petli: po zwolnieniu
    // flagi watek SPI wpisuje do frame_buf_ nastepna klatke i pakiety szlyby z dwoch klatek naraz.
    if (this->sat_full_ && received_hdmi_frame) {
      const uint8_t *f = this->frame_buf_;
      this->full_snap_.assign(f, f + (size_t) this->grid_w_ * this->grid_h_ * 3);
    }
#endif
  }
  const bool sig = this->hdmi_activity_.update(now, spi_activity, true, this->signal_timeout_ms_);
  const bool signal_changed = sig != this->signal_;
  if (signal_changed) {
    this->signal_ = sig;
    if (!sig)
      this->hdmi_cadence_ = {};
    ESP_LOGD(TAG, "Signal from the video chip: %s", sig ? "present" : "none");
  }
#ifdef USE_BINARY_SENSOR
  if (this->signal_sensor_ != nullptr && (signal_changed || !this->signal_sensor_->has_state()))
    this->signal_sensor_->publish_state(sig);
#endif
  if (received_hdmi_frame)
    this->log_stats_();
  if (consumed_hdmi_frame)
    this->frame_ready_ = false;
#endif
  const bool source_changed = this->update_source_();
  const bool clock_changed = this->update_strip_clock_();
  if (this->source_ == AmbilightSource::MANUAL) {
    this->render_output_(clock_changed);
  } else if (this->light_ != nullptr) {
    this->output_active_ = false;
    const bool udp = this->source_ == AmbilightSource::UDP;
    if (source_changed || (udp ? received_udp_frame : received_hdmi_frame)) {
#ifdef SYNCBOX_TIMING_DIAGNOSTICS
      ++timing.current.id;
      timing.current.video = !source_changed;
      if (udp)
        timing.current.received = timing.last_rx;
#endif
      if (udp) {
#ifdef SYNCBOX_TIMING_DIAGNOSTICS
        const uint32_t color_start = strip_wire_micros();
#endif
        this->prepare_udp_frame_();
#ifdef SYNCBOX_TIMING_DIAGNOSTICS
        timing.color_us = strip_wire_micros() - color_start;
#endif
      }
      this->publish_video_target_(source_changed);
#ifdef SYNCBOX_TIMING_DIAGNOSTICS
      timing.prepared(strip_wire_micros(), udp);
      timing.current.video = false;
#endif
    } else if (clock_changed) {
      this->light_->refresh();
    } else if (!this->uses_strip_worker() && this->strip_output_period_us_ != 0 &&
               this->strip_output_due_(micros(), false)) {
      this->light_->refresh_video_output();
    } else {
      this->light_->refresh_transition();
    }
  }
#ifdef USE_SENSOR
  if (this->input_fps_sensor_ != nullptr) {
    const uint32_t period = this->input_frame_period_();
    const bool first_estimate = period != 0 && this->input_fps_sensor_->state == 0.0f;
    if (source_changed || !this->input_fps_sensor_->has_state() || first_estimate ||
        now - this->last_input_fps_ms_ >= 10000U) {
      this->last_input_fps_ms_ = now;
      const float fps = period == 0 ? 0.0f : std::round(10000000.0f / period) * 0.1f;
      if (!this->input_fps_sensor_->has_state() || fps != this->input_fps_sensor_->state)
        this->input_fps_sensor_->publish_state(fps);
    }
  }
#endif
  this->consume_strip_output_();
#ifdef SYNCBOX_TIMING_DIAGNOSTICS
  if (source_changed && this->source_ == AmbilightSource::UDP) {
    ESP_LOGI("syncbox.timing", "UDP output=%s period=%uus dither=%s late=%ums log_interval=%ums",
             this->uses_strip_worker() ? "worker" : "loop", (unsigned) this->strip_output_period_us_,
             YESNO(this->light_ != nullptr && this->uses_output_dithering()),
             (unsigned) (SYNCBOX_UDP_LATE_US / 1000), (unsigned) (SYNCBOX_LOG_INTERVAL_US / 1000));
  }
  timing.service_network(strip_wire_micros());
  const uint32_t log_start = strip_wire_micros();
  timing.report_render(log_start, this->frames_out_, this->uses_strip_worker(), this->strip_output_period_us_);
  timing.flush(timing.loop_start, strip_wire_micros);
  timing.log_us = strip_wire_micros() - log_start;
#endif

  // Okresowe odswiezanie: jesli przez refresh_interval nic nie poszlo do tasmy, wyslij bufor ponownie
  // (uklady SM16703 po zaklóceniu albo po wlaczeniu zasilania moga trzymac smieci / biel).
  if (this->refresh_interval_ms_ != 0 && this->light_ != nullptr && this->light_->is_on() &&
      (int32_t) (now - this->last_tx_ms_) >= (int32_t) this->refresh_interval_ms_)
    this->light_->refresh();  // (roznica bez znaku dawala tu drugi zapis tasmy zaraz po kazdej klatce)

  const uint32_t strip_now = millis();
  const uint32_t strip_elapsed = strip_now - this->strip_stats_ms_;
  if (strip_elapsed >= 15000U) {
    const uint32_t completed = this->frames_out_;
    this->led_fps_ = (completed - this->stats_frames_out_) * 1000.0f / strip_elapsed;
    this->stats_frames_out_ = completed;
    this->strip_stats_ms_ = strip_now;
  }

  if (now - this->last_stats_ms_ >= 60000) {
#ifdef SYNCBOX_TIMING_DIAGNOSTICS
    const uint32_t stats_start = strip_wire_micros();
#endif
    const float dt = (now - this->last_stats_ms_) / 1000.0f;
    const uint32_t fin = this->frames_total_;
    this->video_fps_ = (fin - this->stats_frames_in_) / dt;
    this->stats_frames_in_ = fin;
    this->last_stats_ms_ = now;
#ifdef SYNCBOX_TIMING_DIAGNOSTICS
    timing.stats60_us = strip_wire_micros() - stats_start;
#endif
  }
#ifdef USE_TEXT_SENSOR
  if (this->avg_sensor_ != nullptr && this->avg_dirty_ && (uint32_t) (now - this->avg_published_ms_) >= 2000) {
    const Color c = this->avg_color_;
    const int dr = abs((int) c.r - this->avg_published_.r), dg = abs((int) c.g - this->avg_published_.g),
              db = abs((int) c.b - this->avg_published_.b);
    if (dr + dg + db >= 6 || !this->avg_sensor_->has_state()) {
      char buf[8];
      snprintf(buf, sizeof(buf), "#%02X%02X%02X", c.r, c.g, c.b);
      this->avg_sensor_->publish_state(buf);
      this->avg_published_ = c;
      this->avg_published_ms_ = now;
    }
    this->avg_dirty_ = false;
  }
#endif
#ifdef SYNCBOX_SATELLITES
  // Keep the receiver's stream alive even if the physical strip has not changed.
  if (!this->sat_rgb_.empty() && this->light_ != nullptr && this->light_->is_on())
    this->send_satellites_(this->sat_rgb_.data(), this->sat_rgb_.size() / 3, true, false);
#endif
#ifdef SYNCBOX_TIMING_DIAGNOSTICS
  timing.loop_end = strip_wire_micros();
#endif
}

bool SyncBox::video_active_() const {
  return this->mode_ == MODE_VIDEO && this->source_ == AmbilightSource::HDMI && this->light_ != nullptr &&
         this->light_->is_on();
}

// Tablica: wartosc z klatki (0..255) -> po poziomach, balansie bieli i gammie. Przeliczana po zmianie parametrow.
void SyncBox::rebuild_lut_() {
  const float span = (float) (this->level_white_ - this->level_black_);
  for (int c = 0; c < 3; c++) {
    for (int i = 0; i < 256; i++) {
      float v = ((float) i - this->level_black_) / (span > 0 ? span : 1.0f);
      v = clamp(v, 0.0f, 1.0f) * this->wb_[c];
      v = clamp(v, 0.0f, 1.0f);
      const float gm = this->video_gamma_ * this->gamma_ch_[c];
      if (gm != 1.0f)
        v = powf(v, gm);
      this->lut_[c][i] = (uint8_t) (v * 255.0f + 0.5f);
      this->lutf_[c][i] = v * 255.0f;
    }
  }
  this->lut_dirty_ = false;
}

void SyncBox::update_average_(const uint8_t *rgb, size_t num_leds, bool light_on) {
  Color c = Color::BLACK;
  if (light_on && num_leds > 0) {
    uint32_t r = 0, g = 0, b = 0;
    for (size_t i = 0; i < num_leds; i++) {
      r += rgb[i * 3];
      g += rgb[i * 3 + 1];
      b += rgb[i * 3 + 2];
    }
    c = Color((uint8_t) (r / num_leds), (uint8_t) (g / num_leds), (uint8_t) (b / num_leds));
  }
  if (c.r != this->avg_color_.r || c.g != this->avg_color_.g || c.b != this->avg_color_.b) {
    this->avg_color_ = c;
    this->avg_dirty_ = true;
  }
}

void SyncBox::set_satellites_enabled(bool b) {
  if (b == this->satellites_enabled_)
    return;
  this->satellites_enabled_ = b;
  ESP_LOGI(TAG, "Satellites: %s", b ? "enabled" : "disabled");
#ifdef SYNCBOX_SATELLITES
  if (!b) {
    // zgas satelity: ramka czerni, bez limitu fps
    std::vector<uint8_t> black(this->seq_.size() * 3, 0);
    this->satellites_enabled_ = true;
    this->send_satellites_(black.data(), this->seq_.size(), false, true);
    this->satellites_enabled_ = false;
  } else if (this->light_ != nullptr) {
    this->light_->refresh();
  }
#endif
}

#ifdef SYNCBOX_SATELLITES
void SyncBox::add_satellite(const std::string &name, const std::string &address, uint16_t port, uint8_t mode,
                            uint16_t leds, float brightness, uint8_t max_fps, uint32_t transition_ms, float gamma) {
  Satellite sat;
  sat.name = name;
  sat.address = address;
  sat.port = port;
  sat.mode = mode;
  if (mode == SAT_FULL)
    this->sat_full_ = true;
  sat.leds = leds == 0 ? 1 : (leds > 170 ? 170 : leds);
  sat.brightness = clamp(brightness, 0.0f, 1.0f);
  sat.min_interval_us = 1000000 / (max_fps == 0 ? 1 : max_fps);
  sat.tau_us = transition_ms * 1000u;
  sat.gamma = gamma < 1.0f ? 1.0f : gamma;
  memset(&sat.addr, 0, sizeof(sat.addr));
  this->satellites_.push_back(sat);
}

void SyncBox::set_satellite_blur(uint8_t radius, bool closed) {
  if (this->satellites_.empty())
    return;
  this->satellites_.back().blur = radius;
  this->satellites_.back().closed = closed;
}

void SyncBox::add_satellite_segment(float u0, float u1, uint16_t leds) {
  if (this->satellites_.empty() || leds == 0)
    return;
  this->satellites_.back().segs.push_back(SatSegment{u0, u1, leds});
}

// Punkt u obwodu ekranu (opis u przy SatSegment) jako mieszanka dwoch sekcji tasmy TV. Miedzy srodkami sasiednich
// sekcji tego samego boku interpolacja liniowa; bok bez sekcji (zwykle dolny) to plynne przejscie od ostatniej sekcji
// boku przed nim do pierwszej sekcji boku za nim. false = tasma bez sekcji.
bool SyncBox::ring_tap_(float u, SatTap &tap) const {
  u -= 4.0f * floorf(u / 4.0f);
  int side = (int) u;
  if (side > 3)
    side = 3;
  const float t = u - (float) side;
  float f;  // udzial drugiej sekcji
  const int n = (int) this->side_pos_[side].size();
  if (n > 0) {
    float x = t * (float) n - 0.5f;
    if (x < 0.0f)
      x = 0.0f;
    if (x > (float) (n - 1))
      x = (float) (n - 1);
    const int i0 = (int) x;
    const int i1 = i0 + 1 < n ? i0 + 1 : n - 1;
    f = x - (float) i0;
    tap.pa = this->side_pos_[side][i0];
    tap.pb = this->side_pos_[side][i1];
  } else {
    int before = 0, after = 0;  // ile pustych bokow przed tym i za tym (w ciagu pustych)
    while (before < 3 && this->side_pos_[(side + 3 - before) & 3].empty())
      before++;
    while (after < 3 && this->side_pos_[(side + 1 + after) & 3].empty())
      after++;
    const auto &prev = this->side_pos_[(side + 3 - before) & 3];
    const auto &next = this->side_pos_[(side + 1 + after) & 3];
    if (prev.empty() || next.empty())
      return false;
    f = ((float) before + t) / (float) (before + 1 + after);
    tap.pa = prev.back();
    tap.pb = next.front();
  }
  tap.fw = (uint16_t) (f * 256.0f + 0.5f);
  return true;
}

// Raz, przy pierwszej wysylce: wagi diod (SAT_ROOM), bufor stanu i tablica kodowania gamma.
void SyncBox::prepare_satellite_(Satellite &sat) {
  sat.prepared = true;
  size_t px = 1;  // tryby jednego koloru
  if (sat.mode == SAT_ROOM) {
    sat.taps.clear();
    for (const auto &sg : sat.segs) {
      for (uint16_t j = 0; j < sg.leds && sat.taps.size() < 170; j++) {
        SatTap tap{0, 0, 0};
        this->ring_tap_(sg.u0 + (sg.u1 - sg.u0) * ((float) j + 0.5f) / (float) sg.leds, tap);
        sat.taps.push_back(tap);
      }
    }
    px = sat.taps.size();
  } else if (sat.mode == SAT_MIRROR) {
    px = std::min<size_t>(this->seq_.size(), 170);
  }
  sat.state.assign(px * 3, 0);
  sat.enc.clear();
  if (sat.gamma > 1.001f) {
    sat.enc.resize(1021);
    const float inv = 1.0f / sat.gamma;
    for (int i = 0; i <= 1020; i++)
      sat.enc[i] = (uint8_t) (255.0f * powf((float) i / 1020.0f, inv) + 0.5f);
  }
}

void SyncBox::send_raw_satellite_(Satellite &sat, const uint8_t *data, size_t channels) {
  if (!sat.resolved) {
    sat.addrlen = socket::set_sockaddr(reinterpret_cast<struct sockaddr *>(&sat.addr), sizeof(sat.addr),
                                      sat.address.c_str(), sat.port);
    sat.resolved = sat.addrlen != 0;
    if (!sat.resolved) {
      ESP_LOGW(TAG, "Satellite %s: invalid IPv4 destination", sat.name.c_str());
      return;
    }
  }
  if (!this->udp_) {
    auto sender = socket::socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (!sender || sender->setblocking(false) < 0)
      return;
    this->udp_ = std::move(sender);
  }
  const auto *destination = reinterpret_cast<const struct sockaddr *>(&sat.addr);
  if (this->udp_->sendto(data, channels, 0, destination, sat.addrlen) < 0)
    this->sat_errors_++;
  else
    this->sat_packets_++;
}

void SyncBox::send_satellites_(const uint8_t *rgb, size_t num_leds, bool light_on, bool force) {
  if (this->satellites_.empty() || !this->satellites_enabled_ || !network::is_connected())
    return;
  const uint32_t now = micros();
  // Enforce max_fps using elapsed time since the last packet.
  bool any_due = force;
  for (auto &sat : this->satellites_)
    if ((uint32_t) (now - sat.last_tx_us) >= sat.min_interval_us)
      any_due = true;
  if (!any_due)
    return;

  // srednie: cala tasma + kazdy bok (wg kolejnosci sekcji seq_)
  uint32_t sum[5][3] = {{0}};
  uint32_t cnt[5] = {0};
  const size_t n = std::min(num_leds, this->seq_.size());
  for (size_t i = 0; i < n; i++) {
    const uint8_t side = this->seq_[i].side < 4 ? this->seq_[i].side : 0;
    for (uint8_t c = 0; c < 3; c++) {
      sum[4][c] += rgb[i * 3 + c];
      sum[side][c] += rgb[i * 3 + c];
    }
    cnt[4]++;
    cnt[side]++;
  }

  uint8_t data[RAW_MAX_PIXELS * 3];
  for (auto &sat : this->satellites_) {
    if (!force && (uint32_t) (now - sat.last_tx_us) < sat.min_interval_us)
      continue;
    const uint32_t t_sat = micros();
    const float br = light_on ? sat.brightness : 0.0f;
    if (sat.mode == SAT_FULL) {
#ifdef SYNCBOX_VIDEO
      // Send the whole HDMI field row by row. UDP RAW needs a single fixed-size datagram.
      const float field_brightness = this->video_active_() ? br : 0.0f;
      const size_t total_px = this->full_snap_.size() / 3;
      const uint8_t *f = this->full_snap_.data();
      const uint8_t ir = this->pix_order_[0], ig = this->pix_order_[1], ib = this->pix_order_[2];
      if (this->lut_dirty_)
        this->rebuild_lut_();

      for (size_t i = 0; i < total_px; i++) {
        const uint8_t *p = f + i * 3;
        data[i * 3] = (uint8_t) (this->lut_[0][p[ir]] * field_brightness + 0.5f);
        data[i * 3 + 1] = (uint8_t) (this->lut_[1][p[ig]] * field_brightness + 0.5f);
        data[i * 3 + 2] = (uint8_t) (this->lut_[2][p[ib]] * field_brightness + 0.5f);
      }
      this->send_raw_satellite_(sat, data, total_px * 3);
#endif
      sat.last_tx_us = now;
      const uint32_t us_full = micros() - t_sat;      // czas obslugi liczony takze dla `full`
      this->sat_us_sum_ += us_full;
      this->sat_us_cnt_++;
      if (us_full > this->sat_us_max_)
        this->sat_us_max_ = us_full;
      continue;
    }
    // Pozostale tryby: kolor docelowy kazdej diody (1/256 poziomu tasmy) -> wygladzanie w czasie -> jasnosc ->
    // kodowanie gamma pod odbiornik. Wejscie to bufor tasmy po ditheringu (skacze o 1 poziom miedzy zapisami), wiec
    // bez wygladzania i z gamma odbiornika ciemne kolory migotalyby.
    if (!sat.prepared)
      this->prepare_satellite_(sat);
    const size_t px = sat.state.size() / 3;
    static int32_t tgt[170 * 3];
    if (sat.mode == SAT_ROOM) {
      for (size_t k = 0; k < px; k++) {
        const SatTap &tp = sat.taps[k];
        if (tp.pa >= num_leds || tp.pb >= num_leds) {
          tgt[k * 3] = tgt[k * 3 + 1] = tgt[k * 3 + 2] = 0;
          continue;
        }
        for (uint8_t c = 0; c < 3; c++)
          tgt[k * 3 + c] = (int32_t) rgb[tp.pa * 3 + c] * (256 - tp.fw) + (int32_t) rgb[tp.pb * 3 + c] * tp.fw;
      }
      // Rozmycie wzdluz tasmy lampy: dwa razy srednia z diod w promieniu `blur` (razem okno trojkatne +-2 x blur).
      // W petli zamknietej okno przechodzi przez poczatek tasmy, w otwartej jest przycinane do koncow.
      if (sat.blur != 0 && px > 1) {
        static int32_t tmp[170 * 3];
        const int r = sat.blur, n = (int) px;
        for (uint8_t pass = 0; pass < 2; pass++) {
          const int32_t *src = pass == 0 ? tgt : tmp;
          int32_t *dst = pass == 0 ? tmp : tgt;
          for (int k = 0; k < n; k++) {
            int32_t acc[3] = {0, 0, 0};
            int m = 0;
            for (int j = k - r; j <= k + r; j++) {
              int q = j;
              if (sat.closed) {
                q %= n;
                if (q < 0)
                  q += n;
              } else if (q < 0 || q >= n) {
                continue;
              }
              acc[0] += src[q * 3];
              acc[1] += src[q * 3 + 1];
              acc[2] += src[q * 3 + 2];
              m++;
            }
            dst[k * 3] = acc[0] / m;
            dst[k * 3 + 1] = acc[1] / m;
            dst[k * 3 + 2] = acc[2] / m;
          }
        }
      }
    } else if (sat.mode == SAT_MIRROR) {
      for (size_t i = 0; i < px * 3; i++)
        tgt[i] = i < num_leds * 3 ? (int32_t) rgb[i] << 8 : 0;
    } else {
      int idx = 4;  // average
      if (sat.mode >= SAT_LEFT && sat.mode <= SAT_BOTTOM)
        idx = sat.mode - SAT_LEFT;
      if (cnt[idx] == 0)
        idx = 4;
      for (uint8_t c = 0; c < 3; c++)
        tgt[c] = cnt[idx] != 0 ? (int32_t) ((sum[idx][c] << 8) / cnt[idx]) : 0;
    }
    // udzial nowej wartosci: 1 - exp(-dt / tau); przy zgaszonym swietle i bez wygladzania od razu
    int32_t a16 = 65536;
    if (light_on && sat.tau_us != 0) {
      uint32_t dt = now - sat.last_tx_us;
      if (dt < sat.tau_us * 8u)
        a16 = (int32_t) (65536.0f * (1.0f - expf(-(float) dt / (float) sat.tau_us)));
    }
    const int32_t br8 = (int32_t) (br * 256.0f + 0.5f);
    const bool use_enc = !sat.enc.empty();
    const size_t out_px = (sat.mode == SAT_ROOM || sat.mode == SAT_MIRROR) ? px : sat.leds;
    for (size_t k = 0; k < out_px; k++) {
      const size_t sp = px == 1 ? 0 : k;
      for (uint8_t c = 0; c < 3; c++) {
        if (k < px) {
          int32_t &st = sat.state[sp * 3 + c];
          st += (int32_t) (((int64_t) (tgt[sp * 3 + c] - st) * a16) >> 16);
        }
        int32_t v = (sat.state[sp * 3 + c] * br8) >> 8;  // 1/256 poziomu
        v = v < 0 ? 0 : (v > 65280 ? 65280 : v);
        data[k * 3 + c] = use_enc ? sat.enc[(v + 32) >> 6] : (uint8_t) ((v + 128) >> 8);
      }
    }
    // Diagnostyka (przelacznik "log sekcji"), raz na sekunde dla satelity "obwod pokoju": kolory sekcji tasmy TV
    // (sat-we: L, G, P, D jak w logu sekcji), kolory docelowe diod lampy przed wygladzaniem (sat-cel) i bajty wyslane do
    // lampy (sat-wy), do 75 pierwszych diod.
    if (sat.mode == SAT_ROOM && this->log_sections_ && (uint32_t) (millis() - this->sat_log_ms_) >= 1000) {
      this->sat_log_ms_ = millis();
      static char buf[470];
      int p = 0;
      static const char NAMES[4] = {'L', 'T', 'R', 'B'};
      buf[0] = 0;
      for (uint8_t side = 0; side < 4; side++) {
        if (this->side_pos_[side].empty())
          continue;
        p += snprintf(buf + p, sizeof(buf) - p, "%c:", NAMES[side]);
        for (uint8_t pos : this->side_pos_[side])
          if (pos < num_leds && p < (int) sizeof(buf) - 8)
            p += snprintf(buf + p, sizeof(buf) - p, "%02X%02X%02X ", rgb[pos * 3], rgb[pos * 3 + 1], rgb[pos * 3 + 2]);
      }
      ESP_LOGI(TAG, "sat-in %s", buf);
      p = 0;
      buf[0] = 0;
      for (size_t i = 0; i < px && i < 75; i++)
        p += snprintf(buf + p, sizeof(buf) - p, "%02X%02X%02X", (unsigned) ((tgt[i * 3] + 128) >> 8),
                      (unsigned) ((tgt[i * 3 + 1] + 128) >> 8), (unsigned) ((tgt[i * 3 + 2] + 128) >> 8));
      ESP_LOGI(TAG, "sat-target %s", buf);
      p = 0;
      buf[0] = 0;
      for (size_t i = 0; i < out_px && i < 75; i++)
        p += snprintf(buf + p, sizeof(buf) - p, "%02X%02X%02X", data[i * 3], data[i * 3 + 1], data[i * 3 + 2]);
      ESP_LOGI(TAG, "sat-out %s", buf);
    }
    this->send_raw_satellite_(sat, data, out_px * 3);
    sat.last_tx_us = now;
    const uint32_t us = micros() - t_sat;
    this->sat_us_sum_ += us;
    this->sat_us_cnt_++;
    if (us > this->sat_us_max_)
      this->sat_us_max_ = us;
  }
}
#endif

#ifdef SYNCBOX_VIDEO
void SyncBox::spi_task_() {
  struct spi_message msg;
  const uint16_t fs = this->frame_size_;
  while (true) {
    // znacznik na końcu bufora: po transferze mówi, czy klatka była pełna
    this->rx_buf_[fs - 1] = 0xA5;
    this->rx_buf_[fs - 2] = 0x5A;
    this->rx_buf_[fs - 3] = 0xA5;
    msg.send_buf = nullptr;
    msg.send_len = 0;
    msg.recv_buf = this->rx_buf_;
    msg.recv_len = fs;
    bk_spi_slave_dma_xfer(&msg);  // blokuje do odebrania fs bajtów lub do końca CS
    const bool complete =
        !(this->rx_buf_[fs - 1] == 0xA5 && this->rx_buf_[fs - 2] == 0x5A && this->rx_buf_[fs - 3] == 0xA5);
    if (!complete) {
      this->frames_partial_++;
      continue;
    }
    this->frames_total_++;
    // Keep draining SPI DMA so the next capture is fresh on UDP timeout.
    if (this->skip_hdmi_)
      continue;
    if (!this->frame_ready_) {
      memcpy(this->frame_buf_, this->rx_buf_, fs);
      this->hdmi_received_us_ = strip_wire_micros();
      this->frame_ready_ = true;
      this->enable_loop_soon_any_context();
    } else {
      this->frames_dropped_++;  // petla glowna nie zdazyla przetworzyc poprzedniej klatki
    }
  }
}

void SyncBox::update_crop_(const uint8_t *rows, const uint8_t *cols, const uint8_t *cols_mid) {
  // rows / cols: najjasniejsza skladowa w wierszu / kolumnie pola; cols_mid: to samo z wierszy wokol srodka ekranu
  const int W = this->grid_w_, H = this->grid_h_;
  // Najwiekszy pas z jednej strony: 1/4 wysokosci i 1/4 szerokosci (obraz 2,39:1 to 12,5 % wysokosci, 4:3 to 12,5 %
  // szerokosci, 1:1 to 22 %). Szerszy czarny obszar (pionowe wideo, logo na czarnym tle) nie jest pasem: boki
  // zostaja ciemne albo dostaja doswietlenie ze srodka.
  const int max_v = H / 4, max_h = W / 4;
  bool any_bright = false;
  for (int y = 0; y < H; y++)
    if (rows[y] >= LUM_DARK)
      any_bright = true;
  if (!any_bright)
    return;  // czarny ekran: nie zmieniaj kadru
  int top = 0, bot = 0, left = 0, right = 0;
  while (top <= max_v && top < H && rows[top] < LUM_BAR)
    top++;
  while (bot <= max_v && bot < H && rows[H - 1 - bot] < LUM_BAR)
    bot++;
  if (top > max_v)
    top = 0;  // ciemny obszar wiekszy niz jakikolwiek pas: to obraz, nie pas
  if (bot > max_v)
    bot = 0;
  while (left <= max_h && left < W && cols[left] < LUM_BAR)
    left++;
  while (right <= max_h && right < W && cols[W - 1 - right] < LUM_BAR)
    right++;
  // Rozmycie w ESP32 (wzdluz gornej i dolnej krawedzi poziome) wciaga obraz do 2-3 kolumn pasa, wiec pas liczony
  // z calych kolumn jest za waski. W srodkowych wierszach rozmycie jest pionowe: tam granica jest ostra, z jedna
  // kolumna polcienia. Przesuwamy granice do pierwszej kolumny samego obrazu.
  const auto refine = [&](int n, bool from_left) {
    if (n == 0 || n > max_h)
      return n;
    const auto at = [&](int i) { return (int) cols_mid[from_left ? i : W - 1 - i]; };
    for (int k = 0; k < 3 && n < max_h && at(n) < LUM_BAR; k++)
      n++;
    if (n < max_h && n + 1 < W && at(n) * 2 < at(n + 1))
      n++;  // kolumna polcienia
    return n;
  };
  left = refine(left, true);
  right = refine(right, false);
  if (left > max_h || right > max_h) {
    left = right = 0;
  } else {
    // pasy boczne sa symetryczne; rozne szerokosci oznaczaja ciemny fragment obrazu z jednej strony
    const int d = left > right ? left - right : right - left;
    left = right = d > 1 ? 0 : std::min(left, right);
  }
  const Crop cand{(uint8_t) left, (uint8_t) top, (uint8_t) (W - 1 - right), (uint8_t) (H - 1 - bot)};
  if (cand == this->crop_) {
    this->pending_crop_ = cand;
    this->pending_count_ = 0;
    return;
  }
  if (cand == this->pending_crop_) {
    if (this->pending_count_ < 255)
      this->pending_count_++;
  } else {
    this->pending_crop_ = cand;
    this->pending_count_ = 0;
  }
  const bool grows = cand.x0 <= this->crop_.x0 && cand.x1 >= this->crop_.x1 && cand.y0 <= this->crop_.y0 &&
                     cand.y1 >= this->crop_.y1;
  if (this->pending_count_ >= (grows ? CROP_GROW_FRAMES : CROP_SHRINK_FRAMES)) {
    this->crop_ = cand;
    ESP_LOGI(TAG, "Crop: x %u..%u, y %u..%u", cand.x0, cand.x1, cand.y0, cand.y1);
  }
}

void SyncBox::cell_range_(uint8_t side, uint8_t index, uint8_t &xa, uint8_t &xb, uint8_t &ya, uint8_t &yb) const {
  const int cx0 = this->crop_.x0, cx1 = this->crop_.x1, cy0 = this->crop_.y0, cy1 = this->crop_.y1;
  const int cw = cx1 - cx0 + 1, ch = cy1 - cy0 + 1;
  int n = this->sides_[side];
  if (n <= 0)
    n = 1;
  const int d = this->depth_;
  const int off = this->side_offset_[side];

  auto span = [](int base, int total, int count, int i, bool reverse, int &a, int &b) {
    const float step = (float) total / (float) count;
    const int k = reverse ? (count - 1 - i) : i;
    a = base + (int) floorf(k * step + 1e-4f);
    b = base + (int) ceilf((k + 1) * step - 1e-4f) - 1;
    if (b < a)
      b = a;
  };

  int a = 0, b = 0, x0 = 0, x1 = 0, y0 = 0, y1 = 0;
  switch (side) {
    case SIDE_LEFT:  // index 0 = dół
      span(cy0, ch, n, index, true, a, b);
      y0 = a;
      y1 = b;
      x0 = cx0 + off;
      x1 = x0 + d - 1;
      break;
    case SIDE_TOP:  // index 0 = lewo
      span(cx0, cw, n, index, false, a, b);
      x0 = a;
      x1 = b;
      y0 = cy0 + off;
      y1 = y0 + d - 1;
      break;
    case SIDE_RIGHT:  // index 0 = góra
      span(cy0, ch, n, index, false, a, b);
      y0 = a;
      y1 = b;
      x1 = cx1 - off;
      x0 = x1 - d + 1;
      break;
    default:  // SIDE_BOTTOM, index 0 = prawo
      span(cx0, cw, n, index, true, a, b);
      x0 = a;
      x1 = b;
      y1 = cy1 - off;
      y0 = y1 - d + 1;
      break;
  }
  const int gw = this->grid_w_ - 1, gh = this->grid_h_ - 1;
  x0 = std::clamp(x0, 0, gw);
  x1 = std::clamp(x1, 0, gw);
  y0 = std::clamp(y0, 0, gh);
  y1 = std::clamp(y1, 0, gh);
  if (x1 < x0)
    x1 = x0;
  if (y1 < y0)
    y1 = y0;
  xa = x0;
  xb = x1;
  ya = y0;
  yb = y1;
}

bool SyncBox::process_frame_() {
  if ((size_t) this->grid_w_ * this->grid_h_ * 3 > this->frame_size_)
    return false;
  const int W = this->grid_w_;
  const uint8_t *f = this->frame_buf_;
  const int H = this->grid_h_;
  const uint8_t ir = this->pix_order_[0], ig = this->pix_order_[1], ib = this->pix_order_[2];

  if (this->letterbox_) {
    uint8_t rows[64] = {0}, cols[64] = {0}, cols_mid[64] = {0};  // najjasniejsza skladowa w wierszu / kolumnie
    // wiersze wokol srodka ekranu (ok. 1/4 wysokosci): tam rozmycie pola w ESP32 jest pionowe takze 1/4 szerokosci
    // od bocznej krawedzi, wiec granica pasa jest ostra
    const int ym0 = H * 3 / 8, ym1 = H - 1 - H * 3 / 8;
    for (int y = 0; y < H; y++) {
      const uint8_t *p = f + y * W * 3;
      const bool mid = y >= ym0 && y <= ym1;
      uint8_t rm = 0;
      for (int x = 0; x < W; x++, p += 3) {
        const uint8_t l = std::max(p[0], std::max(p[1], p[2]));
        if (l > rm)
          rm = l;
        if (l > cols[x])
          cols[x] = l;
        if (mid && l > cols_mid[x])
          cols_mid[x] = l;
      }
      rows[y] = rm;
    }
    this->update_crop_(rows, cols, cols_mid);
  }

  if (this->lut_dirty_)
    this->rebuild_lut_();
  this->hdmi_cadence_.observe(this->hdmi_received_us_);
  const float vb = this->video_brightness_;
  const size_t n = this->seq_.size();
  const float mix = this->inner_mix_, dim = this->inner_dim_;
  const bool mix_on = (mix > 0.0f || dim > 0.0f) && this->mix_v_.size() >= n && this->mix_d_.size() >= n;
  const auto period = this->hdmi_cadence_.period();
  const float mix_att = std::min(1.0f, (period == 0 ? 100000U : period) / MIX_TAU_US);
  for (size_t s = 0; s < n; s++) {
    uint8_t xa, xb, ya, yb;
    this->cell_range_(this->seq_[s].side, this->seq_[s].index, xa, xb, ya, yb);
    uint32_t r = 0, g = 0, b = 0, cnt = 0;
    for (int y = ya; y <= yb; y++) {
      for (int x = xa; x <= xb; x++) {
        const uint8_t *p = f + (y * W + x) * 3;
        r += p[ir];
        g += p[ig];
        b += p[ib];
        cnt++;
      }
    }
    if (cnt == 0)
      cnt = 1;
    // poziomy czerni/bieli, balans bieli, gamma (tablica bez zaokraglen, interpolowana dla ulamkowej sredniej)
    const auto lut = [this, cnt](int c, uint32_t sum) -> float {
      const float a = (float) sum / (float) cnt;
      int i = (int) a;
      if (i >= 255)
        return this->lutf_[c][255];
      const float t = a - (float) i;
      return this->lutf_[c][i] + (this->lutf_[c][i + 1] - this->lutf_[c][i]) * t;
    };
    float fr = lut(0, r), fg = lut(1, g), fb = lut(2, b);
    this->apply_color_tuning_(fr, fg, fb);
    // Doswietlenie ze srodka. Sekcja pokazuje kolor krawedzi; gdy krawedz jest duzo ciemniejsza od obrazu w glebi
    // (pas tej sekcji od krawedzi do osi kadru), dostaje brakujace swiatlo w kolorze srodka, do `mix` jego jasnosci.
    // Bez progu wlaczenia: dodatek maleje plynnie do zera, gdy krawedz jasnieje, wiec nic nie pulsuje; kolor krawedzi
    // nie jest ani przyciemniany, ani wzmacniany (szum ciemnej krawedzi zostaje maly). Jasnosc = najjasniejsza skladowa.
    // Liczone po nasyceniu obu kolorow, wiec najjasniejsza skladowa wyniku to dokladnie `mix` jasnosci srodka,
    // a slaby kolor krawedzi nie jest wycinany przez nasycenie mieszanki.
    if (mix_on) {
      float &vs = this->mix_v_[s];
      uint8_t ixa = xa, ixb = xb, iya = ya, iyb = yb;
      if (!this->inner_range_(this->seq_[s].side, ixa, ixb, iya, iyb)) {
        vs = 0.0f;
      } else {
        uint32_t mr = 0, mg = 0, mb = 0;
        for (int y = iya; y <= iyb; y++) {
          const uint8_t *p = f + (y * W + ixa) * 3;
          for (int x = ixa; x <= ixb; x++, p += 3) {  // srednia swiatla (po tablicy), nie kodow obrazu
            mr += this->lut_[0][p[ir]];
            mg += this->lut_[1][p[ig]];
            mb += this->lut_[2][p[ib]];
          }
        }
        const float inv = 1.0f / (float) ((iyb - iya + 1) * (ixb - ixa + 1));
        float m_r = (float) mr * inv, m_g = (float) mg * inv, m_b = (float) mb * inv;
        this->apply_color_tuning_(m_r, m_g, m_b);
        const float vm = std::max(m_r, std::max(m_g, m_b)), ve = std::max(fr, std::max(fg, fb));
        vs += (vm - vs) * mix_att;                 // narasta ze stala czasowa MIX_TAU_US ...
        const float veff = vm < vs ? vm : vs;      // ... opada od razu
        const float lift = mix * (veff - MIX_KNEE) - ve;
        if (lift > 0.0f) {                         // tu vm > MIX_KNEE, wiec dzielnik nie jest maly
          const float k = lift / vm;
          fr += k * m_r;
          fg += k * m_g;
          fb += k * m_b;
        }
        // Przygaszanie przy ciemnym srodku (druga strona doswietlenia): gdy obraz w glebi jest ciemniejszy od
        // krawedzi, sekcja traci `dim` tej roznicy jasnosci; kolor krawedzi zostaje. dim = 1: sekcja swieci tak
        // jasno jak srodek. Tez bez progu: przy srodku rownym krawedzi nic sie nie zmienia. Jasnosc srodka
        // narasta tu od razu, a opada ze stala czasowa MIX_TAU_US, zeby ciemne pojedyncze klatki nie migaly tasma.
        // Doswietlenie i przygaszanie nie nakladaja sie: pierwsze wymaga srodka jasniejszego od krawedzi.
        float &vd = this->mix_d_[s];
        if (vm >= vd)
          vd = vm;
        else
          vd += (vm - vd) * mix_att;
        if (dim > 0.0f && vd < ve) {                // ve > vd >= 0
          const float k = 1.0f - dim * (ve - vd) / ve;
          fr *= k;
          fg *= k;
          fb *= k;
        }
      }
    }
    float *levels = &this->hdmi_levels_[s * 3];
    levels[0] = fr;
    levels[1] = fg;
    levels[2] = fb;
    this->seg_colors_[s] = Color((uint8_t) (fr * vb + 0.5f), (uint8_t) (fg * vb + 0.5f),
                                 (uint8_t) (fb * vb + 0.5f));
  }
  return true;
}

void SyncBox::log_stats_() {
  if ((!this->log_frames_ && !this->log_sections_) || this->frames_total_ - this->last_log_frames_ < 60)
    return;
  this->last_log_frames_ = this->frames_total_;
  const uint32_t t0 = micros();
  if (this->log_frames_) {
    const uint8_t *f = this->frame_buf_;
    ESP_LOGI(TAG,
             "frames: %u ok, %u partial, %u dropped; video %.1f fps, strip %.1f fps; bytes: %02X %02X %02X %02X "
             "%02X %02X; seg0=%02X%02X%02X; log %u us",
             (unsigned) this->frames_total_, (unsigned) this->frames_partial_, (unsigned) this->frames_dropped_,
             this->video_fps_, this->led_fps_, f[0], f[1], f[2], f[3], f[4], f[5], this->seg_colors_[0].r,
             this->seg_colors_[0].g, this->seg_colors_[0].b, (unsigned) this->log_us_);
#ifdef SYNCBOX_SATELLITES
    if (this->sat_us_cnt_ != 0) {
      ESP_LOGI(TAG, "satellites: %u packets, service avg %u us, max %u us, send errors %u", (unsigned) this->sat_us_cnt_,
               (unsigned) (this->sat_us_sum_ / this->sat_us_cnt_), (unsigned) this->sat_us_max_, (unsigned) this->sat_errors_);
      this->sat_us_sum_ = this->sat_us_max_ = this->sat_us_cnt_ = 0;
    }
#endif
  }
  if (this->log_sections_)
    this->log_sections_line_();
  this->log_us_ = micros() - t0;
}

// Kolory sekcji bokami: L od dolu do gory, G od lewej do prawej, P od gory do dolu (jak indeksy w cell_range_).
void SyncBox::log_sections_line_() {
  char buf[400];
  int k = 0;
  static const char NAMES[4] = {'L', 'T', 'R', 'B'};
  for (uint8_t side = 0; side < 4; side++) {
    if (this->sides_[side] == 0)
      continue;
    k += snprintf(buf + k, sizeof(buf) - k, "%c:", NAMES[side]);
    for (uint8_t idx = 0; idx < this->sides_[side]; idx++) {
      for (size_t s = 0; s < this->seq_.size(); s++) {
        if (this->seq_[s].side != side || this->seq_[s].index != idx)
          continue;
        const Color c = this->seg_colors_[s];
        if (k < (int) sizeof(buf) - 8)
          k += snprintf(buf + k, sizeof(buf) - k, "%02X%02X%02X ", c.r, c.g, c.b);
        break;
      }
    }
  }
  ESP_LOGI(TAG, "sections %s crop x %u..%u y %u..%u inner %.0f%%", buf, this->crop_.x0, this->crop_.x1, this->crop_.y0,
           this->crop_.y1, this->inner_mix_ * 100.0f);
}

// Pas "srodka" dla sekcji: od wewnetrznej granicy jej prostokata przy krawedzi (wejscie = wynik cell_range_) do osi
// kadru, na szerokosci samej sekcji. false = pas za plytki (waski kadr, duza glebokosc probkowania).
bool SyncBox::inner_range_(uint8_t side, uint8_t &xa, uint8_t &xb, uint8_t &ya, uint8_t &yb) const {
  const int cx0 = this->crop_.x0, cx1 = this->crop_.x1, cy0 = this->crop_.y0, cy1 = this->crop_.y1;
  const int cw = cx1 - cx0 + 1, ch = cy1 - cy0 + 1;
  int a, b;
  switch (side) {
    case SIDE_LEFT:
      a = xb + 1;
      b = cx0 + cw / 2 - 1;
      break;
    case SIDE_RIGHT:
      a = cx1 - cw / 2 + 1;
      b = xa - 1;
      break;
    case SIDE_TOP:
      a = yb + 1;
      b = cy0 + ch / 2 - 1;
      break;
    default:  // SIDE_BOTTOM
      a = cy1 - ch / 2 + 1;
      b = ya - 1;
      break;
  }
  if (b - a + 1 < MIX_MIN_CELLS)
    return false;
  if (side == SIDE_LEFT || side == SIDE_RIGHT) {
    xa = (uint8_t) a;
    xb = (uint8_t) b;
  } else {
    ya = (uint8_t) a;
    yb = (uint8_t) b;
  }
  return true;
}

#else
void SyncBox::spi_task_() {}
void SyncBox::update_crop_(const uint8_t *, const uint8_t *, const uint8_t *) {}
void SyncBox::cell_range_(uint8_t, uint8_t, uint8_t &xa, uint8_t &xb, uint8_t &ya, uint8_t &yb) const {
  xa = xb = ya = yb = 0;
}
bool SyncBox::process_frame_() { return false; }
void SyncBox::log_stats_() {}
void SyncBox::log_sections_line_() {}
bool SyncBox::inner_range_(uint8_t, uint8_t &, uint8_t &, uint8_t &, uint8_t &) const { return false; }
#endif

// ------------------------------------------------------------- SyncBoxLight

void SyncBoxLight::setup() {
  if (this->num_leds_ == 0 && this->parent_ != nullptr)
    this->num_leds_ = this->parent_->total_segments();
  if (this->num_leds_ == 0)
    this->num_leds_ = 28;
  RAMAllocator<uint8_t> allocator;
  if (!this->strip_colors_.allocate(allocator, this->num_leds_)) {
    ESP_LOGE(TAG, "Out of memory for the strip buffer");
    this->mark_failed();
    return;
  }
  this->accessor_ = &this->strip_colors_;
  const size_t channels = this->num_leds_ * 3;
  this->output_rgb_.assign(channels, 0);
  this->strip_target_levels_.resize(channels);
  this->fallback_transition_.reserve(channels);
  this->vid_f_.assign(channels, 0.0f);
  this->dith_err_.assign(channels, 0);
  this->rendered_.assign(channels, 0.0f);
  this->fade_from_.assign(channels, 0.0f);
}

void SyncBoxLight::dump_config() {
  ESP_LOGCONFIG(TAG,
                "Sync Box LED strip:\n"
                "  Sections: %u\n"
                "  Max refresh rate: %u us",
                this->num_leds_, (unsigned) this->max_refresh_rate_);
}

std::unique_ptr<light::LightTransformer> SyncBoxLight::create_default_transition() {
  // The hub applies brightness to each target before quantizing the output.
  return LightOutput::create_default_transition();
}

void SyncBoxLight::setup_state(light::LightState *state) {
  AddressableLight::setup_state(state);
  this->manual_transition_ms_ = state->get_default_transition_length();
  state->add_remote_values_listener(this);
}

void SyncBoxLight::on_light_remote_values_update() {
  auto &light = *this->state_parent_;
  if (!light.remote_values.is_on()) {
    // ESPHome has already stopped the effect. Fade its last visible frame.
    if (!this->was_off_ && this->selected_effect_ != 0 && this->video_f_)
      this->start_fade_(Fade::POWER_OFF, this->manual_transition_ms_ * 1000U);
    this->expected_on_ = light.remote_values;
    this->expected_on_.set_state(true);
    this->was_off_ = true;
    return;
  }

  if (this->was_off_) {
    this->was_off_ = false;
    // HA sends color_mode even on a simple ON. ESPHome only resumes a bare ON.
    if (this->resume_effect_ && this->selected_effect_ != 0 && light.get_current_effect_index() == 0 &&
        light.remote_values == this->expected_on_) {
      light.make_call().set_effect(this->selected_effect_).set_publish(false).set_save(false).perform();
    }
    // Starting an effect cancels ESPHome's transition. Blend the actual frames
    // so the same power curve applies to HDMI, UDP and addressable effects.
    if (light.get_current_effect_index() != 0 || this->fade_ == Fade::POWER_OFF)
      this->start_fade_(Fade::POWER_ON, this->manual_transition_ms_ * 1000U);
  }
  this->selected_effect_ = light.get_current_effect_index();
}

void SyncBoxLight::update_state(light::LightState *state) {
  AddressableLight::update_state(state);
  this->update_transition_default();
}

void SyncBoxLight::update_transition_default() {
  if (this->state_parent_ == nullptr || this->parent_ == nullptr)
    return;
  const uint32_t duration = this->parent_->uses_manual_light() ? this->manual_transition_ms_ : 0U;
  if (this->state_parent_->get_default_transition_length() != duration)
    this->state_parent_->set_default_transition_length(duration);
}

void SyncBoxLight::write_state(light::LightState *state) {
  if (this->parent_ == nullptr || this->strip_colors_.color_data == nullptr || state == nullptr)
    return;
  if (!state->current_values.is_on()) {
    if (this->fade_ != Fade::POWER_OFF && !state->remote_values.is_on() && this->parent_->is_enabled())
      this->turn_off_strip_();
    return;
  }
  if (this->parent_->uses_animation())
    this->mark_shown_();
}

void SyncBoxLight::turn_off_strip_() {
  this->reset_precision();
  std::fill(this->vid_f_.begin(), this->vid_f_.end(), 0.0f);
  std::fill(this->output_rgb_.begin(), this->output_rgb_.end(), 0);
  this->parent_->transmit(this->output_rgb_.data(), this->num_leds_, false);
}

void SyncBoxLight::render_animation() {
  if (this->strip_colors_.color_data == nullptr)
    return;
  for (size_t i = 0; i < this->vid_f_.size(); ++i)
    this->vid_f_[i] = this->strip_colors_.color_data[i] * this->animation_correction_[i % 3];
  const bool first = !this->video_f_;
  this->video_f_ = true;
  if (this->fade_ == Fade::SOURCE)
    this->fade_ = Fade::NONE;
  this->write_precision_(first);
}

void SyncBoxLight::write_precision_(bool force) {
  if (!this->is_on() || this->parent_ == nullptr || this->output_rgb_.empty())
    return;
  const uint32_t now = micros();
  if (this->max_refresh_rate_ != 0 && now - this->last_refresh_ < this->max_refresh_rate_)
    return;
  this->last_refresh_ = now;
  const auto &state = this->state_parent_->current_values;
  // HDMI and UDP targets already include Video: brightness.
  const float manual_gain = this->parent_->uses_video_brightness() ? 1.0f : state.get_brightness();
  const float power_level = state.get_state();
  const bool animation = this->parent_->uses_animation();
  const bool dither = this->parent_->uses_output_dithering();
  const bool use_worker = this->parent_->uses_strip_worker();
  this->strip_target_levels_.resize(this->vid_f_.size());
  float blend = 1.0f;
  if (this->fade_ != Fade::NONE) {
    const uint32_t elapsed = now - this->fade_start_us_;
    if (elapsed < this->fade_duration_us_) {
      blend = static_cast<float>(elapsed) / this->fade_duration_us_;
      if (this->power_fading_()) {
        // Same smoothstep curve as ESPHome's LightTransformer.
        blend = blend * blend * blend * (blend * (blend * 6.0f - 15.0f) + 10.0f);
      }
    } else if (this->fade_ == Fade::POWER_OFF) {
      this->turn_off_strip_();
      return;
    } else {
      this->fade_ = Fade::NONE;
    }
  }
  const bool fading_off = this->fade_ == Fade::POWER_OFF;
  for (size_t i = 0; i < this->vid_f_.size(); ++i) {
    float target = fading_off ? 0.0f : std::clamp(this->vid_f_[i] * manual_gain * power_level, 0.0f, 255.0f);
    if (animation)
      target = 255.0f * this->state_parent_->gamma_correct_lut(target / 255.0f);
    const float v = blend < 1.0f ? this->fade_from_[i] + (target - this->fade_from_[i]) * blend : target;
    this->rendered_[i] = v;
    this->strip_target_levels_[i] = static_cast<uint16_t>(v * 256.0f + 0.5f);
  }
  // Source and power fades already generate intermediate targets in this task.
  const bool video_transition = this->fade_ == Fade::NONE;
  const uint32_t interpolation_us = video_transition ? this->parent_->interpolation_period() : 0U;
  const uint32_t smoothing_us = video_transition ? this->parent_->output_smoothing_us() : 0U;
#ifdef SYNCBOX_TIMING_DIAGNOSTICS
  auto &diagnostics = this->parent_->timing_;
  auto &trace = diagnostics.current;
  trace.video &= video_transition;
  if (trace.video)
    trace.expected10 = diagnostics.expected_response(interpolation_us, smoothing_us);
#endif
  if (use_worker) {
    this->fallback_transition_.reset();
    this->parent_->queue_strip_levels(this->strip_target_levels_, interpolation_us, smoothing_us, dither, force);
    return;
  }

#ifdef SYNCBOX_TIMING_DIAGNOSTICS
  auto &zones = this->parent_->fallback_zones_;
  const uint32_t render_start = strip_wire_micros();
  trace.queued = render_start;
  if (trace.video || !video_transition || !this->parent_->uses_video_brightness())
    zones.target(trace, this->strip_target_levels_, this->fallback_transition_, this->output_rgb_, interpolation_us,
                 smoothing_us, render_start);
#endif
  this->fallback_transition_.retarget(this->strip_target_levels_, now, interpolation_us, smoothing_us);
  bool changed = false;
  for (size_t i = 0; i < this->vid_f_.size(); ++i) {
    const uint16_t target = this->fallback_transition_.level(i);
    this->rendered_[i] = target / 256.0f;
    const uint8_t level = strip_output_level(target, dither, this->dith_err_[i]);
    changed |= this->output_rgb_[i] != level;
    this->output_rgb_[i] = level;
  }
#ifdef SYNCBOX_TIMING_DIAGNOSTICS
  zones.rendered(this->fallback_transition_, render_start);
  const uint32_t calc = strip_wire_micros() - render_start;
  const uint32_t tick = this->parent_->strip_output_period_us_;
  if (tick)
    diagnostics.sample_render(tick, 0, calc, 0, trace.video);
  if (tick && calc >= 10000U && calc > tick)
    diagnostics.record({TimingDiagnostics::RENDER, render_start, trace.id, calc - tick, {tick, 0, calc, 0}});
#endif
  if (force || changed) {
    this->parent_->transmit(this->output_rgb_.data(), this->num_leds_, true);
#ifdef SYNCBOX_TIMING_DIAGNOSTICS
    zones.sent(diagnostics, this->output_rgb_, this->parent_->last_tx_end_us_);
#endif
  }
}

void SyncBoxLight::push_video_f(const float *rgb, size_t n, bool repeat) {
  if (!this->is_on() || this->vid_f_.empty())
    return;
  const size_t channels = 3 * std::min<size_t>(n, this->num_leds_);
  std::copy_n(rgb, channels, this->vid_f_.begin());
  const bool first = !this->video_f_;
  this->video_f_ = true;
  this->write_precision_(repeat || first);
}

void SyncBoxLight::reset_precision() {
  this->video_f_ = false;
  this->fade_ = Fade::NONE;
  this->fallback_transition_.reset();
  std::fill(this->dith_err_.begin(), this->dith_err_.end(), 0);
}

void SyncBoxLight::begin_source_transition(uint32_t duration_us) {
  if (this->fade_ == Fade::POWER_OFF)
    return;
  if (this->fade_ == Fade::POWER_ON) {
    // UDP can take over from HDMI or standby partway through power-up.
    // Continue from the visible colors without extending the power transition.
    const uint32_t elapsed = micros() - this->fade_start_us_;
    if (this->video_f_ && elapsed < this->fade_duration_us_)
      this->start_fade_(Fade::POWER_ON, this->fade_duration_us_ - elapsed);
    return;
  }
  this->start_fade_(Fade::SOURCE, this->video_f_ ? duration_us : 0U);
}

void SyncBoxLight::start_fade_(Fade fade, uint32_t duration_us) {
  this->fade_ = duration_us == 0 ? Fade::NONE : fade;
  if (duration_us == 0)
    return;
  if (!this->video_f_)
    std::fill(this->fade_from_.begin(), this->fade_from_.end(), 0.0f);
  else if (!this->parent_->copy_worker_output(this->fade_from_))
    this->fade_from_ = this->rendered_;
  this->fade_start_us_ = micros();
  this->fade_duration_us_ = duration_us;
}

void SyncBoxLight::refresh_transition() {
  if (this->fade_ != Fade::NONE && micros() - this->last_refresh_ >= (this->power_fading_() ? 1000U : 16000U))
    this->write_precision_(false);
}

void SyncBoxLight::refresh() {
  if (this->video_f_)
    this->write_precision_();
}

}  // namespace esphome::syncbox

#endif  // USE_BK72XX
