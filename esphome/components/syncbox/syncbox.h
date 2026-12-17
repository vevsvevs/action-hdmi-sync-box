#pragma once

#ifdef USE_BK72XX

#include <algorithm>
#include <array>
#include <cstring>
#include <memory>
#include <string>
#include <vector>

#include "frame_timing.h"
#include "input_activity.h"

#include "esphome/core/color.h"
#include "esphome/core/component.h"
#include "esphome/core/hal.h"
#include "esphome/core/helpers.h"
#include "esphome/components/light/addressable_light.h"
#include "esphome/components/light/addressable_light_effect.h"
#include "esphome/components/light/esp_color_view.h"
#ifdef USE_SENSOR
#include "esphome/components/sensor/sensor.h"
#endif
#ifdef USE_BINARY_SENSOR
#include "esphome/components/binary_sensor/binary_sensor.h"
#endif
#ifdef USE_TEXT_SENSOR
#include "esphome/components/text_sensor/text_sensor.h"
#endif
#include "esphome/components/socket/socket.h"
#include "esphome/components/switch/switch.h"

namespace esphome::syncbox {

enum SyncBoxMode : uint8_t { MODE_LIGHT, MODE_VIDEO };
enum Side : uint8_t { SIDE_LEFT = 0, SIDE_TOP = 1, SIDE_RIGHT = 2, SIDE_BOTTOM = 3 };
// Co dostaje satelita (raw UDP RGB receiver):
enum SatelliteMode : uint8_t {
  SAT_AVERAGE = 0,  // sredni kolor calej tasmy
  SAT_MIRROR = 1,   // kopia wszystkich sekcji 1:1
  SAT_LEFT = 2,     // sredni kolor lewego boku
  SAT_TOP = 3,      // ... gornego
  SAT_RIGHT = 4,    // ... prawego
  SAT_BOTTOM = 5,   // ... dolnego
  SAT_FULL = 6,     // HDMI grid in one datagram
  SAT_ROOM = 7,     // obwod pokoju: kolory krawedzi ekranu rozlozone po odcinkach tasmy lampy (segs)
};

class SyncBoxLight;

struct Segment {
  uint8_t side;
  uint8_t index;
};

struct Crop {
  uint8_t x0, y0, x1, y1;
  bool operator==(const Crop &o) const { return x0 == o.x0 && y0 == o.y0 && x1 == o.x1 && y1 == o.y1; }
  bool operator!=(const Crop &o) const { return !(*this == o); }
};

#ifdef SYNCBOX_SATELLITES
// Odcinek tasmy satelity w trybie SAT_ROOM: `leds` diod pokazuje obwod ekranu od u0 do u1.
// u: 0..1 lewy bok (dol -> gora), 1..2 gorna krawedz (lewo -> prawo), 2..3 prawy bok (gora -> dol),
//    3..4 dolna krawedz (prawo -> lewo); u0 > u1 = odcinek biegnie w przeciwna strone.
struct SatSegment {
  float u0, u1;
  uint16_t leds;
};

// Jedna dioda satelity w trybie SAT_ROOM: mieszanka dwoch sekcji tasmy TV (pozycje pa, pb; udzial drugiej fw/256).
struct SatTap {
  uint8_t pa, pb;
  uint16_t fw;
};

struct Satellite {
  std::string name;
  std::string address;  // IPv4 address of the receiver
  uint16_t port{19446};
  uint8_t mode{SAT_AVERAGE};
  uint16_t leds{1};  // ile pikseli RGB wyslac (average/boki); mirror = liczba sekcji
  float brightness{1.0f};
  uint32_t min_interval_us{33333};
  uint32_t last_tx_us{0};
  struct sockaddr_storage addr;
  socklen_t addrlen{0};
  bool resolved{false};
  std::vector<SatSegment> segs;  // tylko SAT_ROOM
  std::vector<SatTap> taps;      // tylko SAT_ROOM: wagi diod, liczone raz przy pierwszej wysylce
  uint32_t tau_us{0};            // stala czasowa wygladzania (0 = bez)
  float gamma{1.0f};             // gamma odbiornika (1 = wysylka wprost)
  std::vector<int32_t> state;    // wygladzony kolor diod, 1/256 poziomu
  std::vector<uint8_t> enc;      // kodowanie gamma: indeks = poziom x 4 (0..1020)
  bool prepared{false};
  uint8_t blur{0};               // SAT_ROOM: promien rozmycia wzdluz tasmy lampy (diody), dwa przebiegi
  bool closed{false};            // SAT_ROOM: tasma lampy tworzy zamknieta petle
};
#endif

class SyncBox : public Component {
 public:
  void setup() override;
  void loop() override;
  void dump_config() override;
  float get_setup_priority() const override { return setup_priority::BUS; }

  // ---- konfiguracja (codegen) ----
  void set_enable_pin(GPIOPin *pin) { this->enable_pin_ = pin; }
  void set_sides(uint8_t l, uint8_t t, uint8_t r, uint8_t b) {
    this->sides_[0] = l;
    this->sides_[1] = t;
    this->sides_[2] = r;
    this->sides_[3] = b;
  }
  void set_start_corner(uint8_t c) { this->start_corner_ = c; }
  void set_clockwise(bool cw) { this->clockwise_ = cw; }
  void set_color_order(uint8_t a, uint8_t b, uint8_t c) {
    this->order_[0] = a;
    this->order_[1] = b;
    this->order_[2] = c;
  }
  void set_reset_time(uint32_t us) { this->reset_us_ = us; }
  void set_refresh_interval(uint32_t ms) { this->refresh_interval_ms_ = ms; }
  void set_video_enabled(bool v) { this->video_enabled_ = v; }
  void set_spi_mode(uint8_t m) { this->spi_mode_ = m; }
  void set_frame_size(uint16_t s) { this->frame_size_ = s; }
  void set_grid(uint8_t w, uint8_t h) {
    this->grid_w_ = w;
    this->grid_h_ = h;
  }
  void set_pixel_order(uint8_t a, uint8_t b, uint8_t c) {
    this->pix_order_[0] = a;
    this->pix_order_[1] = b;
    this->pix_order_[2] = c;
  }
  void set_depth(uint8_t d) { this->depth_ = d == 0 ? 1 : d; }
  void set_smoothing(float fraction) { this->legacy_smoothing_ = clamp(fraction, 0.0f, 0.99f); }
  void set_smoothing_ms(float time_constant_ms) {
    this->smoothing_ms_ = clamp(time_constant_ms, 0.0f, 500.0f);
    this->legacy_smoothing_ = -1.0f;
  }
  void set_cut_detection(uint8_t sensitivity) { this->cut_detection_ = std::min<uint8_t>(sensitivity, 10); }
  void set_cut_boost(float fraction) { this->cut_boost_ = clamp(fraction, 0.0f, 1.0f); }
  void set_saturation(float s) { this->saturation_ = clamp(s, 0.0f, 3.0f); }
  void set_video_brightness(float b) { this->video_brightness_ = clamp(b, 0.0f, 1.0f); }
  // Kalibracja kolorow obrazu (przed nasyceniem i jasnoscia):
  // poziomy wejsciowe 0..255 rozciagane do pelnej skali (czern ponizej black -> 0, biel powyzej white -> 255)
  void set_video_levels(uint8_t black, uint8_t white) {
    this->level_black_ = black;
    this->level_white_ = white > black ? white : (uint8_t) (black + 1);
    this->lut_dirty_ = true;
  }
  // balans bieli: mnozniki kanalow R/G/B (1.0 = bez zmian; niebieskawa biel -> blue ~0.85)
  void set_white_balance(float r, float g, float b) {
    this->wb_[0] = clamp(r, 0.0f, 2.0f);
    this->wb_[1] = clamp(g, 0.0f, 2.0f);
    this->wb_[2] = clamp(b, 0.0f, 2.0f);
    this->lut_dirty_ = true;
  }
  // gamma obrazu: 1.0 = bez zmian, 1.6-2.2 = wiekszy kontrast (ciemniejsze polcienie, zywsze kolory)
  void set_video_gamma(float g) {
    this->video_gamma_ = clamp(g, 0.3f, 4.0f);
    this->lut_dirty_ = true;
  }
  // Wylaczenie wykrywania pasow przywraca pelny kadr (inaczej zostawal ostatni wykryty).
  void set_letterbox_detection(bool b) {
    this->letterbox_ = b;
    if (!b) {
      this->crop_ = Crop{0, 0, (uint8_t) (this->grid_w_ - 1), (uint8_t) (this->grid_h_ - 1)};
      this->pending_crop_ = this->crop_;
      this->pending_count_ = 0;
    }
  }
  // Doswietlenie ze srodka obrazu: 0 = wylaczone, 0.25 = sekcja swieci co najmniej 25 % swiatla obrazu w glebi.
  void set_inner_mix(float s) {
    this->inner_mix_ = clamp(s, 0.0f, 0.5f);
    if (this->inner_mix_ <= 0.0f)
      std::fill(this->mix_v_.begin(), this->mix_v_.end(), 0.0f);
  }
  float get_inner_mix() const { return this->inner_mix_; }
  // Przygaszanie przy ciemnym srodku: 0 = wylaczone, 1 = sekcja nie swieci jasniej niz obraz w glebi.
  void set_inner_dim(float s) { this->inner_dim_ = clamp(s, 0.0f, 1.0f); }
  float get_inner_dim() const { return this->inner_dim_; }
  // Domieszka: ile swiatla kanalu `out` (0 = R, 1 = G, 2 = B) dodac za kolor `in` z obrazu, 0..0.5. Wiersz macierzy
  // jest normowany do sumy 1, wiec biel i szarosci sie nie zmieniaja: np. domieszka G do niebieskiego rozjasnia i
  // odbarwia sam niebieski, a czysta zielen swieci o tyle slabiej.
  void set_color_mix(uint8_t out, uint8_t in, float v) {
    if (out > 2 || in > 2 || out == in || v != v)
      return;
    this->cmix_[out][in] = clamp(v, 0.0f, 0.5f);
    this->cmix_on_ = false;
    for (uint8_t o = 0; o < 3; o++) {
      float sum = 0.0f;
      for (uint8_t i = 0; i < 3; i++)
        if (i != o) {
          sum += this->cmix_[o][i];
          if (this->cmix_[o][i] > 0.0f)
            this->cmix_on_ = true;
        }
      this->cmix_[o][o] = sum < 1.0f ? 1.0f - sum : 0.0f;
    }
  }
  // Mnoznik gammy jednego kanalu (1 = jak suwak gammy). Wiekszy = kanal narasta wolniej (ciemne i srednie poziomy
  // slabsze, pelny poziom bez zmian).
  void set_gamma_channel(uint8_t c, float m) {
    if (c < 3 && m == m) {
      this->gamma_ch_[c] = clamp(m, 0.3f, 3.0f);
      this->lut_dirty_ = true;
    }
  }
  // Raz na sekunde kolory wszystkich sekcji w logu (do testow na stanowisku).
  void set_log_sections(bool b) { this->log_sections_ = b; }
  // Pojedyncze skladowe kalibracji (suwaki w HA ustawiaja je niezaleznie, takze przy starcie).
  void set_wb_channel(uint8_t c, float v) {
    if (c < 3 && v == v) {
      this->wb_[c] = clamp(v, 0.0f, 2.0f);
      this->lut_dirty_ = true;
    }
  }
  void set_video_black(float v) {
    if (v == v)
      this->set_video_levels((uint8_t) clamp(v, 0.0f, 200.0f), this->level_white_);
  }
  void set_video_white(float v) {
    if (v == v)
      this->set_video_levels(this->level_black_, (uint8_t) clamp(v, 1.0f, 255.0f));
  }
  void set_signal_timeout(uint32_t ms) { this->signal_timeout_ms_ = ms; }
  void set_log_frames(bool b) { this->log_frames_ = b; }
  void set_interpolation(bool enabled);
  void set_side_offset(uint8_t side, uint8_t cells) {
    if (side < 4)
      this->side_offset_[side] = cells;
  }
  void set_enable_follows_light(bool b) { this->enable_follows_light_ = b; }
  void set_light(SyncBoxLight *l) { this->light_ = l; }
#ifdef USE_SENSOR
  void set_input_fps_sensor(sensor::Sensor *s) { this->input_fps_sensor_ = s; }
#endif
#ifdef USE_BINARY_SENSOR
  void set_signal_sensor(binary_sensor::BinarySensor *b) { this->signal_sensor_ = b; }
#endif
#ifdef USE_TEXT_SENSOR
  void set_average_color_sensor(text_sensor::TextSensor *t) { this->avg_sensor_ = t; }
#endif
#ifdef SYNCBOX_SATELLITES
  void add_satellite(const std::string &name, const std::string &address, uint16_t port, uint8_t mode,
                     uint16_t leds, float brightness, uint8_t max_fps, uint32_t transition_ms, float gamma);
  // odcinek ostatnio dodanego satelity (tryb SAT_ROOM), w kolejnosci diod lampy
  void add_satellite_segment(float u0, float u1, uint16_t leds);
  void set_satellite_blur(uint8_t radius, bool closed);
#endif

  // ---- runtime ----
  // Tryb ustawia efekt swiatla "Synchronizacja HDMI" (SyncBoxVideoEffect): start = MODE_VIDEO, stop = MODE_LIGHT.
  void set_mode(SyncBoxMode m);
  void set_output_limits(uint16_t rate, bool dithering, bool interpolation) {
    this->render_rate_hz_ = rate;
    this->dithering_available_ = dithering;
    this->interpolation_available_ = interpolation;
  }
  void set_dithering(bool enabled);
  bool uses_strip_worker() const { return this->strip_worker_enabled_; }
  bool uses_animation() const;
  bool uses_manual_light() const;
  bool uses_output_dithering() const;
  void queue_strip_levels(std::vector<uint16_t> &levels, uint32_t interpolation_us, uint32_t smoothing_us, bool dither,
                          bool force);
  bool copy_worker_output(std::vector<float> &levels) const;
  uint32_t interpolation_period() const;
  uint32_t output_smoothing_us() const;
  void set_udp_port(uint16_t port) { this->raw_port_ = port; }
  void set_udp_timeout(uint32_t ms) { this->raw_timeout_ms_ = ms; }
  void set_source_transition(uint32_t ms) { this->source_transition_us_ = ms * 1000; }
  bool uses_video_brightness() const { return this->source_ != AmbilightSource::MANUAL; }
  const char *get_source() const;
  SyncBoxMode get_mode() const { return this->mode_; }
  void set_enable(bool on);
  bool is_enabled() const { return this->enabled_; }
  // Satelity: wlacz/wylacz wysylke (po wylaczeniu satelity gasna)
  void set_satellites_enabled(bool b);
  bool get_satellites_enabled() const { return this->satellites_enabled_; }
  Color get_average_color() const { return this->avg_color_; }
  uint16_t total_segments() const {
    return this->sides_[0] + this->sides_[1] + this->sides_[2] + this->sides_[3];
  }
  bool has_signal() const { return this->signal_; }
  float get_video_fps() const { return this->video_fps_; }
  float get_led_fps() const { return this->led_fps_; }
  uint32_t get_frames_dropped() const { return this->frames_dropped_; }
  uint8_t get_depth() const { return this->depth_; }
  float get_saturation() const { return this->saturation_; }
  float get_video_brightness() const { return this->video_brightness_; }

  // wywolywane przez SyncBoxLight: rgb = R,G,B na piksel (po korekcji ESPHome);
  // light_on = stan wlaczenia swiatla, steruje zasilaniem tasmy (P24)
  void transmit(const uint8_t *rgb, size_t num_leds, bool light_on);

  // cialo watku SPI (publiczne tylko dla trampoliny C)
  void spi_task_();

 protected:
  void build_sequence_();
  bool process_frame_();
  void open_raw_socket_(uint32_t now);
  bool poll_raw_(uint32_t now);
  bool update_source_();
  void prepare_udp_frame_();
  void publish_video_target_(bool source_changed);
  uint32_t input_frame_period_() const;
  void apply_color_tuning_(float &r, float &g, float &b) const;
  void render_output_(bool clock_changed);
  bool update_strip_clock_();
  void start_strip_timer_(uint32_t period_us);
  void stop_strip_timer_();
  bool strip_output_due_(uint32_t now, bool first);
  void consume_strip_output_();
  void publish_strip_colors_(const uint8_t *rgb, size_t num_leds, bool light_on);
  void encode_strip_frame_(const uint8_t *rgb, size_t channels, std::vector<uint8_t> &frame) const;
  void setup_strip_dma_();
  bool write_strip_dma_(const uint8_t *frame, size_t bytes);
  void write_strip_frame_(const uint8_t *frame, size_t bytes);
  void strip_worker_loop_();
  void cancel_strip_queue_();
  void update_crop_(const uint8_t *lum_rows, const uint8_t *lum_cols, const uint8_t *lum_cols_mid);
  void cell_range_(uint8_t side, uint8_t index, uint8_t &xa, uint8_t &xb, uint8_t &ya, uint8_t &yb) const;
  bool inner_range_(uint8_t side, uint8_t &xa, uint8_t &xb, uint8_t &ya, uint8_t &yb) const;
  void log_sections_line_();
  void log_stats_();
  void update_average_(const uint8_t *rgb, size_t num_leds, bool light_on);
  void rebuild_lut_();
  bool video_active_() const;
#ifdef SYNCBOX_SATELLITES
  void send_satellites_(const uint8_t *rgb, size_t num_leds, bool light_on, bool force);
  void send_raw_satellite_(Satellite &sat, const uint8_t *data, size_t channels);
  bool ring_tap_(float u, SatTap &tap) const;
  void prepare_satellite_(Satellite &sat);
#endif

  // piny / wyjscie
  GPIOPin *enable_pin_{nullptr};
  bool enabled_{false};
  bool enable_follows_light_{true};
  uint8_t order_[3]{2, 0, 1};  // BRG
  uint32_t reset_us_{300};
  std::vector<uint8_t> tx_buf_;
  uint32_t last_tx_end_us_{0};
  volatile uint32_t last_tx_ms_{0};
  uint32_t refresh_interval_ms_{1000};  // 0 = bez okresowego odswiezania
  bool uart_ready_{false};
  volatile bool strip_dma_ready_{false};
  bool strip_worker_enabled_{false};
  bool strip_frame_pending_{false};
  bool strip_frame_force_{false};
  bool strip_frame_dither_{false};
  bool last_output_from_worker_{false};
  uint32_t strip_frame_duration_{0};
  uint32_t strip_frame_smoothing_us_{0};
  bool strip_colors_pending_{false};
  uint32_t strip_worker_generation_{0};
  std::vector<uint16_t> strip_pending_levels_;
  std::vector<uint8_t> strip_sent_colors_;
  std::vector<uint8_t> strip_report_colors_;
  uint16_t render_rate_hz_{800};
  bool dithering_available_{true};
  bool interpolation_available_{true};

  // uklad tasmy
  uint8_t sides_[4]{7, 14, 7, 0};
  uint8_t start_corner_{0};
  bool clockwise_{true};
  std::vector<Segment> seq_;

  // wideo
  bool video_enabled_{true};
  uint8_t spi_mode_{0};
  uint16_t frame_size_{768};
  uint8_t grid_w_{16};
  uint8_t grid_h_{16};
  uint8_t pix_order_[3]{0, 1, 2};
  uint8_t depth_{3};
  uint8_t side_offset_[4]{0, 0, 0, 0};
  float smoothing_ms_{45.0f};
  float cut_boost_{0.8f};
  float legacy_smoothing_{-1.0f};
  uint8_t cut_detection_{5};
  bool interpolation_{true};
  bool scene_cut_frame_{false};
  bool first_video_frame_{false};
  float saturation_{1.3f};
  float video_brightness_{1.0f};
  uint8_t level_black_{0};
  uint8_t level_white_{255};
  float wb_[3]{1.0f, 1.0f, 1.0f};
  float video_gamma_{1.0f};
  uint8_t lut_[3][256];
  float lutf_[3][256];  // to samo co lut_, ale bez zaokraglania do 8 bitow (ciemne kolory)
  bool lut_dirty_{true};
  bool letterbox_{true};
  uint32_t signal_timeout_ms_{1000};
  bool log_frames_{false};
  bool log_sections_{false};
  uint32_t log_us_{0};          // czas ostatniego wydruku statystyk (us) - czy log blokuje petle
  uint32_t last_log_frames_{0};
  // doswietlenie ze srodka: udzial i wygladzona jasnosc srodka kazdej sekcji
  float inner_mix_{0.0f};
  float inner_dim_{0.0f};
  float cmix_[3][3]{{1.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f}, {0.0f, 0.0f, 1.0f}};  // [wyjscie][wejscie]
  bool cmix_on_{false};
  float gamma_ch_[3]{1.0f, 1.0f, 1.0f};
  void apply_cmix_(float &r, float &g, float &b) const {
    const float i0 = r, i1 = g, i2 = b;
    r = clamp(this->cmix_[0][0] * i0 + this->cmix_[0][1] * i1 + this->cmix_[0][2] * i2, 0.0f, 255.0f);
    g = clamp(this->cmix_[1][0] * i0 + this->cmix_[1][1] * i1 + this->cmix_[1][2] * i2, 0.0f, 255.0f);
    b = clamp(this->cmix_[2][0] * i0 + this->cmix_[2][1] * i1 + this->cmix_[2][2] * i2, 0.0f, 255.0f);
  }
  std::vector<float> mix_v_;  // jasnosc srodka do doswietlenia: narasta powoli, opada od razu
  std::vector<float> mix_d_;  // jasnosc srodka do przygaszania: narasta od razu, opada powoli
  uint8_t *rx_buf_{nullptr};
  uint8_t *frame_buf_{nullptr};
  volatile bool frame_ready_{false};
  volatile bool skip_hdmi_{false};
  uint32_t last_hdmi_count_{0};
  bool hdmi_target_ready_{false};
  uint32_t hdmi_received_us_{0};
  volatile uint32_t frames_total_{0};
  volatile uint32_t frames_partial_{0};
  volatile uint32_t frames_dropped_{0};
  volatile uint32_t frames_out_{0};
  void *spi_thread_{nullptr};

  bool spi_started_{false};

  Crop crop_{0, 0, 15, 15};
  Crop pending_crop_{0, 0, 15, 15};
  uint8_t pending_count_{0};
  FrameCadence hdmi_cadence_, udp_cadence_;
  SceneCutDetector scene_cut_;
  std::vector<float> hdmi_levels_, udp_levels_;
  std::vector<Color> seg_colors_;

  // stan
  SyncBoxMode mode_{MODE_LIGHT};
  AmbilightSource source_{AmbilightSource::MANUAL};
  UdpActivity raw_activity_;
  std::unique_ptr<socket::Socket> raw_socket_;
  std::vector<uint8_t> raw_packet_, raw_rgb_;
  std::vector<float> aux_levels_;
  uint16_t raw_port_{5568};
  uint32_t raw_timeout_ms_{1000};
  uint32_t raw_retry_ms_{0};
  uint32_t source_transition_us_{250000};
  uint32_t next_output_us_{0};
  uint32_t strip_output_period_us_{0};
  uint32_t strip_timer_tick_seen_{0};
  bool strip_timer_running_{false};
  bool raw_open_attempted_{false}, output_active_{false};
  bool signal_{false};
  HdmiActivity hdmi_activity_;
  // "sa ramki": liczone z licznika ramek i zegara petli glownej (bez znacznika czasu z watku SPI)
  uint32_t last_stats_ms_{0};
  uint32_t stats_frames_in_{0};
  uint32_t stats_frames_out_{0};
  uint32_t strip_stats_ms_{0};
  float video_fps_{0};
  float led_fps_{0};
  SyncBoxLight *light_{nullptr};
#ifdef USE_SENSOR
  uint32_t last_input_fps_ms_{0};
  sensor::Sensor *input_fps_sensor_{nullptr};
#endif
#ifdef USE_BINARY_SENSOR
  binary_sensor::BinarySensor *signal_sensor_{nullptr};
#endif

  // sredni kolor (dla automatyzacji HA, e.g. Tuya lamps)
  Color avg_color_{Color::BLACK};
  Color avg_published_{Color::BLACK};
  uint32_t avg_published_ms_{0};
  bool avg_dirty_{true};
#ifdef USE_TEXT_SENSOR
  text_sensor::TextSensor *avg_sensor_{nullptr};
#endif

  // UDP RAW satellites
  bool satellites_enabled_{true};
#ifdef SYNCBOX_SATELLITES
  std::vector<Satellite> satellites_;
  std::unique_ptr<socket::Socket> udp_;
  uint32_t sat_packets_{0};
  uint32_t sat_errors_{0};
  std::vector<uint8_t> side_pos_[4];  // [bok][indeks na boku] -> pozycja sekcji na tasmie TV
  uint32_t sat_log_ms_{0};
  // ostatni bufor tasmy czekajacy na wysylke do satelitow (wysylka idzie z petli, nie z transmit())
  std::vector<uint8_t> sat_rgb_;
  uint32_t sat_us_sum_{0}, sat_us_max_{0}, sat_us_cnt_{0};  // czas obslugi jednego satelity (liczenie + UDP)
  bool sat_full_{false};              // jest satelita `full`: loop() robi kopie pola dla wysylki
  std::vector<uint8_t> full_snap_;    // kopia pola (grid_w x grid_h x 3) z chwili przetworzenia klatki
#endif
};

class SyncBoxLight : public light::AddressableLight, public light::LightRemoteValuesListener {
 public:
  void setup() override;
  void setup_state(light::LightState *state) override;
  void on_light_remote_values_update() override;
  void update_state(light::LightState *state) override;
  void write_state(light::LightState *state) override;
  std::unique_ptr<light::LightTransformer> create_default_transition() override;
  void dump_config() override;
  float get_setup_priority() const override { return setup_priority::HARDWARE; }

  int32_t size() const override { return this->num_leds_; }
  light::LightTraits get_traits() override {
    auto traits = light::LightTraits();
    traits.set_supported_color_modes({light::ColorMode::RGB});
    return traits;
  }
  void clear_effect_data() override { this->strip_colors_.clear_effect_data(this->num_leds_); }

  void set_parent(SyncBox *p) { this->parent_ = p; }
  void set_resume_effect(bool enabled) { this->resume_effect_ = enabled; }
  void set_num_leds(uint16_t n) { this->num_leds_ = n; }
  void set_max_refresh_rate(uint32_t us) { this->max_refresh_rate_ = us; }
  void set_correction(float red, float green, float blue, float white = 1.0f) {
    AddressableLight::set_correction(red, green, blue, white);
    this->animation_correction_ = {red, green, blue};
  }

  bool is_on() const {
    if (this->was_off_ && this->selected_effect_ != 0)
      return this->fade_ == Fade::POWER_OFF;
    return this->state_parent_ != nullptr && this->state_parent_->current_values.is_on();
  }
  bool is_transitioning() const {
    return this->power_fading_() || (this->state_parent_ != nullptr && this->state_parent_->is_transitioning());
  }
  void update_transition_default();
  bool is_requested_on() const { return this->state_parent_ != nullptr && this->state_parent_->remote_values.is_on(); }
  // Wpisuje kolory wideo do bufora (z korekcja i jasnoscia swiatla) i planuje wyslanie.
  void reset_precision();
  void begin_source_transition(uint32_t duration_us);
  void refresh_transition();
  std::array<float, 3> normal_color() const {
    if (this->state_parent_ == nullptr)
      return {};
    const auto &v = this->state_parent_->current_values;
    const float scale = 255.0f * v.get_color_brightness();
    return {v.get_red() * scale, v.get_green() * scale, v.get_blue() * scale};
  }
  void render_animation();
  // Jak wyzej, ale z kolorami ulamkowymi (0..255, R,G,B na sekcje). Czesc ulamkowa jest oddawana przez
  // przelaczanie sasiednich poziomow w kolejnych zapisach tasmy (dithering w czasie), dzieki czemu ciemne
  // kolory nie skacza miedzy poziomami 1, 2, 3 i zachowuja odcien.
  void push_video_f(const float *rgb, size_t n, bool repeat = true);
  void refresh_video_output() { this->write_precision_(false); }
  void set_dithering(bool on) { this->dither_ = on; }
  bool get_dithering() const { return this->dither_; }
  // Ponowne wyslanie aktualnego bufora (okresowe odswiezanie tasmy).
  void refresh();

 protected:
  enum class Fade : uint8_t { NONE, SOURCE, POWER_ON, POWER_OFF };
  bool power_fading_() const { return this->fade_ == Fade::POWER_ON || this->fade_ == Fade::POWER_OFF; }
  void start_fade_(Fade fade, uint32_t duration_us);
  void turn_off_strip_();
  void write_precision_(bool force = true);

  light::RawBufferColorAccessor strip_colors_{nullptr, nullptr, {0, 1, 2}};
  std::vector<uint8_t> output_rgb_;
  std::vector<uint16_t> strip_target_levels_;
  StripTransition fallback_transition_;
  std::array<float, 3> animation_correction_{1.0f, 1.0f, 1.0f};
  SyncBox *parent_{nullptr};
  uint16_t num_leds_{0};
  uint32_t last_refresh_{0};
  uint32_t manual_transition_ms_{0};
  bool resume_effect_{false};
  bool was_off_{true};
  uint32_t selected_effect_{0};
  light::LightColorValues expected_on_;
  uint32_t max_refresh_rate_{0};
  bool dither_{true};
  bool video_f_{false};            // bufor vid_f_ jest aktualny (tryb wideo)
  std::vector<float> vid_f_;       // kolory wideo przed zaokragleniem
  std::vector<float> rendered_;
  std::vector<float> fade_from_;
  Fade fade_{Fade::NONE};
  uint32_t fade_start_us_{0}, fade_duration_us_{0};
  std::vector<int8_t> dith_err_;    // blad zaokraglenia przenoszony do nastepnego zapisu
};

// Efekt swiatla "Synchronizacja HDMI": dopoki jest aktywny, kolory sekcji pochodza z obrazu.
// Sam efekt nic nie rysuje - klatki trafiaja do bufora swiatla bezposrednio z hubu (push_video).
class SyncBoxVideoEffect : public light::AddressableLightEffect {
 public:
  explicit SyncBoxVideoEffect(const char *name) : AddressableLightEffect(name) {}
  void set_parent(SyncBox *p) { this->parent_ = p; }
  void start() override {
    if (this->parent_ != nullptr)
      this->parent_->set_mode(MODE_VIDEO);
  }
  void stop() override {
    AddressableLightEffect::stop();
    if (this->parent_ != nullptr)
      this->parent_->set_mode(MODE_LIGHT);
  }
  // Bazowe apply() po kazdym obiegu petli woła schedule_show() -> dodatkowy zapis tasmy co 16 ms (120 fps zamiast 60).
  // Klatki trafiaja na tasme bezposrednio z hubu, wiec efekt sam nic nie odswieza.
  void apply() override {}
  void apply(light::AddressableLight &it, const Color &current_color) override {}

 protected:
  SyncBox *parent_{nullptr};
};

class SyncBoxOutputSwitch : public switch_::Switch, public Component {
 public:
  void set_output(SyncBox *parent, bool dithering) {
    this->parent_ = parent;
    this->dithering_ = dithering;
  }
  void setup() override { this->restore(); }

 protected:
  void write_state(bool state) override {
    if (this->dithering_)
      this->parent_->set_dithering(state);
    else
      this->parent_->set_interpolation(state);
    this->publish_state(state);
  }

 private:
  SyncBox *parent_{nullptr};
  bool dithering_{false};
};

#ifdef SYNCBOX_SATELLITES
class SyncBoxSatellitesSwitch : public switch_::Switch, public Component {
 public:
  void set_parent(SyncBox *parent) { this->parent_ = parent; }
  void setup() override { this->restore(); }

 protected:
  void write_state(bool state) override {
    this->parent_->set_satellites_enabled(state);
    this->publish_state(state);
  }

 private:
  SyncBox *parent_{nullptr};
};
#endif

}  // namespace esphome::syncbox

#endif  // USE_BK72XX
