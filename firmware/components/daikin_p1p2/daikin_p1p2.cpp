#include "daikin_p1p2.h"
#include "daikin_p1p2_climate.h"

#include <cinttypes>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "esphome/core/log.h"
#include "esphome/components/network/util.h"

#include "esphome/core/hal.h"
#include "esphome/core/helpers.h"
#ifdef USE_API
#include "esphome/components/api/api_server.h"
#endif

#include "driver/gpio.h"
#include "hal/gpio_ll.h"
#include "soc/gpio_struct.h"
#include "esp_heap_caps.h"
#include "esp_idf_version.h"
#include "esp_timer.h"
#include "lwip/inet.h"
#include "lwip/sockets.h"

namespace esphome {
namespace daikin_p1p2 {

static const char *const TAG = "daikin_p1p2";
static const char *const TAG_RAW = "p1p2.raw";

// RMT counts at 1 MHz: one tick per microsecond.
static constexpr uint32_t RMT_RESOLUTION_HZ = 1000000;
// Longest time between planning a reply and handing it to the RMT.
static constexpr int64_t TX_MAX_HELD_US = 2000;
// 9600 baud bit period in ticks x 1000.
static constexpr uint32_t BIT_TICKS_X1000 = 104167;

static constexpr size_t RECORD_QUEUE_LEN = 64;
static constexpr size_t MAX_RECORDS_PER_LOOP = 16;
static constexpr uint32_t RX_TASK_STACK = 8192;
static constexpr UBaseType_t RX_TASK_PRIORITY = 12;

static uint32_t udp_addr_ = 0;  // network byte order; 0 = not set

// TxDisableReason as text.
static const char *tx_reason_str(uint8_t reason) {
  static const char *const WHY[] = {"none", "switched off", "error budget used up", "another device on our address"};
  return reason < 4 ? WHY[reason] : "?";
}

void DaikinP1P2::setup() {
  // 1. Transmitter off. TX enable (RST) is active low: drive it high before
  //    making it an output so it never glitches low. DIN idles high.
  //    Only a reply (tx_enable) drives RST low, and only while it is sent.
  for (uint8_t pin : {this->tx_enable_pin_, this->tx_pin_}) {
    gpio_set_level(static_cast<gpio_num_t>(pin), 1);
    gpio_config_t io{};
    io.pin_bit_mask = 1ULL << pin;
    io.mode = GPIO_MODE_OUTPUT;
    io.pull_up_en = GPIO_PULLUP_DISABLE;
    io.pull_down_en = GPIO_PULLDOWN_DISABLE;
    io.intr_type = GPIO_INTR_DISABLE;
    gpio_config(&io);
    gpio_set_level(static_cast<gpio_num_t>(pin), 1);
  }

  // 2. Receive buffers (double-buffered: one is being filled while the other is decoded).
  for (auto &buf : this->rx_buffers_) {
    buf = static_cast<hbs::Symbol *>(
        heap_caps_calloc(this->rx_symbols_, sizeof(hbs::Symbol), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
    if (buf == nullptr) {
      ESP_LOGE(TAG, "Failed to allocate RX buffer");
      this->mark_failed();
      return;
    }
  }
  this->isr_queue_ = xQueueCreate(4, sizeof(RxEvent));
  this->record_queue_ = xQueueCreate(RECORD_QUEUE_LEN, sizeof(PacketRecord));
  if (this->isr_queue_ == nullptr || this->record_queue_ == nullptr) {
    ESP_LOGE(TAG, "Failed to create queues");
    this->mark_failed();
    return;
  }

  // 3. RMT receive channel.
  rmt_rx_channel_config_t cfg{};
  cfg.gpio_num = static_cast<gpio_num_t>(this->rx_pin_);
  cfg.clk_src = RMT_CLK_SRC_DEFAULT;
  cfg.resolution_hz = RMT_RESOLUTION_HZ;
  cfg.mem_block_symbols = this->rx_symbols_;  // classic ESP32: no ping-pong, whole packet must fit
  esp_err_t err = rmt_new_rx_channel(&cfg, &this->rx_channel_);
  if (err != ESP_OK) {
    ESP_LOGE(TAG, "rmt_new_rx_channel failed: %s", esp_err_to_name(err));
    this->mark_failed();
    return;
  }
  // DOUT is driven by the isolator; the pull-up only keeps the pin quiet if it ever floats.
  gpio_pullup_en(static_cast<gpio_num_t>(this->rx_pin_));

  rmt_rx_event_callbacks_t cbs{};
  cbs.on_recv_done = DaikinP1P2::rx_done_isr_;
  err = rmt_rx_register_event_callbacks(this->rx_channel_, &cbs, this);
  if (err == ESP_OK)
    err = rmt_enable(this->rx_channel_);
  if (err != ESP_OK) {
    ESP_LOGE(TAG, "RMT setup failed: %s", esp_err_to_name(err));
    this->mark_failed();
    return;
  }

  // Optional transmit self-test (DIN only, RST stays high) or real transmission.
  // Both use the RMT TX channel and the hardware capture of DIN.
  if ((this->tx_self_test_ || this->tx_enable_) && !this->setup_self_test_()) {
    ESP_LOGE(TAG, "TX setup failed; continuing receive-only");
    this->tx_self_test_ = false;
    this->tx_enable_ = false;
  }
  if (this->tx_enable_) {
    this->claim_ = new hbs::AddressClaim(this->tx_address_, this->claim_threshold_,
                                         int64_t(this->claim_settle_ms_) * 1000);
    // The MMI starts polling the HomeHub address when it is added in menu 9,
    // at any time: answer its first poll.
    if (this->hh_address_ != 0)
      this->hh_claim_ = new hbs::AddressClaim(this->hh_address_, 0, 0);
    this->rt_link_ok_ms_ = millis();
    this->tx_pref_ = global_preferences->make_preference<TxPersist>(fnv1_hash("daikin_p1p2_tx"));
    TxPersist ps{};
    const bool saved = this->tx_pref_.load(&ps);
    this->tx_boot_ = hbs::tx_boot_state(saved, saved && ps.disabled, this->tx_start_off_);
    this->tx_boot_reason_ = this->tx_boot_ == hbs::TXB_OFF_SAVED ? ps.reason : 0;
    this->tx_off_reason_ = this->tx_boot_reason_;
    this->tx_allowed_ = hbs::tx_boot_allowed(this->tx_boot_);
    if (this->tx_boot_ == hbs::TXB_OFF_SAVED) {
      ESP_LOGW(TAG, "Transmission stays disabled (reason %u: %s) until switched on again", ps.reason,
               tx_reason_str(ps.reason));
    } else if (this->tx_boot_ == hbs::TXB_OFF_FIRST_START) {
      ESP_LOGW(TAG, "Transmission off until switched on (first start)");
    }
    // Carrier sense: falling edges on DOUT during our lead-in cancel the reply.
    // Enabled only while a reply is pending.
    const gpio_num_t rx = static_cast<gpio_num_t>(this->rx_pin_);
    esp_err_t e = gpio_install_isr_service(ESP_INTR_FLAG_IRAM);
    if (e != ESP_OK && e != ESP_ERR_INVALID_STATE) {
      ESP_LOGE(TAG, "gpio_install_isr_service failed: %s; transmission disabled", esp_err_to_name(e));
      this->tx_enable_ = false;
      this->tx_allowed_ = false;
    } else {
      gpio_set_intr_type(rx, GPIO_INTR_NEGEDGE);
      gpio_isr_handler_add(rx, DaikinP1P2::carrier_isr_, this);
      gpio_intr_disable(rx);
    }
    this->tx_budget_refill_ms_ = millis();
#ifdef USE_OTA_STATE_LISTENER
    ota::get_global_ota_callback()->add_global_state_listener(this);
#endif
  }

  if (this->udp_host_ != nullptr) {
    in_addr a{};
    if (inet_aton(this->udp_host_, &a)) {
      udp_addr_ = a.s_addr;
    } else {
      ESP_LOGE(TAG, "udp host '%s' is not an IPv4 address; UDP stream disabled", this->udp_host_);
    }
  }

  // 4. RX task: re-arms the receiver and decodes, independent of loop() timing.
  if (xTaskCreatePinnedToCore(DaikinP1P2::rx_task_, "p1p2_rx", RX_TASK_STACK, this, RX_TASK_PRIORITY,
                              &this->rx_task_handle_, 1) != pdPASS) {
    ESP_LOGE(TAG, "Failed to create RX task");
    this->mark_failed();
    return;
  }
}

bool IRAM_ATTR DaikinP1P2::rx_done_isr_(rmt_channel_handle_t channel, const rmt_rx_done_event_data_t *edata,
                                        void *arg) {
  auto *self = static_cast<DaikinP1P2 *>(arg);
  RxEvent ev{edata->num_symbols, esp_timer_get_time()};
  BaseType_t woken = pdFALSE;
  xQueueSendFromISR(self->isr_queue_, &ev, &woken);
  return woken == pdTRUE;
}

void DaikinP1P2::rx_task_(void *arg) { static_cast<DaikinP1P2 *>(arg)->rx_task_loop_(); }

bool DaikinP1P2::arm_receive_(uint8_t buf) {
  rmt_receive_config_t rc{};
  rc.signal_range_min_ns = this->filter_ns_;     // glitch filter
  rc.signal_range_max_ns = this->idle_us_ * 1000;  // idle gap that ends a packet
  for (int attempt = 0; attempt < 5; attempt++) {
    if (rmt_receive(this->rx_channel_, this->rx_buffers_[buf], this->rx_symbols_ * sizeof(hbs::Symbol), &rc) ==
        ESP_OK)
      return true;
    this->arm_errors_++;
    vTaskDelay(1);
  }
  return false;
}

void DaikinP1P2::rx_task_loop_() {
  uint8_t cur = 0;
  this->arm_receive_(cur);
  for (;;) {
    RxEvent ev;
    if (xQueueReceive(this->isr_queue_, &ev, portMAX_DELAY) != pdTRUE)
      continue;
    // Re-arm on the other buffer first: the next packet is >= ~25 ms away.
    const uint8_t done = cur;
    cur ^= 1;
    this->arm_receive_(cur);

    PacketRecord rec{};
    hbs::decode_symbols(this->rx_buffers_[done], ev.num_symbols, BIT_TICKS_X1000, &rec.pkt);
    if (ev.num_symbols >= this->rx_symbols_)
      rec.pkt.errors |= hbs::ERR_OVERFLOW;  // hardware buffer full: packet truncated
    rec.seq = this->seq_++;
    rec.start_us = ev.time_us - int64_t(this->idle_us_) - int64_t(rec.pkt.last_edge);
    rec.gap_us = -1;

    const uint8_t e = rec.pkt.errors;
    if (e & hbs::ERR_SHORT) {
      this->noise_++;
    } else {
      this->packets_++;
      if (e & hbs::ERR_CRC)
        this->crc_errors_++;
      if (e & hbs::ERR_PARITY)
        this->parity_errors_++;
      if (e & hbs::ERR_FRAMING)
        this->framing_errors_++;
      if (e & hbs::ERR_OVERFLOW)
        this->overflow_errors_++;
      if (this->prev_end_us_ != 0)
        rec.gap_us = int32_t(rec.start_us - this->prev_end_us_);
      this->prev_end_us_ = rec.start_us + rec.pkt.duration;
    }

    if (this->tx_self_test_ || this->tx_enable_)
      this->st_on_packet_(rec);

    if (xQueueSend(this->record_queue_, &rec, 0) != pdTRUE)
      this->dropped_++;
  }
}

void DaikinP1P2::loop() {
  if (this->record_queue_ == nullptr)
    return;
  if (this->tx_enable_ && this->tx_address_ == 0xF1 && this->rt_enabled_()) {
    static uint32_t last = 0;
    if (millis() - last >= 1000) {
      last = millis();
      this->select_room_temperature_();
    }
  }
  if (this->climate_ != nullptr)
    this->climate_loop_();
  if (this->dhw_writes_ && this->tx_enable_)
    this->dhw_loop_();
  PacketRecord rec;
  for (size_t i = 0; i < MAX_RECORDS_PER_LOOP && xQueueReceive(this->record_queue_, &rec, 0) == pdTRUE; i++)
    this->handle_record_(rec);
}

// Line format (one packet per line, columns separated by single spaces; see firmware/README.md):
//   seq  t_ms  gap_ms  wmin-wmax  status  hex bytes...
//   000123 12345.678 25.104 49-53 OK 40 00 10 01 81 ...
void DaikinP1P2::handle_record_(const PacketRecord &rec) {
  const hbs::Packet &p = rec.pkt;
  char status[24];
  hbs::errors_to_str(p.errors, status, sizeof(status));

  char gap[16];
  if (rec.gap_us < 0) {
    snprintf(gap, sizeof(gap), "-");
  } else {
    snprintf(gap, sizeof(gap), "%" PRId32 ".%03" PRId32, rec.gap_us / 1000, rec.gap_us % 1000);
  }

  char line[48 + hbs::MAX_PACKET_BYTES * 3 + 8];
  int64_t ms = rec.start_us / 1000;
  int n = snprintf(line, sizeof(line), "%06" PRIu32 " %" PRId64 ".%03d %s %" PRIu32 "-%" PRIu32 " %s", rec.seq, ms,
                   int(rec.start_us % 1000), gap, p.min_width, p.max_width, status);
  for (uint8_t i = 0; i < p.len && n > 0 && size_t(n) + 4 < sizeof(line); i++)
    n += snprintf(line + n, sizeof(line) - n, " %02X", p.data[i]);

  if (this->log_packets_) {
    if (p.errors & hbs::ERR_SHORT) {
      ESP_LOGV(TAG_RAW, "%s", line);
    } else if (p.errors != hbs::ERR_NONE) {
      ESP_LOGW(TAG_RAW, "%s", line);
    } else {
      ESP_LOGI(TAG_RAW, "%s", line);
    }
  }
  if (n > 0 && size_t(n) < sizeof(line))
    this->send_udp_(line, n);

  if (p.errors == hbs::ERR_NONE)
    this->decode_values_(p);
}

void DaikinP1P2::publish_if_changed_(sensor::Sensor *s, float value) {
  if (s == nullptr)
    return;
  if (!s->has_state() || s->get_raw_state() != value)
    s->publish_state(value);
}

// Values from the indoor unit's replies: decoding in hbs_values.cpp.
void DaikinP1P2::decode_values_(const hbs::Packet &p) {
  hbs::Value vals[16];
  const size_t n = hbs::decode_values(p.data, p.len, vals, 16);
  for (size_t i = 0; i < n; i++) {
    UnitState &u = this->unit_;  // for the climate entity and the room temperature fallback
    switch (vals[i].id) {
      case hbs::V_ROOM_HEATING_SETPOINT:
        u.heat_setpoint = vals[i].value;
        break;
      case hbs::V_ROOM_COOLING_SETPOINT:
        u.cool_setpoint = vals[i].value;
        break;
      case hbs::V_HEATING_ON:
        u.heating_on = vals[i].value != 0.0f;
        break;
      case hbs::V_COOLING_ON:
        u.cooling_on = vals[i].value != 0.0f;
        break;
      case hbs::V_MODE_COOLING:
        u.mode_cooling = vals[i].value != 0.0f;
        break;
      case hbs::V_COMPRESSOR:
        u.compressor = vals[i].value != 0.0f;
        break;
      case hbs::V_DEFROST:
        u.defrost = vals[i].value != 0.0f;
        break;
      case hbs::V_ROOM:
        u.room = vals[i].value;
        break;
      default:
        break;
    }
    publish_if_changed_(this->value_sensors_[vals[i].id], vals[i].value);
    binary_sensor::BinarySensor *b = this->value_binary_sensors_[vals[i].id];
    if (b != nullptr)
      b->publish_state(vals[i].value != 0.0f);  // publishes only on change
  }
  if (this->climate_ != nullptr && n > 0 && !std::isnan(this->unit_.heat_setpoint) && !std::isnan(this->unit_.room))
    this->climate_->on_unit_state(this->unit_);
}

void DaikinP1P2::send_udp_(const char *line, size_t len) {
  if (udp_addr_ == 0 || !network::is_connected())
    return;
  if (this->udp_socket_ < 0) {
    this->udp_socket_ = ::socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (this->udp_socket_ < 0) {
      if (!this->udp_warned_)
        ESP_LOGW(TAG, "UDP socket failed: errno %d", errno);
      this->udp_warned_ = true;
      return;
    }
    int one = 1;  // allow 255.255.255.255 / subnet broadcast targets
    ::setsockopt(this->udp_socket_, SOL_SOCKET, SO_BROADCAST, &one, sizeof(one));
  }
  sockaddr_in to{};
  to.sin_family = AF_INET;
  to.sin_port = htons(this->udp_port_);
  to.sin_addr.s_addr = udp_addr_;
  // Newline-terminated so the receiver can append datagrams straight to a file.
  char buf[256];
  if (len + 1 >= sizeof(buf))
    return;
  memcpy(buf, line, len);
  buf[len++] = '\n';
  ::sendto(this->udp_socket_, buf, len, MSG_DONTWAIT, reinterpret_cast<sockaddr *>(&to), sizeof(to));
}

void DaikinP1P2::update() {
  const uint32_t packets = this->packets_, crc = this->crc_errors_, par = this->parity_errors_,
                 frm = this->framing_errors_, ovf = this->overflow_errors_, noise = this->noise_,
                 dropped = this->dropped_;
  if (this->packets_sensor_ != nullptr)
    this->packets_sensor_->publish_state(packets);
  if (this->bus_errors_sensor_ != nullptr)
    this->bus_errors_sensor_->publish_state(crc + par + frm + ovf);
  if (this->crc_errors_sensor_ != nullptr)
    this->crc_errors_sensor_->publish_state(crc);
  if (this->parity_errors_sensor_ != nullptr)
    this->parity_errors_sensor_->publish_state(par);
  if (this->framing_errors_sensor_ != nullptr)
    this->framing_errors_sensor_->publish_state(frm);
  if (this->overflow_errors_sensor_ != nullptr)
    this->overflow_errors_sensor_->publish_state(ovf);
  if (this->noise_sensor_ != nullptr)
    this->noise_sensor_->publish_state(noise);
  if (this->dropped_sensor_ != nullptr)
    this->dropped_sensor_->publish_state(dropped);

  // Counter snapshot into the capture stream, as a comment line.
  char line[224];
  int n = snprintf(line, sizeof(line),
                   "# stats uptime_ms=%" PRId64 " packets=%" PRIu32 " crc=%" PRIu32 " parity=%" PRIu32
                   " framing=%" PRIu32 " overflow=%" PRIu32 " noise=%" PRIu32 " dropped=%" PRIu32 " arm=%" PRIu32,
                   esp_timer_get_time() / 1000, packets, crc, par, frm, ovf, noise, dropped,
                   uint32_t(this->arm_errors_));
  if (n > 0 && size_t(n) < sizeof(line))
    this->send_udp_(line, n);
  ESP_LOGD(TAG, "%s", line + 2);

  if (this->tx_enable_) {
    // Error budget refills by 1 per hour, up to 20.
    if (millis() - this->tx_budget_refill_ms_ >= 3600000UL) {
      this->tx_budget_refill_ms_ += 3600000UL;
      if (this->tx_budget_ < 20)
        this->tx_budget_++;
    }
    // Write budget: +1 per 30 min up to 10; at most 20 writes per 24 h.
    if (this->wr_budget_refill_ms_ == 0)
      this->wr_budget_refill_ms_ = this->wr_day_start_ms_ = millis();
    if (millis() - this->wr_budget_refill_ms_ >= 1800000UL) {
      this->wr_budget_refill_ms_ += 1800000UL;
      if (this->wr_budget_ < 10)
        this->wr_budget_++;
    }
    if (millis() - this->wr_day_start_ms_ >= 86400000UL) {
      this->wr_day_start_ms_ += 86400000UL;
      this->wr_day_count_ = 0;
      this->dhw_wr_day_count_ = 0;
    }
    {
      char wl[160];
      int m = snprintf(wl, sizeof(wl),
                       "# writes sent=%" PRIu32 " confirmed=%" PRIu32 " failed=%" PRIu32
                       " budget=%u today=%u pending=%d heat_sp=%" PRId32 " cool_sp=%" PRId32 " lwt_dev=%" PRId32,
                       uint32_t(this->wr_sent_), uint32_t(this->wr_confirmed_), uint32_t(this->wr_failed_),
                       this->wr_budget_, this->wr_day_count_, int(bool(this->wr_active_)), this->heat_sp_x10_,
                       this->cool_sp_x10_, int32_t(this->lwt_dev_x10_));
      if (m > 0 && size_t(m) < sizeof(wl))
        this->send_udp_(wl, m);
    }
    const uint32_t errors = this->tx_echo_err_ + this->tx_cancel_count_;
    if (this->tx_replies_sensor_ != nullptr)
      this->tx_replies_sensor_->publish_state(this->tx_replies_);
    if (this->tx_errors_sensor_ != nullptr)
      this->tx_errors_sensor_->publish_state(errors);
    n = snprintf(line, sizeof(line),
                 "# tx allowed=%d claimed=%d unanswered=%u budget=%u replies=%" PRIu32 " echo_ok=%" PRIu32
                 " echo_err=%" PRIu32 " cancelled=%" PRIu32 " late=%" PRIu32 " hh_claimed=%d off_reason=%u"
                 " boot=%s boot_reason=%u",
                 int(this->tx_allowed_), int(this->claim_->claimed()), this->claim_->unanswered(), this->tx_budget_,
                 uint32_t(this->tx_replies_), uint32_t(this->tx_echo_ok_), uint32_t(this->tx_echo_err_),
                 uint32_t(this->tx_cancel_count_), uint32_t(this->tx_late_),
                 this->hh_claim_ == nullptr ? -1 : int(this->hh_claim_->claimed()), this->tx_off_reason_,
                 hbs::tx_boot_str(this->tx_boot_), this->tx_boot_reason_);
    if (n > 0 && size_t(n) < sizeof(line))
      this->send_udp_(line, n);
    ESP_LOGI(TAG, "%s", line + 2);
    if (this->hh_address_ != 0) {
      n = snprintf(line, sizeof(line),
                   "# sg want_mode=%u want_limit_x2=%u in_sync=%d blocks=%" PRIu32 " mmi_0093=%d mismatches=%u",
                   uint8_t(this->sg_want_mode_), uint8_t(this->sg_want_limit_x2_),
                   int(this->sg_sent_seq_ == this->sg_want_seq_), uint32_t(this->sg_blocks_), this->sg_mmi_0093_,
                   this->sg_mismatches_);
      if (n > 0 && size_t(n) < sizeof(line))
        this->send_udp_(line, n);
    }
    if (this->rt_enabled_() && this->tx_address_ == 0xF1) {
      const int32_t v = this->rt_x10_.load();
      n = snprintf(line, sizeof(line), "# room source=%d value_x10=%" PRId32 " sent=%" PRIu32 " last_sent_x10=%d",
                   this->rt_active_ < 0 ? -1
                   : this->rt_active_ == int(this->rt_sources_.size()) ? 0
                                                                         : this->rt_active_ + 1,
                   v == INT32_MIN ? int32_t(-32768) : v, this->rt_sent_, int(this->rt_last_x10_));
      if (n > 0 && size_t(n) < sizeof(line))
        this->send_udp_(line, n);
      ESP_LOGI(TAG, "%s", line + 2);
    }
  }

  if (this->tx_self_test_ || this->tx_enable_) {
    if (this->self_test_ok_sensor_ != nullptr)
      this->self_test_ok_sensor_->publish_state(this->st_ok_);
    if (this->self_test_failed_sensor_ != nullptr)
      this->self_test_failed_sensor_->publish_state(this->st_failed_);
    const int32_t dmin = this->st_delay_min_us_, dmax = this->st_delay_max_us_;
    const uint32_t wmin = this->st_width_min_, wmax = this->st_width_max_;
    n = snprintf(line, sizeof(line),
                 "# selftest ok=%" PRIu32 " failed=%" PRIu32 " late=%" PRIu32 " ref_same=%" PRIu32
                 " ref_diff=%" PRIu32 " delay_us=%" PRId32 "..%" PRId32 " width_us=%" PRIu32 "..%" PRIu32
                 " lat_comp_us=%" PRId32,
                 uint32_t(this->st_ok_), uint32_t(this->st_failed_), uint32_t(this->st_late_),
                 uint32_t(this->st_ref_same_), uint32_t(this->st_ref_diff_), dmin == INT32_MAX ? 0 : dmin,
                 dmax == INT32_MIN ? 0 : dmax, wmin == UINT32_MAX ? 0 : wmin, wmax, this->st_lat_comp_us_);
    if (n > 0 && size_t(n) < sizeof(line))
      this->send_udp_(line, n);
    ESP_LOGI(TAG, "%s", line + 2);
  }
}

// ---------------------------------------------------------------------------
// Transmit self-test, also the transmit path (tx_enable).
//
// SAFETY: with tx_self_test, the transceiver's TX enable (RST, GPIO4) is set
// high in setup() and nothing touches it. With RST high the MAX22088 driver is
// disabled, so the pulses we generate on DIN (GPIO32) never reach the bus. We
// verify our own DIN output through the GPIO loopback.
// ---------------------------------------------------------------------------

bool DaikinP1P2::setup_self_test_() {
  rmt_tx_channel_config_t tc{};
  tc.gpio_num = static_cast<gpio_num_t>(this->tx_pin_);
  tc.clk_src = RMT_CLK_SRC_DEFAULT;
  tc.resolution_hz = RMT_RESOLUTION_HZ;
  tc.mem_block_symbols = 64;  // longer replies are refilled by the driver
  tc.trans_queue_depth = 2;
  tc.flags.init_level = 1;  // DIN idles high
#if ESP_IDF_VERSION < ESP_IDF_VERSION_VAL(6, 0, 0)
  // Keep the input path on, so we can see our own output. ESP-IDF 6 dropped the
  // flag: there, the RX channel below turns the input on by itself.
  tc.flags.io_loop_back = 1;
#endif
  esp_err_t err = rmt_new_tx_channel(&tc, &this->tx_channel_);
  if (err != ESP_OK) {
    ESP_LOGE(TAG, "rmt_new_tx_channel failed: %s", esp_err_to_name(err));
    return false;
  }
  rmt_copy_encoder_config_t ec{};
  err = rmt_new_copy_encoder(&ec, &this->tx_encoder_);
  rmt_tx_event_callbacks_t cbs{};
  cbs.on_trans_done = DaikinP1P2::st_tx_done_isr_;
  if (err == ESP_OK)
    err = rmt_tx_register_event_callbacks(this->tx_channel_, &cbs, this);
  if (err == ESP_OK)
    err = rmt_enable(this->tx_channel_);
  if (err != ESP_OK) {
    ESP_LOGE(TAG, "RMT TX setup failed: %s", esp_err_to_name(err));
    return false;
  }

  // Hardware capture of our own DIN output: a second RMT RX channel on the
  // same GPIO. RMT RX only enables the input, it doesn't touch the output
  // routing. Edge times come from the RMT hardware, so interrupt latency can't
  // distort them.
  this->st_cap_buf_ = static_cast<hbs::Symbol *>(
      heap_caps_calloc(ST_CAP_SYMBOLS, sizeof(hbs::Symbol), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
  if (this->st_cap_buf_ == nullptr)
    return false;
  rmt_rx_channel_config_t rc{};
  rc.gpio_num = static_cast<gpio_num_t>(this->tx_pin_);
  rc.clk_src = RMT_CLK_SRC_DEFAULT;
  rc.resolution_hz = RMT_RESOLUTION_HZ;
  rc.mem_block_symbols = ST_CAP_SYMBOLS;
  err = rmt_new_rx_channel(&rc, &this->cap_channel_);
  if (err != ESP_OK) {
    ESP_LOGE(TAG, "capture rmt_new_rx_channel failed: %s", esp_err_to_name(err));
    return false;
  }
  rmt_rx_event_callbacks_t rcb{};
  rcb.on_recv_done = DaikinP1P2::st_cap_done_isr_;
  err = rmt_rx_register_event_callbacks(this->cap_channel_, &rcb, this);
  if (err == ESP_OK)
    err = rmt_enable(this->cap_channel_);
  if (err != ESP_OK) {
    ESP_LOGE(TAG, "capture RMT setup failed: %s", esp_err_to_name(err));
    return false;
  }
  return true;
}

bool IRAM_ATTR DaikinP1P2::st_cap_done_isr_(rmt_channel_handle_t channel, const rmt_rx_done_event_data_t *edata,
                                            void *arg) {
  auto *self = static_cast<DaikinP1P2 *>(arg);
  self->st_cap_symbols_ = edata->num_symbols;
  self->st_cap_time_us_ = esp_timer_get_time();
  self->st_cap_done_ = true;
  return false;
}

bool IRAM_ATTR DaikinP1P2::st_tx_done_isr_(rmt_channel_handle_t channel, const rmt_tx_done_event_data_t *edata,
                                           void *arg) {
  auto *self = static_cast<DaikinP1P2 *>(arg);
  // End of our stop bit: the last DIN rising edge was >= 1 bit (104 µs) ago,
  // so the MAX22088's 34 µs RST hold time is already met.
  self->rst_off_();
  self->tx_lead_active_ = false;
  gpio_ll_intr_disable(&GPIO, self->rx_pin_);
  self->st_tx_done_ = true;
  return false;
}

void IRAM_ATTR DaikinP1P2::rst_off_() { gpio_ll_set_level(&GPIO, this->tx_enable_pin_, 1); }

void IRAM_ATTR DaikinP1P2::carrier_isr_(void *arg) {
  auto *self = static_cast<DaikinP1P2 *>(arg);
  gpio_ll_intr_disable(&GPIO, self->rx_pin_);  // one edge is enough
  if (!self->tx_lead_active_)
    return;
  self->tx_lead_active_ = false;
  // Edges within 1 ms of our planned start are our own start bit (the learned
  // start latency is accurate to ~±0.2 ms). Anything earlier is someone else.
  if (esp_timer_get_time() < self->tx_start_us_ - 1000) {
    self->rst_off_();
    self->tx_cancelled_ = true;
  }
}

void DaikinP1P2::disable_tx_(TxDisableReason reason) {
  this->tx_allowed_ = false;
  this->rst_off_();
  this->tx_off_reason_ = uint8_t(reason);
  TxPersist ps{1, uint8_t(reason)};
  this->tx_pref_.save(&ps);
  global_preferences->sync();
  ESP_LOGW(TAG, "Transmission DISABLED: %s (persists until switched on again)", tx_reason_str(reason));
}

void DaikinP1P2::on_safe_shutdown() {
  this->tx_paused_ = true;
  this->rst_off_();
}

#ifdef USE_OTA_STATE_LISTENER
void DaikinP1P2::on_ota_global_state(ota::OTAState state, float progress, uint8_t error, ota::OTAComponent *comp) {
  if (state == ota::OTA_STARTED) {
    if (!this->tx_paused_)
      ESP_LOGI(TAG, "OTA started: replies paused");
    this->tx_paused_ = true;
  } else if (state == ota::OTA_ERROR || state == ota::OTA_ABORT) {
    if (this->tx_paused_)
      ESP_LOGI(TAG, "OTA failed: replies resumed");
    this->tx_paused_ = false;
  }
  // OTA_COMPLETED: stay paused, the restart follows.
}
#endif

void DaikinP1P2::set_tx_allowed(bool on) {
  if (!on) {
    if (this->tx_enable_)
      this->disable_tx_(TXD_USER);
    this->tx_allowed_ = false;
    return;
  }
  if (!this->tx_enable_) {
    ESP_LOGW(TAG, "Transmission not enabled in the configuration (tx_enable)");
    return;
  }
  this->tx_budget_ = 10;
  if (this->claim_ != nullptr)
    this->claim_->restart();  // otherwise a conflict seen while off disables it again at once
  if (this->hh_claim_ != nullptr)
    this->hh_claim_->restart();
  TxPersist ps{0, TXD_NONE};
  this->tx_pref_.save(&ps);
  global_preferences->sync();
  this->tx_off_reason_ = TXD_NONE;
  this->tx_allowed_ = true;
  ESP_LOGW(TAG, "Transmission allowed (error budget reset to 10)");
}

bool DaikinP1P2::queue_write(uint8_t type, uint16_t param, int32_t value) {
  if (!this->tx_enable_ || !this->tx_allowed_) {
    ESP_LOGW(TAG, "write refused: transmission not enabled/allowed");
    return false;
  }
  // Smart Grid is not a write: it sets the wanted state (no write budget).
  if (type == 0x35 && param == 0x0202) {
    this->set_sg_mode(uint8_t(value < 0 ? 255 : value > 255 ? 255 : value));
    return true;
  }
  if (type == 0x35 && param == 0x0094) {
    this->set_sg_power_limit(value / 2.0f);
    return true;
  }
  const uint8_t addr = this->tx_address_;
  if (!this->tx_claimed_(addr)) {
    ESP_LOGW(TAG, "write refused: address 0x%02X not claimed (yet)", addr);
    return false;
  }
  if (this->wr_active_) {
    ESP_LOGW(TAG, "write refused: another write is still in progress");
    return false;
  }
  // Whitelist with ranges.
  bool ok = false;
  if (type == 0x36 && param == 0x0000)
    ok = value >= 120 && value <= 300;  // room heating setpoint 12.0..30.0 °C
  else if (type == 0x36 && param == 0x0001)
    ok = value >= 150 && value <= 350;  // room cooling setpoint 15.0..35.0 °C
  else if (type == 0x35 && param == 0x0031)
    ok = value == 0 || value == 1;  // heating on/off (room thermostat mode)
  else if (type == 0x3A && param == 0x004E)
    ok = value >= 0 && value <= 2;  // operation mode: heat / cool / auto
  else if (type == 0x36 && param == 0x0008)
    ok = value >= -100 && value <= 100 && value % 10 == 0;  // LWT deviation, whole °C
  else if (this->dhw_writes_ && type == 0x36 && param == 0x0003)
    ok = hbs::dhw_setpoint_allowed(value);  // DHW setpoint, whole °C
  else if (this->dhw_writes_ && type == 0x35 && param == 0x0040)
    ok = value == 0 || value == 1;  // DHW on/off
  if (!ok) {
    ESP_LOGW(TAG, "write refused: %02X/%04X = %" PRId32 " is not whitelisted or out of range", type, param, value);
    return false;
  }
  // Don't spend a flash write on a value that is already set.
  if (type == 0x36 && ((param == 0x0000 && value == this->heat_sp_x10_) ||
                       (param == 0x0001 && value == this->cool_sp_x10_) ||
                       (param == 0x0003 && value == this->dhw_sp_x10_) ||
                       (param == 0x0008 && value == this->lwt_dev_x10_))) {
    ESP_LOGI(TAG, "write skipped: %02X/%04X is already %" PRId32, type, param, value);
    return true;
  }
  const bool dhw_on_write = type == 0x35 && param == 0x0040 && value == 1;
  if (type == 0x35 && param == 0x0040 && value == this->dhw_req_on_) {
    ESP_LOGI(TAG, "write skipped: DHW is already %s", value ? "on" : "off");
    return true;
  }
  // "On" must never be held back: without it an "off" would leave the hot water off.
  if (!dhw_on_write && (this->wr_budget_ == 0 || this->wr_day_count_ >= 20)) {
    ESP_LOGW(TAG, "write refused: write budget used up (budget %u, today %u of 20)", this->wr_budget_,
             this->wr_day_count_);
    return false;
  }
  if (type == 0x36 && param == 0x0003 && this->dhw_wr_day_count_ >= hbs::DHW_WRITES_PER_DAY) {
    ESP_LOGW(TAG, "write refused: %u DHW setpoint writes today already", hbs::DHW_WRITES_PER_DAY);
    return false;
  }
  this->wr_addr_ = addr;
  this->wr_type_ = type;
  this->wr_param_ = param;
  this->wr_value_ = uint32_t(value);
  this->wr_stage_ = WR_QUEUED;
  this->wr_polls_ = 0;
  this->wr_sent_us_ = esp_timer_get_time();  // queue time, until sent
  this->wr_active_ = true;                   // last: hands the write to the RX task
  ESP_LOGI(TAG, "write queued: %02X/%04X = %" PRId32, type, param, value);
  return true;
}

bool DaikinP1P2::request_setpoint(float celsius, bool cooling) {
  const int32_t x10 = int32_t(lroundf(celsius * 2.0f)) * 5;  // 0.5 °C steps
  const int32_t lo = cooling ? 150 : 120, hi = cooling ? 350 : 300;
  if (!this->tx_enable_ || this->tx_address_ != 0xF1 || x10 < lo || x10 > hi) {
    ESP_LOGW(TAG, "climate: %s setpoint %.1f refused (needs transmission at F1, %.1f-%.1f)",
             cooling ? "cooling" : "heating", celsius, lo / 10.0f, hi / 10.0f);
    return false;
  }
  this->cl_sp_pending_x10_ = x10;
  this->cl_sp_cooling_ = cooling;
  this->cl_deadline_ms_ = millis() + 4000;
  return true;
}

bool DaikinP1P2::set_lwt_deviation(float celsius) {
  if (std::isnan(celsius))
    return false;
  return this->queue_write(0x36, 0x0008, int32_t(lroundf(celsius)) * 10);
}

bool DaikinP1P2::set_dhw_setpoint(float celsius) {
  if (std::isnan(celsius))
    return false;
  const int32_t v = int32_t(lroundf(celsius * 10.0f));
  if (!this->dhw_writes_ || !hbs::dhw_setpoint_allowed(v)) {
    ESP_LOGW(TAG, "DHW setpoint %.1f refused", celsius);
    return false;
  }
  if (this->wr_active_ || this->dhw_on_pending_ >= 0) {
    this->dhw_sp_pending_x10_ = v;  // sent when the current write is done
    return true;
  }
  this->dhw_sp_pending_x10_ = -1;
  return this->queue_write(0x36, 0x0003, v);
}

bool DaikinP1P2::set_dhw_on(bool on) {
  if (!this->dhw_writes_)
    return false;
  this->dhw_on_pending_ = on ? 1 : 0;
  this->dhw_on_tries_ = 0;
  this->dhw_on_next_ms_ = millis();
  return true;
}

// Main loop: send waiting DHW requests one at a time ("on" first, then the
// setpoint, then "off"), retry a failed "on", and undo an "off" of ours when
// HA has been gone for 3 minutes.
void DaikinP1P2::dhw_loop_() {
  const uint32_t now = millis();
  if (this->dhw_on_failed_.exchange(false) && this->dhw_on_pending_ != 0 && this->dhw_on_tries_ < 30) {
    this->dhw_on_pending_ = 1;
    this->dhw_on_next_ms_ = now + 10000;
  }
  if (this->dhw_off_sent_) {
    if (this->dhw_req_on_ == 0) {
      this->dhw_off_by_us_ = true;
      this->dhw_off_sent_ = false;
    } else if (!this->wr_active_) {
      this->dhw_off_sent_ = false;  // failed: nothing to undo
    }
  } else if (this->dhw_req_on_ == 1) {
    this->dhw_off_by_us_ = false;
  }
#ifdef USE_API
  const bool linked = api::global_api_server != nullptr && api::global_api_server->is_connected();
#else
  const bool linked = true;
#endif
  if (linked || !this->dhw_off_by_us_) {
    this->dhw_link_lost_ms_ = now;
  } else if (now - this->dhw_link_lost_ms_ >= 180000) {
    ESP_LOGW(TAG, "DHW was switched off by us and HA has been gone for 3 min: switching it on");
    this->dhw_off_by_us_ = false;
    this->dhw_on_pending_ = 1;
    this->dhw_on_tries_ = 0;
    this->dhw_on_next_ms_ = now;
  }
  if (this->wr_active_)
    return;
  const int8_t want = this->dhw_on_pending_;
  if (want == 1 && int32_t(now - this->dhw_on_next_ms_) >= 0) {
    if (this->dhw_req_on_ == 1) {
      this->dhw_on_pending_ = -1;
      return;
    }
    if (++this->dhw_on_tries_ > 30) {
      ESP_LOGE(TAG, "DHW on: giving up after 30 tries");
      this->dhw_on_pending_ = -1;
      return;
    }
    if (this->queue_write(0x35, 0x0040, 1))
      this->dhw_on_pending_ = -1;
    else
      this->dhw_on_next_ms_ = now + 10000;  // refused (e.g. address not claimed): try again
    return;
  }
  if (want == 1)
    return;
  if (this->dhw_sp_pending_x10_ >= 0) {
    const int32_t v = this->dhw_sp_pending_x10_;
    this->dhw_sp_pending_x10_ = -1;
    this->queue_write(0x36, 0x0003, v);
    return;
  }
  if (want == 0) {
    this->dhw_on_pending_ = -1;
    if (this->queue_write(0x35, 0x0040, 0) && this->dhw_req_on_ != 0)
      this->dhw_off_sent_ = true;
  }
}

float DaikinP1P2::requested_dhw_setpoint() const {
  const int32_t v = this->dhw_sp_x10_;
  return v < 0 ? NAN : v / 10.0f;
}

float DaikinP1P2::lwt_deviation() const {
  const int32_t v = this->lwt_dev_x10_;
  return v == INT32_MIN ? NAN : v / 10.0f;
}

bool DaikinP1P2::request_mode(uint8_t mode) {
  if (!this->tx_enable_ || this->tx_address_ != 0xF1 || mode > 2) {
    ESP_LOGW(TAG, "climate: mode change refused (needs transmission at F1)");
    return false;
  }
  const UnitState &u = this->unit_;
  this->cl_on_pending_ = (mode != 0) == u.on() ? -1 : (mode != 0 ? 1 : 0);
  if (mode == 0)
    this->cl_mode_pending_ = -1;  // off: keep the selected heating/cooling mode
  else
    this->cl_mode_pending_ = (mode == 2) == u.mode_cooling ? -1 : (mode == 2 ? 1 : 0);
  return true;
}

// Main loop: hand coalesced climate requests to queue_write() one at a time
// (mode first, then on/off, then the setpoint), and show the unit's values
// again once nothing is pending.
void DaikinP1P2::climate_loop_() {
  if (!this->wr_active_) {
    if (this->cl_mode_pending_ >= 0) {
      const int32_t v = this->cl_mode_pending_;
      this->cl_mode_pending_ = -1;
      this->queue_write(0x3A, 0x004E, v);
    } else if (this->cl_on_pending_ >= 0) {
      const int32_t v = this->cl_on_pending_;
      this->cl_on_pending_ = -1;
      this->queue_write(0x35, 0x0031, v);
    } else if (this->cl_sp_pending_x10_ >= 0 && int32_t(millis() - this->cl_deadline_ms_) >= 0) {
      const int32_t v = this->cl_sp_pending_x10_;
      this->cl_sp_pending_x10_ = -1;
      this->queue_write(0x36, this->cl_sp_cooling_ ? 0x0001 : 0x0000, v);
    }
  }
  const bool pending = this->climate_change_pending();
  if (this->cl_was_busy_ && !pending)
    this->climate_->resync();
  this->cl_was_busy_ = pending;
}

void DaikinP1P2::write_finish_(bool ok, const char *what) {
  if (!ok && this->wr_type_ == 0x35 && this->wr_param_ == 0x0040 && this->wr_value_ == 1)
    this->dhw_on_failed_ = true;  // dhw_loop_ tries again
  this->wr_active_ = false;
  if (ok) {
    this->wr_confirmed_++;
    ESP_LOGI(TAG, "write %02X/%04X = %" PRId32 ": %s", this->wr_type_, this->wr_param_, int32_t(this->wr_value_), what);
  } else {
    this->wr_failed_++;
    ESP_LOGW(TAG, "write %02X/%04X = %" PRId32 " FAILED: %s", this->wr_type_, this->wr_param_, int32_t(this->wr_value_), what);
  }
}

void DaikinP1P2::write_on_packet_(const hbs::Packet &p) {
  // MMI -> indoor unit status request 000010: room setpoints, integer °C + tenths.
  if (p.len >= 3 + 17 + 1 && p.data[0] == 0x00 && p.data[1] == 0x00 && p.data[2] == 0x10) {
    const uint8_t *pl = p.data + 3;
    this->heat_sp_x10_ = int32_t(pl[7]) * 10 + pl[8];
    this->cool_sp_x10_ = int32_t(pl[15]) * 10 + pl[16];
  }
  const int dhw_on = hbs::dhw_on_from_request(p.data, p.len);
  if (dhw_on >= 0)
    this->dhw_req_on_ = int8_t(dhw_on);
  const int32_t dhw_sp = hbs::dhw_setpoint_from_request(p.data, p.len);
  if (dhw_sp >= 0)
    this->dhw_sp_x10_ = dhw_sp;
  // MMI -> indoor unit 000014: byte 8 = LWT deviation heating main zone,
  // sign-magnitude (bit 4 = negative, bits 0-3 = whole °C; P1P2MQTT doc).
  if (p.len >= 3 + 9 + 1 && p.data[0] == 0x00 && p.data[1] == 0x00 && p.data[2] == 0x14) {
    const uint8_t b = p.data[3 + 8];
    const int32_t mag = b & 0x0F;
    this->lwt_dev_x10_ = (b & 0x10 ? -mag : mag) * 10;
  }
  if (!this->wr_active_)
    return;
  // wr_sent_us_ holds the queue time until the write is sent.
  const int64_t age = esp_timer_get_time() - this->wr_sent_us_;
  if (this->wr_stage_ != WR_SENT) {
    if (age > 30000000)
      this->write_finish_(false, "not sent within 30 s (transmission off or address lost?)");
    return;
  }
  if (this->wr_type_ == 0x36 && this->wr_param_ <= 0x0001) {
    const int32_t now = this->wr_param_ == 0x0000 ? this->heat_sp_x10_ : this->cool_sp_x10_;
    if (now == int32_t(this->wr_value_))
      this->write_finish_(true, "confirmed (MMI sends the new setpoint to the indoor unit)");
    else if (age > 30000000)
      this->write_finish_(false, "not confirmed within 30 s (setpoint unchanged in 000010)");
  } else if (this->wr_type_ == 0x36 && this->wr_param_ == 0x0008) {
    if (this->lwt_dev_x10_ == int32_t(this->wr_value_))
      this->write_finish_(true, "confirmed (MMI sends the new LWT deviation to the indoor unit)");
    else if (age > 30000000)
      this->write_finish_(false, "not confirmed within 30 s (LWT deviation unchanged in 000014)");
  } else if (this->wr_type_ == 0x35 && this->wr_param_ == 0x0040) {
    if (this->dhw_req_on_ == int8_t(this->wr_value_))
      this->write_finish_(true, "confirmed (MMI sends the new DHW on/off to the indoor unit)");
    else if (age > 30000000)
      this->write_finish_(false, "not confirmed within 30 s (DHW on/off unchanged in 000010)");
  } else if (this->wr_type_ == 0x36 && this->wr_param_ == 0x0003) {
    if (this->dhw_sp_x10_ == int32_t(this->wr_value_))
      this->write_finish_(true, "confirmed (MMI sends the new DHW setpoint to the indoor unit)");
    else if (age > 30000000)
      this->write_finish_(false, "not confirmed within 30 s (DHW setpoint unchanged in 000010)");
  } else if (age > 10000000) {
    this->write_finish_(true, "sent (no read-back for this parameter; check the MMI)");
  }
}

void DaikinP1P2::set_sg_mode(uint8_t mode) {
  static const char *const NAMES[] = {"free running", "forced off", "recommended on", "forced on"};
  if (this->hh_address_ == 0 || mode > 3) {
    ESP_LOGW(TAG, "SG mode %u refused (needs homehub_address; 0..3)", mode);
    return;
  }
  if (mode != this->sg_want_mode_) {
    this->sg_want_mode_ = mode;
    this->sg_want_seq_++;
    ESP_LOGI(TAG, "SG mode wanted: %s", NAMES[mode]);
  }
}

void DaikinP1P2::set_sg_power_limit(float kw) {
  if (this->hh_address_ == 0 || std::isnan(kw) || kw < 0.0f || kw > 20.0f) {
    ESP_LOGW(TAG, "SG power limit %.1f kW refused (needs homehub_address; 0..20)", kw);
    return;
  }
  const uint8_t x2 = uint8_t(lroundf(kw * 2.0f));
  if (x2 != this->sg_want_limit_x2_) {
    this->sg_want_limit_x2_ = x2;
    this->sg_want_seq_++;
    ESP_LOGI(TAG, "SG power limit wanted: %.1f kW", x2 / 2.0f);
  }
}

// RX task: the echo of our last reply is in (or it failed). Advance the SG
// block only when its packet came back intact.
void DaikinP1P2::sg_finish_packet_(bool echo_ok) {
  const int8_t k = this->sg_tx_inflight_;
  this->sg_tx_inflight_ = -1;
  if (k < 0 || !echo_ok || k != int8_t(this->sg_tx_next_))
    return;
  if (++this->sg_tx_next_ < hbs::HH_SG_PACKETS)
    return;
  memcpy(this->sg_sent_, this->sg_tx_, sizeof(this->sg_sent_));
  this->sg_sent_valid_ = true;
  this->sg_sent_seq_ = this->sg_tx_seq_;
  this->sg_last_done_us_ = esp_timer_get_time();
  this->sg_blocks_++;
  ESP_LOGI(TAG, "SG: block sent (%" PRIu32 " so far)", uint32_t(this->sg_blocks_));
}

// RX task: an MMI push to the HomeHub. If it contradicts a value we sent (the
// MMI restarted, or rejects it), send the block again; give up after 3 tries
// for the same wanted state.
void DaikinP1P2::sg_on_mmi_push_(const uint8_t *d, size_t len) {
  for (size_t i = 3; i + 3 < len; i += 3) {
    if (d[i] == 0xFF && d[i + 1] == 0xFF)
      break;
    const uint16_t prm = uint16_t(d[i] | d[i + 1] << 8);
    const uint8_t v = d[i + 2];
    if (prm == 0x0093)
      this->sg_mmi_0093_ = v;
    if (!this->sg_sent_valid_ || this->sg_sent_seq_ == 0)
      continue;
    for (size_t j = 0; j + 2 < sizeof(this->sg_sent_); j += 3) {
      const uint8_t *t = this->sg_sent_ + j;
      if (uint16_t(t[0] | t[1] << 8) != prm || t[2] == v)
        continue;
      if (this->sg_mismatches_ < 3) {
        this->sg_mismatches_++;
        this->sg_sent_seq_ = 0;
        ESP_LOGW(TAG, "SG: MMI has %04X = %u, we sent %u; sending again (%u/3)", prm, v, t[2], this->sg_mismatches_);
      } else if (this->sg_mismatches_ == 3) {
        this->sg_mismatches_++;
        ESP_LOGW(TAG, "SG: MMI keeps overriding %04X; not resending until the wanted state changes", prm);
      }
      break;
    }
  }
}

void DaikinP1P2::tx_error_(const char *what) {
  if (this->tx_paused_) {
    ESP_LOGW(TAG, "TX error while paused (OTA), not counted: %s", what);
    return;
  }
  if (this->tx_budget_ > 0)
    this->tx_budget_--;
  ESP_LOGW(TAG, "TX error: %s (error budget now %u)", what, this->tx_budget_);
  // Below 2 no reply is sent anyway (so the budget would never reach 0); stop
  // for good here instead of retrying every refill.
  if (this->tx_budget_ < 2 && this->tx_allowed_)
    this->disable_tx_(TXD_BUDGET);
}

void DaikinP1P2::tx_check_echo_(const PacketRecord &rec) {
  const hbs::Packet &p = rec.pkt;
  // Watchdog: our longest reply ends ~25 ms after its start bit.
  if (this->tx_awaiting_echo_ && esp_timer_get_time() > this->tx_start_us_ + 40000)
    this->rst_off_();

  bool own = false;
  if (this->tx_awaiting_echo_) {
    const hbs::Echo echo = hbs::classify_echo(p.data, p.len, p.errors == hbs::ERR_NONE, rec.start_us,
                                              this->st_reply_, this->st_reply_len_, this->tx_start_us_);
    if (this->tx_cancelled_) {
      this->tx_awaiting_echo_ = false;
      this->tx_cancel_count_++;
      this->sg_finish_packet_(false);
      this->tx_error_("bus activity during the lead-in, reply cancelled");
    } else if (echo == hbs::Echo::LATE) {
      // Ours, so not a conflict, but the unit may have stopped waiting for it.
      own = true;
      this->tx_awaiting_echo_ = false;
      this->tx_late_++;
      this->sg_finish_packet_(false);
      this->tx_error_("our reply came late");
    } else if (echo == hbs::Echo::OK || echo == hbs::Echo::DAMAGED) {
      own = true;
      this->tx_awaiting_echo_ = false;
      if (echo == hbs::Echo::OK) {
        this->tx_echo_ok_++;
        this->sg_finish_packet_(true);
      } else {
        this->tx_echo_err_++;
        this->sg_finish_packet_(false);
        this->tx_error_("echo differs from what we sent (collision?)");
      }
    } else if (echo == hbs::Echo::MISSING) {
      this->tx_awaiting_echo_ = false;
      this->tx_echo_err_++;
      this->sg_finish_packet_(false);
      this->tx_error_("no echo of our reply (TX enable not connected?)");
    }
  }
  if (p.errors == hbs::ERR_NONE) {
    const bool was_claimed = this->claim_->claimed();
    this->claim_->on_packet(p.data, p.len, rec.start_us, rec.gap_us, own);
    if (this->claim_->claimed() != was_claimed) {
      ESP_LOGI(TAG, "Address 0x%02X %s", this->tx_address_, this->claim_->claimed() ? "claimed" : "released");
      if (this->claim_->claimed())
        this->push_echo_.reset();  // a new session: the next sync is not a change
    }
    if (this->hh_claim_ != nullptr) {
      const bool hh_was = this->hh_claim_->claimed();
      this->hh_claim_->on_packet(p.data, p.len, rec.start_us, rec.gap_us, own);
      if (this->hh_claim_->claimed() != hh_was) {
        ESP_LOGI(TAG, "HomeHub address 0x%02X %s", this->hh_address_, hh_was ? "released" : "claimed");
        // Bus restart: the MMI forgets the SG state (RAM). Send it again once reclaimed.
        this->sg_sent_seq_ = 0;
        this->sg_sent_valid_ = false;
        this->sg_tx_next_ = hbs::HH_SG_PACKETS;
        this->sg_tx_inflight_ = -1;
        this->sg_mismatches_ = 0;
      }
    }
    const bool conflict = this->claim_->conflict() || (this->hh_claim_ != nullptr && this->hh_claim_->conflict());
    if (conflict && this->tx_paused_) {
      // During an OTA a flash write can delay the RX interrupt by milliseconds,
      // so our own echo (of a reply sent just before the pause) misses the
      // 3 ms echo window and looks like another device's reply. Don't persist
      // that: forget it and claim afresh; a real other device stops the claim again.
      ESP_LOGW(TAG, "Reply on our address while paused (OTA): not counted as a conflict, claiming afresh");
      if (this->claim_->conflict())
        this->claim_->restart();
      if (this->hh_claim_ != nullptr && this->hh_claim_->conflict())
        this->hh_claim_->restart();
    } else if (conflict && this->tx_allowed_) {
      this->disable_tx_(TXD_CONFLICT);
    }
  }
}

static void hex_into(char *buf, size_t buf_len, const uint8_t *data, size_t len) {
  size_t pos = 0;
  buf[0] = '\0';
  for (size_t i = 0; i < len && pos + 3 < buf_len; i++)
    pos += snprintf(buf + pos, buf_len - pos, "%02X", data[i]);
}

void DaikinP1P2::st_on_packet_(const PacketRecord &rec) {
  // 1. Evaluate our previous reply once its transmission has finished.
  if (this->st_pending_ && this->st_tx_done_ && this->st_cap_done_)
    this->st_evaluate_();

  // Real transmission: echo check, watchdog and address claim, for every packet.
  const bool txmode = this->tx_enable_;
  if (txmode)
    this->tx_check_echo_(rec);

  const hbs::Packet &p = rec.pkt;
  if (p.errors != hbs::ERR_NONE || p.len < 4)
    return;
  if (txmode)
    this->write_on_packet_(p);
  const uint8_t addr = txmode ? this->tx_address_ : this->self_test_address_;

  // 2. Self-test only: the real responder's reply to the last request: check
  //    that our reply builder produces the same bytes for the same state (same
  //    rules as the host test: skip parameter writes and the undocumented
  //    40Fx31 byte 1).
  if (!txmode && this->st_req_len_ > 0 && p.data[0] == 0x40 && p.data[1] == addr &&
      p.data[2] == this->st_req_[2]) {
    const uint8_t *m = p.data;
    const size_t n = p.len;
    auto all_ff = [&](size_t from) {
      for (size_t i = from; i + 1 < n; i++)
        if (m[i] != 0xFF)
          return false;
      return true;
    };
    hbs::AuxState ref{};
    bool skip = false;
    switch (m[2]) {
      case 0x30:
        ref.room_temp_pending = n > 8 && m[8] == 0x01;
        break;
      case 0x31:
        skip = m[4] != 0x00;
        break;
      case 0x32:
        break;
      case 0x36:
        if (!all_ff(3)) {
          skip = m[3] != 0x02 || m[4] != 0x00 || !all_ff(7);
          ref.room_temp_pending = true;
          ref.room_temp_x10 = int16_t(m[5] | m[6] << 8);
        }
        break;
      default:
        skip = !all_ff(3);
        break;
    }
    if (!skip) {
      uint8_t ours[hbs::MAX_PACKET_BYTES];
      const size_t k = hbs::build_aux_reply(this->st_req_, this->st_req_len_, addr, ref, ours, sizeof(ours));
      if (k == n && memcmp(ours, m, n) == 0) {
        this->st_ref_same_++;
      } else {
        this->st_ref_diff_++;
        char a[2 * hbs::MAX_PACKET_BYTES + 1], b[2 * hbs::MAX_PACKET_BYTES + 1];
        hex_into(a, sizeof(a), m, n);
        hex_into(b, sizeof(b), ours, k);
        ESP_LOGW(TAG, "selftest: reply builder differs from the bus: real %s ours %s", a, b);
      }
    }
    this->st_req_len_ = 0;
  }

  // 3. A request to "our" address: build the reply and generate it on DIN.
  //    In transmit mode also the HomeHub address, when configured.
  const bool to_hh = txmode && this->hh_address_ != 0 && p.data[1] == this->hh_address_;
  if (p.data[0] != 0x00 || (p.data[1] != addr && !to_hh) || (p.data[2] & 0xF0) != 0x30)
    return;
  const uint8_t req_addr = p.data[1];
  memcpy(this->st_req_, p.data, p.len);
  this->st_req_len_ = p.len;
  // Track MMI pushes even when we don't answer, so the startup sync is known.
  const uint8_t echo_mask = (txmode && !to_hh && this->echo_pushes_) ? this->push_echo_.on_request(p.data, p.len) : 0;
  if (this->st_pending_) {
    this->st_failed_++;  // previous reply still running: should never happen
    ESP_LOGW(TAG, "selftest: previous reply not finished");
    return;
  }
  // MMI pushes to the HomeHub (sync, echoes): track the SG state it holds.
  if (to_hh && p.data[2] == 0x35)
    this->sg_on_mmi_push_(p.data, p.len);
  if (to_hh && p.data[2] == 0x30)
    this->sg_mmi_busy_ = p.len > 3 + 4 && p.data[3 + 4] != 0;  // 35 pushes pending for F2
  // Real transmission only when everything allows it.
  if (txmode && (this->tx_paused_ || !this->tx_allowed_ || !this->tx_claimed_(req_addr) || this->tx_budget_ < 2 || this->tx_awaiting_echo_))
    return;

  // Like the Madoka: always ask for 31 and 32. With only a 36 request (no 31/32),
  // the MMI never polled 00F036 at F0.
  hbs::AuxState state{};
  if (txmode) {
    state.echo_mask = echo_mask;
    state.homehub = to_hh;
    state.lan_adapter = !to_hh && this->aux_lan_adapter_;
    // Madoka emulation: room temperature in 36/0002 at most every 3 s (the
    // Madoka: about every other cycle), 0x8000 = no reading.
    if (!to_hh && this->tx_address_ == 0xF1 && this->rt_enabled_()) {
      state.room_temp_pending = esp_timer_get_time() - this->rt_last_sent_us_ >= 3000000;
      const int32_t v = this->rt_x10_.load();
      state.room_temp_x10 = v != INT32_MIN ? int16_t(v) : INT16_MIN;
    }
  }
  // A pending write: request its packet type in 40Fx30, send it in that reply.
  bool carries_write = false;
  if (txmode && this->wr_active_ && this->wr_stage_ != WR_SENT && req_addr == this->wr_addr_ &&
      (p.data[2] == 0x30 || p.data[2] == this->wr_type_)) {
    state.wr_pending = true;
    state.wr_type = this->wr_type_;
    state.wr_param = this->wr_param_;
    state.wr_value = this->wr_value_;
    carries_write = p.data[2] == this->wr_type_;
  }
  // Smart Grid (HomeHub address): start a block when the wanted state isn't
  // what the MMI has, then hand it out packet by packet (sg_finish_packet_
  // advances on a good echo).
  int8_t sg_packet = -1;
  if (to_hh) {
    const int64_t now = esp_timer_get_time();
    if (this->sg_tx_next_ < hbs::HH_SG_PACKETS && now - this->sg_tx_start_us_ > 30000000) {
      ESP_LOGW(TAG, "SG: the MMI did not collect the block within 30 s; retrying");
      this->sg_tx_next_ = hbs::HH_SG_PACKETS;
      this->sg_last_done_us_ = now;
    }
    const uint32_t want = this->sg_want_seq_;
    if (want != this->sg_tx_seq_)
      this->sg_mismatches_ = 0;  // a new wanted state: resend attempts start over
    const int64_t spacing = this->sg_mismatches_ ? 60000000 : 10000000;
    if (p.data[2] == 0x30 && this->sg_tx_next_ >= hbs::HH_SG_PACKETS && want != this->sg_sent_seq_ &&
        !this->sg_mmi_busy_ && now - this->sg_last_done_us_ >= spacing) {
      const uint8_t mode = this->sg_want_mode_;
      const uint8_t limit = mode == 1 ? 0 : uint8_t(this->sg_want_limit_x2_);
      hbs::homehub_sg_packets(mode, limit, mode == 3, this->sg_tx_);
      this->sg_tx_seq_ = want;
      this->sg_tx_next_ = 0;
      this->sg_tx_start_us_ = now;
      ESP_LOGI(TAG, "SG: sending mode %u, limit %.1f kW, requests %s", mode, limit / 2.0f, mode == 3 ? "on" : "off");
    }
    if (this->sg_tx_next_ < hbs::HH_SG_PACKETS) {
      state.wr_pending = true;
      state.wr_type = 0x35;
      if (p.data[2] == 0x30) {
        state.wr_count = uint8_t(hbs::HH_SG_PACKETS - this->sg_tx_next_);
      } else if (p.data[2] == 0x35) {
        memcpy(state.wr_raw, this->sg_tx_ + this->sg_tx_next_ * hbs::HH_SG_PACKET_LEN, hbs::HH_SG_PACKET_LEN);
        state.wr_raw_len = hbs::HH_SG_PACKET_LEN;
        sg_packet = int8_t(this->sg_tx_next_);
      }
    }
  }
  const size_t n = hbs::build_aux_reply(p.data, p.len, req_addr, state, this->st_reply_, sizeof(this->st_reply_));
  if (n == 0)
    return;
  this->st_reply_len_ = n;
  // Poll replies (40Fx30) come late in transmit mode, after any genuine device.
  const uint32_t delay_us = (txmode && p.data[2] == 0x30) ? this->poll_reply_delay_us_ : this->reply_delay_us_;
  this->st_delay_used_us_ = delay_us;
  const int64_t req_end = rec.start_us + int64_t(p.duration);
  this->st_target_us_ = req_end + int64_t(delay_us);
  // Subtract the learned start latency of the RMT transmission (see st_evaluate_()).
  const int64_t lead_from_us = esp_timer_get_time();
  const int64_t lead = this->st_target_us_ - lead_from_us - this->st_lat_comp_us_;
  if (lead < 500) {
    this->st_late_++;
    if (txmode)
      this->tx_late_++;
    return;
  }
  const size_t ns = hbs::encode_packet(this->st_reply_, n, uint32_t(lead), this->st_symbols_, ST_MAX_SYMBOLS);
  if (ns == 0) {
    this->st_failed_++;
    return;
  }
  // Arm the capture first: DIN is idle high during the lead-in, so it waits
  // for our start bit and ends after the normal idle gap.
  this->st_tx_done_ = false;
  this->st_cap_done_ = false;
  rmt_receive_config_t rc{};
  rc.signal_range_min_ns = this->filter_ns_;
  rc.signal_range_max_ns = this->idle_us_ * 1000;
  esp_err_t err =
      rmt_receive(this->cap_channel_, this->st_cap_buf_, ST_CAP_SYMBOLS * sizeof(hbs::Symbol), &rc);
  if (err != ESP_OK) {
    this->st_failed_++;
    ESP_LOGW(TAG, "selftest: capture rmt_receive failed: %s", esp_err_to_name(err));
    return;
  }
  if (txmode) {
    // Transmitter on for this one reply. DIN is high during the lead-in, so the
    // MAX22088 driver stays Hi-Z until our start bit. RST goes high again in
    // the TX-done ISR, on carrier sense, or by the watchdog.
    this->tx_cancelled_ = false;
    this->tx_start_us_ = this->st_target_us_;
    this->tx_type_ = p.data[2];
    gpio_ll_set_level(&GPIO, this->tx_enable_pin_, 0);
    this->tx_lead_active_ = true;
    gpio_intr_enable(static_cast<gpio_num_t>(this->rx_pin_));
  }
  this->st_pending_ = true;
  rmt_transmit_config_t cfg{};
  cfg.loop_count = 0;
  cfg.flags.eot_level = 1;  // DIN idle high afterwards
  err = rmt_transmit(this->tx_channel_, this->tx_encoder_, this->st_symbols_, ns * sizeof(hbs::Symbol), &cfg);
  if (err != ESP_OK) {
    this->rst_off_();
    this->tx_lead_active_ = false;
    gpio_intr_disable(static_cast<gpio_num_t>(this->rx_pin_));
    this->st_pending_ = false;
    this->st_failed_++;
    ESP_LOGW(TAG, "selftest: rmt_transmit failed: %s", esp_err_to_name(err));
    return;
  }
  if (txmode) {
    // A flash write (preferences, for example) can stall the CPU for tens of ms
    // after the lead was calculated. The reply would then start late, on top of the
    // unit's next request. No start bit seen yet: keep this one off the bus.
    const int64_t held_us = esp_timer_get_time() - lead_from_us;
    if (held_us > TX_MAX_HELD_US && this->tx_lead_active_) {
      this->rst_off_();
      this->tx_lead_active_ = false;
      gpio_intr_disable(static_cast<gpio_num_t>(this->rx_pin_));
      this->tx_late_++;
      ESP_LOGW(TAG, "Reply dropped: it would have been %" PRId32 " ms late", int32_t(held_us / 1000));
      return;
    }
    this->tx_awaiting_echo_ = true;
    this->tx_replies_++;
    this->sg_tx_inflight_ = sg_packet;
    if (state.room_temp_pending && p.data[2] == 0x36) {
      this->rt_last_sent_us_ = esp_timer_get_time();
      this->rt_last_x10_ = state.room_temp_x10;
      this->rt_sent_++;
    }
    if (carries_write) {
      this->wr_stage_ = WR_SENT;
      this->wr_sent_us_ = esp_timer_get_time();
      this->wr_sent_++;
      if (this->wr_budget_ > 0)
        this->wr_budget_--;
      this->wr_day_count_++;
      if (this->wr_type_ == 0x36 && this->wr_param_ == 0x0003)
        this->dhw_wr_day_count_++;
      ESP_LOGI(TAG, "write %02X/%04X = %" PRId32 " sent", this->wr_type_, this->wr_param_, int32_t(this->wr_value_));
    } else if (state.wr_pending && p.data[2] == 0x30) {
      this->wr_stage_ = WR_REQUESTED;
      if (++this->wr_polls_ > 5)
        this->write_finish_(false, "the MMI did not open the write slot within 5 polls");
    }
  }
}

void DaikinP1P2::add_room_temperature_source(sensor::Sensor *s, float offset, uint32_t max_age_ms,
                                             const char *label) {
  const size_t i = this->rt_sources_.size();
  this->rt_labels_.push_back(label);
  hbs::RoomSource src{};
  src.offset = offset;
  src.max_age_ms = max_age_ms;
  this->rt_sources_.push_back(src);
  s->add_on_state_callback([this, i](float x) {
    // Home Assistant sends NaN for unavailable/unknown. Glitches put the source
    // on hold (room_source.h).
    const auto r = hbs::room_source_update(this->rt_sources_[i], x, millis());
    if (r == hbs::RoomReading::IMPLAUSIBLE || r == hbs::RoomReading::JUMP)
      ESP_LOGW(TAG, "room temperature %s: %s reading %.2f, not used for %u min", this->rt_labels_[i],
               r == hbs::RoomReading::IMPLAUSIBLE ? "implausible" : "sudden jump to", x,
               unsigned(hbs::ROOM_HOLDOFF_MS / 60000));
  });
}

// Main loop: pick the room temperature for the RX task (rt_x10_).
void DaikinP1P2::select_room_temperature_() {
  const uint32_t now = millis();
  bool link = true;
#ifdef USE_API
  if (api::global_api_server != nullptr && api::global_api_server->is_connected())
    this->rt_link_ok_ms_ = now;
  link = now - this->rt_link_ok_ms_ <= this->rt_link_timeout_ms_;
#endif
  float v = NAN;
  int idx = hbs::select_room_source(this->rt_sources_.data(), this->rt_sources_.size(), now, link, &v);
  if (idx < 0 && this->fb_enabled_) {
    const UnitState &u = this->unit_;
    const float f = hbs::fallback_room_temperature(u.heat_setpoint, u.cool_setpoint, u.mode_cooling, u.on(),
                                                   u.compressor, this->fb_idle_below_, this->fb_running_below_);
    if (!std::isnan(f)) {
      idx = int(this->rt_sources_.size());
      v = f;
    }
  } else if (idx < 0 && this->rt_has_default_) {
    idx = int(this->rt_sources_.size());
    v = this->rt_default_;
  }
  if (idx >= 0)
    v += this->rt_offset_;
  this->rt_x10_.store(idx >= 0 ? int32_t(lroundf(v * 10.0f)) : INT32_MIN);
  if (idx != this->rt_active_) {
    if (idx < 0)
      ESP_LOGW(TAG, "room temperature: no usable source, sending 0x8000 (no reading)");
    else if (idx == int(this->rt_sources_.size()))
      ESP_LOGW(TAG, "room temperature: no usable source, sending the %s %.1f",
               this->fb_enabled_ ? "setpoint-following fallback" : "default", v);
    else
      ESP_LOGI(TAG, "room temperature: using source %d", idx + 1);
    this->rt_active_ = idx;
    if (this->rt_source_sensor_ != nullptr)
      this->rt_source_sensor_->publish_state(idx < 0                                   ? "none"
                                             : idx == int(this->rt_sources_.size()) ? (this->fb_enabled_ ? "fallback" : "default")
                                                                                    : this->rt_labels_[idx]);
  }
  if (this->rt_sent_sensor_ != nullptr) {
    const float sent = idx >= 0 ? float(lroundf(v * 10.0f)) / 10.0f : NAN;
    if (!this->rt_sent_sensor_->has_state() || !(this->rt_sent_sensor_->get_raw_state() == sent ||
                                                 (std::isnan(sent) && std::isnan(this->rt_sent_sensor_->get_raw_state()))))
      this->rt_sent_sensor_->publish_state(sent);
  }
}

void DaikinP1P2::st_evaluate_() {
  this->st_pending_ = false;
  const size_t ns = this->st_cap_symbols_;

  // Decode the hardware capture of our own DIN output. Start of our start bit
  // = capture-done time − idle threshold − time from first to last edge
  // (same reconstruction as the main receiver).
  hbs::Packet out;
  hbs::decode_symbols(this->st_cap_buf_, ns, 104167, &out);
  const bool have = ns > 0 && out.len > 0;
  const int64_t t0 = this->st_cap_time_us_ - int64_t(this->idle_us_) - int64_t(out.last_edge);
  const int32_t delay = have ? int32_t(t0 - (this->st_target_us_ - int64_t(this->st_delay_used_us_))) : -1;
  const size_t np = have ? 1 : 0;  // "we captured something"
  const size_t ne = ns;            // symbols, for the failure log
  const bool bytes_ok = out.errors == hbs::ERR_NONE && out.len == this->st_reply_len_ &&
                        memcmp(out.data, this->st_reply_, this->st_reply_len_) == 0;
  const int32_t delay_err = delay - int32_t(this->st_delay_used_us_);
  const bool delay_ok = np > 0 && std::abs(delay_err) <= 200;
  // Learn the start latency (rmt_transmit() to the start of the lead-in) from
  // correctly decoded replies; gain 1/4, clamped to a sane range. A reply held up
  // by a flash write says nothing about the latency.
  if (np > 0 && out.errors == hbs::ERR_NONE && std::abs(delay_err) <= 3000) {
    int32_t comp = this->st_lat_comp_us_ + delay_err / 4;
    this->st_lat_comp_us_ = comp < 0 ? 0 : (comp > 2000 ? 2000 : comp);
  }
  const bool width_ok = np > 0 && out.min_width >= 40 && out.max_width <= 64;
  const bool overflow = ne >= ST_CAP_SYMBOLS;  // capture buffer full: reply truncated

  if (np > 0) {
    if (delay < this->st_delay_min_us_)
      this->st_delay_min_us_ = delay;
    if (delay > this->st_delay_max_us_)
      this->st_delay_max_us_ = delay;
    if (out.min_width < this->st_width_min_)
      this->st_width_min_ = out.min_width;
    if (out.max_width > this->st_width_max_)
      this->st_width_max_ = out.max_width;
  }

  if (bytes_ok && delay_ok && width_ok && !overflow) {
    this->st_ok_++;
    return;
  }
  this->st_failed_++;
  char want[2 * hbs::MAX_PACKET_BYTES + 1], got[2 * hbs::MAX_PACKET_BYTES + 1], st[24];
  hex_into(want, sizeof(want), this->st_reply_, this->st_reply_len_);
  hex_into(got, sizeof(got), out.data, out.len);
  ESP_LOGW(TAG, "selftest FAILED: want %s got %s (%s) delay=%" PRId32 "us width=%" PRIu32 "-%" PRIu32 "us symbols=%u",
           want, got, hbs::errors_to_str(out.errors, st, sizeof(st)), delay, out.min_width, out.max_width,
           unsigned(ne));
}

void DaikinP1P2::dump_config() {
  ESP_LOGCONFIG(TAG,
                "Daikin P1/P2:\n"
                "  RX pin: GPIO%u (RMT, %u symbols)\n"
                "  TX pin: GPIO%u (held high = idle)\n"
                "  TX enable pin: GPIO%u (held high = transmitter off)\n"
                "  Glitch filter: %" PRIu32 " ns, idle gap: %" PRIu32 " us",
                this->rx_pin_, this->rx_symbols_, this->tx_pin_, this->tx_enable_pin_, this->filter_ns_,
                this->idle_us_);
  if (this->udp_host_ != nullptr)
    ESP_LOGCONFIG(TAG, "  UDP capture stream: %s:%u", this->udp_host_, this->udp_port_);
  if (this->tx_enable_)
    ESP_LOGCONFIG(TAG,
                  "  TRANSMIT: ENABLED at address 0x%02X, \"nothing to report\" replies only\n"
                  "    Allowed now: %s; poll reply delay %" PRIu32 " us, other replies %" PRIu32 " us\n"
                  "    Needs TX enable (RST) connected; RST low only during a reply; echo check; error budget %u",
                  this->tx_address_, YESNO(this->tx_allowed_), this->poll_reply_delay_us_, this->reply_delay_us_,
                  this->tx_budget_);
  if (this->tx_enable_)
    ESP_LOGCONFIG(TAG,
                  "    At boot: %s (saved reason %u: %s); now off for: %s\n"
                  "    Paused (OTA/restart): %s",
                  hbs::tx_boot_str(this->tx_boot_), this->tx_boot_reason_, tx_reason_str(this->tx_boot_reason_),
                  tx_reason_str(this->tx_off_reason_), YESNO(this->tx_paused_));
  else if (!this->tx_self_test_)
    ESP_LOGCONFIG(TAG, "  Transmit: off (receive only, RST held high)");
  if (this->tx_self_test_)
    ESP_LOGCONFIG(TAG,
                  "  TX self-test: ON (DIN only, RST held high: nothing reaches the bus)\n"
                  "    Mimics address 0x%02X, reply delay %" PRIu32 " us",
                  this->self_test_address_, this->reply_delay_us_);
  if (this->is_failed())
    ESP_LOGE(TAG, "  Setup failed");
}

}  // namespace daikin_p1p2
}  // namespace esphome
