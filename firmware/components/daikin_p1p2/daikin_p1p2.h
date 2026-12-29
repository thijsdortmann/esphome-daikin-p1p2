// daikin_p1p2: Daikin P1/P2 (Home Bus System) monitor and auxiliary controller.
//
// By default it only receives: the transceiver's TX enable (RST, active low)
// is driven high in setup() and stays high.
//
// tx_self_test: replies are generated on DIN (GPIO32)
// only, RST stays high; our own DIN output is captured and checked.
//
// tx_enable: real transmission. Only when ALL hold:
// tx_enable configured, not disabled at runtime/persisted, error budget >= 2,
// the address claimed (polls unanswered, not during a bus restart), and TX
// enable (RST) connected. RST goes low only for the duration of one reply, a falling edge on
// DOUT during the lead-in cancels it, and every reply's echo on DOUT is
// compared with what we sent. Parameter writes: queue_write().
#pragma once

#include <atomic>
#include <cstdint>

#include "esphome/core/component.h"
#include "esphome/core/preferences.h"
#include "esphome/components/sensor/sensor.h"
#include "esphome/components/binary_sensor/binary_sensor.h"
#include "esphome/components/text_sensor/text_sensor.h"
#ifdef USE_OTA_STATE_LISTENER
#include "esphome/components/ota/ota_backend.h"
#endif

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "driver/rmt_rx.h"
#include "driver/rmt_tx.h"

#include "hbs_decoder.h"
#include "hbs_values.h"
#include "room_source.h"

#include <vector>
#include "hbs_encoder.h"

namespace esphome {
namespace daikin_p1p2 {

// One received packet, handed from the RX task to loop().
struct PacketRecord {
  uint32_t seq;
  int64_t start_us;  // esp_timer time of the first falling edge
  int32_t gap_us;    // from the end of the previous packet to the start of this one (-1: none)
  hbs::Packet pkt;
};

class DaikinP1P2Climate;

// The indoor unit's state as decoded from 400010/400011 (main loop).
struct UnitState {
  float room{NAN};
  float heat_setpoint{NAN};
  float cool_setpoint{NAN};
  bool heating_on{false};
  bool cooling_on{false};
  bool mode_cooling{false};  // cooling mode selected (also while off)
  bool compressor{false};
  bool defrost{false};
  bool on() const { return this->heating_on || this->cooling_on; }
};

class DaikinP1P2 : public PollingComponent
#ifdef USE_OTA_STATE_LISTENER
    ,
                   public ota::OTAGlobalStateListener
#endif
{
 public:
  void setup() override;
  void loop() override;
  void update() override;
  void dump_config() override;
  // Restart: no replies while the preferences are written and the chip resets.
  void on_safe_shutdown() override;
#ifdef USE_OTA_STATE_LISTENER
  // Pauses replies for the whole OTA (any OTA platform), resumes after a failed one.
  void on_ota_global_state(ota::OTAState state, float progress, uint8_t error, ota::OTAComponent *comp) override;
#endif
  // Before everything else: TX enable must be driven high as early as possible.
  float get_setup_priority() const override { return setup_priority::BUS; }

  void set_rx_pin(uint8_t pin) { this->rx_pin_ = pin; }
  void set_tx_pin(uint8_t pin) { this->tx_pin_ = pin; }
  void set_tx_enable_pin(uint8_t pin) { this->tx_enable_pin_ = pin; }
  void set_rx_symbols(uint16_t n) { this->rx_symbols_ = n; }
  void set_filter_ns(uint32_t ns) { this->filter_ns_ = ns; }
  void set_idle_us(uint32_t us) { this->idle_us_ = us; }
  void set_log_packets(bool b) { this->log_packets_ = b; }
  void set_udp_target(const char *host, uint16_t port) {
    this->udp_host_ = host;
    this->udp_port_ = port;
  }

  void set_packets_sensor(sensor::Sensor *s) { this->packets_sensor_ = s; }
  void set_crc_errors_sensor(sensor::Sensor *s) { this->crc_errors_sensor_ = s; }
  void set_parity_errors_sensor(sensor::Sensor *s) { this->parity_errors_sensor_ = s; }
  void set_framing_errors_sensor(sensor::Sensor *s) { this->framing_errors_sensor_ = s; }
  void set_overflow_errors_sensor(sensor::Sensor *s) { this->overflow_errors_sensor_ = s; }
  void set_noise_sensor(sensor::Sensor *s) { this->noise_sensor_ = s; }
  void set_dropped_sensor(sensor::Sensor *s) { this->dropped_sensor_ = s; }

  // Decoded values (hbs_values.h), one optional entity per ValueId.
  void set_value_sensor(uint8_t id, sensor::Sensor *s) { this->value_sensors_[id] = s; }
  void set_value_binary_sensor(uint8_t id, binary_sensor::BinarySensor *s) { this->value_binary_sensors_[id] = s; }

  void set_tx_self_test(bool b) { this->tx_self_test_ = b; }
  void set_self_test_address(uint8_t a) { this->self_test_address_ = a; }
  void set_reply_delay_us(uint32_t us) { this->reply_delay_us_ = us; }
  void set_self_test_ok_sensor(sensor::Sensor *s) { this->self_test_ok_sensor_ = s; }
  void set_self_test_failed_sensor(sensor::Sensor *s) { this->self_test_failed_sensor_ = s; }

  // ---- real transmission: replies at tx_address ----
  void set_tx_enable(bool b) { this->tx_enable_ = b; }
  void set_tx_address(uint8_t a) { this->tx_address_ = a; }
  void set_poll_reply_delay_us(uint32_t us) { this->poll_reply_delay_us_ = us; }
  // HomeHub (EKRHH) emulation at a second address (0xF2), next to tx_address.
  // The MMI polls it only after "Add Daikin HomeHub" in installer menu 9.
  // Replies like the HomeHub (logs in P1P2MQTT issue #69). Claimed at its first poll; a
  // foreign reply there = conflict.
  void set_homehub_address(uint8_t a) { this->hh_address_ = a; }
  // Smart Grid, the way a HomeHub drives it (docs/protocol.md): HA sets
  // a wanted state; the board sends the HomeHub's full 17-value block from F2
  // (three 40F235 packets) when it differs from what the MMI has: at most once
  // per 10 s, again after an MMI restart, and at boot. Not part of the write
  // budget (the MMI keeps this state in RAM: lost on a restart).
  //   mode 0 free running: no requests, limit as set
  //   mode 1 forced off:   no requests, limit 0 kW
  //   mode 2 recommended:  no requests, limit as set
  //   mode 3 forced on:    all request flags, limit as set
  void set_sg_mode(uint8_t mode);
  void set_sg_power_limit(float kw);  // 0..20 kW, 0.5 kW steps
  uint8_t sg_mode() const { return this->sg_want_mode_; }
  float sg_power_limit() const { return this->sg_want_limit_x2_ / 2.0f; }
  // OTA in progress: send no replies, don't count missed echoes as errors and
  // don't take a misread echo for another device (flash writes stall the RX
  // path, which could otherwise end in a persisted disable). Not
  // persisted. Done automatically when an ota: platform is configured.
  void pause_tx(bool paused) { this->tx_paused_ = paused; }
  // Address claim: unanswered polls needed, and wait after a bus restart.
  // F0 test: 6 / 30 s. F1 (Madoka emulation): 0 / 0 (answer the first poll).
  void set_claim(uint8_t unanswered_polls, uint32_t settle_ms) {
    this->claim_threshold_ = unanswered_polls;
    this->claim_settle_ms_ = settle_ms;
  }
  // Madoka emulation (tx_address 0xF1): room temperature sent in 36/0002, from
  // the first usable source in order (room_source.h), else the default, else
  // 0x8000 ("no reading").
  void add_room_temperature_source(sensor::Sensor *s, float offset, uint32_t max_age_ms, const char *label);
  void set_room_temperature_offset(float o) { this->rt_offset_ = o; }
  void set_room_temperature_default(float c) {
    this->rt_default_ = c;
    this->rt_has_default_ = true;
  }
  // Fallback following the unit (room_source.h: fallback_room_temperature).
  void set_room_temperature_fallback(float idle_below, float running_below) {
    this->fb_enabled_ = true;
    this->fb_idle_below_ = idle_below;
    this->fb_running_below_ = running_below;
  }
  void set_room_temperature_link_timeout_ms(uint32_t ms) { this->rt_link_timeout_ms_ = ms; }
  void set_room_temperature_sent_sensor(sensor::Sensor *s) { this->rt_sent_sensor_ = s; }
  void set_room_temperature_source_sensor(text_sensor::TextSensor *s) { this->rt_source_sensor_ = s; }
  void set_bus_errors_sensor(sensor::Sensor *s) { this->bus_errors_sensor_ = s; }
  void set_tx_replies_sensor(sensor::Sensor *s) { this->tx_replies_sensor_ = s; }
  void set_tx_errors_sensor(sensor::Sensor *s) { this->tx_errors_sensor_ = s; }
  // Kill switch (e.g. from a template switch in HA). Off is persisted across
  // reboots; on clears a persisted disable and resets the error budget.
  void set_tx_allowed(bool on);
  bool is_tx_allowed() const { return this->tx_allowed_; }
  // Queue one parameter write (e.g. from an HA action).
  // Whitelist: 36/0000 room heating setpoint ×10 (120..300), 36/0001 room
  // cooling setpoint ×10 (150..350), 35/0031 heating on/off (0/1), 3A/004E mode
  // (0..2), 36/0008 LWT deviation ×10 (-100..100, whole °C); with
  // homehub_address also 35/0202 SG mode (0..3) and 35/0094 power limit ×2 kW
  // (0..40), which set the Smart Grid wanted state instead.
  // Needs transmission allowed and the address claimed; one write at a
  // time; write budget (start 5, +1 per 30 min, max 10, max 20 per day).
  // Returns false (and logs why) if refused.
  bool queue_write(uint8_t type, uint16_t param, int32_t value);
  // Opt-in (dhw_writes) for a unit with a DHW tank: adds 36/0003, DHW setpoint
  // ×10 (whole °C, 30..52), to the whitelist, with its own daily cap; confirmed
  // in 000010 byte 18. Also allows DHW on/off (set_dhw_on).
  void set_dhw_writes(bool on) { this->dhw_writes_ = on; }
  // 40Fx31 auxiliary type B4 10 (LAN adapter) instead of 00 00 (room
  // thermostat). Only for the address in tx_address, not the HomeHub's.
  void set_aux_lan_adapter(bool on) { this->aux_lan_adapter_ = on; }
  // Without a saved state (first start): off until switched on.
  void set_tx_start_off(bool on) { this->tx_start_off_ = on; }
  void set_echo_pushes(bool on) { this->echo_pushes_ = on; }
  bool set_dhw_setpoint(float celsius);
  // DHW on/off, 35/0040 (dhw_writes; confirmed in 000010 byte 2 bit 0). "On" is
  // never refused for lack of write budget and is retried (10 s apart, up to 30
  // times), so an "off" can't strand the hot water because of the limits. If the
  // HA link is down for 3 min while an "off" of ours is in force, the firmware
  // switches hot water on again (not across a reboot of the board).
  bool set_dhw_on(bool on);
  // 0 / 1 as the MMI asks for it, -1 until 000010 was seen.
  int requested_dhw_on() const { return this->dhw_req_on_; }
  // NAN until 000010 was seen.
  float requested_dhw_setpoint() const;
  // Climate entity (daikin_p1p2_climate.h). Requests are coalesced: a setpoint
  // is written 4 s after the last change, so clicking +0.5 three times costs
  // one write; mode, on/off and setpoint go out one write at a time. Return
  // false if the request can't be honoured at all.
  void set_climate(DaikinP1P2Climate *c) { this->climate_ = c; }
  const UnitState &unit_state() const { return this->unit_; }
  bool request_setpoint(float celsius, bool cooling);
  // 0 = off, 1 = heat, 2 = cool.
  bool request_mode(uint8_t mode);
  // Weather-curve deviation, main zone heating (36/0008, whole °C, -10..+10):
  // a write with the write budget, confirmed when the MMI passes it on in
  // 000014 byte 8. Works with [8-05] modulation on (verified on an EHBX08E6V), even
  // though the MMI and Onecta show the LWT as read-only then. lwt_deviation()
  // is NAN until 000014 was seen.
  bool set_lwt_deviation(float celsius);
  float lwt_deviation() const;
  bool climate_change_pending() const {
    return this->cl_sp_pending_x10_ >= 0 || this->cl_on_pending_ >= 0 || this->cl_mode_pending_ >= 0 ||
           this->wr_active_;
  }

 protected:
  // ---- real transmission ----
  struct TxPersist {
    uint8_t disabled;  // 1 = transmission disabled until switched on again
    uint8_t reason;    // TxDisableReason
  };
  enum TxDisableReason : uint8_t { TXD_NONE = 0, TXD_USER, TXD_BUDGET, TXD_CONFLICT };
  void disable_tx_(TxDisableReason reason);
  void rst_off_();  // RST high: transmitter off (also from ISRs)
  static void carrier_isr_(void *arg);
  void tx_check_echo_(const PacketRecord &rec);  // RX task context
  void tx_error_(const char *what);              // RX task context
  bool tx_enable_{false};
  uint8_t tx_address_{0xF0};
  uint32_t poll_reply_delay_us_{100000};
  uint8_t claim_threshold_{6};
  uint32_t claim_settle_ms_{30000};
  hbs::PushEcho push_echo_;
  // Room temperature (written by loop(), read by the RX task).
  std::vector<hbs::RoomSource> rt_sources_;
  float rt_offset_{0.0f};
  float rt_default_{0.0f};
  bool rt_has_default_{false};
  uint32_t rt_link_timeout_ms_{300000};
  uint32_t rt_link_ok_ms_{0};
  int rt_active_{-2};  // index of the source in use; n = default; -1 = none
  sensor::Sensor *rt_sent_sensor_{nullptr};
  text_sensor::TextSensor *rt_source_sensor_{nullptr};
  std::vector<const char *> rt_labels_;
  sensor::Sensor *bus_errors_sensor_{nullptr};
  void select_room_temperature_();
  bool rt_enabled_() const { return !this->rt_sources_.empty() || this->rt_has_default_ || this->fb_enabled_; }
  DaikinP1P2Climate *climate_{nullptr};
  int32_t cl_sp_pending_x10_{-1};
  bool cl_sp_cooling_{false};
  int8_t cl_on_pending_{-1};
  int8_t cl_mode_pending_{-1};  // 3A/004E: 0 heat, 1 cool
  uint32_t cl_deadline_ms_{0};
  bool cl_was_busy_{false};
  UnitState unit_;
  void climate_loop_();
  bool fb_enabled_{false};
  float fb_idle_below_{1.0f};
  float fb_running_below_{0.5f};

  std::atomic<int32_t> rt_x10_{INT32_MIN};  // selected value (×10); INT32_MIN = none (0x8000)
  int64_t rt_last_sent_us_{0};
  uint32_t rt_sent_{0};
  int16_t rt_last_x10_{INT16_MIN};
  bool tx_allowed_{false};
  ESPPreferenceObject tx_pref_;
  // Kill-switch state found at boot, and the reason of the current disable
  // (TxDisableReason; 0 while allowed). Reported in dump_config and "# tx".
  hbs::TxBoot tx_boot_{hbs::TXB_ON_DEFAULT};
  uint8_t tx_boot_reason_{0};
  uint8_t tx_off_reason_{0};
  hbs::AddressClaim *claim_{nullptr};
  uint8_t hh_address_{0};  // 0 = no HomeHub emulation
  hbs::AddressClaim *hh_claim_{nullptr};
  uint8_t tx_reply_addr_{0};  // address of the reply awaiting its echo
  volatile bool tx_paused_{false};
  // Smart Grid: wanted (main loop) vs sent (RX task).
  std::atomic<uint8_t> sg_want_mode_{0};
  std::atomic<uint8_t> sg_want_limit_x2_{40};
  std::atomic<uint32_t> sg_want_seq_{1};  // bumped on every change
  uint32_t sg_sent_seq_{0};               // 0 = MMI state unknown: send
  uint8_t sg_sent_[hbs::HH_SG_PACKETS * hbs::HH_SG_PACKET_LEN]{};
  bool sg_sent_valid_{false};
  uint8_t sg_tx_[hbs::HH_SG_PACKETS * hbs::HH_SG_PACKET_LEN]{};
  uint32_t sg_tx_seq_{0};
  uint8_t sg_tx_next_{hbs::HH_SG_PACKETS};  // next packet of sg_tx_ to send; HH_SG_PACKETS = none in progress
  int8_t sg_tx_inflight_{-1};  // packet in the reply awaiting its echo
  int64_t sg_tx_start_us_{0};
  int64_t sg_last_done_us_{INT64_MIN / 2};
  uint8_t sg_mismatches_{0};   // MMI overrode our values; give up after 3
  bool sg_mmi_busy_{false};    // the MMI's last 00F230 announced pushes for F2
  int16_t sg_mmi_0093_{-1};
  std::atomic<uint32_t> sg_blocks_{0};
  void sg_on_mmi_push_(const uint8_t *d, size_t len);  // RX task
  void sg_finish_packet_(bool echo_ok);                // RX task
  bool tx_claimed_(uint8_t addr) const {
    hbs::AddressClaim *c = addr == this->tx_address_ ? this->claim_ : addr == this->hh_address_ ? this->hh_claim_ : nullptr;
    return c != nullptr && c->claimed();
  }
  uint8_t tx_budget_{10};
  uint32_t tx_budget_refill_ms_{0};
  volatile bool tx_lead_active_{false};  // RST low, waiting for our start bit
  volatile bool tx_cancelled_{false};    // carrier sense saw an edge during the lead-in
  bool tx_awaiting_echo_{false};
  int64_t tx_start_us_{0};  // planned start of our start bit
  uint8_t tx_type_{0};
  std::atomic<uint32_t> tx_replies_{0};
  std::atomic<uint32_t> tx_echo_ok_{0};
  std::atomic<uint32_t> tx_echo_err_{0};
  std::atomic<uint32_t> tx_cancel_count_{0};
  std::atomic<uint32_t> tx_late_{0};
  sensor::Sensor *tx_replies_sensor_{nullptr};
  sensor::Sensor *tx_errors_sensor_{nullptr};
  uint32_t st_delay_used_us_{25500};  // reply delay used for the reply being evaluated

  // ---- parameter writes ----
  enum WriteStage : uint8_t { WR_QUEUED = 0, WR_REQUESTED, WR_SENT };
  void write_on_packet_(const hbs::Packet &p);  // RX task: confirmation via 000010
  void write_finish_(bool ok, const char *what);
  std::atomic<bool> wr_active_{false};
  uint8_t wr_addr_{0};  // address the write is sent from
  uint8_t wr_type_{0};
  uint16_t wr_param_{0};
  uint32_t wr_value_{0};
  uint8_t wr_stage_{WR_QUEUED};
  uint8_t wr_polls_{0};
  int64_t wr_sent_us_{0};
  uint8_t wr_budget_{5};
  uint32_t wr_budget_refill_ms_{0};
  uint8_t wr_day_count_{0};
  uint32_t wr_day_start_ms_{0};
  int32_t heat_sp_x10_{-1};  // current room setpoints as sent MMI -> indoor unit (000010)
  int32_t cool_sp_x10_{-1};
  void dhw_loop_();
  bool dhw_writes_{false};
  int32_t dhw_sp_pending_x10_{-1};       // setpoint waiting for a free write slot (latest wins)
  std::atomic<int8_t> dhw_on_pending_{-1};  // on/off waiting (-1 none)
  std::atomic<bool> dhw_on_failed_{false};  // RX task: an "on" was not confirmed
  uint8_t dhw_on_tries_{0};
  uint32_t dhw_on_next_ms_{0};
  bool dhw_off_sent_{false};  // our "off" is on its way (not confirmed yet)
  bool dhw_off_by_us_{false};  // the MMI took our "off"; cleared when it is on again
  uint32_t dhw_link_lost_ms_{0};
  std::atomic<int8_t> dhw_req_on_{-1};      // 000010 byte 2 bit 0
  bool echo_pushes_{true};
  bool tx_start_off_{false};
  bool aux_lan_adapter_{false};
  std::atomic<uint8_t> dhw_wr_day_count_{0};
  std::atomic<int32_t> dhw_sp_x10_{-1};  // 000010 byte 18, ×10
  std::atomic<int32_t> lwt_dev_x10_{INT32_MIN};  // 000014 byte 8 (sign bit 4, magnitude °C), ×10
  std::atomic<uint32_t> wr_sent_{0};
  std::atomic<uint32_t> wr_confirmed_{0};
  std::atomic<uint32_t> wr_failed_{0};

  // ---- transmit self-test (DIN only, RST stays high) ----
  static constexpr size_t ST_MAX_SYMBOLS = 400;
  // Capture of our own DIN output: the 3 RMT memory blocks left after the
  // main RX (4) and TX (1). Our longest reply (40F132, 20 bytes) has 184 pulses.
  static constexpr size_t ST_CAP_SYMBOLS = 192;
  bool setup_self_test_();
  static bool st_tx_done_isr_(rmt_channel_handle_t channel, const rmt_tx_done_event_data_t *edata, void *arg);
  static bool st_cap_done_isr_(rmt_channel_handle_t channel, const rmt_rx_done_event_data_t *edata, void *arg);
  void st_on_packet_(const PacketRecord &rec);  // RX task context
  void st_evaluate_();                          // RX task context

  bool tx_self_test_{false};
  uint8_t self_test_address_{0xF1};
  uint32_t reply_delay_us_{25500};
  rmt_channel_handle_t tx_channel_{nullptr};
  rmt_encoder_handle_t tx_encoder_{nullptr};
  rmt_channel_handle_t cap_channel_{nullptr};
  hbs::Symbol st_symbols_[ST_MAX_SYMBOLS];
  hbs::Symbol *st_cap_buf_{nullptr};
  volatile size_t st_cap_symbols_{0};
  volatile int64_t st_cap_time_us_{0};
  volatile bool st_cap_done_{false};
  volatile bool st_tx_done_{false};
  bool st_pending_{false};  // a self-test reply was sent and not yet evaluated
  uint8_t st_reply_[hbs::MAX_PACKET_BYTES];
  size_t st_reply_len_{0};
  int64_t st_target_us_{0};  // when our start bit should begin (esp_timer µs)
  int32_t st_lat_comp_us_{0};  // learned delay between rmt_transmit() and the lead-in starting
  uint8_t st_req_[hbs::MAX_PACKET_BYTES];  // last request to us, for comparing with the real reply
  size_t st_req_len_{0};

  std::atomic<uint32_t> st_ok_{0};
  std::atomic<uint32_t> st_failed_{0};
  std::atomic<uint32_t> st_late_{0};
  std::atomic<uint32_t> st_ref_same_{0};
  std::atomic<uint32_t> st_ref_diff_{0};
  std::atomic<int32_t> st_delay_min_us_{INT32_MAX};
  std::atomic<int32_t> st_delay_max_us_{INT32_MIN};
  std::atomic<uint32_t> st_width_min_{UINT32_MAX};
  std::atomic<uint32_t> st_width_max_{0};
  sensor::Sensor *self_test_ok_sensor_{nullptr};
  sensor::Sensor *self_test_failed_sensor_{nullptr};

  struct RxEvent {
    size_t num_symbols;
    int64_t time_us;
  };

  static bool rx_done_isr_(rmt_channel_handle_t channel, const rmt_rx_done_event_data_t *edata, void *arg);
  static void rx_task_(void *arg);
  void rx_task_loop_();
  bool arm_receive_(uint8_t buf);
  void handle_record_(const PacketRecord &rec);
  void decode_values_(const hbs::Packet &pkt);
  void send_udp_(const char *line, size_t len);
  static void publish_if_changed_(sensor::Sensor *s, float value);

  uint8_t rx_pin_{33};
  uint8_t tx_pin_{32};
  uint8_t tx_enable_pin_{4};
  uint16_t rx_symbols_{256};
  uint32_t filter_ns_{3000};
  uint32_t idle_us_{1250};
  bool log_packets_{true};

  const char *udp_host_{nullptr};
  uint16_t udp_port_{0};
  int udp_socket_{-1};
  bool udp_warned_{false};

  rmt_channel_handle_t rx_channel_{nullptr};
  hbs::Symbol *rx_buffers_[2]{nullptr, nullptr};
  QueueHandle_t isr_queue_{nullptr};
  QueueHandle_t record_queue_{nullptr};
  TaskHandle_t rx_task_handle_{nullptr};

  // Written by the RX task, read by loop()/update().
  std::atomic<uint32_t> packets_{0};
  std::atomic<uint32_t> crc_errors_{0};
  std::atomic<uint32_t> parity_errors_{0};
  std::atomic<uint32_t> framing_errors_{0};
  std::atomic<uint32_t> overflow_errors_{0};
  std::atomic<uint32_t> noise_{0};
  std::atomic<uint32_t> dropped_{0};
  std::atomic<uint32_t> arm_errors_{0};

  // RX task state.
  uint32_t seq_{0};
  int64_t prev_end_us_{0};

  sensor::Sensor *packets_sensor_{nullptr};
  sensor::Sensor *crc_errors_sensor_{nullptr};
  sensor::Sensor *parity_errors_sensor_{nullptr};
  sensor::Sensor *framing_errors_sensor_{nullptr};
  sensor::Sensor *overflow_errors_sensor_{nullptr};
  sensor::Sensor *noise_sensor_{nullptr};
  sensor::Sensor *dropped_sensor_{nullptr};

  sensor::Sensor *value_sensors_[hbs::V_COUNT]{};
  binary_sensor::BinarySensor *value_binary_sensors_[hbs::V_COUNT]{};
};

}  // namespace daikin_p1p2
}  // namespace esphome
