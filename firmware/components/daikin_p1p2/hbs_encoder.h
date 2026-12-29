// Home Bus System transmit encoding and auxiliary-controller replies.
//
// Pure C++ (host-testable, see firmware/test/). Nothing here touches hardware.
#pragma once

#include <cstddef>
#include <cstdint>

#include "hbs_decoder.h"

namespace esphome {
namespace daikin_p1p2 {
namespace hbs {

// Width of the low pulse on DIN for a 0 bit (half a bit at 9600 baud), µs.
static constexpr uint32_t TX_PULSE_US = 52;

// Encodes a packet (bytes already including the CRC) as RMT symbols at 1 MHz
// for DIN: idle high, every 0 bit (start, data, parity) a TX_PULSE_US low
// pulse at its bit start, bytes back to back. The first symbol(s) are an
// idle-high lead-in of `lead_us`, so the start bit begins exactly `lead_us`
// after the transmission is started. The last symbol ends at the end of the
// last stop bit. Returns the number of symbols written, 0 if `max` is too small.
size_t encode_packet(const uint8_t *data, size_t len, uint32_t lead_us, Symbol *out, size_t max);

// State an auxiliary controller reports. Mirrors what the Madoka sends.
struct AuxState {
  bool room_temp_pending{false};  // set byte 5 of 40Fx30 and send 36/0002
  int16_t room_temp_x10{0};       // °C × 10
  bool ask_31_32{true};           // Madoka always asks for 31 and 32; false = "no requests" (F0 test)
  bool homehub{false};            // HomeHub (EKRHH) at F2: 40F231 zeroes payload bytes 3-5, not only 4-5
  // Answer like a LAN adapter instead of a room thermostat (Madoka): 40Fx31
  // bytes 4-5 = B4 10 (P1P2MQTT/budulinek docs; not captured from a real one), 40Fx32
  // a copy of the request, 40Fx30 asks for 31/32 only when the request announces
  // them, and 40Fx3E (schedules) repeats the request's first byte.
  bool lan_adapter{false};
  uint8_t echo_mask{0};           // 35 pushes to echo (PushEcho): bit 0 = 002E, 1 = 0030, 2 = 003C
  // One pending parameter write: requested via the type flag in 40Fx30, then
  // sent as a tuple <nrL nrH value LE> in the reply to 00Fx<wr_type>.
  bool wr_pending{false};
  uint8_t wr_type{0};     // 0x35..0x3D
  uint8_t wr_count{1};    // packets of wr_type requested in 40Fx30 (HomeHub SG block: 3)
  uint16_t wr_param{0};
  uint32_t wr_value{0};
  // Instead of the single tuple: raw tuples to send (e.g. the HomeHub's SG block).
  uint8_t wr_raw[18]{};
  uint8_t wr_raw_len{0};
};

// The Smart Grid state a HomeHub (EKRHH) writes, as three 18-byte 40F235
// payloads (P1P2MQTT issue #69 logs, byte-identical to its mode 0 and mode 3
// writes): 0202 = SG mode (MMI display), 0093 = 1 (power limit active),
// 0094 = general power limit (kW × 2), the request flags 009C–00A0, 0194,
// 0195 (all 1 = "buffer now", as in mode 3) and 0095–009B (never seen
// non-zero; always 0 here). The last packet is padded with FF.
static constexpr size_t HH_SG_PACKETS = 3;
static constexpr size_t HH_SG_PACKET_LEN = 18;
static constexpr size_t HH_SG_PARAMS = 17;
extern const uint16_t HH_SG_ORDER[HH_SG_PARAMS];
void homehub_sg_packets(uint8_t mode, uint8_t limit_x2, bool requests, uint8_t out[HH_SG_PACKETS * HH_SG_PACKET_LEN]);

// Bytes per value for parameter-carrying packet types (35/3A: 1, 36/3B: 2,
// 37/3C: 3, 38/39/3D: 4); 0 for other types.
uint8_t param_value_size(uint8_t type);

// Transmission state at boot, from the saved kill-switch state: on or off, and why.
enum TxBoot : uint8_t {
  TXB_ON_SAVED = 0,     // saved as allowed
  TXB_ON_DEFAULT,       // nothing saved, tx_start_off not set
  TXB_OFF_SAVED,        // saved as disabled (the saved reason says why)
  TXB_OFF_FIRST_START,  // nothing saved (or unreadable) and tx_start_off set
};
// `saved`: the preference could be loaded; `saved_disabled`: its disabled flag.
TxBoot tx_boot_state(bool saved, bool saved_disabled, bool start_off);
inline bool tx_boot_allowed(TxBoot b) { return b == TXB_ON_SAVED || b == TXB_ON_DEFAULT; }
const char *tx_boot_str(TxBoot b);

// Is a received packet the echo of the reply we planned to start at `planned_us`?
// A flash write stalls the CPU for tens of ms, so our own reply can start, or be
// timestamped, late. The same bytes a bit too late are ours, not another device's.
enum class Echo : uint8_t {
  NOT_YET,  // a packet from before our reply
  OK,       // on time, as sent
  DAMAGED,  // on time, but not what we sent
  LATE,     // as sent, but late
  MISSING,  // something else came: our reply never appeared
};
static const int64_t ECHO_WINDOW_US = 3000;
static const int64_t ECHO_LATE_MAX_US = 200000;
Echo classify_echo(const uint8_t *data, size_t len, bool valid, int64_t start_us, const uint8_t *reply,
                   size_t reply_len, int64_t planned_us);

// Decides when an auxiliary address is free to use, from the bus traffic.
// Feed every decoded, error-free packet in order. Rules:
//  - claimed after `threshold` consecutive polls 00<addr>30 that nobody answered;
//  - a reply 40<addr>xx that isn't ours resets the count, and after we claimed
//    it is a conflict (another device on our address: go silent for good);
//  - a bus restart (80xx packets, 0000 00..05/20/60..9F) or > 10 s of silence
//    resets the claim, and no claim is made until `settle_us` after the last
//    restart packet: during startup the MMI polls F0 every 0.3 s, so a pure
//    poll count would claim in the middle of the startup sync.
class AddressClaim {
 public:
  explicit AddressClaim(uint8_t address, uint8_t threshold = 6, int64_t settle_us = 30000000)
      : address_(address), threshold_(threshold), settle_us_(settle_us) {}
  // `now_us`: packet time; `gap_us`: silence before this packet (<0 if unknown);
  // `own`: this is the echo of our own reply.
  void on_packet(const uint8_t *data, size_t len, int64_t now_us, int32_t gap_us, bool own);
  bool claimed() const { return claimed_; }
  bool conflict() const { return conflict_; }
  uint8_t unanswered() const { return unanswered_; }
  void reset() {
    unanswered_ = 0;
    claimed_ = false;
    awaiting_ = false;
  }
  // The user switched transmission on again: forget an earlier conflict
  // (e.g. the Madoka answering at F1 before it was unplugged) and claim afresh.
  void restart() {
    reset();
    conflict_ = false;
  }

 protected:
  uint8_t address_;
  uint8_t threshold_;
  int64_t settle_us_;
  int64_t last_restart_us_{INT64_MIN};
  uint8_t unanswered_{0};
  bool awaiting_{false};  // last packet was a poll to our address
  bool claimed_{false};
  bool conflict_{false};
};

// Which MMI pushes the Madoka writes back: 35/002E, 0030 and 003C, but only
// when their value changes (captured: 0 in the startup sync -> no echo; 1 at
// heating on / 18:40 -> echoed). Feed every 00Fx35 request in order.
class PushEcho {
 public:
  uint8_t on_request(const uint8_t *req, size_t len);  // returns AuxState::echo_mask
  void reset() { last_[0] = last_[1] = last_[2] = -1; }

 protected:
  int16_t last_[3]{-1, -1, -1};
};

// Builds the reply an auxiliary at `address` gives to request `req`
// (00 <address> 3x ... crc), byte for byte as the Madoka (BRC1HHDA) does on
// an EHBX08E6V (firmware/test/fixtures/madoka-pairs.txt):
//   30: 01 01 00 00 00 <pending> 00 ...      (asks for 31 and 32, and 36 when pending)
//   31: copy of the request with payload bytes 4-5 = 00 00 (HomeHub: 3-5;
//       the real HomeHub puts its own clock in bytes 6-11, we copy the MMI's)
//   32: all zeros
//   35: the request's 002E / 0030 / 003C tuples selected by echo_mask, then FF
//   36: 02 00 <T lo> <T hi> FF ... when pending, else all FF
//   other 3x: all FF
// A pending write (wr_*) goes first in the reply to its type.
// The reply has the same length as the request. Returns the reply length
// including CRC, or 0 if this is not a request we answer.
size_t build_aux_reply(const uint8_t *req, size_t req_len, uint8_t address, const AuxState &state, uint8_t *out,
                       size_t max);

}  // namespace hbs
}  // namespace daikin_p1p2
}  // namespace esphome
