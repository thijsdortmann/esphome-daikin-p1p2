#include "hbs_encoder.h"

#include <cstring>

namespace esphome {
namespace daikin_p1p2 {
namespace hbs {

static constexpr uint32_t MAX_HALF = 32767;  // 15-bit RMT duration field

// Bit k of the packet starts at k × 104.1667 µs; rounded to whole µs.
static uint32_t bit_start_us(uint32_t k) { return uint32_t((uint64_t(k) * 104167 + 500) / 1000); }

size_t encode_packet(const uint8_t *data, size_t len, uint32_t lead_us, Symbol *out, size_t max) {
  size_t n = 0;
  auto push = [&](uint32_t l0, uint32_t d0, uint32_t l1, uint32_t d1) -> bool {
    if (n >= max)
      return false;
    Symbol s{};
    s.level0 = l0;
    s.duration0 = d0;
    s.level1 = l1;
    s.duration1 = d1;
    out[n++] = s;
    return true;
  };

  // Lead-in: idle high, split over as many symbols as needed. Both halves
  // must be non-zero (a zero duration ends the transmission).
  while (lead_us > 0) {
    uint32_t chunk = lead_us > 2 * MAX_HALF ? 2 * MAX_HALF : lead_us;
    if (chunk < 2)
      chunk = 2;
    if (!push(1, chunk / 2, 1, chunk - chunk / 2))
      return 0;
    lead_us = lead_us > chunk ? lead_us - chunk : 0;
  }

  // Collect the start times of all 0 bits.
  const uint32_t total_bits = uint32_t(len) * 11;
  uint32_t prev_zero = UINT32_MAX;
  for (size_t b = 0; b < len; b++) {
    const uint8_t v = data[b];
    const bool parity = __builtin_popcount(v) & 1;  // even parity bit
    for (uint32_t k = 0; k < 11; k++) {
      bool one;
      if (k == 0)
        one = false;  // start bit
      else if (k <= 8)
        one = (v >> (k - 1)) & 1;
      else if (k == 9)
        one = parity;
      else
        one = true;  // stop bit
      if (one)
        continue;
      const uint32_t bit = uint32_t(b) * 11 + k;
      if (prev_zero != UINT32_MAX) {
        // Close the previous pulse: high until this 0 bit starts.
        const uint32_t high = bit_start_us(bit) - bit_start_us(prev_zero) - TX_PULSE_US;
        if (!push(0, TX_PULSE_US, 1, high))
          return 0;
      }
      prev_zero = bit;
    }
  }
  if (prev_zero != UINT32_MAX) {
    const uint32_t high = bit_start_us(total_bits) - bit_start_us(prev_zero) - TX_PULSE_US;
    if (!push(0, TX_PULSE_US, 1, high))
      return 0;
  }
  return n;
}

TxBoot tx_boot_state(bool saved, bool saved_disabled, bool start_off) {
  if (saved)
    return saved_disabled ? TXB_OFF_SAVED : TXB_ON_SAVED;
  return start_off ? TXB_OFF_FIRST_START : TXB_ON_DEFAULT;
}

const char *tx_boot_str(TxBoot b) {
  switch (b) {
    case TXB_ON_SAVED:
      return "on_saved";
    case TXB_ON_DEFAULT:
      return "on_default";
    case TXB_OFF_SAVED:
      return "off_saved";
    case TXB_OFF_FIRST_START:
      return "off_first_start";
  }
  return "?";
}

uint8_t param_value_size(uint8_t type) {
  switch (type) {
    case 0x35:
    case 0x3A:
      return 1;
    case 0x36:
    case 0x3B:
      return 2;
    case 0x37:
    case 0x3C:
      return 3;
    case 0x38:
    case 0x39:
    case 0x3D:
      return 4;
    default:
      return 0;
  }
}

size_t build_aux_reply(const uint8_t *req, size_t req_len, uint8_t address, const AuxState &state, uint8_t *out,
                       size_t max) {
  if (req_len < 4 || req_len > max || req[0] != 0x00 || req[1] != address || (req[2] & 0xF0) != 0x30)
    return 0;
  const size_t pl_len = req_len - 4;  // payload without header and CRC
  const uint8_t type = req[2];
  out[0] = 0x40;
  out[1] = address;
  out[2] = type;
  uint8_t *pl = out + 3;

  switch (type) {
    case 0x30:
      memset(pl, 0x00, pl_len);
      if (pl_len > 1 && state.lan_adapter) {
        pl[0] = req[3];
        pl[1] = req[4];
      } else if (pl_len > 1 && state.ask_31_32) {
        pl[0] = 0x01;  // request 00Fx31
        pl[1] = 0x01;  // request 00Fx32
      }
      if (pl_len > 5)
        pl[5] = state.room_temp_pending ? 0x01 : 0x00;  // request 00Fx36
      if (state.wr_pending && state.wr_type > 0x31 && size_t(state.wr_type - 0x31) < pl_len)
        pl[state.wr_type - 0x31] = state.wr_count;  // request 00Fx<wr_type> (that many packets)
      break;
    case 0x31:
      memcpy(pl, req + 3, pl_len);
      if (pl_len > 5) {
        pl[4] = state.lan_adapter ? 0xB4 : 0x00;  // auxiliary type: Madoka sends 00 00
        pl[5] = state.lan_adapter ? 0x10 : 0x00;
        if (state.homehub)
          pl[3] = 0x00;  // HomeHub (P1P2MQTT issue #69 logs): 00F231 ... 01 A0 40 -> 40F231 ... 00 00 00
      }
      break;
    case 0x32:
      if (state.lan_adapter)
        memcpy(pl, req + 3, pl_len);
      else
        memset(pl, 0x00, pl_len);
      break;
    case 0x3E:
      memset(pl, 0xFF, pl_len);
      if (state.lan_adapter && pl_len > 0)
        pl[0] = req[3];
      break;
    default: {
      memset(pl, 0xFF, pl_len);
      size_t pos = 0;
      // The Madoka writes some MMI pushes straight back (see PushEcho).
      if (type == 0x35 && state.echo_mask) {
        for (size_t i = 0; i + 3 <= pl_len; i += 3) {
          const uint8_t *t = req + 3 + i;
          if (t[0] == 0xFF && t[1] == 0xFF)
            break;
          const uint16_t prm = uint16_t(t[0] | t[1] << 8);
          const int bit = prm == 0x002E ? 0 : prm == 0x0030 ? 1 : prm == 0x003C ? 2 : -1;
          if (bit >= 0 && (state.echo_mask >> bit) & 1) {
            pl[pos++] = t[0];
            pl[pos++] = t[1];
            pl[pos++] = t[2];
          }
        }
      }
      // The Madoka puts a write before its room temperature (captured: 00 00 C8 00 02 00 C3 00).
      const uint8_t vs = param_value_size(type);
      if (state.wr_pending && type == state.wr_type && state.wr_raw_len > 0 && pos + state.wr_raw_len <= pl_len) {
        memcpy(pl + pos, state.wr_raw, state.wr_raw_len);
        pos += state.wr_raw_len;
      } else if (state.wr_pending && type == state.wr_type && vs > 0 && pos + 2 + vs <= pl_len) {
        pl[pos++] = uint8_t(state.wr_param & 0xFF);
        pl[pos++] = uint8_t(state.wr_param >> 8);
        for (uint8_t i = 0; i < vs; i++)
          pl[pos++] = uint8_t(state.wr_value >> (8 * i));
      }
      if (type == 0x36 && state.room_temp_pending && pos + 4 <= pl_len) {
        pl[pos++] = 0x02;  // parameter 0x0002, little-endian
        pl[pos++] = 0x00;
        pl[pos++] = uint8_t(uint16_t(state.room_temp_x10) & 0xFF);
        pl[pos++] = uint8_t(uint16_t(state.room_temp_x10) >> 8);
      }
      break;
    }
  }
  out[req_len - 1] = crc8(out, req_len - 1);
  return req_len;
}

const uint16_t HH_SG_ORDER[HH_SG_PARAMS] = {0x0202, 0x0093, 0x0094, 0x009B, 0x00A0, 0x0097,  //
                                            0x009E, 0x0099, 0x0194, 0x009A, 0x0195, 0x0096,  //
                                            0x009D, 0x0098, 0x009F, 0x0095, 0x009C};

void homehub_sg_packets(uint8_t mode, uint8_t limit_x2, bool requests, uint8_t out[HH_SG_PACKETS * HH_SG_PACKET_LEN]) {
  memset(out, 0xFF, HH_SG_PACKETS * HH_SG_PACKET_LEN);
  for (size_t i = 0; i < HH_SG_PARAMS; i++) {
    const uint16_t prm = HH_SG_ORDER[i];
    uint8_t v = 0;
    if (prm == 0x0202)
      v = mode;
    else if (prm == 0x0093)
      v = 1;
    else if (prm == 0x0094)
      v = limit_x2;
    else if ((prm >= 0x009C && prm <= 0x00A0) || prm == 0x0194 || prm == 0x0195)
      v = requests ? 1 : 0;
    uint8_t *t = out + (i / 6) * HH_SG_PACKET_LEN + (i % 6) * 3;
    t[0] = uint8_t(prm & 0xFF);
    t[1] = uint8_t(prm >> 8);
    t[2] = v;
  }
}

uint8_t PushEcho::on_request(const uint8_t *req, size_t len) {
  if (len < 5 || req[2] != 0x35)
    return 0;
  uint8_t mask = 0;
  for (size_t i = 3; i + 3 < len; i += 3) {
    if (req[i] == 0xFF && req[i + 1] == 0xFF)
      break;
    const uint16_t prm = uint16_t(req[i] | req[i + 1] << 8);
    const int bit = prm == 0x002E ? 0 : prm == 0x0030 ? 1 : prm == 0x003C ? 2 : -1;
    if (bit < 0)
      continue;
    if (this->last_[bit] >= 0 && this->last_[bit] != req[i + 2])
      mask |= uint8_t(1 << bit);
    this->last_[bit] = req[i + 2];
  }
  return mask;
}

static bool is_restart_packet(const uint8_t *d, size_t len) {
  if (len < 3)
    return false;
  if (d[0] == 0x80 || d[1] == 0x80)
    return true;  // 8080xx restart phase
  if (d[0] == 0x00 && d[1] == 0x00) {
    const uint8_t t = d[2];
    return t <= 0x05 || t == 0x20 || (t >= 0x60 && t <= 0x9F);  // restart, peripheral scan, field-settings dump
  }
  return false;
}

Echo classify_echo(const uint8_t *data, size_t len, bool valid, int64_t start_us, const uint8_t *reply,
                   size_t reply_len, int64_t planned_us) {
  const int64_t off = start_us - planned_us;
  const bool same = valid && len == reply_len && memcmp(data, reply, len) == 0;
  const bool our_address = len >= 3 && reply_len >= 3 && data[0] == 0x40 && data[1] == reply[1];
  if (our_address && off > -ECHO_WINDOW_US && off < ECHO_WINDOW_US)
    return same ? Echo::OK : Echo::DAMAGED;
  if (off <= ECHO_WINDOW_US)
    return Echo::NOT_YET;
  return same && off <= ECHO_LATE_MAX_US ? Echo::LATE : Echo::MISSING;
}

void AddressClaim::on_packet(const uint8_t *d, size_t len, int64_t now_us, int32_t gap_us, bool own) {
  if (len < 3)
    return;
  if ((gap_us > 10000000) || is_restart_packet(d, len)) {
    this->reset();
    this->last_restart_us_ = now_us;
    return;
  }
  const bool settled = this->last_restart_us_ == INT64_MIN || now_us - this->last_restart_us_ >= this->settle_us_;
  const bool to_us = d[0] == 0x00 && d[1] == this->address_;
  const bool from_us_addr = d[0] == 0x40 && d[1] == this->address_;

  if (from_us_addr && !own) {
    // Someone else answers on this address.
    if (this->claimed_)
      this->conflict_ = true;
    this->unanswered_ = 0;
    this->claimed_ = false;
    this->awaiting_ = false;
    return;
  }
  // Threshold 0 (F1 emulation): claim at the first poll, no waiting.
  if (this->threshold_ == 0 && to_us && d[2] == 0x30 && settled && !this->conflict_)
    this->claimed_ = true;
  if (this->awaiting_ && !from_us_addr) {
    // The poll before this packet went unanswered.
    if (this->unanswered_ < 255)
      this->unanswered_++;
    if (this->unanswered_ >= this->threshold_ && settled)
      this->claimed_ = true;
  }
  this->awaiting_ = to_us && d[2] == 0x30;
}

}  // namespace hbs
}  // namespace daikin_p1p2
}  // namespace esphome
