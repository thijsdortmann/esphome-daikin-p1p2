#include "hbs_decoder.h"

#include <cstdio>
#include <cstring>

namespace esphome {
namespace daikin_p1p2 {
namespace hbs {

uint8_t crc8(const uint8_t *data, size_t len) {
  uint8_t crc = 0;
  for (size_t n = 0; n < len; n++) {
    uint8_t c = data[n];
    for (int i = 0; i < 8; i++) {
      crc = ((crc ^ c) & 1) ? (crc >> 1) ^ 0xD9 : (crc >> 1);
      c >>= 1;
    }
  }
  return crc;
}

size_t symbols_to_pulses(const Symbol *symbols, size_t num_symbols, Pulse *pulses, size_t max_pulses,
                         bool *truncated) {
  size_t count = 0;
  uint32_t t = 0;
  bool in_low = false;
  uint32_t low_start = 0;
  *truncated = false;

  auto half = [&](uint32_t level, uint32_t duration) -> bool {
    if (duration == 0)
      return false;  // end marker
    if (level == 0) {
      if (!in_low) {
        in_low = true;
        low_start = t;
      }
    } else if (in_low) {
      in_low = false;
      if (count < max_pulses) {
        pulses[count++] = Pulse{low_start, t - low_start};
      } else {
        *truncated = true;
      }
    }
    t += duration;
    return true;
  };

  for (size_t i = 0; i < num_symbols; i++) {
    if (!half(symbols[i].level0, symbols[i].duration0))
      break;
    if (!half(symbols[i].level1, symbols[i].duration1))
      break;
  }
  // A low level still active at the end (line stuck low, or end marker right
  // after a low half) still counts as a pulse.
  if (in_low) {
    if (count < max_pulses) {
      pulses[count++] = Pulse{low_start, t - low_start};
    } else {
      *truncated = true;
    }
  }
  return count;
}

void decode_pulses(const Pulse *pulses, size_t num_pulses, uint32_t bit_ticks_x1000, Packet *out) {
  memset(out, 0, sizeof(*out));
  const uint64_t T = bit_ticks_x1000;
  const uint64_t half_T = T / 2;

  for (size_t i = 0; i < num_pulses; i++) {
    uint32_t w = pulses[i].width;
    if (i == 0 || w < out->min_width)
      out->min_width = w;
    if (w > out->max_width)
      out->max_width = w;
  }

  size_t i = 0;
  uint64_t end = 0;
  while (i < num_pulses) {
    if (out->len >= MAX_PACKET_BYTES) {
      out->errors |= ERR_OVERFLOW;
      break;
    }
    // Start bit: the first pulse not yet consumed.
    const uint64_t t0 = uint64_t(pulses[i].start) * 1000;
    i++;

    uint16_t bits = 0;  // bit k set = bit k of the frame is a 1
    bool stray = false;
    for (int k = 1; k <= 10; k++) {
      const uint64_t lo = t0 + k * T - half_T;
      const uint64_t hi = t0 + k * T + half_T;
      bool zero = false;
      while (i < num_pulses && uint64_t(pulses[i].start) * 1000 < hi) {
        if (!zero && uint64_t(pulses[i].start) * 1000 >= lo) {
          zero = true;
        } else {
          stray = true;  // extra pulse inside a bit, or between windows
        }
        i++;
      }
      if (!zero)
        bits |= 1u << k;
    }
    end = t0 + 11 * T;

    const uint8_t data = (bits >> 1) & 0xFF;
    const bool parity = bits & (1u << 9);
    const bool stop = bits & (1u << 10);
    if (!stop || stray) {
      out->framing_errors++;
      out->errors |= ERR_FRAMING;
    }
    if (((__builtin_popcount(data) + (parity ? 1 : 0)) & 1) != 0) {
      out->parity_errors++;
      out->errors |= ERR_PARITY;
    }
    out->data[out->len++] = data;
  }

  if (num_pulses > 0) {
    out->duration = uint32_t((end - uint64_t(pulses[0].start) * 1000) / 1000);
    const Pulse &last = pulses[num_pulses - 1];
    out->last_edge = last.start + last.width - pulses[0].start;
  }

  if (out->len < 3) {
    out->errors |= ERR_SHORT;
  } else if (crc8(out->data, out->len - 1) != out->data[out->len - 1]) {
    out->errors |= ERR_CRC;
  }
}

void decode_symbols(const Symbol *symbols, size_t num_symbols, uint32_t bit_ticks_x1000, Packet *out) {
  // 11 bit times per byte, at most 10 of them zero (start + 8 data + parity).
  static constexpr size_t MAX_PULSES = MAX_PACKET_BYTES * 10 + 16;
  Pulse pulses[MAX_PULSES];
  bool truncated = false;
  size_t n = symbols_to_pulses(symbols, num_symbols, pulses, MAX_PULSES, &truncated);
  decode_pulses(pulses, n, bit_ticks_x1000, out);
  if (truncated)
    out->errors |= ERR_OVERFLOW;
}

const char *errors_to_str(uint8_t errors, char *buf, size_t buf_len) {
  if (errors == ERR_NONE) {
    snprintf(buf, buf_len, "OK");
    return buf;
  }
  static const struct {
    uint8_t flag;
    const char *name;
  } NAMES[] = {{ERR_CRC, "CRC"}, {ERR_PARITY, "PAR"}, {ERR_FRAMING, "FRM"}, {ERR_OVERFLOW, "OVF"}, {ERR_SHORT, "SHT"}};
  size_t pos = 0;
  buf[0] = '\0';
  for (const auto &n : NAMES) {
    if (!(errors & n.flag))
      continue;
    int w = snprintf(buf + pos, buf_len - pos, "%s%s", pos ? "," : "", n.name);
    if (w < 0 || size_t(w) >= buf_len - pos)
      break;
    pos += w;
  }
  return buf;
}

}  // namespace hbs
}  // namespace daikin_p1p2
}  // namespace esphome
