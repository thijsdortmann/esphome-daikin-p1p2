// Home Bus System (HBS / Daikin P1/P2) receive decoder.
//
// Pure C++ with no ESP-IDF or ESPHome dependencies, so it can be unit-tested
// on the host (see firmware/test/).
//
// Signal model: 9600 baud, 8E1, LSB first. After the
// MAX22088, DOUT idles high; a `0` bit is a low pulse during roughly the
// first half of the bit, a `1` bit is no pulse. Every byte therefore starts
// with a falling edge (the start bit), which we use to re-synchronise.
#pragma once

#include <cstddef>
#include <cstdint>

namespace esphome {
namespace daikin_p1p2 {
namespace hbs {

// Same bit layout as ESP-IDF's rmt_symbol_word_t, so the device code can
// reinterpret the RMT receive buffer and the host test can build its own.
union Symbol {
  struct {
    uint16_t duration0 : 15;
    uint16_t level0 : 1;
    uint16_t duration1 : 15;
    uint16_t level1 : 1;
  };
  uint32_t val;
};
static_assert(sizeof(Symbol) == 4, "Symbol must match rmt_symbol_word_t");

// A low pulse on DOUT, in receiver ticks.
struct Pulse {
  uint32_t start;
  uint32_t width;
};

static constexpr size_t MAX_PACKET_BYTES = 32;  // Daikin packets are <= 24 bytes

// Error flags for one packet.
enum : uint8_t {
  ERR_NONE = 0,
  ERR_CRC = 1 << 0,       // last byte is not the CRC of the others
  ERR_PARITY = 1 << 1,    // at least one byte had bad even parity
  ERR_FRAMING = 1 << 2,   // a stop bit was 0, or a pulse fell outside a bit window
  ERR_OVERFLOW = 1 << 3,  // more bytes than MAX_PACKET_BYTES, or RMT buffer full
  ERR_SHORT = 1 << 4,     // fewer than 3 bytes (no room for header + CRC); usually noise
};

struct Packet {
  uint8_t data[MAX_PACKET_BYTES];
  uint8_t len;
  uint8_t errors;         // ERR_* flags
  uint8_t parity_errors;  // number of bytes with bad parity
  uint8_t framing_errors; // number of bad stop bits / stray pulses
  uint32_t min_width;     // narrowest low pulse, ticks (0 if no pulses)
  uint32_t max_width;     // widest low pulse, ticks
  uint32_t duration;      // first falling edge to end of last byte's stop bit, ticks
  uint32_t last_edge;     // first falling edge to the end of the last low pulse, ticks
};

// CRC-8 used by Daikin P1/P2 (poly 0xD9 reflected, init 0x00, = CRC-8/WCDMA).
uint8_t crc8(const uint8_t *data, size_t len);

// Converts RMT symbols to low pulses. Stops at the first zero duration (the
// RMT end marker). Returns the number of pulses written (<= max_pulses); sets
// *truncated if there were more pulses than fit.
size_t symbols_to_pulses(const Symbol *symbols, size_t num_symbols, Pulse *pulses, size_t max_pulses,
                         bool *truncated);

// Decodes low pulses into bytes. `bit_ticks_x1000` is the bit period in
// ticks multiplied by 1000 (1 MHz ticks at 9600 baud: 104167). Always fills
// `out` with whatever could be decoded, even on errors, so bad packets can
// still be logged.
void decode_pulses(const Pulse *pulses, size_t num_pulses, uint32_t bit_ticks_x1000, Packet *out);

// symbols_to_pulses + decode_pulses + CRC check.
void decode_symbols(const Symbol *symbols, size_t num_symbols, uint32_t bit_ticks_x1000, Packet *out);

// Writes a short status string for the flags ("OK", or e.g. "CRC,PAR").
// Returns `buf`. `buf` needs at least 24 bytes.
const char *errors_to_str(uint8_t errors, char *buf, size_t buf_len);

}  // namespace hbs
}  // namespace daikin_p1p2
}  // namespace esphome
