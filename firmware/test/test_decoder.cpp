// Host-side unit test for the HBS decoder.
//
//   make -C firmware/test
//
// 1. Every packet in our own captures (fixtures/own-packets.hex: every packet
//    type seen on an EHBX08E6V) has a valid CRC.
// 2. Each packet, encoded to RMT symbols with clock skew, edge jitter and
//    varying pulse widths, decodes back to the same bytes with no errors.
// 3. Injected faults (missing pulse, stray pulse, bad stop bit, truncation,
//    noise) are flagged.
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <random>
#include <string>
#include <vector>

#include "../components/daikin_p1p2/hbs_decoder.h"

using namespace esphome::daikin_p1p2::hbs;

static int failures = 0;
#define CHECK(cond, ...)                                  \
  do {                                                    \
    if (!(cond)) {                                        \
      failures++;                                         \
      fprintf(stderr, "FAIL %s:%d: ", __FILE__, __LINE__); \
      fprintf(stderr, __VA_ARGS__);                       \
      fprintf(stderr, "\n");                              \
    }                                                     \
  } while (0)

static constexpr uint32_t BIT_X1000 = 104167;  // 1 MHz ticks, 9600 baud

static std::vector<uint8_t> parse_hex(const std::string &s) {
  std::vector<uint8_t> out;
  for (size_t i = 0; i + 1 < s.size(); i += 2)
    out.push_back(uint8_t(strtoul(s.substr(i, 2).c_str(), nullptr, 16)));
  return out;
}

static std::vector<std::vector<uint8_t>> load(const char *path) {
  std::vector<std::vector<uint8_t>> pkts;
  std::ifstream f(path);
  std::string line;
  while (std::getline(f, line)) {
    while (!line.empty() && (line.back() == '\r' || line.back() == ' '))
      line.pop_back();
    if (line.size() >= 6)
      pkts.push_back(parse_hex(line));
  }
  return pkts;
}

struct EncodeOpts {
  double clock = 1.0;        // bit-period multiplier (sender clock skew)
  double jitter_us = 0.0;    // +- uniform jitter on each falling edge
  double width_us = 52.0;    // nominal low-pulse width
  double width_var_us = 0.0; // +- uniform variation of the width
  double inter_byte_gap_bits = 0.0;
};

// Builds the low-pulse list the transceiver would produce, then packs it into
// RMT symbols (low, high) ending with a zero-duration end marker, like the
// ESP32 RMT does after the idle threshold.
static std::vector<Symbol> encode(const std::vector<uint8_t> &bytes, const EncodeOpts &o, std::mt19937 &rng,
                                  std::vector<int> *drop_bit = nullptr) {
  std::uniform_real_distribution<double> u(-1.0, 1.0);
  const double T = 1e6 / 9600.0 * o.clock;
  std::vector<std::pair<double, double>> pulses;  // start, width (us)
  double t = 100.0;
  for (size_t b = 0; b < bytes.size(); b++) {
    uint16_t frame = 0;  // bit k = value of frame bit k
    uint8_t v = bytes[b];
    bool par = __builtin_popcount(v) & 1;
    frame = uint16_t(v) << 1 | uint16_t(par) << 9 | 1u << 10;  // start bit 0
    for (int k = 0; k < 11; k++) {
      bool one = frame & (1u << k);
      if (drop_bit && b == size_t((*drop_bit)[0]) && k == (*drop_bit)[1])
        one = !one;
      if (!one)
        pulses.push_back({t + k * T + o.jitter_us * u(rng), o.width_us + o.width_var_us * u(rng)});
    }
    t += (11 + o.inter_byte_gap_bits) * T;
  }
  std::vector<Symbol> syms;
  for (size_t i = 0; i < pulses.size(); i++) {
    uint32_t start = uint32_t(pulses[i].first + 0.5);
    uint32_t width = uint32_t(pulses[i].second + 0.5);
    Symbol s{};
    s.level0 = 0;
    s.duration0 = width;
    s.level1 = 1;
    if (i + 1 < pulses.size()) {
      uint32_t next = uint32_t(pulses[i + 1].first + 0.5);
      s.duration1 = next - start - width;
    } else {
      s.duration1 = 0;  // end marker: idle threshold reached
    }
    syms.push_back(s);
  }
  return syms;
}

static void test_crc_vector() {
  auto p = parse_hex("40F1300101000000000000000000000000DD");
  CHECK(crc8(p.data(), p.size() - 1) == 0xDD, "CRC vector");
}

static size_t test_fixture_crcs(const std::vector<std::vector<uint8_t>> &pkts, const char *name) {
  size_t ok = 0;
  for (auto &p : pkts) {
    if (crc8(p.data(), p.size() - 1) == p.back()) {
      ok++;
    } else {
      fprintf(stderr, "  %s: bad CRC in fixture: ", name);
      for (auto b : p)
        fprintf(stderr, "%02X", b);
      fprintf(stderr, "\n");
    }
  }
  printf("%-24s %5zu packets, %5zu valid CRC\n", name, pkts.size(), ok);
  CHECK(ok == pkts.size(), "%s: %zu of %zu CRCs valid", name, ok, pkts.size());
  return ok;
}

static void test_roundtrip(const std::vector<std::vector<uint8_t>> &pkts, const char *name) {
  std::mt19937 rng(1234);
  const EncodeOpts variants[] = {
      {},
      {1.03, 3.0, 52.0, 15.0, 0.0},   // sender 3% slow, jitter, 37..67 us pulses
      {0.97, 3.0, 40.0, 10.0, 0.0},   // sender 3% fast, narrow pulses
      {1.0, 2.0, 52.0, 5.0, 3.0},     // 3 idle bits between bytes
  };
  size_t n = 0;
  for (auto &p : pkts) {
    for (auto &o : variants) {
      auto syms = encode(p, o, rng);
      Packet out;
      decode_symbols(syms.data(), syms.size(), BIT_X1000, &out);
      bool same = out.len == p.size() && memcmp(out.data, p.data(), p.size()) == 0;
      CHECK(same && out.errors == ERR_NONE, "%s roundtrip (clock %.2f) len %u/%zu errors %02X", name, o.clock,
            out.len, p.size(), out.errors);
      n++;
    }
  }
  printf("%-24s %5zu round trips\n", name, n);
}

static void test_faults() {
  std::mt19937 rng(42);
  auto p = parse_hex("40F131000000010000170314150A311E");
  Packet out;
  char buf[32];

  // A 1 data bit read as 0 (extra pulse): parity error.
  {
    std::vector<int> d = {4, 3};
    auto s = encode(p, {}, rng, &d);
    decode_symbols(s.data(), s.size(), BIT_X1000, &out);
    CHECK(out.errors & ERR_PARITY, "flipped bit -> parity (%s)", errors_to_str(out.errors, buf, sizeof buf));
    CHECK(out.parity_errors == 1, "one parity error, got %u", out.parity_errors);
  }
  // Stop bit forced to 0: framing error.
  {
    std::vector<int> d = {2, 10};
    auto s = encode(p, {}, rng, &d);
    decode_symbols(s.data(), s.size(), BIT_X1000, &out);
    CHECK(out.errors & ERR_FRAMING, "bad stop -> framing (%s)", errors_to_str(out.errors, buf, sizeof buf));
  }
  // Truncated packet: CRC error, bytes still reported.
  {
    std::vector<uint8_t> t(p.begin(), p.end() - 3);
    auto s = encode(t, {}, rng);
    decode_symbols(s.data(), s.size(), BIT_X1000, &out);
    CHECK(out.errors == ERR_CRC, "truncated -> CRC only (%s)", errors_to_str(out.errors, buf, sizeof buf));
    CHECK(out.len == t.size(), "truncated length %u", out.len);
  }
  // A lone noise pulse: short.
  {
    Symbol s{};
    s.level0 = 0;
    s.duration0 = 20;
    s.level1 = 1;
    s.duration1 = 0;
    decode_symbols(&s, 1, BIT_X1000, &out);
    CHECK(out.errors & ERR_SHORT, "noise -> short (%s)", errors_to_str(out.errors, buf, sizeof buf));
  }
  // Pulse width statistics.
  {
    auto s = encode(p, {1.0, 0.0, 50.0, 0.0, 0.0}, rng);
    decode_symbols(s.data(), s.size(), BIT_X1000, &out);
    CHECK(out.min_width == 50 && out.max_width == 50, "widths %u..%u", out.min_width, out.max_width);
    const uint32_t expect = uint32_t(p.size() * 11 * 104.167);  // 11 bit times per byte
    CHECK(out.duration + 2 >= expect && out.duration <= expect + 2, "duration %u, expected %u", out.duration,
          expect);
  }
  // Too many bytes: overflow.
  {
    std::vector<uint8_t> big(40, 0x55);
    auto s = encode(big, {}, rng);
    decode_symbols(s.data(), s.size(), BIT_X1000, &out);
    CHECK(out.errors & ERR_OVERFLOW, "40 bytes -> overflow (%s)", errors_to_str(out.errors, buf, sizeof buf));
  }
  // Status string.
  CHECK(strcmp(errors_to_str(ERR_CRC | ERR_PARITY, buf, sizeof buf), "CRC,PAR") == 0, "errors_to_str: %s", buf);
}

int main(int argc, char **argv) {
  const char *dir = argc > 1 ? argv[1] : "fixtures";
  test_crc_vector();
  for (const char *f : {"own-packets.hex"}) {
    std::string path = std::string(dir) + "/" + f;
    auto pkts = load(path.c_str());
    CHECK(!pkts.empty(), "no packets in %s", path.c_str());
    test_fixture_crcs(pkts, f);
    test_roundtrip(pkts, f);
  }
  test_faults();
  if (failures) {
    printf("%d FAILURES\n", failures);
    return 1;
  }
  printf("all tests passed\n");
  return 0;
}
