// Host-side test for the transmit encoder and the Madoka-style reply builder.
//
//   make -C firmware/test
//
// 1. encode_packet: every fixture packet, encoded to RMT symbols with a lead-in,
//    decodes back to the same bytes with no errors, starts exactly after the
//    lead-in, and has 52 µs pulses.
// 2. build_aux_reply: for each captured 00F13x request, our reply equals the
//    Madoka's actual reply (given the same "pending" state), except where the
//    Madoka writes parameters or sets the undocumented 40F131 byte 1.
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <map>
#include <sstream>
#include <string>
#include <vector>

#include "../components/daikin_p1p2/hbs_decoder.h"
#include "../components/daikin_p1p2/hbs_encoder.h"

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

static std::vector<uint8_t> hex(const std::string &s) {
  std::vector<uint8_t> o;
  for (size_t i = 0; i + 1 < s.size(); i += 2)
    o.push_back(uint8_t(strtoul(s.substr(i, 2).c_str(), nullptr, 16)));
  return o;
}

static void test_encode(const std::vector<std::vector<uint8_t>> &pkts) {
  static Symbol sym[400];
  static Pulse pulses[400];
  size_t n_ok = 0;
  for (const auto &p : pkts) {
    for (uint32_t lead : {25500u, 100000u}) {
      size_t n = encode_packet(p.data(), p.size(), lead, sym, 400);
      CHECK(n > 0, "encode failed (len %zu)", p.size());
      // Last symbol must end exactly at the end of the last stop bit.
      uint64_t total = 0;
      for (size_t i = 0; i < n; i++) {
        CHECK(sym[i].duration0 > 0 && sym[i].duration1 > 0, "zero duration in symbol %zu", i);
        total += sym[i].duration0 + sym[i].duration1;
      }
      const uint64_t expect = lead + (uint64_t(p.size()) * 11 * 104167 + 500) / 1000;
      CHECK(total == expect, "total %llu, expected %llu", (unsigned long long) total, (unsigned long long) expect);

      bool trunc = false;
      size_t np = symbols_to_pulses(sym, n, pulses, 400, &trunc);
      CHECK(!trunc && np > 0, "no pulses");
      CHECK(pulses[0].start == lead, "first pulse at %u, expected %u", pulses[0].start, lead);
      Packet out;
      decode_pulses(pulses, np, 104167, &out);
      bool same = out.len == p.size() && memcmp(out.data, p.data(), p.size()) == 0;
      CHECK(same && out.errors == ERR_NONE, "roundtrip mismatch len %u/%zu errors %02X", out.len, p.size(),
            out.errors);
      CHECK(out.min_width == TX_PULSE_US && out.max_width == TX_PULSE_US, "widths %u-%u", out.min_width,
            out.max_width);
      if (same)
        n_ok++;
    }
  }
  printf("encoder: %zu/%zu round trips OK\n", n_ok, pkts.size() * 2);
}

static bool all_ff(const std::vector<uint8_t> &r) {
  for (size_t i = 3; i + 1 < r.size(); i++)
    if (r[i] != 0xFF)
      return false;
  return true;
}

static void test_replies(const char *path) {
  std::ifstream f(path);
  std::string line;
  std::map<int, std::pair<int, int>> stat;  // type -> (compared, matched)
  int skipped_writes = 0, skipped_byte1 = 0;
  PushEcho echo;
  while (std::getline(f, line)) {
    if (line.empty() || line[0] == '#')
      continue;
    std::istringstream ss(line);
    std::string a, b;
    ss >> a >> b;
    auto req = hex(a), madoka = hex(b);
    const int type = req[2];

    AuxState st;
    st.echo_mask = echo.on_request(req.data(), req.size());
    if (type == 0x30) {
      st.room_temp_pending = madoka.size() > 8 && madoka[8] == 0x01;
    } else if (type == 0x36) {
      if (!all_ff(madoka)) {
        if (madoka[3] != 0x02 || madoka[4] != 0x00) {  // a write other than room temperature
          skipped_writes++;
          continue;
        }
        st.room_temp_pending = true;
        st.room_temp_x10 = int16_t(madoka[5] | madoka[6] << 8);
        // Madoka sometimes adds more tuples (e.g. a setpoint); only 0002 alone is comparable.
        bool extra = false;
        for (size_t i = 7; i + 1 < madoka.size(); i++)
          if (madoka[i] != 0xFF)
            extra = true;
        if (extra) {
          skipped_writes++;
          continue;
        }
      }
    } else if (type == 0x31) {
      if (madoka[4] != 0x00) {  // undocumented byte 1: we always send 00
        skipped_byte1++;
        continue;
      }
    } else if (type != 0x32 && type != 0x35 && !all_ff(madoka)) {
      skipped_writes++;  // Madoka writes parameters (e.g. 35/002E at heating on)
      continue;
    }

    uint8_t out[32];
    size_t n = build_aux_reply(req.data(), req.size(), 0xF1, st, out, sizeof(out));
    bool same = n == madoka.size() && memcmp(out, madoka.data(), n) == 0;
    auto &s = stat[type];
    s.first++;
    if (same) {
      s.second++;
    } else {
      fprintf(stderr, "  mismatch type %02X\n    req    %s\n    madoka %s\n    ours   ", type, a.c_str(), b.c_str());
      for (size_t i = 0; i < n; i++)
        fprintf(stderr, "%02X", out[i]);
      fprintf(stderr, "\n");
    }
  }
  for (auto &[t, s] : stat) {
    printf("reply %02X: %d/%d identical to the Madoka\n", t, s.second, s.first);
    CHECK(s.first == s.second, "type %02X: %d mismatches", t, s.first - s.second);
  }
  printf("skipped: %d Madoka parameter writes, %d with 40F131 byte 1 set\n", skipped_writes, skipped_byte1);

  // The Madoka's echo of MMI pushes (setpoint/apilog.txt 18:36:21 and 18:40:30).
  {
    const char *pairs[][2] = {
        {"00F1352E00012F0001300001310001FFFFFFFFFFFFA2", "40F1352E0001300001FFFFFFFFFFFFFFFFFFFFFFFF5F"},
        {"00F1353C0001FFFFFFFFFFFFFFFFFFFFFFFFFFFFFF39", "40F1353C0001FFFFFFFFFFFFFFFFFFFFFFFFFFFFFF7C"},
    };
    // Startup sync first (all three = 0, no echo), as on the bus.
    PushEcho e;
    auto sync1 = hex("00F1351B00001D00002E00002F000030000031000080");
    auto sync2 = hex("00F1353200003900013A00013C00003D00003F0000A1");
    CHECK(e.on_request(sync1.data(), sync1.size()) == 0 && e.on_request(sync2.data(), sync2.size()) == 0,
          "startup sync must not be echoed");
    for (auto &pr : pairs) {
      auto req = hex(pr[0]), madoka = hex(pr[1]);
      uint8_t out[32];
      AuxState st;
      st.echo_mask = e.on_request(req.data(), req.size());
      size_t n = build_aux_reply(req.data(), req.size(), 0xF1, st, out, sizeof(out));
      CHECK(n == madoka.size() && memcmp(out, madoka.data(), n) == 0, "35 push echo differs for %s", pr[0]);
    }
    printf("push echo: 35/002E, 0030, 003C echoed like the Madoka\n");
  }

  // The Madoka's captured setpoint writes (36/0000), rebuilt byte for byte.
  {
    struct {
      const char *req, *madoka;
      uint16_t value;
      bool room;
      int16_t room_x10;
    } cases[] = {
        {"00F1361600E100FFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFA3", "40F1360000CD00FFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFF16", 0xCD,
         false, 0},
        {"00F1361600DA00FFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFF49", "40F1360000C8000200C300FFFFFFFFFFFFFFFFFFFFFFFF12", 0xC8,
         true, 0xC3},
    };
    for (auto &c : cases) {
      auto req = hex(c.req), mad = hex(c.madoka);
      AuxState st;
      st.wr_pending = true;
      st.wr_type = 0x36;
      st.wr_param = 0x0000;
      st.wr_value = c.value;
      st.room_temp_pending = c.room;
      st.room_temp_x10 = c.room_x10;
      uint8_t o[32];
      size_t n = build_aux_reply(req.data(), req.size(), 0xF1, st, o, sizeof(o));
      CHECK(n == mad.size() && memcmp(o, mad.data(), n) == 0, "setpoint write differs from the Madoka's (%s)",
            c.madoka);
    }
    // LWT deviation 36/0008 = -10 (-1.0 °C): signed 16-bit little-endian, as
    // P1P2MQTT's `E36 8 FFF6`.
    {
      auto req = hex(cases[0].req);
      AuxState st;
      st.wr_pending = true;
      st.wr_type = 0x36;
      st.wr_param = 0x0008;
      st.wr_value = uint32_t(int32_t(-10));
      uint8_t o[32];
      size_t n = build_aux_reply(req.data(), req.size(), 0xF1, st, o, sizeof(o));
      const uint8_t want[] = {0x40, 0xF1, 0x36, 0x08, 0x00, 0xF6, 0xFF, 0xFF};
      CHECK(n == req.size() && memcmp(o, want, sizeof(want)) == 0, "LWT deviation write: wrong tuple");
    }
    // The 30 reply requests the write's packet type (36 -> payload byte 5).
    auto poll = hex("00F03001010000060300000600010000133F");
    AuxState st;
    st.ask_31_32 = false;
    st.wr_pending = true;
    st.wr_type = 0x36;
    uint8_t o[32];
    size_t n = build_aux_reply(poll.data(), poll.size(), 0xF0, st, o, sizeof(o));
    CHECK(n == poll.size() && o[3 + 5] == 0x01 && o[3] == 0 && o[4] == 0, "30 reply does not request 36");
    printf("writes: setpoint writes match the Madoka's; 30 requests the write slot\n");
  }

  // Not ours: other address, or a response instead of a request.
  uint8_t out[32];
  auto r = hex("00F03001010000060300000600010000133F");
  CHECK(build_aux_reply(r.data(), r.size(), 0xF1, AuxState{}, out, sizeof(out)) == 0, "answered another address");
  auto s = hex("40F1300101000000000000000000000000DD");
  CHECK(build_aux_reply(s.data(), s.size(), 0xF1, AuxState{}, out, sizeof(out)) == 0, "answered a response");
}

// HomeHub (EKRHH) at F2: real request/reply pairs from P1P2MQTT issue #69
// (log.p1p2.modbus.sgmode.txt).
static void test_homehub() {
  AuxState hh;
  hh.homehub = true;
  uint8_t o[32];
  const char *same[][2] = {
      {"00F2300100000000010000000000000000C1", "40F230010100000000000000000000000005"},
      {"00F2320000060700000000000000000000000073", "40F23200000000000000000000000000000000CB"},
      {"00F2360500BD0115003E01160056012B007400FFFFFFFF80", "40F236FFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFA9"},
      {"00F235FFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFD3", ""},  // idle 35: all FF (constructed)
  };
  for (auto &c : same) {
    auto req = hex(c[0]), want = c[1][0] ? hex(c[1]) : req;
    if (!c[1][0]) {
      want[0] = 0x40;
      want.back() = crc8(want.data(), want.size() - 1);
    }
    size_t n = build_aux_reply(req.data(), req.size(), 0xF2, hh, o, sizeof(o));
    CHECK(n == want.size() && memcmp(o, want.data(), n) == 0, "HomeHub reply to %s differs", c[0]);
  }
  // 31: bytes 3-5 zero (the HomeHub's own clock in 6-11 is not copied).
  auto r31 = hex("00F23100000001A040180B091721014B");
  size_t n = build_aux_reply(r31.data(), r31.size(), 0xF2, hh, o, sizeof(o));
  CHECK(n == r31.size() && o[3 + 3] == 0 && o[3 + 4] == 0 && o[3 + 5] == 0 && memcmp(o + 9, r31.data() + 9, 6) == 0,
        "HomeHub 31 reply wrong");
  // SG mode write: 30 asks for 35 (byte 4), 35 carries 02 02 <mode> first, like the HomeHub.
  hh.wr_pending = true;
  hh.wr_type = 0x35;
  hh.wr_param = 0x0202;
  hh.wr_value = 3;
  auto r30 = hex("00F2300100000000010000000000000000C1");
  n = build_aux_reply(r30.data(), r30.size(), 0xF2, hh, o, sizeof(o));
  CHECK(n == r30.size() && o[3] == 1 && o[4] == 1 && o[3 + 4] == 0x01, "HomeHub 30 does not request 35");
  auto r35 = hex("00F235FFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFD3");
  n = build_aux_reply(r35.data(), r35.size(), 0xF2, hh, o, sizeof(o));
  CHECK(n == r35.size() && o[3] == 0x02 && o[4] == 0x02 && o[5] == 0x03 && o[6] == 0xFF, "SG write tuple wrong");
  // The full SG state: three packets, byte for byte the HomeHub's own writes
  // (issue #69, log.p1p2.modbus.sgmode.txt 13:28:05 mode 0, 13:28:16 mode 3),
  // and the 30 reply asks for three 35 packets (the HomeHub's 40F230 byte 4 = 03).
  const char *blocks[2][4] = {
      {"0", "40F2350202009300019400289B0000A0000097000055", "40F2359E00009900009401009A0000950100960000A9",
       "40F2359D00009800009F00009500009C0000FFFFFFF0"},
      {"3", "40F2350202039300019400289B0000A0000197000070", "40F2359E00019900009401019A00009501019600009B",
       "40F2359D00019800009F00019500009C0001FFFFFFC2"},
  };
  for (auto &b : blocks) {
    const uint8_t mode = uint8_t(b[0][0] - '0');
    uint8_t pk[HH_SG_PACKETS * HH_SG_PACKET_LEN];
    homehub_sg_packets(mode, 40, mode == 3, pk);
    for (size_t k = 0; k < HH_SG_PACKETS; k++) {
      AuxState w;
      w.homehub = true;
      w.wr_pending = true;
      w.wr_type = 0x35;
      memcpy(w.wr_raw, pk + k * HH_SG_PACKET_LEN, HH_SG_PACKET_LEN);
      w.wr_raw_len = HH_SG_PACKET_LEN;
      n = build_aux_reply(r35.data(), r35.size(), 0xF2, w, o, sizeof(o));
      auto want = hex(b[k + 1]);
      CHECK(n == want.size() && memcmp(o, want.data(), n) == 0, "SG mode %u packet %zu differs from the HomeHub's", mode,
            k);
    }
  }
  {
    AuxState w;
    w.homehub = true;
    w.wr_pending = true;
    w.wr_type = 0x35;
    w.wr_count = 3;
    n = build_aux_reply(r30.data(), r30.size(), 0xF2, w, o, sizeof(o));
    auto want = hex("40F23001010000030000000000000000003F");
    CHECK(n == want.size() && memcmp(o, want.data(), n) == 0, "30 reply for a 3-packet write differs from the HomeHub's");
  }
  printf("homehub: replies match the EKRHH's; 3-packet SG state for mode 0 and 3 byte-identical\n");
}

// Address claim against the captured power cycle (bus restart at t=0, F0/FF
// never answered, Madoka at F1).
static void test_claim(const char *path) {
  std::vector<std::pair<double, std::vector<uint8_t>>> pkts;
  std::ifstream f(path);
  std::string line;
  while (std::getline(f, line)) {
    std::istringstream ss(line);
    double t;
    ss >> t;
    std::string hx, b;
    while (ss >> b)
      hx += b;
    if (hx.size() >= 6)
      pkts.push_back({t, hex(hx)});
  }
  AddressClaim f0(0xF0), f1(0xF1);
  AddressClaim e1(0xF1, 0, 0);  // F1 emulation: claim at the first poll
  double claimed_at = -1, e1_claimed_at = -1, e1_conflict_at = -1;
  for (auto &[t, p] : pkts) {
    f0.on_packet(p.data(), p.size(), int64_t(t * 1e6), -1, false);
    f1.on_packet(p.data(), p.size(), int64_t(t * 1e6), -1, false);
    e1.on_packet(p.data(), p.size(), int64_t(t * 1e6), -1, false);
    if (f0.claimed() && claimed_at < 0)
      claimed_at = t;
    if (e1.claimed() && e1_claimed_at < 0)
      e1_claimed_at = t;
    if (e1.conflict() && e1_conflict_at < 0)
      e1_conflict_at = t;
  }
  // Emulation claims F1 at the MMI's first 00F130 (16.47 s), and with the
  // Madoka still present its reply right after is a conflict.
  printf("claim F1 emulation: claimed at t=%.2f s, conflict at t=%.2f s (Madoka still on the bus)\n", e1_claimed_at,
         e1_conflict_at);
  CHECK(e1_claimed_at > 16.4 && e1_claimed_at < 16.5, "F1 emulation claimed at t=%.2f", e1_claimed_at);
  CHECK(e1_conflict_at > 16.5 && e1_conflict_at < 16.6, "F1 emulation conflict at t=%.2f", e1_conflict_at);
  // The conflict from before the Madoka was unplugged must not
  // survive switching transmission on again.
  e1.restart();
  CHECK(!e1.conflict() && !e1.claimed(), "restart() must clear conflict and claim");
  {
    auto p130 = hex("00F1300100000000000000000000000000B1");
    e1.on_packet(p130.data(), p130.size(), 100000000, -1, false);
    CHECK(e1.claimed() && !e1.conflict(), "after restart() the next F1 poll must be claimed");
  }
  const double t_end = pkts.back().first;
  printf("claim: capture ends at t=%.1f s; F0 claimed at t=%.1f s; F1 claimed=%d conflict=%d\n", t_end, claimed_at,
         f1.claimed(), f1.conflict());
  // The last restart packet (field-settings dump) is at ~12.7 s: claim only after ~42.7 s,
  // never during the restart/sync, and only once the poll threshold is also met.
  CHECK(claimed_at >= 12.7 + 30 && claimed_at < 12.7 + 30 + 4 * 2.0, "F0 claimed at t=%.1f", claimed_at);
  CHECK(!f0.conflict(), "F0 conflict without a foreign responder");
  CHECK(!f1.claimed(), "F1 claimed although the Madoka answers there");

  // Foreign reply after claiming -> conflict; restart -> claim reset.
  auto poll = hex("00F03001010000060300000600010000133F");
  auto foreign = hex("40F0300000000000000000000000000000EB");
  auto restart = hex("8080020100");
  CHECK(f0.claimed(), "precondition: F0 claimed");
  f0.on_packet(poll.data(), poll.size(), 200000000, -1, false);
  f0.on_packet(foreign.data(), foreign.size(), 200100000, -1, false);
  CHECK(f0.conflict() && !f0.claimed(), "foreign reply not detected");
  AddressClaim g(0xF0);
  for (int i = 0; i < 8; i++)
    g.on_packet(poll.data(), poll.size(), int64_t(i) * 2000000, -1, false);
  CHECK(g.claimed(), "unanswered polls on a running bus did not claim");
  g.on_packet(restart.data(), restart.size(), 20000000, -1, false);
  CHECK(!g.claimed(), "restart did not reset the claim");
  g.on_packet(poll.data(), poll.size(), 40000000, 12000000, false);
  CHECK(!g.claimed() && g.unanswered() == 0, "long silence did not reset the claim");
  // Our own echo on the address is not a conflict.
  AddressClaim h(0xF0);
  for (int i = 0; i < 9; i++)
    h.on_packet(poll.data(), poll.size(), int64_t(i) * 2000000, -1, false);
  h.on_packet(foreign.data(), foreign.size(), 18100000, -1, true);
  CHECK(h.claimed() && !h.conflict(), "own echo treated as conflict");
  // Our echo not recognised as ours (its timestamp shifted >= 3 ms by a flash
  // write during an OTA) looks like another device: a conflict. restart()
  // (done for a conflict seen while paused) forgets it and claims afresh.
  h.on_packet(poll.data(), poll.size(), 20000000, -1, false);
  h.on_packet(foreign.data(), foreign.size(), 20100000, -1, false);
  CHECK(h.conflict() && !h.claimed(), "unrecognised own echo not a conflict");
  h.restart();
  CHECK(!h.conflict() && !h.claimed() && h.unanswered() == 0, "restart did not clear the conflict");
  for (int i = 0; i < 7; i++)
    h.on_packet(poll.data(), poll.size(), 22000000 + int64_t(i) * 2000000, -1, false);
  CHECK(h.claimed() && !h.conflict(), "no new claim after restart");
}

// Our own reply, late after a flash write: recorded on an Altherma 3 about 60 s
// after boot, 58.8 ms late. It was once taken for another device's.
static void test_late_echo() {
  const auto reply = hex("40F23200000000000000000000000000000000CB");
  auto other = reply;
  other[5] ^= 0x01;
  const auto next = hex("00F030010100000D0400000A010101001773");
  const int64_t t = 60147000;
  auto echo = [&](const std::vector<uint8_t> &p, int64_t off, bool valid = true) {
    return classify_echo(p.data(), p.size(), valid, t + off, reply.data(), reply.size(), t);
  };
  CHECK(echo(reply, 0) == Echo::OK, "on time");
  CHECK(echo(reply, -2900) == Echo::OK && echo(reply, 2900) == Echo::OK, "within the window");
  CHECK(echo(reply, 0, false) == Echo::DAMAGED, "damaged");
  CHECK(echo(other, 0) == Echo::DAMAGED, "other bytes on time");
  CHECK(echo(reply, 58804) == Echo::LATE, "58.8 ms late");
  CHECK(echo(other, 58804) == Echo::MISSING, "another device's reply");
  CHECK(echo(reply, 58804, false) == Echo::MISSING, "late and damaged");
  CHECK(echo(reply, 250000) == Echo::MISSING, "too late to be ours");
  CHECK(echo(reply, -10000) == Echo::NOT_YET, "before our reply");
  CHECK(echo(next, 100000) == Echo::MISSING, "next request");

  // A late echo keeps the address; the same packet without a reply of ours does not.
  const auto poll = hex("00F2300100000000010000000000000000C1");
  AddressClaim a(0xF2, 0, 0), b(0xF2, 0, 0);
  a.on_packet(poll.data(), poll.size(), t - 300000, 1000, false);
  b.on_packet(poll.data(), poll.size(), t - 300000, 1000, false);
  a.on_packet(reply.data(), reply.size(), t + 58804, 86797, true);
  b.on_packet(reply.data(), reply.size(), t + 58804, 86797, false);
  CHECK(a.claimed() && !a.conflict(), "late echo released the address");
  CHECK(!b.claimed() && b.conflict(), "another device was not noticed");
}

// Kill-switch state at boot.
static void test_tx_boot() {
  CHECK(tx_boot_state(true, false, true) == TXB_ON_SAVED, "saved on");
  CHECK(tx_boot_state(true, false, false) == TXB_ON_SAVED, "saved on, no start_off");
  CHECK(tx_boot_state(true, true, false) == TXB_OFF_SAVED, "saved off");
  CHECK(tx_boot_state(true, true, true) == TXB_OFF_SAVED, "saved off, start_off");
  CHECK(tx_boot_state(false, false, true) == TXB_OFF_FIRST_START, "nothing saved, start_off");
  CHECK(tx_boot_state(false, true, false) == TXB_ON_DEFAULT, "nothing saved");
  CHECK(tx_boot_allowed(TXB_ON_SAVED) && tx_boot_allowed(TXB_ON_DEFAULT), "on states");
  CHECK(!tx_boot_allowed(TXB_OFF_SAVED) && !tx_boot_allowed(TXB_OFF_FIRST_START), "off states");
  CHECK(std::string(tx_boot_str(TXB_OFF_SAVED)) == "off_saved", "boot string");
  CHECK(std::string(tx_boot_str(TXB_OFF_FIRST_START)) == "off_first_start", "boot string");
}

// DHW setpoint 36/0003 from F1. Expected bytes are the
// Altherma's packet lengths; not captured on a tank.
static void test_dhw_write() {
  auto reply = [](uint8_t type, size_t pl, bool write, uint32_t v) {
    std::vector<uint8_t> req{0x00, 0xF1, type};
    req.resize(3 + pl + 1, 0x00);
    AuxState st{};
    st.wr_pending = write;
    st.wr_type = 0x36;
    st.wr_param = 0x0003;
    st.wr_value = v;
    std::vector<uint8_t> out(64);
    out.resize(build_aux_reply(req.data(), req.size(), 0xF1, st, out.data(), out.size()));
    return out;
  };
  auto check = [](const char *name, const std::vector<uint8_t> &got, const char *want) {
    if (got != hex(want)) {
      printf("FAIL dhw write: %s\n", name);
      failures++;
    }
  };
  check("ask for 36", reply(0x30, 14, true, 520), "40F13001010000000100000000000000" "0075");
  check("52", reply(0x36, 20, true, 520), "40F13603000802FFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFF93");
  check("35", reply(0x36, 20, true, 350), "40F13603005E01FFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFF41");
  // DHW on/off 35/0040 (byte order as on the bus; not captured from a real auxiliary).
  {
    auto on_off = [](uint32_t v) {
      std::vector<uint8_t> req{0x00, 0xF0, 0x35};
      req.resize(3 + 18 + 1, 0x00);
      AuxState s{};
      s.lan_adapter = true;
      s.wr_pending = true;
      s.wr_type = 0x35;
      s.wr_param = 0x0040;
      s.wr_value = v;
      std::vector<uint8_t> o(64);
      o.resize(build_aux_reply(req.data(), req.size(), 0xF0, s, o.data(), o.size()));
      return o;
    };
    auto on = on_off(1), off = on_off(0);
    const bool ok = on.size() == 22 && on[0] == 0x40 && on[1] == 0xF0 && on[2] == 0x35 && on[3] == 0x40 && on[4] == 0x00 &&
                    on[5] == 0x01 && on[6] == 0xFF && off[5] == 0x00;
    if (!ok) {
      printf("FAIL dhw on/off write\n");
      failures++;
    }
  }
  // Auxiliary type in 40F131; the request is a real one from the tank.
  {
    const auto req = hex("00F13100000000" "60401A0B1E132E12DB");
    AuxState st{};
    uint8_t out[64];
    size_t n = build_aux_reply(req.data(), req.size(), 0xF1, st, out, sizeof(out));
    check("31 thermostat", std::vector<uint8_t>(out, out + n), "40F1310000000000001A0B1E132E12E1");
    st.lan_adapter = true;
    n = build_aux_reply(req.data(), req.size(), 0xF1, st, out, sizeof(out));
    std::vector<uint8_t> lan(out, out + n);
    if (n != req.size() || lan[7] != 0xB4 || lan[8] != 0x10 || lan[9] != 0x1A || lan[3] != 0x00) {
      printf("FAIL dhw write: 31 lan adapter\n");
      failures++;
    }
    // LAN adapter at F0: the poll's 31/32 flags are repeated, 32 is a copy, 3E
    // repeats the first byte, a write sets its own flag.
    auto reply_lan = [&](const char *request, bool write) {
      auto r = hex(request);
      AuxState s2{};
      s2.lan_adapter = true;
      s2.wr_pending = write;
      s2.wr_type = 0x36;
      s2.wr_param = 0x0003;
      s2.wr_value = 520;
      std::vector<uint8_t> o(64);
      o.resize(build_aux_reply(r.data(), r.size(), 0xF0, s2, o.data(), o.size()));
      return o;
    };
    auto poll = reply_lan("00F03001010000060300000600010000133F", false);
    if (poll.size() != 18 || poll[3] != 0x01 || poll[4] != 0x01 || poll[5] != 0x00 || poll[8] != 0x00) {
      printf("FAIL lan 30\n");
      failures++;
    }
    auto poll_wr = reply_lan("00F0300000000000000000000000000000FF", true);
    if (poll_wr.size() != 18 || poll_wr[3] != 0x00 || poll_wr[8] != 0x01) {
      printf("FAIL lan 30 write\n");
      failures++;
    }
    auto r32 = reply_lan("00F0320102030405060708090A0B0C0D0E0F101112131415" "00", false);
    if (r32[3] != 0x01 || r32[4] != 0x02) {
      printf("FAIL lan 32\n");
      failures++;
    }
    auto r3e = reply_lan("00F03E01000102030405060708090A0B0C0D0E0F10111200", false);
    if (r3e[3] != 0x01 || r3e[4] != 0xFF || r3e[r3e.size() - 2] != 0xFF) {
      printf("FAIL lan 3E\n");
      failures++;
    }
  }
  // Without a write: nothing but padding, and no room temperature.
  check("idle 36", reply(0x36, 20, false, 0), "40F136FFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFF14");
  check("idle 30", reply(0x30, 14, false, 0), "40F1300101000000000000000000000000DD");
}

int main(int argc, char **argv) {
  const std::string dir = argc > 1 ? argv[1] : "fixtures";
  std::vector<std::vector<uint8_t>> pkts;
  std::ifstream f(dir + "/own-packets.hex");
  std::string line;
  while (std::getline(f, line))
    if (line.size() >= 6)
      pkts.push_back(hex(line));
  test_encode(pkts);
  test_replies((dir + "/madoka-pairs.txt").c_str());
  test_claim((dir + "/startup.txt").c_str());
  test_homehub();
  test_dhw_write();
  test_tx_boot();
  test_late_echo();
  if (failures) {
    printf("%d FAILURES\n", failures);
    return 1;
  }
  printf("all encoder/reply tests passed\n");
  return 0;
}
