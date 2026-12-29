// Host-side test for hbs_values: decodes real packets captured on an EHBX08E6V
// and a Multi+ tank, and checks every value against what we know (ESPAltherma at the
// same moment, the defrost event, field settings, B8 sums).
#include <cmath>
#include <cstdio>
#include <sstream>
#include <string>
#include <vector>
#include "../components/daikin_p1p2/hbs_decoder.h"
#include "../components/daikin_p1p2/hbs_values.h"
#include "../components/daikin_p1p2/room_source.h"

using namespace esphome::daikin_p1p2::hbs;

static int failures = 0;

static std::vector<uint8_t> hex(const char *s) {
  std::vector<uint8_t> v;
  std::istringstream in(s);
  std::string b;
  while (in >> b)
    v.push_back(uint8_t(std::stoul(b, nullptr, 16)));
  return v;
}

struct Expect {
  ValueId id;
  float value;
};

static void check(const char *name, const char *pkt, std::vector<Expect> want, size_t want_count) {
  auto d = hex(pkt);
  if (crc8(d.data(), d.size() - 1) != d.back()) {
    printf("FAIL %s: bad CRC in fixture\n", name);
    failures++;
    return;
  }
  Value vals[32];
  size_t n = decode_values(d.data(), d.size(), vals, 32);
  if (n != want_count) {
    printf("FAIL %s: %zu values, want %zu\n", name, n, want_count);
    failures++;
  }
  for (auto &w : want) {
    bool found = false;
    for (size_t i = 0; i < n; i++) {
      if (vals[i].id != w.id)
        continue;
      found = true;
      if (std::fabs(vals[i].value - w.value) > 0.01f) {
        printf("FAIL %s: value %d = %.3f, want %.3f\n", name, int(w.id), vals[i].value, w.value);
        failures++;
      }
    }
    if (!found) {
      printf("FAIL %s: value %d missing\n", name, int(w.id));
      failures++;
    }
  }
}

static void expect(const char *name, bool ok) {
  if (!ok) {
    printf("FAIL %s\n", name);
    failures++;
  }
}

static void test_dhw_setpoint() {
  expect("dhw 30", dhw_setpoint_allowed(300));
  expect("dhw 52", dhw_setpoint_allowed(520));
  expect("dhw 29", !dhw_setpoint_allowed(290));
  expect("dhw 53", !dhw_setpoint_allowed(530));
  expect("dhw 40.5", !dhw_setpoint_allowed(405));
  expect("dhw negative", !dhw_setpoint_allowed(-10));
  // The Multi+ tank's 000010 payload (idle, setpoint 35), CRC not checked here.
  uint8_t d[] = {0x00, 0x00, 0x10, 0x00, 0x01, 0x01, 0x00, 0x00, 0x00, 0x00, 0x14, 0x00,
                 0x00, 0x00, 0x00, 0x08, 0x20, 0x00, 0x14, 0x00, 0x40, 0x23, 0x00, 0x00};
  expect("000010 35", dhw_setpoint_from_request(d, sizeof(d)) == 350);
  d[21] = 0x34;
  expect("000010 52", dhw_setpoint_from_request(d, sizeof(d)) == 520);
  expect("000010 short", dhw_setpoint_from_request(d, 22) == -1);
  // On/off: real values around an off/on: b2 01 = on, 04 = going off,
  // 00 = off, 05 = going on.
  const uint8_t cases[][2] = {{0x01, 1}, {0x04, 0}, {0x00, 0}, {0x05, 1}};
  for (const auto &c : cases) {
    d[5] = c[0];
    expect("000010 dhw on/off", dhw_on_from_request(d, sizeof(d)) == c[1]);
  }
  d[5] = 0x01;
  d[0] = 0x40;
  expect("400010 is not a request", dhw_setpoint_from_request(d, sizeof(d)) == -1);
}

int main() {
  test_dhw_setpoint();
  // Defrost with backup heater step 2: byte 17 = 02, byte 18 = 2B.
  check("400010 defrost", "40 00 10 01 80 21 00 2D 00 18 05 14 00 1A 00 00 00 00 00 00 02 2B 00 C6",
        {{V_HEATING_ON, 1},
         {V_ROOM_COOLING_SETPOINT, 24.5f},
         {V_ROOM_HEATING_SETPOINT, 20.0f},
         {V_DEFROST, 1},
         {V_COMPRESSOR, 1},
         {V_BACKUP_HEATER_1, 1},
         {V_CIRCULATION_PUMP, 1},
         {V_BACKUP_HEATER_2, 1},
         {V_DHW_ON, 0},
         {V_DHW_TANK_POWER, 0},
         {V_DHW_SETPOINT, 45.0f},
         {V_COOLING_ON, 0},
         {V_MODE_COOLING, 0}},
        14);
  check("400010 normal", "40 00 10 01 80 21 00 2D 00 18 05 14 00 1A 00 00 00 00 00 00 00 09 00 25",
        {{V_DEFROST, 0}, {V_COMPRESSOR, 1}, {V_BACKUP_HEATER_1, 0}, {V_CIRCULATION_PUMP, 1}, {V_BACKUP_HEATER_2, 0}},
        14);
  // Multi+ tank, DHW cycle on the electric heater: setpoint 52.
  check("400010 tank", "40 00 10 00 00 81 01 34 00 14 00 14 00 1A 00 00 00 00 00 00 40 0A 00 D2",
        {{V_DHW_ON, 1},
         {V_DHW_TANK_POWER, 1},
         {V_DHW_SETPOINT, 52.0f},
         {V_COMPRESSOR, 0},
         {V_BACKUP_HEATER_1, 1},
         {V_CIRCULATION_PUMP, 1},
         {V_DHW_DISINFECTION, 0}},
        14);
  // Multi+ tank during its disinfection run: b11 = 01, heater on,
  // setpoint still 35; 400013 b0 = 3C (60).
  check("400010 tank disinfection", "40 00 10 00 00 81 01 23 00 14 00 14 00 1A 01 00 00 00 00 00 40 0A 00 A8",
        {{V_DHW_DISINFECTION, 1}, {V_DHW_SETPOINT, 35.0f}, {V_BACKUP_HEATER_1, 1}}, 14);
  check("400013 tank disinfection", "40 00 13 3C 00 0E 50 80 80 0C 80 00 AE 44 01 FF FF 00 00 20 00 00 00 31",
        {{V_DHW_TARGET, 60.0f}, {V_WATER_PRESSURE, 1.2f}}, 3);
  check("400012 tank", "40 00 12 40 00 00 00 00 00 00 00 FE 80 00 7F 81 04 00 00 00 00 00 00 E2",
        {{V_DHW_ACTIVE, 1}}, 1);
  check("400011", "40 00 11 1A E4 DB 1C 04 80 17 BC 1A BC 19 B4 14 9A 04 81 00 00 00 00 F5",
        {{V_LWT, 26.89f},
         {V_DHW, -36.89f},
         {V_OUTDOOR, 4.5f},
         {V_RWT, 23.73f},
         {V_LWT_BEFORE_BUH, 26.73f},
         {V_REFRIGERANT, 25.70f},
         {V_ROOM, 20.60f},
         {V_OUTDOOR_AVERAGED, 4.50f}},
        8);
  check("400013", "40 00 13 2D 00 08 50 80 80 0D 80 00 77 02 23 FF FF 00 00 10", {{V_FLOW, 11.9f}, {V_WATER_PRESSURE, 1.3f}, {V_DHW_TARGET, 45.0f}}, 3);
  // Multi+ tank, pump running.
  check("400013 tank", "40 00 13 34 00 0E 50 80 80 0B 80 00 B0 44 01 FF FF 00 00 20 00 00 00 BF",
        {{V_FLOW, 17.6f}, {V_WATER_PRESSURE, 1.1f}, {V_DHW_TARGET, 52.0f}}, 3);
  check("400014", "40 00 14 19 00 14 00 19 00 14 00 00 00 00 00 00 00 00 1B 00 2A 00 C6", {{V_LWT_SETPOINT, 27.0f}}, 1);
  check("400015", "40 00 15 00 00 FF 80 00 00 18 00 00 C7", {{V_OUTDOOR_COIL, -0.5f}}, 1);
  check("400015 tank", "40 00 15 00 00 03 80 00 00 19 00 01 00 7D 1F 08 C8 C8 32 28 2F D4 00 58",
        {{V_OUTDOOR_COIL, 3.5f}, {V_DHW_UPPER, 50.16f}}, 2);
  // Backup heater steps 1+2: 0x34 = 5.2 kW, 0x18 = 24 A (meter: 5.65 kW).
  check("400016", "40 00 16 01 00 34 18 00 00 88 00 00 1D",
        {{V_COMPRESSOR_POWER, 100}, {V_COMPRESSOR_CURRENT, 0}, {V_BACKUP_HEATER_POWER, 5200}, {V_BACKUP_HEATER_CURRENT, 24}},
        4);
  // Multi+ tank, compressor at 44 rps (ESPAltherma INV primary 7.5 A).
  check("400016 tank", "40 00 16 10 07 00 00 00 00 00 8F 00 00 00 00 00 00 00 00 00 00 00 00 8C",
        {{V_COMPRESSOR_POWER, 1600}, {V_COMPRESSOR_CURRENT, 7}, {V_BACKUP_HEATER_POWER, 0}, {V_BACKUP_HEATER_CURRENT, 0}},
        4);
  check("4000B8 consumed",
        "40 00 B8 00 00 00 C3 00 00 00 00 08 B5 00 00 49 00 00 00 00 09 C2 61",
        {{V_E_CONS_BUH_HEATING, 195},
         {V_E_CONS_BUH_DHW, 0},
         {V_E_CONS_COMP_HEATING, 2229},
         {V_E_CONS_COMP_COOLING, 73},
         {V_E_CONS_COMP_DHW, 0},
         {V_E_CONS_TOTAL, 2498}},
        6);
  check("4000B8 produced", "40 00 B8 01 00 25 01 00 01 3D 00 00 00 00 26 3E B8",
        {{V_E_PROD_HEATING, 9473}, {V_E_PROD_COOLING, 317}, {V_E_PROD_DHW, 0}, {V_E_PROD_TOTAL, 9790}}, 4);
  check("4000B8 subtype 05 (zeros)",
        "40 00 B8 05 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 29", {}, 0);
  // Requests from the MMI (00xxxx) are not decoded.
  check("000010 ignored", "00 00 10 01 81 00 00 00 00 00 14 00 00 00 00 08 00 00 18 05 00 2D 00 E6", {}, 0);

  // MMI -> HomeHub pushes (00F236), only the changed parameters per packet.
  // 14:06:23: 00A8 = 423 W electrical, 00A9 = 2516 W heat.
  check("00F236 power + heat", "00 F2 36 A8 00 A7 01 A9 00 D4 09 FF FF FF FF FF FF FF FF FF FF FF FF 17",
        {{V_ELECTRICAL_POWER, 423}, {V_HEAT_OUTPUT, 2516}}, 2);
  // 19:44:18: heat alone, between 0014 (return water) and 00AB (not decoded).
  check("00F236 heat only", "00 F2 36 14 00 D5 00 A9 00 7C 02 AB 00 AE 00 FF FF FF FF FF FF FF FF 03",
        {{V_HEAT_OUTPUT, 636}}, 1);
  // 14:06:18, the MMI's resync of F2: both 0 for a few seconds.
  check("00F236 resync", "00 F2 36 A5 00 00 00 A6 00 E8 03 A7 00 00 00 A8 00 00 00 A9 00 00 00 0E",
        {{V_ELECTRICAL_POWER, 0}, {V_HEAT_OUTPUT, 0}}, 2);
  // Our own HomeHub reply is not decoded.
  check("40F236 ignored", "40 F2 36 FF FF FF FF FF FF FF FF FF FF FF FF FF FF FF FF FF FF FF FF A9", {}, 0);

  // Room temperature source selection: CO2 monitor first, Airzone second.
  {
    RoomSource src[2];
    src[0].max_age_ms = 30 * 60000;  // CO2 monitor updates every few minutes
    src[1].offset = 0.2f;            // Airzone: no age limit (changes rarely)
    float v = 0;
    auto expect = [&](const char *what, uint32_t now, bool link, int want_idx, float want_v) {
      int idx = select_room_source(src, 2, now, link, &v);
      if (idx != want_idx || (idx >= 0 && std::fabs(v - want_v) > 0.001f)) {
        printf("FAIL room source %s: index %d value %.2f, want %d %.2f\n", what, idx, v, want_idx, want_v);
        failures++;
      }
    };
    expect("nothing yet", 1000, true, -1, 0);
    src[1].value = 19.9f;
    src[1].updated_ms = 1000;
    expect("only Airzone", 2000, true, 1, 20.1f);
    src[0].value = 19.5f;
    src[0].updated_ms = 3000;
    expect("CO2 preferred", 4000, true, 0, 19.5f);
    expect("CO2 too old", 3000 + 31 * 60000, true, 1, 20.1f);
    expect("Airzone has no age limit", 1000 + 600 * 60000, true, 1, 20.1f);
    src[0].updated_ms = 3000 + 31 * 60000;
    src[1].value = NAN;  // Airzone unavailable in HA
    expect("Airzone unavailable", 3000 + 32 * 60000, true, 0, 19.5f);
    src[0].value = NAN;
    expect("both unavailable", 3000 + 32 * 60000, true, -1, 0);
    src[0].value = 19.5f;
    expect("HA link down", 3000 + 32 * 60000, false, -1, 0);
  }

  // Glitch guard, replaying a real sensor restart:
  // 19.59 at 17:26:40, 0.0 at 17:27:05, 22.84 at 17:27:08, 22.77, 21.73, ...,
  // 19.7 at 18:27. Airzone 19.9 with offset -0.3 throughout.
  {
    RoomSource src[2];
    src[0].max_age_ms = 30 * 60000;
    src[1].offset = -0.3f;
    const uint32_t t0 = 1000;  // 17:26:40
    float v = 0;
    auto expect = [&](const char *what, uint32_t now, int want_idx, float want_v) {
      int idx = select_room_source(src, 2, now, true, &v);
      if (idx != want_idx || (idx >= 0 && std::fabs(v - want_v) > 0.001f)) {
        printf("FAIL glitch guard %s: index %d value %.2f, want %d %.2f\n", what, idx, v, want_idx, want_v);
        failures++;
      }
    };
    auto reading = [&](int i, float x, uint32_t now, RoomReading want) {
      RoomReading r = room_source_update(src[i], x, now);
      if (r != want) {
        printf("FAIL glitch guard reading %.2f: result %d, want %d\n", x, int(r), int(want));
        failures++;
      }
    };
    reading(1, 19.9f, t0, RoomReading::OK);
    reading(0, 19.59f, t0, RoomReading::OK);
    expect("before", t0, 0, 19.59f);
    reading(0, 0.0f, t0 + 25000, RoomReading::IMPLAUSIBLE);  // 17:27:05
    expect("0.0 not used", t0 + 25000, 1, 19.6f);
    const uint32_t tj = t0 + 28000;  // 17:27:08
    reading(0, 22.84f, tj, RoomReading::JUMP);
    expect("22.84 not used", tj, 1, 19.6f);
    reading(0, 22.77f, tj + 18000, RoomReading::OK);
    reading(0, 21.73f, tj + 48000, RoomReading::OK);  // -1.04 in 30 s: decay, not a jump
    reading(0, 21.13f, tj + 78000, RoomReading::OK);
    reading(0, 20.5f, tj + 13 * 60000, RoomReading::OK);
    reading(0, 20.03f, tj + 34 * 60000, RoomReading::OK);
    expect("still on hold after 34 min", tj + 34 * 60000, 1, 19.6f);
    reading(0, 19.7f, tj + 60 * 60000 - 5000, RoomReading::OK);
    expect("still on hold at 59:55", tj + 60 * 60000 - 5000, 1, 19.6f);
    expect("back after 60 min", tj + 60 * 60000, 0, 19.7f);
    // Unavailable and back with the same value (e.g. an HA restart): no hold.
    reading(0, NAN, tj + 61 * 60000, RoomReading::UNAVAILABLE);
    expect("unavailable", tj + 61 * 60000, 1, 19.6f);
    reading(0, 19.8f, tj + 62 * 60000, RoomReading::OK);
    expect("back after unavailable", tj + 62 * 60000, 0, 19.8f);
    // Unavailable and back far off (restart without a 0.0): hold.
    reading(0, NAN, tj + 63 * 60000, RoomReading::UNAVAILABLE);
    reading(0, 22.5f, tj + 64 * 60000, RoomReading::JUMP);
    expect("jump after unavailable", tj + 64 * 60000, 1, 19.6f);
    reading(0, 22.4f, tj + 64 * 60000 + ROOM_HOLDOFF_MS - 30000, RoomReading::OK);
    expect("hold over", tj + 64 * 60000 + ROOM_HOLDOFF_MS, 0, 22.4f);
    // Hold across a millis() wrap (no max_age).
    RoomSource w[1];
    const uint32_t tw = 0xFFFF0000u;
    room_source_update(w[0], 20.0f, tw);
    room_source_update(w[0], 25.0f, tw + 1000);  // jump: held until after the wrap
    float wv = 0;
    if (select_room_source(w, 1, tw + 2000, true, &wv) != -1 || select_room_source(w, 1, tw + 1000 + ROOM_HOLDOFF_MS - 1, true, &wv) != -1 ||
        select_room_source(w, 1, tw + 1000 + ROOM_HOLDOFF_MS, true, &wv) != 0) {
      printf("FAIL glitch guard: hold across the millis() wrap\n");
      failures++;
    }
  }

  // Setpoint-following fallback (heat 20.0 / cool 24.5, [9-0C] = 1.0).
  {
    struct {
      bool cool, on, comp;
      float want;
    } cases[] = {
        {false, true, false, 19.0f},  // heating idle: well below the switch-on point
        {false, true, true, 19.5f},   // heating running: below the switch-off point
        {false, false, false, 20.0f}, // off: setpoint
        {true, true, false, 23.5f},   // cooling: below the cooling switch-off point, so it stops
        {true, true, true, 23.5f},
        {true, false, false, 24.5f},
    };
    for (auto &c : cases) {
      float v = fallback_room_temperature(20.0f, 24.5f, c.cool, c.on, c.comp, 1.0f, 0.5f);
      if (std::fabs(v - c.want) > 0.001f) {
        printf("FAIL fallback cool %d on %d comp %d: %.2f, want %.2f\n", c.cool, c.on, c.comp, v, c.want);
        failures++;
      }
    }
    if (!std::isnan(fallback_room_temperature(NAN, 24.5f, false, true, true, 1.0f, 0.5f))) {
      printf("FAIL fallback without a setpoint must be NaN\n");
      failures++;
    }
  }
  // Cooling bits on a synthetic 400010 (byte 0 = 02 cooling active, byte 2 = 22 main zone + cooling mode).
  {
    auto d = hex("40 00 10 02 80 22 00 2D 00 18 05 14 00 1A 00 00 00 00 00 00 00 09 00 00");
    d.back() = crc8(d.data(), d.size() - 1);
    Value vals[32];
    size_t n = decode_values(d.data(), d.size(), vals, 32);
    int seen = 0;
    for (size_t i = 0; i < n; i++) {
      if (vals[i].id == V_HEATING_ON && vals[i].value == 0) seen++;
      if (vals[i].id == V_COOLING_ON && vals[i].value == 1) seen++;
      if (vals[i].id == V_MODE_COOLING && vals[i].value == 1) seen++;
    }
    if (seen != 3) {
      printf("FAIL cooling bits: %d of 3\n", seen);
      failures++;
    }
  }

  if (failures) {
    printf("%d value test failures\n", failures);
    return 1;
  }
  printf("values: all decoded values match; room source selection and fallback OK\n");
  return 0;
}
