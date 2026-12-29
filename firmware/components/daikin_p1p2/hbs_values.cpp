#include "hbs_values.h"

namespace esphome {
namespace daikin_p1p2 {
namespace hbs {

bool dhw_setpoint_allowed(int32_t value_x10) {
  return value_x10 >= DHW_SETPOINT_MIN_X10 && value_x10 <= DHW_SETPOINT_MAX_X10 && value_x10 % 10 == 0;
}

int32_t dhw_setpoint_from_request(const uint8_t *data, size_t len) {
  if (len < 3 + 19 + 1 || data[0] != 0x00 || data[1] != 0x00 || data[2] != 0x10)
    return -1;
  return int32_t(data[3 + 18]) * 10;
}

int dhw_on_from_request(const uint8_t *data, size_t len) {
  if (len < 3 + 19 + 1 || data[0] != 0x00 || data[1] != 0x00 || data[2] != 0x10)
    return -1;
  return data[3 + 2] & 1;
}

size_t decode_values(const uint8_t *data, size_t len, Value *out, size_t max) {
  if (len < 4)
    return 0;
  const uint8_t *pl = data + 3;
  const size_t n = len - 4;  // payload without header and CRC
  size_t k = 0;
  auto put = [&](ValueId id, float v) {
    if (k < max)
      out[k++] = Value{id, v};
  };

  // MMI -> HomeHub: <param LE, value LE> tuples, FF-padded.
  if (data[0] == 0x00 && data[1] == 0xF2 && data[2] == 0x36) {
    for (size_t i = 0; i + 4 <= n; i += 4) {
      const uint16_t param = uint16_t(pl[i + 1]) << 8 | pl[i];
      if (param == 0xFFFF)
        break;
      const float v = float(uint16_t(pl[i + 3]) << 8 | pl[i + 2]);
      if (param == 0x00A8)
        put(V_ELECTRICAL_POWER, v);
      else if (param == 0x00A9)
        put(V_HEAT_OUTPUT, v);
    }
    return k;
  }
  if (data[0] != 0x40 || data[1] != 0x00)
    return 0;
  auto f88 = [&](size_t i) { return float(int16_t(uint16_t(pl[i]) << 8 | pl[i + 1])) / 256.0f; };
  auto dec = [&](size_t i) { return float(int8_t(pl[i])) + float(pl[i + 1]) / 10.0f; };
  auto bit = [&](size_t i, int b) { return float((pl[i] >> b) & 1); };
  auto u24 = [&](size_t i) { return float(uint32_t(pl[i]) << 16 | uint32_t(pl[i + 1]) << 8 | pl[i + 2]); };

  switch (data[2]) {
    case 0x10:
      if (n < 19)
        break;
      put(V_HEATING_ON, bit(0, 0));
      put(V_COOLING_ON, bit(0, 1));
      put(V_MODE_COOLING, bit(2, 1));
      put(V_ROOM_COOLING_SETPOINT, dec(6));
      put(V_ROOM_HEATING_SETPOINT, dec(8));
      put(V_DEFROST, bit(17, 1));
      put(V_COMPRESSOR, bit(18, 0));
      put(V_BACKUP_HEATER_1, bit(18, 1));
      put(V_CIRCULATION_PUMP, bit(18, 3));
      put(V_BACKUP_HEATER_2, bit(18, 5));
      put(V_DHW_ON, bit(3, 0));
      put(V_DHW_TANK_POWER, bit(2, 7));
      put(V_DHW_SETPOINT, dec(4));
      put(V_DHW_DISINFECTION, bit(11, 0));
      break;
    case 0x11:
      if (n < 16)
        break;
      put(V_LWT, f88(0));
      put(V_DHW, f88(2));
      put(V_OUTDOOR, f88(4));
      put(V_RWT, f88(6));
      put(V_LWT_BEFORE_BUH, f88(8));
      put(V_REFRIGERANT, f88(10));
      put(V_ROOM, f88(12));
      put(V_OUTDOOR_AVERAGED, f88(14));
      break;
    case 0x12:
      if (n >= 13)
        put(V_DHW_ACTIVE, bit(12, 7));
      break;
    case 0x13:
      if (n >= 1)
        put(V_DHW_TARGET, float(pl[0]));
      if (n >= 7)
        put(V_WATER_PRESSURE, float(pl[6]) / 10.0f);
      if (n >= 10)
        put(V_FLOW, float(uint16_t(pl[8]) << 8 | pl[9]) / 10.0f);
      break;
    case 0x14:
      if (n >= 17)
        put(V_LWT_SETPOINT, dec(15));
      break;
    case 0x15:
      if (n >= 4)
        put(V_OUTDOOR_COIL, f88(2));
      if (n >= 17)
        put(V_DHW_UPPER, f88(15));
      break;
    case 0x16:
      if (n >= 4) {
        put(V_COMPRESSOR_POWER, float(pl[0]) * 100.0f);
        put(V_COMPRESSOR_CURRENT, float(pl[1]));
        put(V_BACKUP_HEATER_POWER, float(pl[2]) * 100.0f);
        put(V_BACKUP_HEATER_CURRENT, float(pl[3]));
      }
      break;
    case 0xB8:
      // A reply that is all zeros after the subtype byte is not a counter reading
      // (seen with subtype 05); skip it so total_increasing sensors never drop to 0.
      if (n >= 19 && pl[0] == 0x00) {
        if (u24(16) == 0)
          break;
        put(V_E_CONS_BUH_HEATING, u24(1));
        put(V_E_CONS_BUH_DHW, u24(4));
        put(V_E_CONS_COMP_HEATING, u24(7));
        put(V_E_CONS_COMP_COOLING, u24(10));
        put(V_E_CONS_COMP_DHW, u24(13));
        put(V_E_CONS_TOTAL, u24(16));
      } else if (n >= 13 && pl[0] == 0x01) {
        if (u24(10) == 0)
          break;
        put(V_E_PROD_HEATING, u24(1));
        put(V_E_PROD_COOLING, u24(4));
        put(V_E_PROD_DHW, u24(7));
        put(V_E_PROD_TOTAL, u24(10));
      }
      break;
    default:
      break;
  }
  return k;
}

}  // namespace hbs
}  // namespace daikin_p1p2
}  // namespace esphome
