#pragma once
// Decoded values from the indoor unit's replies (4000xx) and the MMI's pushes to
// the HomeHub (00F236). Pure C++, host-testable.
// Byte offsets are payload bytes after the 3-byte header. Sources: P1P2MQTT doc
// Daikin-protocol-EHYHBX08AAV3.md plus our own matches against
// ESPAltherma on an EHBX08E6V (docs/protocol.md). "EHBX" and "tank" below are that
// unit and a Multi+ DHW tank (CKHWS230).

#include <cstddef>
#include <cstdint>

namespace esphome {
namespace daikin_p1p2 {
namespace hbs {

enum ValueId : uint8_t {
  // 400010
  V_HEATING_ON,           // b0.0 heating active
  V_COOLING_ON,           // b0.1 cooling active (doc; not seen yet)
  V_MODE_COOLING,         // b2.1 cooling mode selected (doc); b2.0 = heating mode, stays 1 while off
  V_ROOM_HEATING_SETPOINT,  // b8 + b9/10
  V_ROOM_COOLING_SETPOINT,  // b6 + b7/10
  V_DEFROST,              // b17.1
  V_COMPRESSOR,           // b18.0
  V_BACKUP_HEATER_1,      // b18.1
  V_CIRCULATION_PUMP,     // b18.3 (doc; always on so far)
  V_BACKUP_HEATER_2,      // b18.5
  // 400010 DHW (verified on the Multi+ tank)
  V_DHW_ON,               // b3.0 (doc's b1.0 never changes on the tank)
  V_DHW_TANK_POWER,       // b2.7 (toggles together with b3.0)
  V_DHW_SETPOINT,         // b4 + b5/10 (45.0 on the EHBX = the sync's 36/0003)
  V_DHW_DISINFECTION,     // b11.0 disinfection run active (b11.1 pulses at the end)
  // 400011 (f8.8)
  V_LWT,                  // b0-1, after the backup heater (R2T)
  V_DHW,                  // b2-3 (-36.8 when no tank sensor is fitted)
  V_OUTDOOR,              // b4-5
  V_RWT,                  // b6-7 (R4T)
  V_LWT_BEFORE_BUH,       // b8-9 (R1T)
  V_REFRIGERANT,          // b10-11 (R3T)
  V_ROOM,                 // b12-13
  V_OUTDOOR_AVERAGED,     // b14-15 (doc: stabilized, not affected by defrost)
  // 400012
  V_DHW_ACTIVE,           // b12.7 unit heating the tank (doc's 400010 b19.2 never set)
  // 400013
  V_DHW_TARGET,           // b0, whole degrees: the temperature the unit heats the tank to
                          // (the setpoint, 60 during a disinfection run; EHBX: 45 = its setpoint)
  V_WATER_PRESSURE,       // b6 / 10, bar (tank: same range as ESPAltherma's water pressure)
  V_FLOW,                 // b8-9 BE / 10, l/min
  // 400014
  V_LWT_SETPOINT,         // b15 + b16/10 (whole degrees in practice)
  // 400015
  V_OUTDOOR_COIL,         // b2-3 f8.8 (outdoor heat exchanger mid-temp.)
  V_DHW_UPPER,            // b15-16 f8.8, tank only (20-byte reply): a tank sensor above
                          // 400011 b2-3, likely R8T (upper)
  // 400016: power/current pairs
  V_COMPRESSOR_POWER,     // b0 x 100 W (EHBX: ~0.75 x the F2 power 36/00A8)
  V_COMPRESSOR_CURRENT,   // b1, A
  V_BACKUP_HEATER_POWER,  // b2 x 100 W (EHBX steps 1.7 / 3.4 / 5.1 kW)
  V_BACKUP_HEATER_CURRENT,  // b3, A
  // 4000B8 subtype 00: energy consumed, kWh (3-byte BE)
  V_E_CONS_BUH_HEATING,   // b1-3
  V_E_CONS_BUH_DHW,       // b4-6
  V_E_CONS_COMP_HEATING,  // b7-9
  V_E_CONS_COMP_COOLING,  // b10-12
  V_E_CONS_COMP_DHW,      // b13-15
  V_E_CONS_TOTAL,         // b16-18
  // 4000B8 subtype 01: energy produced, kWh
  V_E_PROD_HEATING,       // b1-3
  V_E_PROD_COOLING,       // b4-6
  V_E_PROD_DHW,           // b7-9
  V_E_PROD_TOTAL,         // b10-12
  // 00F236: the MMI's pushes to the HomeHub (F2), so only with homehub.yaml.
  // Sent when they change, about every 4 min; each an average over that time
  // (matched against 4000B8 and ESPAltherma).
  V_ELECTRICAL_POWER,     // 36/00A8, W
  V_HEAT_OUTPUT,          // 36/00A9, W
  V_COUNT,
};

struct Value {
  ValueId id;
  float value;  // binary values: 0 / 1
};

// ---- DHW setpoint write (36/0003, opt-in: dhw_writes) ----
constexpr int32_t DHW_SETPOINT_MIN_X10 = 300;
constexpr int32_t DHW_SETPOINT_MAX_X10 = 520;
// Daily cap, on top of the normal write budget. Counted in RAM: a reboot resets it.
constexpr uint8_t DHW_WRITES_PER_DAY = 12;

// Whole degrees within the range above.
bool dhw_setpoint_allowed(int32_t value_x10);
// The DHW setpoint the MMI sends to the indoor unit: 000010 byte 18, whole °C.
// Returns °C x 10, or -1 if this is not such a packet (header + payload + CRC).
int32_t dhw_setpoint_from_request(const uint8_t *data, size_t len);
// DHW on/off as the MMI asks for it: 000010 byte 2 bit 0 (bit 2 is set for a
// cycle or two with every change). Returns 0, 1, or -1 for any other packet.
int dhw_on_from_request(const uint8_t *data, size_t len);

// Decodes one packet (header + payload + CRC, CRC already checked). Returns the
// number of values written to out.
size_t decode_values(const uint8_t *data, size_t len, Value *out, size_t max);

}  // namespace hbs
}  // namespace daikin_p1p2
}  // namespace esphome
