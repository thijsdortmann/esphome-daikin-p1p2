#pragma once
// Room temperature source selection for the Madoka emulation: an ordered list
// of sources, the first usable one wins. Pure C++, host-testable.
//
// A source is usable when it has a value (Home Assistant sends NaN for
// unavailable/unknown), the link to Home Assistant is up (`link_ok`), and,
// if `max_age_ms` is set, its last update is recent enough. Home Assistant only
// pushes changes, so a slow but healthy sensor can go hours without an update:
// leave max_age_ms at 0 for those.
//
// Glitch guard: a reading outside ROOM_MIN/MAX_PLAUSIBLE, or more than
// ROOM_MAX_JUMP away from the source's previous reading, puts that source on
// hold for ROOM_HOLDOFF_MS (each new glitch restarts it); the next source is
// used meanwhile. Unavailable (NaN) is not a glitch: the reading after it is
// compared with the last one before it.

#include <cmath>
#include <cstddef>
#include <cstdint>

namespace esphome {
namespace daikin_p1p2 {
namespace hbs {

// Seen in practice: a sensor restarted, reported 0.0, then read 3.3 °C high and
// took about an hour to settle; passing that on stopped the heating.
static constexpr float ROOM_MIN_PLAUSIBLE = 5.0f;
static constexpr float ROOM_MAX_PLAUSIBLE = 35.0f;
static constexpr float ROOM_MAX_JUMP = 1.5f;
static constexpr uint32_t ROOM_HOLDOFF_MS = 60u * 60u * 1000u;

struct RoomSource {
  float value{NAN};        // last reading; NaN = unavailable or implausible
  uint32_t updated_ms{0};
  float offset{0.0f};      // added to this source's value
  uint32_t max_age_ms{0};  // 0 = no age limit
  float last_plausible{NAN};  // for the jump check; kept while unavailable
  bool held{false};           // on hold after a glitch, until held_until_ms
  uint32_t held_until_ms{0};
};

enum class RoomReading : uint8_t { OK, UNAVAILABLE, IMPLAUSIBLE, JUMP };

// A new reading from Home Assistant (NaN = unavailable/unknown).
inline RoomReading room_source_update(RoomSource &s, float x, uint32_t now_ms) {
  s.updated_ms = now_ms;
  if (std::isnan(x)) {
    s.value = NAN;
    return RoomReading::UNAVAILABLE;
  }
  RoomReading r = RoomReading::OK;
  if (x < ROOM_MIN_PLAUSIBLE || x > ROOM_MAX_PLAUSIBLE) {
    r = RoomReading::IMPLAUSIBLE;
    s.value = NAN;
  } else {
    if (!std::isnan(s.last_plausible) && std::fabs(x - s.last_plausible) > ROOM_MAX_JUMP)
      r = RoomReading::JUMP;
    s.last_plausible = x;
    s.value = x;
  }
  if (r != RoomReading::OK) {
    s.held = true;
    s.held_until_ms = now_ms + ROOM_HOLDOFF_MS;
  }
  return r;
}

// Returns the index of the first usable source (its value + offset in *out), or
// -1 if none is usable. Clears holds that have run out.
inline int select_room_source(RoomSource *s, size_t n, uint32_t now_ms, bool link_ok, float *out) {
  for (size_t i = 0; i < n; i++)
    if (s[i].held && int32_t(now_ms - s[i].held_until_ms) >= 0)
      s[i].held = false;
  if (!link_ok)
    return -1;
  for (size_t i = 0; i < n; i++) {
    if (std::isnan(s[i].value) || s[i].held)
      continue;
    if (s[i].max_age_ms != 0 && now_ms - s[i].updated_ms > s[i].max_age_ms)
      continue;
    *out = s[i].value + s[i].offset;
    return int(i);
  }
  return -1;
}

// Fallback when no source is usable, following the indoor unit's own state
// (400010): the room temperature the unit should "see".
// Heating mode:
//   compressor off: setpoint - idle_below (below the switch-on point
//                   setpoint - [9-0C]/2, so the unit starts)
//   compressor on:  setpoint - running_below (still below the switch-off
//                   point setpoint + [9-0C]/2, so it keeps running with
//                   little extra modulation)
// Cooling mode: cooling setpoint - idle_below, below the cooling switch-off
//   point, so cooling stops: without a room reading, no cooling is the safe
//   side (floor cooling and condensation).
// Climate control off: the setpoint (nothing to drive).
// Returns NaN when the needed setpoint is not known yet.
inline float fallback_room_temperature(float heat_setpoint, float cool_setpoint, bool cooling_mode, bool on,
                                       bool compressor_on, float idle_below, float running_below) {
  const float sp = cooling_mode ? cool_setpoint : heat_setpoint;
  if (std::isnan(sp))
    return NAN;
  if (!on)
    return sp;
  if (cooling_mode)
    return sp - idle_below;
  return sp - (compressor_on ? running_below : idle_below);
}

}  // namespace hbs
}  // namespace daikin_p1p2
}  // namespace esphome
