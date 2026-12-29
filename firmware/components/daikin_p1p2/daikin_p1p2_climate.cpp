#include "daikin_p1p2_climate.h"

#include <cmath>

#include "esphome/core/log.h"

namespace esphome {
namespace daikin_p1p2 {

static const char *const TAG = "daikin_p1p2.climate";

void DaikinP1P2Climate::setup() {
  this->mode = climate::CLIMATE_MODE_OFF;
  this->action = climate::CLIMATE_ACTION_OFF;
  this->parent_->set_climate(this);
}

void DaikinP1P2Climate::dump_config() { LOG_CLIMATE("", "Daikin P1/P2 room thermostat", this); }

climate::ClimateTraits DaikinP1P2Climate::traits() {
  climate::ClimateTraits t;
  t.add_feature_flags(climate::CLIMATE_SUPPORTS_CURRENT_TEMPERATURE | climate::CLIMATE_SUPPORTS_ACTION);
  t.add_supported_mode(climate::CLIMATE_MODE_OFF);
  t.add_supported_mode(climate::CLIMATE_MODE_HEAT);
  t.add_supported_mode(climate::CLIMATE_MODE_COOL);
  // Write whitelist: heating 12.0–30.0, cooling 15.0–35.0 (checked per mode).
  t.set_visual_min_temperature(12.0f);
  t.set_visual_max_temperature(35.0f);
  t.set_visual_target_temperature_step(0.5f);
  t.set_visual_current_temperature_step(0.1f);
  return t;
}

static bool same(float a, float b) { return a == b || (std::isnan(a) && std::isnan(b)); }

void DaikinP1P2Climate::on_unit_state(const UnitState &u) {
  const UnitState &o = this->unit_;
  const bool changed = !this->have_unit_ || !same(u.room, o.room) || !same(u.heat_setpoint, o.heat_setpoint) ||
                       !same(u.cool_setpoint, o.cool_setpoint) || u.heating_on != o.heating_on ||
                       u.cooling_on != o.cooling_on || u.mode_cooling != o.mode_cooling ||
                       u.compressor != o.compressor || u.defrost != o.defrost;
  this->unit_ = u;
  this->have_unit_ = true;
  if (changed && !this->parent_->climate_change_pending())
    this->resync();
}

void DaikinP1P2Climate::resync() {
  if (!this->have_unit_)
    return;
  const UnitState &u = this->unit_;
  // Room temperature with 0.1 °C resolution (the bus carries f8.8).
  this->current_temperature = std::round(u.room * 10.0f) / 10.0f;
  this->mode = u.heating_on   ? climate::CLIMATE_MODE_HEAT
               : u.cooling_on ? climate::CLIMATE_MODE_COOL
                              : climate::CLIMATE_MODE_OFF;
  // While off: the setpoint of the selected mode.
  const bool cooling = u.cooling_on || (!u.heating_on && u.mode_cooling);
  this->target_temperature = cooling ? u.cool_setpoint : u.heat_setpoint;
  if (!u.on())
    this->action = climate::CLIMATE_ACTION_OFF;
  else if (u.defrost)
    this->action = climate::CLIMATE_ACTION_DEFROSTING;
  else if (u.compressor)
    this->action = u.cooling_on ? climate::CLIMATE_ACTION_COOLING : climate::CLIMATE_ACTION_HEATING;
  else
    this->action = climate::CLIMATE_ACTION_IDLE;
  this->publish_state();
}

void DaikinP1P2Climate::control(const climate::ClimateCall &call) {
  bool accepted = false;
  climate::ClimateMode new_mode = this->mode;
  if (call.get_mode().has_value()) {
    const climate::ClimateMode m = *call.get_mode();
    const uint8_t code = m == climate::CLIMATE_MODE_HEAT ? 1 : m == climate::CLIMATE_MODE_COOL ? 2 : 0;
    if ((code != 0 || m == climate::CLIMATE_MODE_OFF) && this->parent_->request_mode(code)) {
      new_mode = m;
      this->mode = m;
      // Show the setpoint that belongs to the new mode.
      const UnitState &u = this->unit_;
      if (m == climate::CLIMATE_MODE_HEAT)
        this->target_temperature = u.heat_setpoint;
      else if (m == climate::CLIMATE_MODE_COOL)
        this->target_temperature = u.cool_setpoint;
      accepted = true;
    }
  }
  if (call.get_target_temperature().has_value()) {
    const float t = *call.get_target_temperature();
    const bool cooling = new_mode == climate::CLIMATE_MODE_COOL ||
                         (new_mode == climate::CLIMATE_MODE_OFF && this->unit_.mode_cooling);
    if (this->parent_->request_setpoint(t, cooling)) {
      this->target_temperature = t;  // optimistic until the unit confirms
      accepted = true;
    }
  }
  if (accepted)
    this->publish_state();
  else
    this->resync();  // refused (no transmission, out of range): show the unit's values
}

}  // namespace daikin_p1p2
}  // namespace esphome
