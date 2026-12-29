#pragma once
// Climate entity for the room thermostat role: shows what the indoor unit uses
// (room temperature, heating or cooling setpoint, mode, compressor/defrost)
// and, with transmission at F1, changes them through the parent's
// rate-limited parameter writes: setpoint 36/0000 (heat) or 36/0001 (cool),
// on/off 35/0031, heating/cooling mode 3A/004E.

#include "esphome/components/climate/climate.h"
#include "esphome/core/component.h"

#include "daikin_p1p2.h"

namespace esphome {
namespace daikin_p1p2 {

class DaikinP1P2Climate : public climate::Climate, public Component {
 public:
  void set_parent(DaikinP1P2 *p) { this->parent_ = p; }
  void setup() override;
  void dump_config() override;

  // Called by the parent when the unit's state is decoded (main loop).
  void on_unit_state(const UnitState &u);
  // Show the unit's values again (after a write finished or was refused).
  void resync();

 protected:
  climate::ClimateTraits traits() override;
  void control(const climate::ClimateCall &call) override;

  DaikinP1P2 *parent_{nullptr};
  UnitState unit_;
  bool have_unit_{false};
};

}  // namespace daikin_p1p2
}  // namespace esphome
