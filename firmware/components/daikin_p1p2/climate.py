"""Room thermostat climate entity for daikin_p1p2 (see daikin_p1p2_climate.h)."""

import esphome.codegen as cg
from esphome.components import climate
import esphome.config_validation as cv

from . import DaikinP1P2, daikin_p1p2_ns

DEPENDENCIES = ["daikin_p1p2"]
CONF_DAIKIN_P1P2_ID = "daikin_p1p2_id"

DaikinP1P2Climate = daikin_p1p2_ns.class_(
    "DaikinP1P2Climate", climate.Climate, cg.Component
)

CONFIG_SCHEMA = climate.climate_schema(DaikinP1P2Climate, icon="mdi:thermostat").extend(
    {cv.GenerateID(CONF_DAIKIN_P1P2_ID): cv.use_id(DaikinP1P2)}
).extend(cv.COMPONENT_SCHEMA)


async def to_code(config):
    var = await climate.new_climate(config)
    await cg.register_component(var, config)
    parent = await cg.get_variable(config[CONF_DAIKIN_P1P2_ID])
    cg.add(var.set_parent(parent))
