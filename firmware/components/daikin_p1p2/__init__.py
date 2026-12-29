"""daikin_p1p2: Daikin P1/P2 (Home Bus System) interface for ESPHome.

Receives with the RMT peripheral, decodes 8E1 + CRC, logs every packet, exposes
counters and decoded values (hbs_values.h). Transmission (self-test, F0 replies,
parameter writes) is off unless enabled; see firmware/README.md.
"""

import esphome.codegen as cg
import esphome.config_validation as cv
from esphome import pins
from esphome.components import binary_sensor, esp32, ota, sensor, text_sensor
from esphome.const import (

    CONF_ID,
    CONF_PORT,
    DEVICE_CLASS_CURRENT,
    DEVICE_CLASS_ENERGY,
    DEVICE_CLASS_POWER,
    DEVICE_CLASS_PRESSURE,
    DEVICE_CLASS_RUNNING,
    DEVICE_CLASS_TEMPERATURE,
    DEVICE_CLASS_VOLUME_FLOW_RATE,
    ENTITY_CATEGORY_DIAGNOSTIC,
    ICON_COUNTER,
    STATE_CLASS_MEASUREMENT,
    STATE_CLASS_TOTAL_INCREASING,
    UNIT_AMPERE,
    UNIT_CELSIUS,
    UNIT_KILOWATT_HOURS,
    UNIT_WATT,
)

CODEOWNERS = []
DEPENDENCIES = ["esp32", "network"]
# climate: daikin_p1p2.cpp always includes daikin_p1p2_climate.h, also in
# configs without the climate entity (e.g. the listen-only Multi+ tank).
AUTO_LOAD = ["sensor", "binary_sensor", "text_sensor", "climate"]

CONF_RX_PIN = "rx_pin"
CONF_TX_PIN = "tx_pin"
CONF_TX_ENABLE_PIN = "tx_enable_pin"
CONF_RX_SYMBOLS = "rx_symbols"
CONF_FILTER = "filter"
CONF_IDLE = "idle"
CONF_LOG_PACKETS = "log_packets"
CONF_UDP = "udp"
CONF_HOST = "host"
# Transmit self-test : generates replies on DIN only;
# TX enable (RST) stays high, so nothing reaches the bus.
CONF_TX_SELF_TEST = "tx_self_test"
CONF_SELF_TEST_ADDRESS = "self_test_address"
CONF_REPLY_DELAY = "reply_delay"
SELF_TEST_COUNTERS = ["self_test_ok", "self_test_failed"]
# Real transmission: replies at tx_address, with echo check, error budget, address claim, kill switch.
CONF_TX_ENABLE = "tx_enable"
CONF_DHW_WRITES = "dhw_writes"
CONF_ECHO_PUSHES = "echo_pushes"
CONF_TX_START_OFF = "tx_start_off"
CONF_AUX_TYPE = "aux_type"
CONF_TX_ADDRESS = "tx_address"
CONF_POLL_REPLY_DELAY = "poll_reply_delay"
# HomeHub (EKRHH) emulation at a second address, for Smart Grid writes.
CONF_HOMEHUB_ADDRESS = "homehub_address"
# Address claim (default 6 / 30 s; Madoka emulation at F1: 0 / 0s).
CONF_CLAIM_UNANSWERED_POLLS = "claim_unanswered_polls"
CONF_CLAIM_SETTLE = "claim_settle"
# Madoka emulation at F1.
CONF_ROOM_TEMPERATURE_SOURCES = "room_temperature_sources"
CONF_SENSOR = "sensor"
CONF_OFFSET = "offset"
CONF_LABEL = "label"
CONF_MAX_AGE = "max_age"
CONF_ROOM_TEMPERATURE_OFFSET = "room_temperature_offset"
CONF_ROOM_TEMPERATURE_DEFAULT = "room_temperature_default"
CONF_ROOM_TEMPERATURE_FALLBACK = "room_temperature_fallback"
CONF_IDLE_BELOW_SETPOINT = "idle_below_setpoint"
CONF_RUNNING_BELOW_SETPOINT = "running_below_setpoint"
CONF_ROOM_TEMPERATURE_LINK_TIMEOUT = "room_temperature_link_timeout"
CONF_ROOM_TEMPERATURE_SENT = "room_temperature_sent"
CONF_ROOM_TEMPERATURE_SOURCE_ACTIVE = "room_temperature_source_active"
TX_COUNTERS = ["tx_replies", "tx_errors"]

# Sum of CRC, parity, framing and overflow errors (one entity to alert on).
CONF_BUS_ERRORS = "bus_errors"
COUNTERS = [
    "packets",
    "crc_errors",
    "parity_errors",
    "framing_errors",
    "overflow_errors",
    "noise",
    "dropped",
]
daikin_p1p2_ns = cg.esphome_ns.namespace("daikin_p1p2")
hbs_ns = daikin_p1p2_ns.namespace("hbs")
DaikinP1P2 = daikin_p1p2_ns.class_("DaikinP1P2", cg.PollingComponent)

COUNTER_SCHEMA = sensor.sensor_schema(
    icon=ICON_COUNTER,
    accuracy_decimals=0,
    state_class=STATE_CLASS_TOTAL_INCREASING,
    entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
)
TEMPERATURE_SCHEMA = sensor.sensor_schema(
    unit_of_measurement=UNIT_CELSIUS,
    accuracy_decimals=1,
    device_class=DEVICE_CLASS_TEMPERATURE,
    state_class=STATE_CLASS_MEASUREMENT,
)
FLOW_SCHEMA = sensor.sensor_schema(
    unit_of_measurement="L/min",
    accuracy_decimals=1,
    device_class=DEVICE_CLASS_VOLUME_FLOW_RATE,
    state_class=STATE_CLASS_MEASUREMENT,
)

PRESSURE_SCHEMA = sensor.sensor_schema(
    unit_of_measurement="bar",
    accuracy_decimals=1,
    device_class=DEVICE_CLASS_PRESSURE,
    state_class=STATE_CLASS_MEASUREMENT,
)
SETPOINT_SCHEMA = sensor.sensor_schema(
    unit_of_measurement=UNIT_CELSIUS,
    accuracy_decimals=1,
    device_class=DEVICE_CLASS_TEMPERATURE,
    state_class=STATE_CLASS_MEASUREMENT,
    icon="mdi:thermostat",
)
POWER_SCHEMA = sensor.sensor_schema(
    unit_of_measurement=UNIT_WATT,
    accuracy_decimals=0,
    device_class=DEVICE_CLASS_POWER,
    state_class=STATE_CLASS_MEASUREMENT,
)
CURRENT_SCHEMA = sensor.sensor_schema(
    unit_of_measurement=UNIT_AMPERE,
    accuracy_decimals=0,
    device_class=DEVICE_CLASS_CURRENT,
    state_class=STATE_CLASS_MEASUREMENT,
)
ENERGY_SCHEMA = sensor.sensor_schema(
    unit_of_measurement=UNIT_KILOWATT_HOURS,
    accuracy_decimals=0,
    device_class=DEVICE_CLASS_ENERGY,
    state_class=STATE_CLASS_TOTAL_INCREASING,
)
RUNNING_SCHEMA = binary_sensor.binary_sensor_schema(device_class=DEVICE_CLASS_RUNNING)

# Decoded values: config key -> (hbs::ValueId, schema). See hbs_values.h for
# the byte positions and docs/protocol.md for the parameters.
VALUE_SENSORS = {
    "leaving_water_temperature": ("V_LWT", TEMPERATURE_SCHEMA),
    "leaving_water_temperature_before_backup_heater": ("V_LWT_BEFORE_BUH", TEMPERATURE_SCHEMA),
    "return_water_temperature": ("V_RWT", TEMPERATURE_SCHEMA),
    "outdoor_temperature": ("V_OUTDOOR", TEMPERATURE_SCHEMA),
    "outdoor_temperature_averaged": ("V_OUTDOOR_AVERAGED", TEMPERATURE_SCHEMA),
    "outdoor_coil_temperature": ("V_OUTDOOR_COIL", TEMPERATURE_SCHEMA),
    "dhw_temperature": ("V_DHW", TEMPERATURE_SCHEMA),
    # Tank only: a second tank sensor, above dhw_temperature (likely R8T).
    "dhw_upper_temperature": ("V_DHW_UPPER", TEMPERATURE_SCHEMA),
    "refrigerant_temperature": ("V_REFRIGERANT", TEMPERATURE_SCHEMA),
    "room_temperature": ("V_ROOM", TEMPERATURE_SCHEMA),
    "flow": ("V_FLOW", FLOW_SCHEMA),
    "water_pressure": ("V_WATER_PRESSURE", PRESSURE_SCHEMA),
    "dhw_setpoint": ("V_DHW_SETPOINT", SETPOINT_SCHEMA),
    # 400013 b0: what the unit heats the tank to (setpoint, or 60 during disinfection).
    "dhw_target_temperature": ("V_DHW_TARGET", SETPOINT_SCHEMA),
    "room_heating_setpoint": ("V_ROOM_HEATING_SETPOINT", SETPOINT_SCHEMA),
    "room_cooling_setpoint": ("V_ROOM_COOLING_SETPOINT", SETPOINT_SCHEMA),
    "leaving_water_setpoint": ("V_LWT_SETPOINT", SETPOINT_SCHEMA),
    # 400016, in 100 W / 1 A steps.
    "compressor_power": ("V_COMPRESSOR_POWER", POWER_SCHEMA),
    "compressor_current": ("V_COMPRESSOR_CURRENT", CURRENT_SCHEMA),
    "backup_heater_power": ("V_BACKUP_HEATER_POWER", POWER_SCHEMA),
    "backup_heater_current": ("V_BACKUP_HEATER_CURRENT", CURRENT_SCHEMA),
    "energy_consumed_backup_heater_heating": ("V_E_CONS_BUH_HEATING", ENERGY_SCHEMA),
    "energy_consumed_backup_heater_dhw": ("V_E_CONS_BUH_DHW", ENERGY_SCHEMA),
    "energy_consumed_compressor_heating": ("V_E_CONS_COMP_HEATING", ENERGY_SCHEMA),
    "energy_consumed_compressor_cooling": ("V_E_CONS_COMP_COOLING", ENERGY_SCHEMA),
    "energy_consumed_compressor_dhw": ("V_E_CONS_COMP_DHW", ENERGY_SCHEMA),
    "energy_consumed_total": ("V_E_CONS_TOTAL", ENERGY_SCHEMA),
    "energy_produced_heating": ("V_E_PROD_HEATING", ENERGY_SCHEMA),
    "energy_produced_cooling": ("V_E_PROD_COOLING", ENERGY_SCHEMA),
    "energy_produced_dhw": ("V_E_PROD_DHW", ENERGY_SCHEMA),
    "energy_produced_total": ("V_E_PROD_TOTAL", ENERGY_SCHEMA),
    # Only with the HomeHub emulation (the MMI sends these to F2): ~4-min averages.
    "electrical_power": ("V_ELECTRICAL_POWER", POWER_SCHEMA),
    "heat_output": ("V_HEAT_OUTPUT", POWER_SCHEMA),
}
VALUE_BINARY_SENSORS = {
    "heating_on": ("V_HEATING_ON", binary_sensor.binary_sensor_schema(icon="mdi:radiator")),
    "cooling_on": ("V_COOLING_ON", binary_sensor.binary_sensor_schema(icon="mdi:snowflake")),
    # Cooling mode selected (also while off); heating mode when off.
    "cooling_mode": ("V_MODE_COOLING", binary_sensor.binary_sensor_schema(icon="mdi:sun-snowflake-variant")),
    "defrost": ("V_DEFROST", binary_sensor.binary_sensor_schema(icon="mdi:snowflake-melt")),
    "compressor": ("V_COMPRESSOR", RUNNING_SCHEMA),
    "backup_heater_step_1": ("V_BACKUP_HEATER_1", RUNNING_SCHEMA),
    "backup_heater_step_2": ("V_BACKUP_HEATER_2", RUNNING_SCHEMA),
    "circulation_pump": ("V_CIRCULATION_PUMP", RUNNING_SCHEMA),
    "dhw_on": ("V_DHW_ON", binary_sensor.binary_sensor_schema(icon="mdi:water-boiler")),
    "dhw_tank_power": ("V_DHW_TANK_POWER", binary_sensor.binary_sensor_schema(icon="mdi:water-boiler")),
    "dhw_active": ("V_DHW_ACTIVE", RUNNING_SCHEMA),
    "dhw_disinfection": ("V_DHW_DISINFECTION", RUNNING_SCHEMA),
}


def _rx_symbols(value):
    value = cv.int_range(min=64, max=448)(value)
    if value % 64:
        raise cv.Invalid("rx_symbols must be a multiple of 64 (one RMT memory block)")
    return value


def _validate_tx_modes(config):
    if config[CONF_TX_ENABLE] and config[CONF_TX_SELF_TEST]:
        raise cv.Invalid("tx_enable and tx_self_test are mutually exclusive")
    if CONF_ROOM_TEMPERATURE_DEFAULT in config and CONF_ROOM_TEMPERATURE_FALLBACK in config:
        raise cv.Invalid(
            "room_temperature_default and room_temperature_fallback are mutually exclusive"
        )
    room = any(
        k in config
        for k in (
            CONF_ROOM_TEMPERATURE_SOURCES,
            CONF_ROOM_TEMPERATURE_DEFAULT,
            CONF_ROOM_TEMPERATURE_FALLBACK,
        )
    )
    if config[CONF_DHW_WRITES] and not config[CONF_TX_ENABLE]:
        raise cv.Invalid("dhw_writes needs tx_enable")
    if CONF_HOMEHUB_ADDRESS in config and not config[CONF_TX_ENABLE]:
        raise cv.Invalid("homehub_address needs tx_enable")
    if config[CONF_AUX_TYPE] == "lan_adapter" and room:
        raise cv.Invalid("a LAN adapter has no room temperature")
    if room and config[CONF_TX_ADDRESS] != 0xF1:
        raise cv.Invalid(
            "room_temperature_sources/default/fallback need tx_address 0xF1 (Madoka emulation)"
        )
    return config


CONFIG_SCHEMA = (
    cv.Schema(
        {
            cv.GenerateID(): cv.declare_id(DaikinP1P2),
            cv.Optional(CONF_RX_PIN, default=33): pins.internal_gpio_input_pin_number,
            cv.Optional(CONF_TX_PIN, default=32): pins.internal_gpio_output_pin_number,
            cv.Optional(CONF_TX_ENABLE_PIN, default=4): pins.internal_gpio_output_pin_number,
            # Classic ESP32 RMT has no RX ping-pong: a whole packet must fit.
            # Worst case 24 bytes x 10 zero bits = 240 symbols.
            cv.Optional(CONF_RX_SYMBOLS, default=256): _rx_symbols,
            # The ESP32 RMT glitch filter is 8 bits of 80 MHz APB ticks: max ~3.1 us.
            cv.Optional(CONF_FILTER, default="3us"): cv.All(
                cv.positive_time_period_nanoseconds,
                cv.Range(max=cv.TimePeriod(nanoseconds=3150)),
            ),
            # Bytes are back to back; a gap of ~12 bit times ends a packet.
            cv.Optional(CONF_IDLE, default="1250us"): cv.All(
                cv.positive_time_period_microseconds,
                cv.Range(
                    min=cv.TimePeriod(microseconds=300),
                    max=cv.TimePeriod(microseconds=20000),
                ),
            ),
            cv.Optional(CONF_LOG_PACKETS, default=True): cv.boolean,
            cv.Optional(CONF_UDP): cv.Schema(
                {
                    cv.Required(CONF_HOST): cv.ipv4address,
                    cv.Optional(CONF_PORT, default=5140): cv.port,
                }
            ),
            cv.Optional(CONF_TX_SELF_TEST, default=False): cv.boolean,
            cv.Optional(CONF_SELF_TEST_ADDRESS, default=0xF1): cv.int_range(
                min=0xF0, max=0xFF
            ),
            cv.Optional(CONF_REPLY_DELAY, default="25500us"): cv.All(
                cv.positive_time_period_microseconds,
                cv.Range(
                    min=cv.TimePeriod(microseconds=5000),
                    max=cv.TimePeriod(microseconds=150000),
                ),
            ),
            cv.Optional(CONF_TX_ENABLE, default=False): cv.boolean,
            # Adds the DHW setpoint (36/0003) and DHW on/off (35/0040) to the write
            # whitelist. Only for a unit with a tank.
            cv.Optional(CONF_DHW_WRITES, default=False): cv.boolean,
            # Without a saved state, transmission stays off until switched on.
            cv.Optional(CONF_TX_START_OFF, default=False): cv.boolean,
            # How we introduce ourselves in 40Fx31: a room thermostat (Madoka; the
            # unit then expects a room temperature) or a LAN adapter.
            cv.Optional(CONF_AUX_TYPE, default="thermostat"): cv.one_of(
                "thermostat", "lan_adapter", lower=True
            ),
            # Madoka behaviour: write changed 35/002E, 0030 and 003C straight back.
            cv.Optional(CONF_ECHO_PUSHES, default=True): cv.boolean,
            # F0: LAN adapter slot. F1: the Madoka's address, only with the
            # Madoka removed (Madoka emulation).
            cv.Optional(CONF_TX_ADDRESS, default=0xF0): cv.one_of(0xF0, 0xF1, int=True),
            cv.Optional(CONF_HOMEHUB_ADDRESS): cv.one_of(0xF2, int=True),
            cv.Optional(CONF_CLAIM_UNANSWERED_POLLS, default=6): cv.int_range(min=0, max=20),
            cv.Optional(CONF_CLAIM_SETTLE, default="30s"): cv.All(
                cv.positive_time_period_milliseconds,
                cv.Range(max=cv.TimePeriod(seconds=120)),
            ),
            cv.Optional(CONF_POLL_REPLY_DELAY, default="100ms"): cv.All(
                cv.positive_time_period_microseconds,
                cv.Range(
                    min=cv.TimePeriod(microseconds=20000),
                    max=cv.TimePeriod(microseconds=150000),
                ),
            ),
            # In order of preference; the first usable one is sent.
            cv.Optional(CONF_ROOM_TEMPERATURE_SOURCES): cv.All(
                cv.ensure_list(
                    cv.Schema(
                        {
                            cv.Required(CONF_SENSOR): cv.use_id(sensor.Sensor),
                            # Shown by room_temperature_source_active.
                            cv.Optional(CONF_LABEL): cv.string_strict,
                            cv.Optional(CONF_OFFSET, default=0.0): cv.float_range(
                                min=-5.0, max=5.0
                            ),
                            # Leave unset for sensors that only report changes rarely.
                            cv.Optional(CONF_MAX_AGE): cv.All(
                                cv.positive_time_period_milliseconds,
                                cv.Range(min=cv.TimePeriod(minutes=1)),
                            ),
                        }
                    )
                ),
                cv.Length(min=1, max=8),
            ),
            # Added to whichever value is sent (also the default), e.g. +1.0 to
            # undo [2-0A] = -1.0.
            cv.Optional(CONF_ROOM_TEMPERATURE_OFFSET, default=0.0): cv.float_range(
                min=-5.0, max=5.0
            ),
            # When no source is usable: a fixed value, or (heating only) a value
            # that follows the unit's setpoint and compressor state. Neither:
            # the MMI gets 0x8000 ("no reading").
            cv.Optional(CONF_ROOM_TEMPERATURE_DEFAULT): cv.float_range(
                min=5.0, max=30.0
            ),
            cv.Optional(CONF_ROOM_TEMPERATURE_FALLBACK): cv.Schema(
                {
                    # Compressor off: below the switch-on point (setpoint - [9-0C]/2).
                    cv.Optional(CONF_IDLE_BELOW_SETPOINT, default=1.0): cv.float_range(
                        min=0.1, max=5.0
                    ),
                    # Compressor on: below the switch-off point (setpoint + [9-0C]/2).
                    cv.Optional(CONF_RUNNING_BELOW_SETPOINT, default=0.5): cv.float_range(
                        min=-0.4, max=5.0
                    ),
                }
            ),
            # Sources count as unusable once the Home Assistant API has been
            # disconnected this long.
            cv.Optional(CONF_ROOM_TEMPERATURE_LINK_TIMEOUT, default="5min"): cv.All(
                cv.positive_time_period_milliseconds,
                cv.Range(min=cv.TimePeriod(seconds=30), max=cv.TimePeriod(hours=2)),
            ),
            cv.Optional(CONF_ROOM_TEMPERATURE_SENT): TEMPERATURE_SCHEMA,
            # Label of the source in use, "fallback"/"default", or "none".
            cv.Optional(
                CONF_ROOM_TEMPERATURE_SOURCE_ACTIVE
            ): text_sensor.text_sensor_schema(
                icon="mdi:source-branch",
                entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
            ),
            cv.Optional(CONF_BUS_ERRORS): COUNTER_SCHEMA,
            **{
                cv.Optional(k): COUNTER_SCHEMA
                for k in COUNTERS + SELF_TEST_COUNTERS + TX_COUNTERS
            },
            **{cv.Optional(k): schema for k, (_, schema) in VALUE_SENSORS.items()},
            **{
                cv.Optional(k): schema
                for k, (_, schema) in VALUE_BINARY_SENSORS.items()
            },
        }
    )
    .extend(cv.polling_component_schema("10s"))
    .add_extra(cv.only_on_esp32)
    .add_extra(_validate_tx_modes)
)


async def to_code(config):
    # ESPHome excludes the RMT driver by default to save build time.
    esp32.include_builtin_idf_component("esp_driver_rmt")

    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)

    cg.add(var.set_rx_pin(config[CONF_RX_PIN]))
    cg.add(var.set_tx_pin(config[CONF_TX_PIN]))
    cg.add(var.set_tx_enable_pin(config[CONF_TX_ENABLE_PIN]))
    cg.add(var.set_rx_symbols(config[CONF_RX_SYMBOLS]))
    cg.add(var.set_filter_ns(config[CONF_FILTER].total_nanoseconds))
    cg.add(var.set_idle_us(config[CONF_IDLE].total_microseconds))
    cg.add(var.set_log_packets(config[CONF_LOG_PACKETS]))
    if udp := config.get(CONF_UDP):
        cg.add(var.set_udp_target(str(udp[CONF_HOST]), udp[CONF_PORT]))

    cg.add(var.set_tx_self_test(config[CONF_TX_SELF_TEST]))
    cg.add(var.set_self_test_address(config[CONF_SELF_TEST_ADDRESS]))
    cg.add(var.set_reply_delay_us(config[CONF_REPLY_DELAY].total_microseconds))
    cg.add(var.set_tx_enable(config[CONF_TX_ENABLE]))
    if config[CONF_TX_ENABLE]:
        # Pause replies during any OTA (flash writes stall the RX path; an OTA
        # without the pause can persist a disable). Only
        # takes effect when an ota: platform is configured.
        ota.request_ota_state_listeners()
    cg.add(var.set_dhw_writes(config[CONF_DHW_WRITES]))
    cg.add(var.set_echo_pushes(config[CONF_ECHO_PUSHES]))
    cg.add(var.set_aux_lan_adapter(config[CONF_AUX_TYPE] == "lan_adapter"))
    cg.add(var.set_tx_start_off(config[CONF_TX_START_OFF]))
    cg.add(var.set_tx_address(config[CONF_TX_ADDRESS]))
    if CONF_HOMEHUB_ADDRESS in config:
        cg.add(var.set_homehub_address(config[CONF_HOMEHUB_ADDRESS]))
    cg.add(
        var.set_poll_reply_delay_us(config[CONF_POLL_REPLY_DELAY].total_microseconds)
    )
    cg.add(
        var.set_claim(
            config[CONF_CLAIM_UNANSWERED_POLLS],
            config[CONF_CLAIM_SETTLE].total_milliseconds,
        )
    )
    for i, src in enumerate(config.get(CONF_ROOM_TEMPERATURE_SOURCES, [])):
        sens = await cg.get_variable(src[CONF_SENSOR])
        max_age = src[CONF_MAX_AGE].total_milliseconds if CONF_MAX_AGE in src else 0
        label = src.get(CONF_LABEL, f"source {i + 1}")
        cg.add(var.add_room_temperature_source(sens, src[CONF_OFFSET], max_age, label))
    cg.add(var.set_room_temperature_offset(config[CONF_ROOM_TEMPERATURE_OFFSET]))
    if CONF_ROOM_TEMPERATURE_DEFAULT in config:
        cg.add(var.set_room_temperature_default(config[CONF_ROOM_TEMPERATURE_DEFAULT]))
    if fb := config.get(CONF_ROOM_TEMPERATURE_FALLBACK):
        cg.add(
            var.set_room_temperature_fallback(
                fb[CONF_IDLE_BELOW_SETPOINT], fb[CONF_RUNNING_BELOW_SETPOINT]
            )
        )
    cg.add(
        var.set_room_temperature_link_timeout_ms(
            config[CONF_ROOM_TEMPERATURE_LINK_TIMEOUT].total_milliseconds
        )
    )
    if conf := config.get(CONF_ROOM_TEMPERATURE_SENT):
        cg.add(var.set_room_temperature_sent_sensor(await sensor.new_sensor(conf)))
    if conf := config.get(CONF_ROOM_TEMPERATURE_SOURCE_ACTIVE):
        cg.add(
            var.set_room_temperature_source_sensor(
                await text_sensor.new_text_sensor(conf)
            )
        )
    if conf := config.get(CONF_BUS_ERRORS):
        cg.add(var.set_bus_errors_sensor(await sensor.new_sensor(conf)))

    for key in COUNTERS + SELF_TEST_COUNTERS + TX_COUNTERS:
        if conf := config.get(key):
            sens = await sensor.new_sensor(conf)
            cg.add(getattr(var, f"set_{key}_sensor")(sens))
    for key, (value_id, _) in VALUE_SENSORS.items():
        if conf := config.get(key):
            sens = await sensor.new_sensor(conf)
            cg.add(var.set_value_sensor(getattr(hbs_ns, value_id), sens))
    for key, (value_id, _) in VALUE_BINARY_SENSORS.items():
        if conf := config.get(key):
            sens = await binary_sensor.new_binary_sensor(conf)
            cg.add(var.set_value_binary_sensor(getattr(hbs_ns, value_id), sens))
