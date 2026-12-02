from pathlib import Path

import esphome.codegen as cg
from esphome.components import gps, sensor, text_sensor, time as time_, uart
import esphome.config_validation as cv
import esphome.final_validate as fv
from esphome import pins
from esphome.const import (
    CONF_ID,
    CONF_SATELLITES,
    CONF_UART_ID,
    STATE_CLASS_MEASUREMENT,
)
from esphome.core import CORE

CONF_GPS_ID = "gps_id"
CONF_NMEA_TAP_UART_ID = "nmea_tap_uart_id"
CONF_PPS_PIN = "pps_pin"
CONF_PPS_INTERVAL_PPB = "pps_interval_ppb"
CONF_PPS_ISR_LATENCY = "pps_isr_latency"
CONF_CLOCK_OFFSET = "clock_offset"
CONF_PPS_DRIFT = "pps_drift"
CONF_GPS_TIME = "gps_time"
CONF_GPS_SATELLITES = "gps_satellites"
CONF_GLONASS_SATELLITES = "glonass_satellites"
CONF_GALILEO_SATELLITES = "galileo_satellites"
CONF_BEIDOU_SATELLITES = "beidou_satellites"
CONF_CRASH_INFO = "crash_info"
CONF_NMEA_CLOCK_DELTA = "nmea_clock_delta"
CONF_ANCHOR_PRED_ERROR = "anchor_pred_error"

DEPENDENCIES = ["gps"]
AUTO_LOAD = ["sensor", "text_sensor"]

gps_pps_time_ns = cg.esphome_ns.namespace("gps_pps_time")
GPSPPSTime = gps_pps_time_ns.class_(
    "GPSPPSTime", time_.RealTimeClock, gps.GPSListener
)

# line_reader.h (GSV tap) needs 2026.11.0+; 2026.11.2 is the oldest release built and tested.
# Checked first so an older ESPHome fails here with a clear message instead of in the compiler.
MIN_ESPHOME_VERSION = (2026, 11, 2)

CONFIG_SCHEMA = time_.TIME_SCHEMA.extend(
    {
        cv.GenerateID(): cv.declare_id(GPSPPSTime),
        cv.GenerateID(CONF_GPS_ID): cv.use_id(gps.GPS),
        # UART whose received bytes are tapped for GSV. Defaults to the referenced gps
        # entry's own uart_id, which is the only sensible choice; kept as an override.
        cv.Optional(CONF_NMEA_TAP_UART_ID): cv.use_id(uart.UARTComponent),
        cv.Required(CONF_PPS_PIN): pins.internal_gpio_input_pin_schema,
        cv.Optional(CONF_SATELLITES): sensor.sensor_schema(
            icon="mdi:satellite-variant",
            accuracy_decimals=0,
            state_class=STATE_CLASS_MEASUREMENT,
        ),
        cv.Optional(CONF_CLOCK_OFFSET): sensor.sensor_schema(
            unit_of_measurement="µs",
            icon="mdi:clock-check-outline",
            accuracy_decimals=0,
            state_class=STATE_CLASS_MEASUREMENT,
        ),
        cv.Optional(CONF_PPS_DRIFT): sensor.sensor_schema(
            unit_of_measurement="µs",
            icon="mdi:clock-alert-outline",
            accuracy_decimals=0,
            state_class=STATE_CLASS_MEASUREMENT,
        ),
        cv.Optional(CONF_PPS_INTERVAL_PPB): sensor.sensor_schema(
            unit_of_measurement="ppb",
            icon="mdi:sine-wave",
            accuracy_decimals=0,
            state_class=STATE_CLASS_MEASUREMENT,
        ),
        # PPS interrupt latency above the fastest edge seen, from pairing the GPIO ISR's
        # micros() stamp with the MCPWM hardware capture of the same edge. Changes are exact;
        # the absolute level is not (the two counters have unrelated zero points).
        cv.Optional(CONF_PPS_ISR_LATENCY): sensor.sensor_schema(
            unit_of_measurement="µs",
            icon="mdi:timer-alert-outline",
            accuracy_decimals=2,
            state_class=STATE_CLASS_MEASUREMENT,
        ),
        cv.Optional(CONF_GPS_TIME): text_sensor.text_sensor_schema(
            icon="mdi:clock-outline",
        ),
        cv.Optional(CONF_GPS_SATELLITES): sensor.sensor_schema(
            icon="mdi:satellite-variant",
            accuracy_decimals=0,
            state_class=STATE_CLASS_MEASUREMENT,
        ),
        cv.Optional(CONF_GLONASS_SATELLITES): sensor.sensor_schema(
            icon="mdi:satellite-variant",
            accuracy_decimals=0,
            state_class=STATE_CLASS_MEASUREMENT,
        ),
        cv.Optional(CONF_NMEA_CLOCK_DELTA): sensor.sensor_schema(
            icon="mdi:clock-alert",
            unit_of_measurement="ms",
            accuracy_decimals=0,
            state_class=STATE_CLASS_MEASUREMENT,
        ),
        cv.Optional(CONF_GALILEO_SATELLITES): sensor.sensor_schema(
            icon="mdi:satellite-variant",
            accuracy_decimals=0,
            state_class=STATE_CLASS_MEASUREMENT,
        ),
        cv.Optional(CONF_BEIDOU_SATELLITES): sensor.sensor_schema(
            icon="mdi:satellite-variant",
            accuracy_decimals=0,
            state_class=STATE_CLASS_MEASUREMENT,
        ),
        cv.Optional(CONF_CRASH_INFO): text_sensor.text_sensor_schema(
            icon="mdi:alert-circle-outline",
        ),
        # Design K diagnostic (docs/superpowers/plans/2026-09-09-p4-ntp-probe.md): the
        # previous PPS anchor's prediction error at the next edge, i.e. the served-time error
        # accumulated between two edges. Diagnostic only -- never fed back into the correction
        # loop or the anchor itself.
        cv.Optional(CONF_ANCHOR_PRED_ERROR): sensor.sensor_schema(
            unit_of_measurement="µs",
            icon="mdi:target-variant",
            accuracy_decimals=1,
            state_class=STATE_CLASS_MEASUREMENT,
        ),
    }
).extend(cv.polling_component_schema("60s"))
CONFIG_SCHEMA = cv.All(cv.require_esphome_version(*MIN_ESPHOME_VERSION), CONFIG_SCHEMA)


def _gps_has_native_parser():
    """True when the gps component is the native-parser one (esphome#23402, ESPHome 2026.12+).

    That change replaced TinyGPS++ and made GPSListener::on_update() take `const GPSData &`
    instead of `TinyGPSPlus &`. It left no Python-level symbol to test: the gps package's
    __init__ only lost its TinyGPSPlus add_library() call, and request_millisecond() and
    friends belong to the follow-up #23427. What #23402 does add is nmea.h (GPSData, the
    parser's field bits), next to the package, so look for that. The path comes from the
    imported package, so it follows an external_components override of `gps` as well.
    """
    return (Path(gps.__file__).parent / "nmea.h").is_file()


def _nmea_tap_uart_id(full_config, config):
    """The UART to tap for GSV: the override, else the referenced gps entry's uart_id."""
    if CONF_NMEA_TAP_UART_ID in config:
        return config[CONF_NMEA_TAP_UART_ID]
    gps_configs = full_config.get("gps", [])
    if isinstance(gps_configs, dict):
        gps_configs = [gps_configs]
    for gps_config in gps_configs:
        if gps_config[CONF_ID].id == config[CONF_GPS_ID].id:
            return gps_config.get(CONF_UART_ID)
    return None


def _final_validate(config):
    if _nmea_tap_uart_id(fv.full_config.get(), config) is None:
        raise cv.Invalid(
            f"Cannot find the UART of gps '{config[CONF_GPS_ID].id}' to read GSV sentences "
            f"from; set '{CONF_NMEA_TAP_UART_ID}' to the GPS UART's id",
            path=[CONF_GPS_ID],
        )
    return config


FINAL_VALIDATE_SCHEMA = _final_validate


async def to_code(config):
    if CORE.is_esp32:
        from esphome.components.esp32 import include_builtin_idf_component

        # driver/mcpwm_cap.h (PPS hardware capture). esp_driver_mcpwm is on ESPHome's
        # default IDF exclusion list; on IDF 5.5 the legacy `driver` component pulled it
        # back in, on IDF 6 nothing does.
        include_builtin_idf_component("esp_driver_mcpwm")
    if _gps_has_native_parser():
        cg.add_define("GPS_PPS_TIME_GPS_DATA_API")
    # GSV reaches us through UARTComponent::add_debug_callback(), compiled only with this.
    cg.add_define("USE_UART_DEBUGGER")

    var = cg.new_Pvariable(config[CONF_ID])
    await time_.register_time(var, config)
    await cg.register_component(var, config)

    paren = await cg.get_variable(config[CONF_GPS_ID])
    # GPS::register_listener() and the loop that calls listeners only exist when
    # GPS_LISTENER_COUNT is defined, and only this helper defines it.
    await gps.register_listener(paren, var)

    tap_uart = await cg.get_variable(_nmea_tap_uart_id(CORE.config, config))
    cg.add(var.set_nmea_tap_uart(tap_uart))

    pps_pin = await cg.gpio_pin_expression(config[CONF_PPS_PIN])
    cg.add(var.set_pps_pin(pps_pin))

    if satellites_config := config.get(CONF_SATELLITES):
        sens = await sensor.new_sensor(satellites_config)
        cg.add(var.set_satellites_sensor(sens))

    if offset_config := config.get(CONF_CLOCK_OFFSET):
        sens = await sensor.new_sensor(offset_config)
        cg.add(var.set_clock_offset_sensor(sens))

    if ppb_config := config.get(CONF_PPS_INTERVAL_PPB):
        sens = await sensor.new_sensor(ppb_config)
        cg.add(var.set_pps_interval_sensor(sens))

    if isr_latency_config := config.get(CONF_PPS_ISR_LATENCY):
        sens = await sensor.new_sensor(isr_latency_config)
        cg.add(var.set_pps_isr_latency_sensor(sens))

    if drift_config := config.get(CONF_PPS_DRIFT):
        sens = await sensor.new_sensor(drift_config)
        cg.add(var.set_pps_drift_sensor(sens))

    if gps_time_config := config.get(CONF_GPS_TIME):
        sens = await text_sensor.new_text_sensor(gps_time_config)
        cg.add(var.set_gps_time_sensor(sens))

    if gps_sat_config := config.get(CONF_GPS_SATELLITES):
        sens = await sensor.new_sensor(gps_sat_config)
        cg.add(var.set_gps_satellites_sensor(sens))

    if glonass_sat_config := config.get(CONF_GLONASS_SATELLITES):
        sens = await sensor.new_sensor(glonass_sat_config)
        cg.add(var.set_glonass_satellites_sensor(sens))

    if galileo_sat_config := config.get(CONF_GALILEO_SATELLITES):
        sens = await sensor.new_sensor(galileo_sat_config)
        cg.add(var.set_galileo_satellites_sensor(sens))

    if crash_info_config := config.get(CONF_CRASH_INFO):
        sens = await text_sensor.new_text_sensor(crash_info_config)
        cg.add(var.set_crash_info_sensor(sens))

    if nmea_delta_config := config.get(CONF_NMEA_CLOCK_DELTA):
        sens = await sensor.new_sensor(nmea_delta_config)
        cg.add(var.set_nmea_clock_delta_sensor(sens))

    if anchor_pred_error_config := config.get(CONF_ANCHOR_PRED_ERROR):
        sens = await sensor.new_sensor(anchor_pred_error_config)
        cg.add(var.set_anchor_pred_error_sensor(sens))

    if beidou_sat_config := config.get(CONF_BEIDOU_SATELLITES):
        sens = await sensor.new_sensor(beidou_sat_config)
        cg.add(var.set_beidou_satellites_sensor(sens))
