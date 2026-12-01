"""UPS HID Component for ESPHome - Enhanced validation and configuration."""

import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.const import (
    CONF_ID,
    CONF_UPDATE_INTERVAL,
)

DEPENDENCIES = ["esp32"]

# control_button.cpp and control_number.cpp are compiled unconditionally, so the
# button and number core components must be present even when a config uses
# neither platform - otherwise the build fails on missing
# esphome/components/{button,number}/*.h.
AUTO_LOAD = ["binary_sensor", "sensor", "text_sensor", "button", "number"]

# One instance only: the S3 has one USB host port, and the stall-recovery RTC
# record is a single static (review R2-10).
MULTI_CONF = False

CONF_SIMULATION_MODE = "simulation_mode"
CONF_USB_VENDOR_ID = "usb_vendor_id"
CONF_USB_PRODUCT_ID = "usb_product_id"
CONF_PROTOCOL_TIMEOUT = "protocol_timeout"
CONF_PROTOCOL = "protocol"
CONF_FALLBACK_NOMINAL_VOLTAGE = "fallback_nominal_voltage"
CONF_UPS_HID_ID = "ups_hid_id"
CONF_STALL_RECOVERY = "stall_recovery"
CONF_FAIL_FAST = "fail_fast"
CONF_AUTO_RECOVER = "auto_recover"
CONF_RECOVER_AFTER = "recover_after"
CONF_ESCALATE_AFTER = "escalate_after"
CONF_MIN_INTERVAL = "min_interval"
CONF_MAX_ATTEMPTS = "max_attempts"

# Known UPS vendor IDs for validation
KNOWN_VENDOR_IDS = {
    0x0463: "MGE Office Protection Systems",
    0x047C: "Dell",
    0x0483: "STMicroelectronics",
    0x04B3: "IBM",
    0x04D8: "OpenUPS",
    0x050D: "Belkin",
    0x051D: "APC",
    0x0592: "Powerware",
    0x05DD: "Delta Electronics",
    0x06DA: "MGE UPS Systems",
    0x075D: "Idowell",
    0x0764: "CyberPower",
    0x09AE: "Tripp Lite",
    0x09D6: "KSTAR",
}

ups_hid_ns = cg.esphome_ns.namespace("ups_hid")
UpsHidComponent = ups_hid_ns.class_("UpsHidComponent", cg.PollingComponent)


def validate_usb_config(config):
    """Validate USB configuration. Manual IDs are now troubleshooting fallbacks only."""
    vendor_id = config.get(CONF_USB_VENDOR_ID)
    product_id = config.get(CONF_USB_PRODUCT_ID)

    # If either ID is specified, both must be provided for troubleshooting mode
    if vendor_id is not None or product_id is not None:
        if vendor_id is None or product_id is None:
            raise cv.Invalid("When using manual USB IDs for troubleshooting, both vendor_id and product_id must be specified")
        
        # Validate non-zero IDs
        if vendor_id == 0 or product_id == 0:
            raise cv.Invalid("USB vendor and product IDs must be non-zero")

        # Warn about unknown vendor IDs
        if vendor_id not in KNOWN_VENDOR_IDS:
            # Just log a warning instead of failing - this is for troubleshooting
            import logging
            logging.getLogger(__name__).warning(
                f"Unknown USB vendor ID 0x{vendor_id:04X}. "
                "Component will attempt auto-detection first, then fall back to manual settings."
            )

    return config


def validate_protocol_timeout(value):
    """Validate protocol timeout with reasonable bounds."""
    value = cv.positive_time_period_milliseconds(value)
    ms = value.total_milliseconds

    if ms < 5000:
        raise cv.Invalid(
            "Protocol timeout must be at least 5 seconds for reliable communication"
        )
    if ms > 60000:
        raise cv.Invalid(
            "Protocol timeout must be at most 60 seconds to avoid blocking"
        )

    return value


def validate_update_interval(value):
    """Validate update interval for UPS HID monitoring."""
    value = cv.update_interval(value)
    ms = value.total_milliseconds

    if ms < 5000:
        cg.global_ns.logger.LOGGER.warning(
            "Update interval less than 5 seconds may cause excessive USB traffic. "
            "Consider using 10s or higher for production."
        )

    return value


def validate_stall_recovery(config):
    """auto_recover needs fail_fast: without it the main loop is blocked for the
    whole stall, so neither the recovery timer nor a button press would run."""
    if config[CONF_AUTO_RECOVER] and not config[CONF_FAIL_FAST]:
        raise cv.Invalid("stall_recovery: auto_recover requires fail_fast: true")
    return config


# HID stall handling. Every default keeps the pre-existing behaviour.
STALL_RECOVERY_SCHEMA = cv.All(
    cv.Schema(
        {
            cv.Optional(CONF_FAIL_FAST, default=False): cv.boolean,
            cv.Optional(CONF_AUTO_RECOVER, default=False): cv.boolean,
            cv.Optional(CONF_RECOVER_AFTER, default="45s"): cv.positive_time_period_milliseconds,
            cv.Optional(CONF_ESCALATE_AFTER, default="60s"): cv.positive_time_period_milliseconds,
            cv.Optional(CONF_MIN_INTERVAL, default="10min"): cv.positive_time_period_milliseconds,
            cv.Optional(CONF_MAX_ATTEMPTS, default=3): cv.int_range(min=1, max=100),
        }
    ),
    validate_stall_recovery,
)


def validate_fallback_nominal_voltage(value):
    """Validate fallback nominal voltage for international compatibility."""
    value = cv.voltage(value)
    
    if value < 80.0:
        raise cv.Invalid("Fallback nominal voltage must be at least 80V")
    if value > 300.0:
        raise cv.Invalid("Fallback nominal voltage must be at most 300V")
    
    return value


def validate_stall_timing(config):
    """escalate_after is checked at the top of update(), BEFORE the read that would
    bring the link back -- so with escalate_after <= update_interval every working
    port cycle escalates to a reboot. Require at least two reads. Reviews R2-2, R4-8."""
    stall = config[CONF_STALL_RECOVERY]
    if not stall[CONF_FAIL_FAST]:
        return config
    for key in (CONF_RECOVER_AFTER, CONF_ESCALATE_AFTER, CONF_MIN_INTERVAL):
        if stall[key].total_milliseconds <= 0:
            raise cv.Invalid(f"stall_recovery: {key} must be greater than 0")
    interval = config.get(CONF_UPDATE_INTERVAL)
    if interval is not None and interval.total_milliseconds < 0xFFFFFFFF:
        # Strictly MORE than 2x: the escalation check runs before the read, so at
        # exactly 2x only one read follows the cycle (review R4-8).
        if stall[CONF_ESCALATE_AFTER].total_milliseconds <= 2 * interval.total_milliseconds:
            raise cv.Invalid(
                "stall_recovery: escalate_after must be more than 2x update_interval "
                f"({stall[CONF_ESCALATE_AFTER]} <= 2 x {interval}), or a port cycle gets a single read"
            )
    return config


CONFIG_SCHEMA = cv.All(
    cv.Schema(
        {
            cv.GenerateID(): cv.declare_id(UpsHidComponent),
            cv.Optional(CONF_SIMULATION_MODE, default=False): cv.boolean,
            # Manual USB IDs are now primarily for troubleshooting when auto-detection fails
            cv.Optional(CONF_USB_VENDOR_ID): cv.hex_uint16_t,
            cv.Optional(CONF_USB_PRODUCT_ID): cv.hex_uint16_t,
            cv.Optional(
                CONF_PROTOCOL_TIMEOUT, default="15s"
            ): validate_protocol_timeout,
            # Protocol selection: auto (default), apc, cyberpower, generic
            cv.Optional(CONF_PROTOCOL, default="auto"): cv.one_of(
                "auto", "apc", "cyberpower", "generic", lower=True
            ),
            # Fallback nominal voltage (European 230V default for international compatibility)
            cv.Optional(CONF_FALLBACK_NOMINAL_VOLTAGE, default="230V"): validate_fallback_nominal_voltage,
            cv.Optional(CONF_STALL_RECOVERY, default={}): STALL_RECOVERY_SCHEMA,
        }
    ).extend(cv.polling_component_schema("30s"))
     .extend(cv.COMPONENT_SCHEMA),
    validate_usb_config,
    validate_stall_timing,
)


async def to_code(config):
    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)

    cg.add(var.set_simulation_mode(config[CONF_SIMULATION_MODE]))
    
    # USB IDs are now optional - only set if provided for troubleshooting
    if CONF_USB_VENDOR_ID in config:
        cg.add(var.set_usb_vendor_id(config[CONF_USB_VENDOR_ID]))
    if CONF_USB_PRODUCT_ID in config:
        cg.add(var.set_usb_product_id(config[CONF_USB_PRODUCT_ID]))
    
    cg.add(var.set_protocol_timeout(config[CONF_PROTOCOL_TIMEOUT]))
    cg.add(var.set_protocol_selection(config[CONF_PROTOCOL]))
    cg.add(var.set_fallback_nominal_voltage(config[CONF_FALLBACK_NOMINAL_VOLTAGE]))

    stall = config[CONF_STALL_RECOVERY]
    cg.add(var.set_stall_fail_fast(stall[CONF_FAIL_FAST]))
    cg.add(var.set_stall_auto_recover(stall[CONF_AUTO_RECOVER]))
    cg.add(var.set_stall_recover_after(stall[CONF_RECOVER_AFTER]))
    cg.add(var.set_stall_escalate_after(stall[CONF_ESCALATE_AFTER]))
    cg.add(var.set_stall_min_interval(stall[CONF_MIN_INTERVAL]))
    cg.add(var.set_stall_max_attempts(stall[CONF_MAX_ATTEMPTS]))
