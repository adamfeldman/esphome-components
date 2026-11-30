import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.components import button
from esphome.const import CONF_ID
from . import ups_hid_ns, CONF_UPS_HID_ID, UpsHidComponent

DEPENDENCIES = ["ups_hid"]

UpsHidButton = ups_hid_ns.class_("UpsHidButton", button.Button, cg.Component)

CONF_BEEPER_ACTION = "beeper_action"
CONF_TEST_ACTION = "test_action"
CONF_RECOVERY_ACTION = "recovery_action"

BEEPER_ACTIONS = {
    "enable": "enable",
    "disable": "disable", 
    "mute": "mute",
    "test": "test"
}

TEST_ACTIONS = {
    "battery_quick": "battery_quick",
    "battery_deep": "battery_deep",
    "battery_stop": "battery_stop",
    "ups_test": "ups_test",
    "ups_stop": "ups_stop"
}

# HID stall recovery + fault injection (#271). These work during a stall only
# when ups_hid's stall_recovery.fail_fast is on -- otherwise the main loop is
# blocked and the press is never processed.
RECOVERY_ACTIONS = {
    "usb_port_reset": "usb_port_reset",
    "reboot": "reboot",
    "inject_stall": "inject_stall",
    "clear_injected_stall": "clear_injected_stall",
}


# Exactly one of beeper_action, test_action, recovery_action
def validate_button_config(config):
    given = [k for k in (CONF_BEEPER_ACTION, CONF_TEST_ACTION, CONF_RECOVERY_ACTION) if k in config]
    if len(given) > 1:
        raise cv.Invalid(f"Specify only one of beeper_action, test_action, recovery_action (got {given})")
    if not given:
        raise cv.Invalid("Must specify one of 'beeper_action', 'test_action' or 'recovery_action'")
    return config

CONFIG_SCHEMA = cv.All(
    button.button_schema(UpsHidButton).extend({
        cv.GenerateID(CONF_UPS_HID_ID): cv.use_id(UpsHidComponent),
        cv.Optional(CONF_BEEPER_ACTION): cv.enum(BEEPER_ACTIONS, lower=True),
        cv.Optional(CONF_TEST_ACTION): cv.enum(TEST_ACTIONS, lower=True),
        cv.Optional(CONF_RECOVERY_ACTION): cv.enum(RECOVERY_ACTIONS, lower=True),
    }).extend(cv.COMPONENT_SCHEMA),
    validate_button_config,
)


async def to_code(config):
    var = await button.new_button(config)
    await cg.register_component(var, config)

    parent = await cg.get_variable(config[CONF_UPS_HID_ID])
    cg.add(var.set_ups_hid_parent(parent))
    
    # Set action based on which type was configured
    if CONF_BEEPER_ACTION in config:
        cg.add(var.set_beeper_action(config[CONF_BEEPER_ACTION]))
    elif CONF_TEST_ACTION in config:
        cg.add(var.set_test_action(config[CONF_TEST_ACTION]))
    elif CONF_RECOVERY_ACTION in config:
        cg.add(var.set_recovery_action(config[CONF_RECOVERY_ACTION]))