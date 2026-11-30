import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.components import climate, sensor, binary_sensor, button, switch, remote_transmitter, text_sensor
from esphome.const import (
    CONF_ID,
    CONF_NAME,
    ENTITY_CATEGORY_DIAGNOSTIC,
    ENTITY_CATEGORY_CONFIG,
    UNIT_CELSIUS,
    UNIT_PERCENT,
    UNIT_SECOND,
)

DEPENDENCIES = ["remote_transmitter"]
AUTO_LOAD = ["sensor", "binary_sensor", "button", "switch", "text_sensor"]
CODEOWNERS = ["@srnoth"]

fcc_ns = cg.esphome_ns.namespace("furrion_chill_cube")
FurrionChillCube = fcc_ns.class_("FurrionChillCube", climate.Climate, cg.Component)

# Button classes
DisplayToggleButton = fcc_ns.class_("DisplayToggleButton", button.Button)
TurboOnButton = fcc_ns.class_("TurboOnButton", button.Button)
TurboOffButton = fcc_ns.class_("TurboOffButton", button.Button)
SwingOnButton = fcc_ns.class_("SwingOnButton", button.Button)
SwingOffButton = fcc_ns.class_("SwingOffButton", button.Button)
VaneStepButton = fcc_ns.class_("VaneStepButton", button.Button)

# Switch classes
VaneMemorySwitch = fcc_ns.class_("VaneMemorySwitch", switch.Switch)

# Config keys
CONF_TRANSMITTER_ID = "transmitter_id"
CONF_INSIDE_TEMPERATURE = "inside_temperature"
CONF_INSIDE_TEMPERATURE_IS_FAHRENHEIT = "inside_temperature_is_fahrenheit"
CONF_OUTSIDE_TEMPERATURE = "outside_temperature"
CONF_OUTSIDE_TEMPERATURE_IS_FAHRENHEIT = "outside_temperature_is_fahrenheit"
CONF_OUTSIDE_LOCKOUT_TEMP = "outside_lockout_temp"
CONF_MODE_SWITCH_IDLE_MIN = "mode_switch_idle_min"
CONF_MODE_SWITCH_EVENT_MIN = "mode_switch_event_min"
CONF_MODE_SWITCH_TEMP_OFFSET = "mode_switch_temp_offset"
CONF_MODE_SWITCH_OFF = "mode_switch_off_time"
CONF_CHANGEOVER_TREND_WINDOW = "changeover_trend_window"
CONF_CHANGEOVER_TREND_MIN = "changeover_trend_min"
# Configurable gear ladders + transition quirks + CS transmit cadence.
# Gears are (gear_number → CS offset from the °C setpoint anchor). Quirks are
# path-dependent transition maneuvers: on a matching (mode, from→to) gear change,
# the controller holds `via_offset` CS for `duration`, re-asserting every
# `quirk_transmit_interval`, then re-evaluates the correct gear. See PHASE2 / session_log.
CONF_COOL_GEARS = "cool_gears"
CONF_HEAT_GEARS = "heat_gears"
CONF_GEAR = "gear"
CONF_CS_OFFSET = "cs_offset"
CONF_GEAR_FAN = "fan"
CONF_COOL_LADDER = "cool_ladder"
CONF_HEAT_LADDER = "heat_ladder"
CONF_MODULATION_SPACING = "modulation_spacing"
CONF_MODULATION_SPAN = "modulation_span"
CONF_MODULATION_HYSTERESIS = "modulation_hysteresis"
CONF_LADDER_START = "start"
CONF_LADDER_STOP = "stop"
CONF_LADDER_IDLE = "idle"
CONF_QUIRKS = "quirks"
CONF_QUIRK_MODE = "mode"
CONF_QUIRK_FROM = "from_gear"
CONF_QUIRK_TO = "to_gear"
CONF_QUIRK_VIA_OFFSET = "via_offset"
CONF_QUIRK_VIA_FAN = "via_fan"
CONF_QUIRK_ESCAPE_UP = "escape_up"
CONF_QUIRK_DURATION = "duration"

# Fan value for the C++ setters (add_*_gear / add_quirk): a Midea board PERCENT — 0 = auto,
# 20/40/60/80/100 = the five fixed blower speeds (2026-09-07; the low/med/high names are gone —
# they mapped to 40/60/100 and hid the 20 and 80 rungs). -1 = unset (→ auto on the wire).
_FAN_PCTS = (0, 20, 40, 60, 80, 100)


def _fan_value(value):
    if isinstance(value, str) and value.strip().lower() == "auto":
        return 0
    try:
        v = int(value)
    except (TypeError, ValueError):
        raise cv.Invalid("fan must be 'auto' or one of 20/40/60/80/100 (board percent)")
    if v not in _FAN_PCTS:
        raise cv.Invalid("fan must be 'auto' or one of 20/40/60/80/100 (board percent)")
    return v


_FAN_NAMES = _fan_value


def _fan_int(row, key):
    """The validated fan percent in row[key] (0 = auto), or -1 if absent."""
    return row[key] if key in row else -1
CONF_QUIRK_DURATION_DEFAULT = "quirk_duration"
CONF_CS_TRANSMIT_INTERVAL = "cs_transmit_interval"
CONF_QUIRK_TRANSMIT_INTERVAL = "quirk_transmit_interval"
CONF_MODE_RESEND_DELAY = "mode_resend_delay"
CONF_GEAR_SCRIPT_TIMEOUT = "gear_script_timeout"
CONF_GEAR_STEP_C = "gear_step_c"
# Timed vane positioning (per-mode delay + interval; ESPHome time format, no defaults)
CONF_HEAT_VENT_MOVE_DELAY = "heat_vent_move_delay"
CONF_HEAT_VENT_INTERVAL = "heat_final_position_interval"
CONF_COOL_VENT_MOVE_DELAY = "cool_vent_move_delay"
CONF_COOL_VENT_INTERVAL = "cool_final_position_interval"
CONF_USE_FAHRENHEIT = "use_fahrenheit"
CONF_TEST_MODE = "test_mode"
# Phase 2 adaptive equilibrium-gear controller (cool mode)
CONF_ADAPTIVE_ENABLE = "adaptive_enable"
CONF_VENT_FAN = "vent_fan"
# Unit power / load shed / display (2026-11-09). All optional; each input left out = feature off.
CONF_LOAD_SHED = "load_shed"                        # ON = shed: running unit → fan-only, compressor off
CONF_LOAD_SHED_FAN = "load_shed_fan"                # fan held while shed (board percent)
CONF_UNIT_POWER = "unit_power"                      # ON = the unit has 120 V; left out = always powered
CONF_POWER_LOSS_TIME = "power_loss_time"            # OFF this long = a real outage (shorter = ignored)
CONF_DISPLAY_OFF_ON_RESTORE = "display_off_on_power_restore"   # true = toggle the display after an outage
CONF_DISPLAY_OFF_DELAY = "display_off_delay"        # restore → display toggle
CONF_EXTERNAL_AUX_HEAT_RUNNING = "external_aux_heat_running"   # ON = another heater is heating now (2026-11-09)
CONF_EXTERNAL_AUX_HEAT_ENABLED = "external_aux_heat_enabled"   # ON = an aux heater is switched on (2026-11-20)
CONF_FAN_FEEDFORWARD_GEARS = "fan_feedforward_gears"
# Setpoint-transition preload (fix-setpoint-transition-integral, 2026-08-02)
CONF_SP_PRELOAD_FACTOR = "sp_preload_factor"
# Heat-side override (2026-11-17): unset = same as sp_preload_factor (bit-identical)
CONF_HEAT_SP_PRELOAD_FACTOR = "heat_sp_preload_factor"
CONF_APPROACH_LEAD = "approach_lead"
# OFF-entry lead override (2026-08-06): an OFF-fired approach rides the 305s clamped start, so its
# lead should match machine readiness (clamp + latency), not the idle-side comfort lead. Unset =
# approach_lead applies to both entry states. approach_lead stays the master enable.
CONF_APPROACH_LEAD_OFF = "approach_lead_off"
# Crossing preload (2026-08-10; sampling reversed 2026-08-14): one-shot bias floor at
# approach-hold → ladder handover, bias = max(bias, kd × drift_at_approach_engagement) — the
# trailing 3-min compressor-free slope captured when the approach hold fires. Configure the
# DERATED gain (0.75 × k_d≈20 ⇒ 15).
CONF_CROSSING_PRELOAD_KD = "crossing_preload_kd"
# Heat landing (2026-11-26): per-gear lead times to leave a heat gear by predicted time-to-crossing
# on a fast rise toward the heat setpoint. Unset = off (bit-identical).
CONF_HEAT_LANDING_LEADS = "heat_landing_leads"


def validate_mode_switch_temp_offset(value):
    """Parse '1F', '0.56C', or bare number (= Celsius). Returns float in °C."""
    if isinstance(value, (int, float)):
        return float(value)
    s = str(value).strip().upper()
    if s.endswith("F"):
        num = float(s[:-1].strip())
        return num * (5.0 / 9.0)  # °F delta → °C delta
    elif s.endswith("C"):
        return float(s[:-1].strip())
    else:
        return float(s)
CONF_HEAT_GEAR = "heat_gear"
CONF_COOL_GEAR = "cool_gear"
CONF_COMPRESSOR_OUTPUT = "compressor_output"
CONF_COMFORT_SENSE_VALUE = "comfort_sense_value"
CONF_DISPLAY_TOGGLE = "display_toggle"
CONF_TURBO_ON = "turbo_on"
CONF_TURBO_OFF = "turbo_off"
CONF_SWING_ON = "swing_on"
CONF_SWING_OFF = "swing_off"
CONF_VANE_STEP = "vane_step"
CONF_VANE_STEP_DURATION = "vane_step_duration"
# Per-mode vane memory (2026-09-29)
CONF_VANE_MEMORY = "vane_memory"
CONF_HEAT_VANE_DEFAULT = "heat_vane_default"
CONF_COOL_VANE_DEFAULT = "cool_vane_default"
CONF_HEAT_VANE_AUTO = "heat_vane_auto"
CONF_COOL_VANE_AUTO = "cool_vane_auto"
VANE_POSITIONS = ["fixed", "auto"]
CONF_DEBUG = "debug"
CONF_DEBUG_ACTIVE_IR_MODE = "debug_active_ir_mode"
CONF_DEBUG_LAST_ACTIVE_MODE = "debug_last_active_mode"
CONF_DEBUG_KICK_PHASE = "debug_kick_phase"
CONF_DEBUG_GEAR_DIFF = "debug_gear_diff"
CONF_DEBUG_TIME_IN_GEAR = "debug_time_in_gear"
CONF_DEBUG_IDLE_DURATION = "debug_idle_duration"
CONF_DEBUG_MODE_SWITCH_COOLDOWN = "debug_mode_switch_cooldown"
CONF_DEBUG_FAN_CLAMP_REMAINING = "debug_fan_clamp_remaining"
CONF_DEBUG_HEATER_LOCKED_OUT = "debug_heater_locked_out"
CONF_DEBUG_FAILSAFE_ACTIVE = "debug_failsafe_active"
CONF_DEBUG_BOOT_READY = "debug_boot_ready"
CONF_DEBUG_ADAPTIVE_BIAS_C = "debug_adaptive_bias_c"
CONF_DEBUG_ROOM_DRIFT = "debug_room_drift"
CONF_DEBUG_FAN_FEEDFORWARD = "debug_fan_feedforward"
CONF_DEBUG_EFFECTIVE_FAN = "debug_effective_fan"
CONF_DEBUG_RAISE_FREEZE = "debug_raise_freeze"
# Engine regime label (2026-09-04): text sensor, one word per controller state — see the
# priority list in publish_debug_state_(). Populated by debug: true like the numeric sensors.
CONF_DEBUG_REGIME = "debug_regime"

# (config_key, setter_name)
DEBUG_SENSOR_MAP = [
    (CONF_DEBUG_ACTIVE_IR_MODE, "set_debug_active_ir_mode_sensor"),
    (CONF_DEBUG_LAST_ACTIVE_MODE, "set_debug_last_active_mode_sensor"),
    (CONF_DEBUG_KICK_PHASE, "set_debug_kick_phase_sensor"),
    (CONF_DEBUG_GEAR_DIFF, "set_debug_gear_diff_sensor"),
    (CONF_DEBUG_TIME_IN_GEAR, "set_debug_time_in_gear_sensor"),
    (CONF_DEBUG_IDLE_DURATION, "set_debug_idle_duration_sensor"),
    (CONF_DEBUG_MODE_SWITCH_COOLDOWN, "set_debug_mode_switch_cooldown_sensor"),
    (CONF_DEBUG_FAN_CLAMP_REMAINING, "set_debug_fan_clamp_remaining_sensor"),
    (CONF_DEBUG_HEATER_LOCKED_OUT, "set_debug_heater_locked_out_sensor"),
    (CONF_DEBUG_FAILSAFE_ACTIVE, "set_debug_failsafe_active_sensor"),
    (CONF_DEBUG_BOOT_READY, "set_debug_boot_ready_sensor"),
    (CONF_DEBUG_ADAPTIVE_BIAS_C, "set_debug_adaptive_bias_c_sensor"),
    (CONF_DEBUG_ROOM_DRIFT, "set_debug_room_drift_sensor"),
    (CONF_DEBUG_FAN_FEEDFORWARD, "set_debug_fan_feedforward_sensor"),
    (CONF_DEBUG_EFFECTIVE_FAN, "set_debug_effective_fan_sensor"),
    (CONF_DEBUG_RAISE_FREEZE, "set_debug_raise_freeze_sensor"),
]

_DEBUG_SENSOR = sensor.sensor_schema(
    accuracy_decimals=0,
    entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
)
_DEBUG_SENSOR_C = sensor.sensor_schema(
    accuracy_decimals=2,
    unit_of_measurement=UNIT_CELSIUS,
    entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
)
_DEBUG_SENSOR_S = sensor.sensor_schema(
    accuracy_decimals=0,
    unit_of_measurement=UNIT_SECOND,
    entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
)
_DEBUG_SENSOR_DRIFT = sensor.sensor_schema(
    accuracy_decimals=3,
    unit_of_measurement="°C/min",
    entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
)

_DEBUG_TEXT = text_sensor.text_sensor_schema(
    entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
)

_DEBUG_SCHEMAS = {
    CONF_DEBUG_ACTIVE_IR_MODE: _DEBUG_SENSOR,
    CONF_DEBUG_LAST_ACTIVE_MODE: _DEBUG_SENSOR,
    CONF_DEBUG_KICK_PHASE: _DEBUG_SENSOR,
    CONF_DEBUG_GEAR_DIFF: _DEBUG_SENSOR_C,
    CONF_DEBUG_TIME_IN_GEAR: _DEBUG_SENSOR_S,
    CONF_DEBUG_IDLE_DURATION: _DEBUG_SENSOR_S,
    CONF_DEBUG_MODE_SWITCH_COOLDOWN: _DEBUG_SENSOR_S,
    CONF_DEBUG_FAN_CLAMP_REMAINING: _DEBUG_SENSOR_S,
    CONF_DEBUG_HEATER_LOCKED_OUT: _DEBUG_SENSOR,
    CONF_DEBUG_FAILSAFE_ACTIVE: _DEBUG_SENSOR,
    CONF_DEBUG_BOOT_READY: _DEBUG_SENSOR,
    CONF_DEBUG_ADAPTIVE_BIAS_C: _DEBUG_SENSOR_C,
    CONF_DEBUG_ROOM_DRIFT: _DEBUG_SENSOR_DRIFT,
    CONF_DEBUG_FAN_FEEDFORWARD: _DEBUG_SENSOR,
    CONF_DEBUG_EFFECTIVE_FAN: _DEBUG_SENSOR,
    # 0 = no raise freeze armed, 1 = cool freeze armed, 2 = heat freeze armed (2026-08-14)
    CONF_DEBUG_RAISE_FREEZE: _DEBUG_SENSOR,
}


def _auto_debug_sensors(config):
    """When debug: true, auto-populate any missing debug sensor configs."""
    if config.get(CONF_DEBUG):
        for key, _ in DEBUG_SENSOR_MAP:
            if key not in config:
                human_name = key.replace("debug_", "Debug ").replace("_", " ").title()
                schema = _DEBUG_SCHEMAS[key]
                # Build a complete config dict with all required fields,
                # then validate through the schema for defaults/normalization
                base = {
                    "name": human_name,
                    "disabled_by_default": False,
                }
                config[key] = schema(base)
        if CONF_DEBUG_REGIME not in config:
            config[CONF_DEBUG_REGIME] = _DEBUG_TEXT(
                {"name": "Debug Regime", "disabled_by_default": False}
            )
    return config


def _validate_vent_pairs(config):
    """A mode's timed vane positioning needs BOTH delay and interval, or neither;
    and a configured value must be > 0 (the C++ treats 0 as 'unset', which would
    silently disable the mode and surprise the user)."""
    for delay, interval, mode in [
        (CONF_HEAT_VENT_MOVE_DELAY, CONF_HEAT_VENT_INTERVAL, "heat"),
        (CONF_COOL_VENT_MOVE_DELAY, CONF_COOL_VENT_INTERVAL, "cool"),
    ]:
        if (delay in config) != (interval in config):
            raise cv.Invalid(
                f"Timed vane positioning for {mode} needs BOTH '{delay}' and "
                f"'{interval}' set (or neither)."
            )
        for key in (delay, interval):
            if key in config and config[key].total_milliseconds == 0:
                raise cv.Invalid(f"'{key}' must be greater than 0.")
    return config


def _validate_vane_memory(config):
    """The per-mode vane switches expose the vane memory, so they need it enabled."""
    if not config[CONF_VANE_MEMORY]:
        for key in (CONF_HEAT_VANE_AUTO, CONF_COOL_VANE_AUTO):
            if key in config:
                raise cv.Invalid(f"'{key}' needs '{CONF_VANE_MEMORY}: true'.")
    return config


def _validate_display_off(config):
    """The display toggle fires on the end of a detected outage, so it needs unit_power."""
    if config[CONF_DISPLAY_OFF_ON_RESTORE] and CONF_UNIT_POWER not in config:
        raise cv.Invalid(f"'{CONF_DISPLAY_OFF_ON_RESTORE}' needs '{CONF_UNIT_POWER}'.")
    return config


# ── Configurable ladders + quirks ───────────────────────────────────────────
# One gear row: gear number, CS offset (°C) from the setpoint anchor, and an optional commanded
# fan (auto | 20 | 40 | 60 | 80 | 100 — board percent). When `fan` is set the controller commands
# it while holding this gear (gear 0 included); omitted → auto. There is no HA fan entity.
GEAR_SCHEMA = cv.Schema(
    {
        cv.Required(CONF_GEAR): cv.int_range(min=0, max=7),
        cv.Required(CONF_CS_OFFSET): cv.int_range(min=-15, max=15),
        cv.Optional(CONF_GEAR_FAN): _FAN_NAMES,
    }
)

# One quirk: a path-dependent transition maneuver. On a `mode` gear change from `from_gear`→
# `to_gear`, hold `via_offset` CS (and, if set, `via_fan`) for `duration` (or the global
# quirk_duration if unset), then re-evaluate. from_gear -1 = OFF (a clamped start), 0 = idle.
# escape_up releases the maneuver early if a higher gear is demanded (default: true iff from_gear -1).
QUIRK_SCHEMA = cv.Schema(
    {
        cv.Required(CONF_QUIRK_MODE): cv.one_of("cool", "heat", lower=True),
        cv.Required(CONF_QUIRK_FROM): cv.int_range(min=-1, max=7),
        cv.Required(CONF_QUIRK_TO): cv.int_range(min=0, max=7),
        cv.Required(CONF_QUIRK_VIA_OFFSET): cv.int_range(min=-15, max=15),
        cv.Optional(CONF_QUIRK_VIA_FAN): _FAN_NAMES,
        cv.Optional(CONF_QUIRK_ESCAPE_UP): cv.boolean,
        cv.Optional(CONF_QUIRK_DURATION): cv.positive_time_period_milliseconds,
    }
)

# Ladder = gear-selection thresholds (diff = room − target, °C). Modulation rungs
# (1↔2, 2↔3, …) are auto-built from spacing S: up-trip(n→n+1) = n·S, down-trip =
# n·S − hysteresis. start (0→1), stop (1→0), idle (0→−1) are pinned off-grid.
# Signs: cool positive-is-hot, heat negative-is-cold (caller supplies signed pins).
# S comes from ONE of: `modulation_spacing` (fixed °C per rung) or `modulation_span` (°C from the
# grid origin to the trip into the TOP gear; S = span / (max_gear − 1), so the ladder auto-scales
# with the gear count — more gears = tighter shift points; 2026-09-07). Neither → span 1.65
# (= the shipped 4-gear cool ladder, 3 × 0.55).
LADDER_SCHEMA = cv.Schema(
    {
        cv.Optional(CONF_MODULATION_SPACING): cv.float_,
        cv.Optional(CONF_MODULATION_SPAN, default=1.65): cv.float_,
        cv.Optional(CONF_MODULATION_HYSTERESIS, default=0.0): cv.float_,
        cv.Required(CONF_LADDER_START): cv.float_,
        cv.Required(CONF_LADDER_STOP): cv.float_,
        cv.Required(CONF_LADDER_IDLE): cv.float_,
    }
)

# Defaults reproduce the shipped behavior bit-identically.
_DEFAULT_COOL_GEARS = [
    {CONF_GEAR: 0, CONF_CS_OFFSET: -5},  # idle (raw, unclamped)
    {CONF_GEAR: 1, CONF_CS_OFFSET: -2},  # LOW
    {CONF_GEAR: 2, CONF_CS_OFFSET: 0},   # MED
    {CONF_GEAR: 3, CONF_CS_OFFSET: 3},   # MAX
]
_DEFAULT_HEAT_GEARS = [
    {CONF_GEAR: 0, CONF_CS_OFFSET: 5},   # idle (raw, unclamped)
    {CONF_GEAR: 1, CONF_CS_OFFSET: 1},
    {CONF_GEAR: 2, CONF_CS_OFFSET: 0},
    {CONF_GEAR: 3, CONF_CS_OFFSET: -1},
]
_DEFAULT_COOL_LADDER = {
    CONF_MODULATION_SPACING: 0.55,
    CONF_MODULATION_HYSTERESIS: 0.0,
    CONF_LADDER_START: 0.35,
    CONF_LADDER_STOP: 0.15,
    CONF_LADDER_IDLE: -0.30,
}
_DEFAULT_HEAT_LADDER = {
    CONF_MODULATION_SPACING: 0.55,
    CONF_MODULATION_HYSTERESIS: 0.0,
    CONF_LADDER_START: -0.35,
    CONF_LADDER_STOP: -0.15,
    CONF_LADDER_IDLE: 0.30,
}
# Default quirks reproduce the v1 behavior — INCLUDING the OFF→gear clamped starts, which v1
# hardcoded in C++ and v2 expresses as from_gear:-1 quirks (escape_up defaults true for from:-1):
#   cool OFF→MED (-1→2) via SP+1, fan=40 %, 305s: the clamped cold-start (caps the startup spike;
#     drops early if MAX is demanded). The cool cold-start floor (2) is derived from this quirk.
#   cool idle→LOW (0→1) via SP+0, 90s: holds the restart CS across the ~3-min anti-short-cycle lockout.
#   cool MAX→MED (3→2) via SP−1, global quirk_duration (60s): re-seat the path-dependent MED (2026-07-09).
#   heat OFF→g1 (-1→1) via SP+0, fan=40 %, 305s: the heat clamped cold-start.
_DEFAULT_QUIRKS = [
    {CONF_QUIRK_MODE: "cool", CONF_QUIRK_FROM: -1, CONF_QUIRK_TO: 2, CONF_QUIRK_VIA_OFFSET: 1,
     CONF_QUIRK_VIA_FAN: 40, CONF_QUIRK_DURATION: "305s"},
    {CONF_QUIRK_MODE: "cool", CONF_QUIRK_FROM: 0, CONF_QUIRK_TO: 1, CONF_QUIRK_VIA_OFFSET: 0,
     CONF_QUIRK_DURATION: "90s"},
    {CONF_QUIRK_MODE: "cool", CONF_QUIRK_FROM: 3, CONF_QUIRK_TO: 2, CONF_QUIRK_VIA_OFFSET: -1},
    {CONF_QUIRK_MODE: "heat", CONF_QUIRK_FROM: -1, CONF_QUIRK_TO: 1, CONF_QUIRK_VIA_OFFSET: 0,
     CONF_QUIRK_VIA_FAN: 40, CONF_QUIRK_DURATION: "305s"},
]


def _validate_gears(key):
    """Gear numbers must be unique and contiguous 0..N (0 = idle, required). The selection loops
    and auto-built ladder assume a contiguous run with no gaps."""
    def validator(value):
        seen = set()
        for row in value:
            g = row[CONF_GEAR]
            if g in seen:
                raise cv.Invalid(f"{key}: gear {g} listed more than once")
            seen.add(g)
        if 0 not in seen:
            raise cv.Invalid(f"{key}: must define gear 0 (idle) offset")
        n = max(seen)
        missing = [g for g in range(0, n + 1) if g not in seen]
        if missing:
            raise cv.Invalid(f"{key}: gears must be contiguous 0..{n}; missing {missing}")
        return value
    return validator


CONFIG_SCHEMA = cv.All(
    climate.climate_schema(FurrionChillCube)
    .extend(
        {
            cv.Required(CONF_TRANSMITTER_ID): cv.use_id(
                remote_transmitter.RemoteTransmitterComponent
            ),
            cv.Required(CONF_INSIDE_TEMPERATURE): cv.use_id(sensor.Sensor),
            cv.Optional(CONF_INSIDE_TEMPERATURE_IS_FAHRENHEIT, default=False): cv.boolean,
            cv.Optional(CONF_OUTSIDE_TEMPERATURE): cv.use_id(sensor.Sensor),
            cv.Optional(CONF_OUTSIDE_TEMPERATURE_IS_FAHRENHEIT, default=False): cv.boolean,
            # Below this outside temp (°F), heating is locked out. Default 35°F ≈ 1.7°C
            cv.Optional(CONF_OUTSIDE_LOCKOUT_TEMP, default=35.0): cv.float_range(
                min=-40.0, max=120.0
            ),
            # Mode switch tunables (all optional with sensible defaults)
            # Minutes the compressor must be at idle (gear 0) before allowing mode switch
            cv.Optional(CONF_MODE_SWITCH_IDLE_MIN, default=10): cv.int_range(min=1, max=60),
            # Minutes since last fresh start before another mode change is allowed
            cv.Optional(CONF_MODE_SWITCH_EVENT_MIN, default=20): cv.int_range(min=1, max=120),
            # Room must be this far past the setpoint before 0→-1. Accepts "1F", "0.56C", or bare = °C
            cv.Optional(CONF_MODE_SWITCH_TEMP_OFFSET, default="1F"): validate_mode_switch_temp_offset,
            # Off-dwell enforced on EVERY heat↔cool transition (direct user flip AND
            # natural HEAT_COOL handoff) and any re-engage from -1. ESPHome time format
            # (e.g. "60s", "90s", "1min"). Default 60s.
            cv.Optional(CONF_MODE_SWITCH_OFF, default="60s"): cv.positive_time_period_milliseconds,
            # HEAT_COOL auto-changeover supervisor (2026-09-30): after mode_switch_idle_min at idle,
            # the wrong-way room trend must be sustained over this window (net ≥ changeover_trend_min,
            # no pullback > ~1 sensor step). Max 15 min = the on-device trend ring's reach.
            cv.Optional(CONF_CHANGEOVER_TREND_WINDOW, default="10min"): cv.All(
                cv.positive_time_period_milliseconds,
                cv.Range(min=cv.TimePeriod(minutes=2), max=cv.TimePeriod(minutes=15)),
            ),
            # Minimum net wrong-way move across the window. "0.1F", "0.05C", or bare = °C.
            cv.Optional(CONF_CHANGEOVER_TREND_MIN, default="0.1F"): validate_mode_switch_temp_offset,
            # Timed vane positioning (optional, no defaults → feature off if unset). On an
            # OFF→active start, wait <move_delay> then run the vane <interval> and stop, landing
            # it at a fixed mode-specific position. A mode runs only if BOTH its values are set.
            cv.Optional(CONF_HEAT_VENT_MOVE_DELAY): cv.positive_time_period_milliseconds,
            cv.Optional(CONF_HEAT_VENT_INTERVAL): cv.positive_time_period_milliseconds,
            cv.Optional(CONF_COOL_VENT_MOVE_DELAY): cv.positive_time_period_milliseconds,
            cv.Optional(CONF_COOL_VENT_INTERVAL): cv.positive_time_period_milliseconds,
            # Manual vane-step nudge: each press of the vane_step button pulses the swing
            # ON then OFF after this duration, for a uniform incremental move. Default 0.5s.
            cv.Optional(CONF_VANE_STEP_DURATION, default="0.5s"): cv.positive_time_period_milliseconds,
            # Per-mode vane memory: remember swing (auto = oscillate / fixed = timed positioning)
            # separately for heat and cool and re-apply it on every mode change. The defaults
            # apply until a mode's value is first saved.
            cv.Optional(CONF_VANE_MEMORY, default=False): cv.boolean,
            cv.Optional(CONF_HEAT_VANE_DEFAULT, default="fixed"): cv.one_of(*VANE_POSITIONS, lower=True),
            cv.Optional(CONF_COOL_VANE_DEFAULT, default="auto"): cv.one_of(*VANE_POSITIONS, lower=True),
            # Configurable gear CS-offset tables (gear → °C offset from setpoint).
            cv.Optional(CONF_COOL_GEARS, default=_DEFAULT_COOL_GEARS): cv.All(
                cv.ensure_list(GEAR_SCHEMA), _validate_gears("cool_gears")
            ),
            cv.Optional(CONF_HEAT_GEARS, default=_DEFAULT_HEAT_GEARS): cv.All(
                cv.ensure_list(GEAR_SCHEMA), _validate_gears("heat_gears")
            ),
            # Gear-selection ladders (auto-built from spacing + pinned start/stop/idle).
            cv.Optional(CONF_COOL_LADDER, default=_DEFAULT_COOL_LADDER): LADDER_SCHEMA,
            cv.Optional(CONF_HEAT_LADDER, default=_DEFAULT_HEAT_LADDER): LADDER_SCHEMA,
            # Path-dependent transition quirks (see QUIRK_SCHEMA).
            cv.Optional(CONF_QUIRKS, default=_DEFAULT_QUIRKS): cv.ensure_list(QUIRK_SCHEMA),
            # Uniform quirk hold (per-quirk `duration` overrides). Default 60s.
            cv.Optional(CONF_QUIRK_DURATION_DEFAULT, default="60s"): cv.positive_time_period_milliseconds,
            # CS re-transmit cadence: normal heartbeat + denser re-assert during a quirk.
            cv.Optional(CONF_CS_TRANSMIT_INTERVAL, default="10s"): cv.positive_time_period_milliseconds,
            cv.Optional(CONF_QUIRK_TRANSMIT_INTERVAL, default="5s"): cv.positive_time_period_milliseconds,
            # One-shot reinforcement of every main mode frame (mode/setpoint/fan) this long after
            # transmit; 0s (default) = no resend. Mode frames have no heartbeat, unlike CS frames.
            cv.Optional(CONF_MODE_RESEND_DELAY, default="0s"): cv.positive_time_period_milliseconds,
            # Gear-script mode (2026-09-05): a scripted gear (set_script_gear from YAML) replaces the
            # logic ladder's pick while the production control ladder executes it. The scripted gear
            # expires this long after its last (re)assert → production resumes. Minimum 60s: the
            # on-device sequencer restamps once a minute, so a shorter expiry would stall a run
            # (bug-check R1); the expiry is the safety net, so it cannot be disabled.
            cv.Optional(CONF_GEAR_SCRIPT_TIMEOUT, default="15min"): cv.All(
                cv.positive_time_period_milliseconds,
                cv.Range(min=cv.TimePeriod(seconds=60)),
            ),
            # Fan feedforward scale: °C of eff_diff per fan-gear (adaptive cool). NOTE:
            # historically tied to modulation spacing; left at 0.25 for behavior-parity.
            cv.Optional(CONF_GEAR_STEP_C, default=0.25): cv.float_range(min=0.0, max=2.0),
            # Target temperature encoding sent to the unit via Toshiba IR.
            # true (default) = Fahrenheit (RAC-PT1411HWRU F-protocol, 60-86°F,
            #   FAH flag set, unit panel displays °F).
            # false          = Celsius (RAC-PT1411HWRU C-protocol, 16-30°C,
            #   unit panel displays °C).
            # NOTE: This only affects the on-the-wire target byte and what the
            # unit's own display shows. Gear-CS math anchors on the unit's
            # internal target (furrion_setpoint_c_): the °C-rounded HA target,
            # except F-protocol heat = the unit's floored 0.5 °C setpoint
            # (Midea F→C table), see compute_setpoint_c_().
            cv.Optional(CONF_USE_FAHRENHEIT, default=True): cv.boolean,
            # Bench test harness: when true, loop() is inert and the unit is driven only by the
            # test_* hooks (from a YAML sequencer). Production controller suspended. Default false.
            cv.Optional(CONF_TEST_MODE, default=False): cv.boolean,
            # Phase 2 adaptive equilibrium-gear controller (cool mode).
            # When enabled, a slow integral floats the cool ladder's operating point to the
            # gear that sustains the current (unobservable-from-outside) load, so the room
            # holds setpoint with a gentle ±1-gear cycle on any day instead of swinging.
            # false (default) = identical to the static ladder. See PHASE2_ADAPTIVE_DESIGN.md.
            cv.Optional(CONF_ADAPTIVE_ENABLE, default=False): cv.boolean,
            # Optional observed-disturbance input: the CO2/fresh-air vent fan. While ON, a
            # fixed feedforward biases cooling up and the integral is frozen across the edge.
            cv.Optional(CONF_VENT_FAN): cv.use_id(binary_sensor.BinarySensor),
            # Unit power / load shed / display (2026-11-09). Binary inputs, normally imported from HA.
            # load_shed ON: a running unit goes fan-only at load_shed_fan (vent open, compressor off); a unit
            # the controller has OFF stays OFF. OFF again: normal control resumes as a start from OFF.
            cv.Optional(CONF_LOAD_SHED): cv.use_id(binary_sensor.BinarySensor),
            cv.Optional(CONF_LOAD_SHED_FAN, default=20): cv.All(_FAN_NAMES, cv.int_range(min=20, max=100)),
            # unit_power OFF for power_loss_time: the controller stands down (no IR, action off); when it
            # comes back ON it re-commands the unit from OFF at whatever the room needs now. The first
            # report after a reboot only initialises (a reboot is never an outage).
            cv.Optional(CONF_UNIT_POWER): cv.use_id(binary_sensor.BinarySensor),
            cv.Optional(CONF_POWER_LOSS_TIME, default="1s"): cv.positive_time_period_milliseconds,
            # display_off_on_power_restore true: one display toggle display_off_delay after a real outage
            # ends (the unit powers up with its display lit). false/unset: leave the display alone. Needs
            # unit_power when true.
            cv.Optional(CONF_DISPLAY_OFF_ON_RESTORE, default=False): cv.boolean,
            cv.Optional(CONF_DISPLAY_OFF_DELAY, default="10s"): cv.positive_time_period_milliseconds,
            # external_aux_heat_running ON: another heater (not this unit) is heating the room. Cooling is held
            # off (a unit in cool goes OFF); after it stops, cool returns only through the HEAT_COOL changeover
            # rule (room past the heat target + offset, idle + trend window, sustained rise). Heat untouched.
            cv.Optional(CONF_EXTERNAL_AUX_HEAT_RUNNING): cv.use_id(binary_sensor.BinarySensor),
            # external_aux_heat_enabled ON: at least one aux heater is switched on (running or idle). OFF = all
            # switched off → no aux latch. Left out = always enabled. A setpoint / mode change re-sets the aux
            # latch (room < heat target) only while enabled.
            cv.Optional(CONF_EXTERNAL_AUX_HEAT_ENABLED): cv.use_id(binary_sensor.BinarySensor),
            # Gear-equivalents of feedforward applied while the vent fan runs (field-tuned).
            cv.Optional(CONF_FAN_FEEDFORWARD_GEARS, default=1): cv.int_range(min=0, max=3),
            # Setpoint-transition preload (default 0 = OFF = bit-identical; needs
            # adaptive_enable — silently inert without it). Fraction of a committed user
            # setpoint change (°C, demand direction: cool drop / heat raise) added to that
            # mode's integral bias immediately, gated on real demand at the new target — trip
            # data 2026-07-30..08-02 showed ~0.3 °C bias needed per °C of drop; run below that
            # so the integral tops up the remainder (under-prediction is the safe side).
            cv.Optional(CONF_SP_PRELOAD_FACTOR, default=0.0): cv.float_range(min=0.0, max=1.0),
            # Heat SP-raise preload, separate from the cool one (2026-11-17). The cool factor was
            # tuned on cool trip data; on heat (oversized unit, no low gears below heat g1) a
            # 60->70 raise preloaded +1.39 C and every downshift ran ~2.5 F late (11-07 +3.0 F,
            # 11-17 +1.8 F overshoot). Unset = sp_preload_factor (bit-identical); 0 = off.
            cv.Optional(CONF_HEAT_SP_PRELOAD_FACTOR): cv.float_range(min=0.0, max=1.0),
            # Approach-side predictive re-engagement (default 0s = OFF = bit-identical). When the
            # room drifts toward the setpoint (sun warming toward a cool SP / envelope loss sinking
            # toward a heat SP) and the predicted crossing is within this lead time, engage gear 1
            # early and hold it to the crossing — airflow before stuffiness, compressor staged by
            # the unit's own CS modulation. Trigger is predicted time-to-crossing, NOT the SP
            # change, so storage mode (SP parked far away) stays fully off by construction.
            cv.Optional(CONF_APPROACH_LEAD, default="0s"): cv.positive_time_period_milliseconds,
            # OFF-entry lead (see CONF_APPROACH_LEAD_OFF note above). Unset = use approach_lead.
            cv.Optional(CONF_APPROACH_LEAD_OFF): cv.positive_time_period_milliseconds,
            # Crossing preload (default 0 = OFF = bit-identical; needs adaptive_enable + an
            # approach hold to ever fire). Bias floor gain in minutes: at the moment an approach
            # hold hands the ladder over, bias = max(bias, kd × drift_at_approach_engagement
            # — the trailing 3-min compressor-free slope captured at hold-fire). k_d ≈ 20
            # across four measured regimes; configure the derated value (15 = 0.75 × 20) so the
            # floor under-predicts and the integral tops up. max() never unwinds retained bias.
            cv.Optional(CONF_CROSSING_PRELOAD_KD, default=0.0): cv.float_range(
                min=0.0, max=60.0
            ),
            # Heat landing (default unset = OFF = bit-identical). List of lead times, first entry =
            # leave gear 1 (→ idle), second = leave gear 2, ...; higher gears reuse the last entry.
            # On a real recovery rise (room ≥ 0.6 C above its ~60-min trough, rising > 0.05 C/min)
            # each heat gear steps down once the predicted crossing (distance / 3-min drift) is within
            # its lead, so the unit's minutes-long wind-down ends at the setpoint instead of after it.
            # While landing: no heat upshift, no idle re-engage, heat integral frozen; released when
            # the room reaches the band, the rise stalls (< 0.02 C/min), on a user change or at 20 min.
            cv.Optional(CONF_HEAT_LANDING_LEADS): cv.All(
                cv.ensure_list(cv.positive_time_period_milliseconds), cv.Length(min=1, max=7)
            ),
            # Diagnostic sensors (optional)
            cv.Optional(CONF_HEAT_GEAR): sensor.sensor_schema(
                accuracy_decimals=0,
                entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
            ),
            cv.Optional(CONF_COOL_GEAR): sensor.sensor_schema(
                accuracy_decimals=0,
                entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
            ),
            cv.Optional(CONF_COMPRESSOR_OUTPUT): sensor.sensor_schema(
                unit_of_measurement=UNIT_PERCENT,
                accuracy_decimals=1,
                entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
            ),
            cv.Optional(CONF_COMFORT_SENSE_VALUE): sensor.sensor_schema(
                accuracy_decimals=0,
                entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
            ),
            # Debug mode: auto-creates diagnostic sensors for internal state
            cv.Optional(CONF_DEBUG, default=False): cv.boolean,
            # Debug sensors (auto-populated when debug: true, or add individually)
            cv.Optional(CONF_DEBUG_ACTIVE_IR_MODE): _DEBUG_SENSOR,
            cv.Optional(CONF_DEBUG_LAST_ACTIVE_MODE): _DEBUG_SENSOR,
            cv.Optional(CONF_DEBUG_KICK_PHASE): _DEBUG_SENSOR,
            cv.Optional(CONF_DEBUG_GEAR_DIFF): _DEBUG_SENSOR_C,
            cv.Optional(CONF_DEBUG_TIME_IN_GEAR): _DEBUG_SENSOR_S,
            cv.Optional(CONF_DEBUG_IDLE_DURATION): _DEBUG_SENSOR_S,
            cv.Optional(CONF_DEBUG_MODE_SWITCH_COOLDOWN): _DEBUG_SENSOR_S,
            cv.Optional(CONF_DEBUG_FAN_CLAMP_REMAINING): _DEBUG_SENSOR_S,
            cv.Optional(CONF_DEBUG_HEATER_LOCKED_OUT): _DEBUG_SENSOR,
            cv.Optional(CONF_DEBUG_FAILSAFE_ACTIVE): _DEBUG_SENSOR,
            cv.Optional(CONF_DEBUG_BOOT_READY): _DEBUG_SENSOR,
            cv.Optional(CONF_DEBUG_ADAPTIVE_BIAS_C): _DEBUG_SENSOR_C,
            cv.Optional(CONF_DEBUG_ROOM_DRIFT): _DEBUG_SENSOR_DRIFT,
            cv.Optional(CONF_DEBUG_FAN_FEEDFORWARD): _DEBUG_SENSOR,
            cv.Optional(CONF_DEBUG_EFFECTIVE_FAN): _DEBUG_SENSOR,
            cv.Optional(CONF_DEBUG_RAISE_FREEZE): _DEBUG_SENSOR,
            cv.Optional(CONF_DEBUG_REGIME): _DEBUG_TEXT,
            # Buttons (optional)
            cv.Optional(CONF_DISPLAY_TOGGLE): button.button_schema(
                DisplayToggleButton,
                entity_category=ENTITY_CATEGORY_CONFIG,
            ),
            cv.Optional(CONF_TURBO_ON): button.button_schema(
                TurboOnButton,
                entity_category=ENTITY_CATEGORY_CONFIG,
            ),
            cv.Optional(CONF_TURBO_OFF): button.button_schema(
                TurboOffButton,
                entity_category=ENTITY_CATEGORY_CONFIG,
            ),
            cv.Optional(CONF_SWING_ON): button.button_schema(
                SwingOnButton,
                entity_category=ENTITY_CATEGORY_CONFIG,
            ),
            cv.Optional(CONF_SWING_OFF): button.button_schema(
                SwingOffButton,
                entity_category=ENTITY_CATEGORY_CONFIG,
            ),
            cv.Optional(CONF_VANE_STEP): button.button_schema(
                VaneStepButton,
                entity_category=ENTITY_CATEGORY_CONFIG,
            ),
            # Per-mode vane memory switches (ON = auto). Need vane_memory: true.
            cv.Optional(CONF_HEAT_VANE_AUTO): switch.switch_schema(
                VaneMemorySwitch,
                entity_category=ENTITY_CATEGORY_CONFIG,
                icon="mdi:arrow-oscillating",
                default_restore_mode="DISABLED",  # the climate component persists + publishes the value
            ),
            cv.Optional(CONF_COOL_VANE_AUTO): switch.switch_schema(
                VaneMemorySwitch,
                entity_category=ENTITY_CATEGORY_CONFIG,
                icon="mdi:arrow-oscillating",
                default_restore_mode="DISABLED",  # the climate component persists + publishes the value
            ),
        }
    )
    .extend(cv.COMPONENT_SCHEMA),
    _auto_debug_sensors,
    _validate_vent_pairs,
    _validate_vane_memory,
    _validate_display_off,
)


async def to_code(config):
    var = await climate.new_climate(config)
    await cg.register_component(var, config)

    # Remote transmitter
    transmitter = await cg.get_variable(config[CONF_TRANSMITTER_ID])
    cg.add(var.set_transmitter(transmitter))

    # Inside temperature sensor (required)
    sens = await cg.get_variable(config[CONF_INSIDE_TEMPERATURE])
    cg.add(var.set_inside_temperature_sensor(sens))
    cg.add(var.set_inside_temperature_fahrenheit(config[CONF_INSIDE_TEMPERATURE_IS_FAHRENHEIT]))

    # Outside temperature sensor (optional)
    if CONF_OUTSIDE_TEMPERATURE in config:
        sens = await cg.get_variable(config[CONF_OUTSIDE_TEMPERATURE])
        cg.add(var.set_outside_temperature_sensor(sens))
        cg.add(
            var.set_outside_temperature_fahrenheit(config[CONF_OUTSIDE_TEMPERATURE_IS_FAHRENHEIT])
        )

    # Configuration values (in Fahrenheit, converted to Celsius internally)
    cg.add(var.set_outside_lockout_temp(config[CONF_OUTSIDE_LOCKOUT_TEMP]))
    cg.add(var.set_mode_switch_idle_min(config[CONF_MODE_SWITCH_IDLE_MIN]))
    cg.add(var.set_mode_switch_event_min(config[CONF_MODE_SWITCH_EVENT_MIN]))
    cg.add(var.set_mode_switch_temp_offset(config[CONF_MODE_SWITCH_TEMP_OFFSET]))
    cg.add(var.set_mode_switch_off_ms(config[CONF_MODE_SWITCH_OFF].total_milliseconds))
    cg.add(var.set_changeover_trend_window_ms(config[CONF_CHANGEOVER_TREND_WINDOW].total_milliseconds))
    cg.add(var.set_changeover_trend_min_c(config[CONF_CHANGEOVER_TREND_MIN]))
    cg.add(var.set_use_fahrenheit(config[CONF_USE_FAHRENHEIT]))
    cg.add(var.set_test_mode(config[CONF_TEST_MODE]))

    # Configurable gear tables (CS offset + optional commanded fan; -1 = unset)
    for row in config[CONF_COOL_GEARS]:
        cg.add(var.add_cool_gear(row[CONF_GEAR], row[CONF_CS_OFFSET], _fan_int(row, CONF_GEAR_FAN)))
    for row in config[CONF_HEAT_GEARS]:
        cg.add(var.add_heat_gear(row[CONF_GEAR], row[CONF_CS_OFFSET], _fan_int(row, CONF_GEAR_FAN)))

    # Gear-selection ladders (spacing + pinned start/stop/idle)
    cool_l = config[CONF_COOL_LADDER]
    cg.add(
        var.set_cool_ladder(
            cool_l.get(CONF_MODULATION_SPACING, -1.0),   # -1 = derive from span in build_ladders_
            cool_l[CONF_MODULATION_SPAN],
            cool_l[CONF_MODULATION_HYSTERESIS],
            cool_l[CONF_LADDER_START],
            cool_l[CONF_LADDER_STOP],
            cool_l[CONF_LADDER_IDLE],
        )
    )
    heat_l = config[CONF_HEAT_LADDER]
    cg.add(
        var.set_heat_ladder(
            heat_l.get(CONF_MODULATION_SPACING, -1.0),
            heat_l[CONF_MODULATION_SPAN],
            heat_l[CONF_MODULATION_HYSTERESIS],
            heat_l[CONF_LADDER_START],
            heat_l[CONF_LADDER_STOP],
            heat_l[CONF_LADDER_IDLE],
        )
    )

    # Transition quirks (per-quirk duration 0 = use global default; via_fan -1 = unset;
    # escape_up defaults to true iff from_gear == -1 — the OFF→gear clamped start's drop-early rule).
    default_quirk_ms = config[CONF_QUIRK_DURATION_DEFAULT].total_milliseconds
    for q in config[CONF_QUIRKS]:
        dur = q[CONF_QUIRK_DURATION].total_milliseconds if CONF_QUIRK_DURATION in q else 0
        escape_up = (
            q[CONF_QUIRK_ESCAPE_UP] if CONF_QUIRK_ESCAPE_UP in q else (q[CONF_QUIRK_FROM] == -1)
        )
        cg.add(
            var.add_quirk(
                q[CONF_QUIRK_MODE] == "heat",
                q[CONF_QUIRK_FROM],
                q[CONF_QUIRK_TO],
                q[CONF_QUIRK_VIA_OFFSET],
                _fan_int(q, CONF_QUIRK_VIA_FAN),
                escape_up,
                dur,
            )
        )
    cg.add(var.set_quirk_duration_ms(default_quirk_ms))
    cg.add(var.set_cs_transmit_interval_ms(config[CONF_CS_TRANSMIT_INTERVAL].total_milliseconds))
    cg.add(var.set_quirk_transmit_interval_ms(config[CONF_QUIRK_TRANSMIT_INTERVAL].total_milliseconds))
    cg.add(var.set_mode_resend_delay_ms(config[CONF_MODE_RESEND_DELAY].total_milliseconds))
    cg.add(var.set_script_timeout_ms(config[CONF_GEAR_SCRIPT_TIMEOUT].total_milliseconds))
    cg.add(var.set_gear_step_c(config[CONF_GEAR_STEP_C]))

    # Timed vane positioning (optional; only plumbed when set)
    for key, setter in [
        (CONF_HEAT_VENT_MOVE_DELAY, "set_heat_vent_move_delay_ms"),
        (CONF_HEAT_VENT_INTERVAL, "set_heat_vent_interval_ms"),
        (CONF_COOL_VENT_MOVE_DELAY, "set_cool_vent_move_delay_ms"),
        (CONF_COOL_VENT_INTERVAL, "set_cool_vent_interval_ms"),
    ]:
        if key in config:
            cg.add(getattr(var, setter)(config[key].total_milliseconds))
    cg.add(var.set_vane_step_duration_ms(config[CONF_VANE_STEP_DURATION].total_milliseconds))

    # Per-mode vane memory (+ optional switches)
    if config[CONF_VANE_MEMORY]:
        cg.add(var.set_vane_memory_enabled(True))
        cg.add(var.set_heat_vane_default(config[CONF_HEAT_VANE_DEFAULT] == "auto"))
        cg.add(var.set_cool_vane_default(config[CONF_COOL_VANE_DEFAULT] == "auto"))
    for key, is_heat, setter in [
        (CONF_HEAT_VANE_AUTO, True, "set_heat_vane_switch"),
        (CONF_COOL_VANE_AUTO, False, "set_cool_vane_switch"),
    ]:
        if key in config:
            sw = await switch.new_switch(config[key])
            await cg.register_parented(sw, config[CONF_ID])
            cg.add(sw.set_is_heat(is_heat))
            cg.add(getattr(var, setter)(sw))

    # Phase 2 adaptive equilibrium-gear controller (cool mode)
    cg.add(var.set_adaptive_enable(config[CONF_ADAPTIVE_ENABLE]))
    cg.add(var.set_fan_feedforward_gears(config[CONF_FAN_FEEDFORWARD_GEARS]))
    cg.add(var.set_sp_preload_factor(config[CONF_SP_PRELOAD_FACTOR]))
    cg.add(
        var.set_heat_sp_preload_factor(
            config.get(CONF_HEAT_SP_PRELOAD_FACTOR, config[CONF_SP_PRELOAD_FACTOR])
        )
    )
    cg.add(var.set_approach_lead_ms(config[CONF_APPROACH_LEAD].total_milliseconds))
    if CONF_APPROACH_LEAD_OFF in config:
        cg.add(var.set_approach_lead_off_ms(config[CONF_APPROACH_LEAD_OFF].total_milliseconds))
    cg.add(var.set_crossing_preload_kd(config[CONF_CROSSING_PRELOAD_KD]))
    for i, lead in enumerate(config.get(CONF_HEAT_LANDING_LEADS, [])):
        cg.add(var.set_heat_landing_lead_ms(i + 1, lead.total_milliseconds))
    if CONF_VENT_FAN in config:
        fan = await cg.get_variable(config[CONF_VENT_FAN])
        cg.add(var.set_vent_fan_sensor(fan))

    # Unit power / load shed / display (2026-11-09)
    cg.add(var.set_load_shed_fan(config[CONF_LOAD_SHED_FAN]))
    cg.add(var.set_power_loss_time_ms(config[CONF_POWER_LOSS_TIME].total_milliseconds))
    cg.add(var.set_display_off_on_restore(config[CONF_DISPLAY_OFF_ON_RESTORE]))
    cg.add(var.set_display_off_delay_ms(config[CONF_DISPLAY_OFF_DELAY].total_milliseconds))
    for key, setter in [
        (CONF_LOAD_SHED, "set_load_shed_sensor"),
        (CONF_UNIT_POWER, "set_unit_power_sensor"),
        (CONF_EXTERNAL_AUX_HEAT_RUNNING, "set_aux_heat_sensor"),
        (CONF_EXTERNAL_AUX_HEAT_ENABLED, "set_aux_heat_enabled_sensor"),
    ]:
        if key in config:
            bs = await cg.get_variable(config[key])
            cg.add(getattr(var, setter)(bs))

    # Diagnostic sensors
    for key, setter in [
        (CONF_HEAT_GEAR, "set_heat_gear_sensor"),
        (CONF_COOL_GEAR, "set_cool_gear_sensor"),
        (CONF_COMPRESSOR_OUTPUT, "set_compressor_output_sensor"),
        (CONF_COMFORT_SENSE_VALUE, "set_comfort_sense_sensor"),
    ]:
        if key in config:
            s = await sensor.new_sensor(config[key])
            cg.add(getattr(var, setter)(s))

    # Buttons
    for key in [
        CONF_DISPLAY_TOGGLE,
        CONF_TURBO_ON,
        CONF_TURBO_OFF,
        CONF_SWING_ON,
        CONF_SWING_OFF,
        CONF_VANE_STEP,
    ]:
        if key in config:
            btn = await button.new_button(config[key])
            await cg.register_parented(btn, config[CONF_ID])

    # Debug sensors (auto-populated by _auto_debug_sensors when debug: true)
    for key, setter in DEBUG_SENSOR_MAP:
        if key in config:
            s = await sensor.new_sensor(config[key])
            cg.add(getattr(var, setter)(s))
    if CONF_DEBUG_REGIME in config:
        t = await text_sensor.new_text_sensor(config[CONF_DEBUG_REGIME])
        cg.add(var.set_debug_regime_sensor(t))
