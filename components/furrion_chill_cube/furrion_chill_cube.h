#pragma once

#include "esphome/core/component.h"
#include "esphome/components/climate/climate.h"
#include "esphome/components/remote_transmitter/remote_transmitter.h"
#include "esphome/components/remote_base/remote_base.h"
#include "esphome/components/sensor/sensor.h"
#include "esphome/components/binary_sensor/binary_sensor.h"
#include "esphome/components/text_sensor/text_sensor.h"
#include "esphome/components/button/button.h"
#include "esphome/components/switch/switch.h"
#include "esphome/core/preferences.h"

namespace esphome {
namespace furrion_chill_cube {

// ============================================================================
// ARCHITECTURE — in standard control-engineering terms (see ARCHITECTURE.md)
//
// This component is a SUPERVISORY CASCADE CONTROLLER for a variable-speed heat
// pump whose only actuator interface is the unit's one-way IR remote protocol
// (the genuinely bespoke half). The control LOGIC itself is the standard
// industrial decomposition for staged/quantized actuators:
//
//   continuous DEMAND SIGNAL  ──▶  STAGE SEQUENCER  ──▶  actuator command shaping
//   (error + disturbance est.)     (gear ladder w/       (IR frames, CS detents,
//                                   staging differentials  kickstart clamps,
//                                   + minimum dwell)       transition quirks)
//
// Rosetta table — project name ⇄ standard name:
//   gear ladder / rungs / HOLD_MS   ⇄  stage sequencer, staging differentials,
//                                       minimum dwell times (move constraints)
//   bias_c_ / bias_h_ ("adaptive    ⇄  input-disturbance estimate from integral
//     bias", the slow loop)             action (a crude disturbance observer)
//   eff_diff = diff + bias          ⇄  demand signal (error + disturbance ff)
//   anti-windup freeze at max gear  ⇄  conditional-integration anti-windup
//   sp_preload (setpoint change)    ⇄  reference feedforward (2-DOF control)
//   approach_lead (early engage)    ⇄  optimum start (optimal start/stop recovery)
//   vent-fan feedforward            ⇄  measured-disturbance feedforward
//   room_drift_cpm_                 ⇄  rate estimate (finite-difference)
//   mode-switch dwell / lockouts    ⇄  equipment-protection interlocks
//   failover invariant              ⇄  fail-operational degraded mode
//   quirks / maneuver engine        ⇄  actuator-specific command shaping (bespoke)
//
// What a model-based (MPC) redesign would change and why we deliberately have
// not: see context/camper-hvac/review-mpc-alignment.md — a quantized 4-level
// actuator with dwell constraints makes true MPC a HYBRID-MPC problem; the
// demand-signal + stage-sequencer split above IS the standard industrial
// answer. Planned evolution: system-ID (RC plant model) → unified disturbance
// observer → optional shadow-mode enumerated MPC.
// ============================================================================
class FurrionChillCube : public climate::Climate, public Component {
 public:
  void setup() override;
  void loop() override;
  void dump_config() override;
  float get_setup_priority() const override { return setup_priority::LATE; }

  // Configuration setters (called by code generation)
  void set_transmitter(remote_transmitter::RemoteTransmitterComponent *tx) { transmitter_ = tx; }
  void set_inside_temperature_sensor(sensor::Sensor *s) { inside_temp_sensor_ = s; }
  void set_inside_temperature_fahrenheit(bool f) { inside_temp_fahrenheit_ = f; }
  void set_outside_temperature_sensor(sensor::Sensor *s) { outside_temp_sensor_ = s; }
  void set_outside_temperature_fahrenheit(bool f) { outside_temp_fahrenheit_ = f; }
  void set_outside_lockout_temp(float temp_f);
  void set_mode_switch_idle_min(int min);
  void set_mode_switch_event_min(int min);
  void set_mode_switch_temp_offset(float offset_c);
  // Off-dwell between active states (ms). Enforced on EVERY heat<->cool transition —
  // direct user mode change AND natural HEAT_COOL handoff — and on any re-engage from -1.
  void set_mode_switch_off_ms(uint32_t ms) { mode_switch_off_ms_ = ms; }
  // HEAT_COOL auto-changeover supervisor (2026-09-30, see changeover_ready_): trailing window the
  // wrong-way trend must be sustained over, and the minimum net move across it (°C).
  void set_changeover_trend_window_ms(uint32_t ms) { changeover_window_ms_ = ms; }
  void set_changeover_trend_min_c(float c) { changeover_trend_min_c_ = c; }
  void set_use_fahrenheit(bool enable) { use_fahrenheit_ = enable; }

  // Configurable gear tables (gear number → °C CS offset from setpoint anchor + optional
  // commanded fan as a board percent: 0 auto, 20/40/60/80/100; -1 = unset → AUTO on the wire).
  // Fan vocabulary (2026-09-07): ONE int everywhere — gears, quirks, test hooks, last_tx_fan_,
  // debug_effective_fan — and no HA fan entity (the controller owns the fan).
  void add_cool_gear(int gear, int cs_offset, int fan) { set_gear_offset_(false, gear, cs_offset, fan); }
  void add_heat_gear(int gear, int cs_offset, int fan) { set_gear_offset_(true, gear, cs_offset, fan); }
  // Ladder params (spacing S, hysteresis h, pinned start/stop/idle). The modulation rungs are
  // auto-built from S in setup() (build_ladders_); pins stored as-is. spacing <= 0 → S is DERIVED
  // from `span` and the registered gear count: S = span / (max_gear − 1), so the top gear's trip
  // stays put and more gears = tighter shift points (Stephen 2026-09-07).
  void set_cool_ladder(float spacing, float span, float hyst, float start, float stop, float idle) {
    cool_spacing_ = spacing; cool_span_ = span; cool_hyst_ = hyst; cool_start_ = start; cool_stop_ = stop; cool_idle_ = idle;
  }
  void set_heat_ladder(float spacing, float span, float hyst, float start, float stop, float idle) {
    heat_spacing_ = spacing; heat_span_ = span; heat_hyst_ = hyst; heat_start_ = start; heat_stop_ = stop; heat_idle_ = idle;
  }
  // Register a transition quirk (path-dependent maneuver). from_gear -1 = OFF→gear clamped start.
  // via_fan -1 = leave fan (else a board percent); escape_up = release early if a higher gear is
  // demanded. duration 0 = global.
  void add_quirk(bool is_heat, int from_gear, int to_gear, int via_offset, int via_fan,
                 bool escape_up, uint32_t duration_ms);
  void set_quirk_duration_ms(uint32_t ms) { quirk_duration_ms_ = ms; }
  void set_cs_transmit_interval_ms(uint32_t ms) { cs_transmit_interval_ms_ = ms; }
  void set_quirk_transmit_interval_ms(uint32_t ms) { quirk_transmit_interval_ms_ = ms; }
  void set_mode_resend_delay_ms(uint32_t ms) { mode_resend_delay_ms_ = ms; }
  void set_gear_step_c(float c) { gear_step_c_ = c; }

  // Timed vane positioning (optional). Per-mode (delay, interval) in ms; 0 = unset.
  // A mode's positioning runs only when BOTH its values are set. See project_vane_control.
  void set_heat_vent_move_delay_ms(uint32_t ms) { heat_vent_move_delay_ms_ = ms; }
  void set_heat_vent_interval_ms(uint32_t ms) { heat_vent_interval_ms_ = ms; }
  void set_cool_vent_move_delay_ms(uint32_t ms) { cool_vent_move_delay_ms_ = ms; }
  void set_cool_vent_interval_ms(uint32_t ms) { cool_vent_interval_ms_ = ms; }
  void set_vane_step_duration_ms(uint32_t ms) { vane_step_duration_ms_ = ms; }

  // Per-mode vane memory (2026-09-29). The swing setting (auto = oscillate / fixed = timed
  // positioning) is remembered separately for heat and cool and re-applied whenever the vane
  // context changes, so cool can run auto and heat fixed-at-floor without re-toggling on every
  // switch. The context is the running wire mode, else the climate mode, else the last one.
  // A climate swing toggle saves into the current context. The optional switches expose each
  // mode's saved value; toggling the live context's switch drives the vane like a climate toggle.
  void set_vane_memory_enabled(bool en) { vane_memory_enabled_ = en; }
  void set_heat_vane_default(bool swing) { heat_vane_swing_ = swing; }
  void set_cool_vane_default(bool swing) { cool_vane_swing_ = swing; }
  void set_heat_vane_switch(switch_::Switch *s) { heat_vane_switch_ = s; }
  void set_cool_vane_switch(switch_::Switch *s) { cool_vane_switch_ = s; }
  void set_vane_memory(bool is_heat, bool swing);   // switch write path

  // Phase 2 adaptive equilibrium-gear controller (cool mode)
  void set_adaptive_enable(bool enable) { adaptive_enable_ = enable; }
  void set_vent_fan_sensor(binary_sensor::BinarySensor *s) { vent_fan_sensor_ = s; }
  void set_fan_feedforward_gears(int g) { fan_feedforward_gears_ = g; }
  // Setpoint-transition preload (fix-setpoint-transition-integral, 2026-08-02). Default 0 = OFF
  // (bit-identical). Fraction of a committed user setpoint change (°C, demand direction) added to
  // the active mode's integral bias, gated on real demand at the new target. (A companion
  // "pulldown windup" option was cut in bug-check — see the note in adaptive_cool_eff_diff_.)
  void set_sp_preload_factor(float f) { sp_preload_factor_ = f; }
  // Heat SP-raise preload factor (2026-11-17), separate from the cool one above. The YAML default
  // (unset) passes sp_preload_factor through, so existing configs are bit-identical.
  void set_heat_sp_preload_factor(float f) { heat_sp_preload_factor_ = f; }
  // Approach-side predictive re-engagement (fix-setpoint-transition-integral §Deferred design,
  // implemented 2026-08-03). 0 (default) = OFF (bit-identical). When the room is below the cool
  // setpoint (above the heat setpoint) and a sustained fresh drift predicts an SP crossing within
  // this lead time, the controller enters gear 1 early and holds it until the crossing, so the fan
  // is already moving air and running by the crossing instead of a late clamp-and-climb. OFF
  // entries go through the NORMAL kickstart clamp (required — from-OFF start needs CS ≥ SP+1 per
  // the 2026-07-07 characterization; no gentle cold start exists on this hardware). Trigger is
  // PREDICTED TIME-TO-CROSSING, not the SP-change event — storage mode (SP parked far away, no
  // approach in progress) stays fully off by construction.
  void set_approach_lead_ms(uint32_t ms) { approach_lead_ms_ = ms; }
  // OFF-entry lead override (Stephen 2026-08-06): an OFF-fired approach IS a 305s clamp blast
  // (there is no gentle cold start), so its lead should equal machine readiness (clamp duration +
  // commit latency, ~6 min) — firing it at the idle-side comfort lead lands the blast far below
  // the SP and arrests the climb occupant-noticeably (2026-08-06 12:54 live data: fired at 66.4°F
  // on a 69°F SP). 0 = unset → approach_lead_ms_ governs both entry states. approach_lead stays
  // the master enable: 0 there disables the feature regardless of this value.
  void set_approach_lead_off_ms(uint32_t ms) { approach_lead_off_ms_ = ms; }
  // Crossing preload (fix-setpoint-transition-integral §Deferred design 2, built 2026-08-10;
  // sampling point REVERSED 2026-08-14). One-shot bias floor at approach-hold → ladder handover:
  // bias = max(bias, kd × drift), with drift SNAPSHOTTED AT APPROACH ENGAGEMENT — the trailing
  // 3-min free-rise slope, the cleanest compressor-free measure of the thermal load (Stephen
  // 2026-08-14). The original build sampled the HANDOVER pass instead (2026-08-05 finding:
  // engage-time drift "over-predicts ~2×"), but the first live payoff case (08-14 morning,
  // SP 64→69 raise) showed the handover sample degenerates to ZERO whenever the OFF-entry clamp
  // blast arrests the rise — the floor no-ops exactly when it's needed, while the over-read
  // failure was already bounded by CROSSING_PRELOAD_DRIFT_CAP_CPM. The configured value is the
  // DERATED gain (0.75 × k_d≈20 ⇒ 15): under-predict, the integral tops up. max()
  // ⇒ retained bias is never unwound (trip 08-08/08-09 backtest: near-no-op both mornings, by
  // design — the payoff case is the unwound-bias morning after a long park). Fires ONLY at hold
  // handover; natural 0→1 re-entries are EXCLUDED — a hunt re-engages every ~15-25 min and a
  // floor there over-biases mild nights ~+50% (08-06 data: drift 0.066 × 15 = 0.99 vs true 0.62)
  // with each re-engage re-applying it before the unwind can correct. 0 = OFF (default;
  // bit-identical).
  void set_crossing_preload_kd(float kd) { crossing_preload_kd_ = kd; }

  // Heat landing (2026-11-26). Lead time to leave each heat gear on a fast rise toward the heat
  // setpoint: gear n steps down when the predicted crossing (distance ÷ 3-min drift) is within
  // lead[n]. The ladder's trips are distances, but this unit needs minutes to wind down (≈1 min
  // before the amps move, ≈3 min to settle a step) and the room keeps rising ≈1.5 min of its
  // approach rate after the stop — a 0.6–1.1 °F/min morning recovery used to cascade 3→2→1→0 in
  // the last ~2.5 min and overshoot by 0.7–1.8 °F. Gears above the last configured index use the
  // last lead. No leads (default) = feature off, bit-identical.
  void set_heat_landing_lead_ms(int gear, uint32_t ms) {
    if (gear >= 1 && gear < MAX_GEARS) {
      heat_landing_lead_ms_[gear] = ms;
      if (gear > heat_landing_n_) heat_landing_n_ = gear;
    }
  }

  // ── Unit power / load shed / display-off (2026-11-09) ─────────────────────────
  // Three optional binary inputs (normally imported from HA). Each one left out = that feature off.
  //   load_shed ON  → a running unit (any gear incl. idle) goes FAN_ONLY at load_shed_fan: compressor
  //                   off, vent open, air moving. A unit the controller has OFF stays OFF. The logic
  //                   ladder is SUSPENDED for the shed (bias parked like a user OFF, no gear moves);
  //                   shed OFF → the next pass is an ordinary start from OFF (pick, OFF-entry clamp).
  //                   Resuming into the OTHER mode (cool↔heat) goes through the forced OFF + dwell.
  //   unit_power OFF for ≥ power_loss_time → outage: no IR (the unit is deaf), gears −1, action OFF,
  //                   bias parked. Power back → immediate re-command from OFF at whatever the room
  //                   needs now (heat↔cool flip allowed, off-dwell bypassed — the unit's own power-on
  //                   delay protects the compressor; the vane re-homes on power-up, so the OFF→ON
  //                   positioning runs as usual). A shorter dip is ignored. The FIRST report after a
  //                   reboot only initialises — a reboot is never an outage.
  //   display_off_on_power_restore true → one display toggle display_off_delay after an outage ends.
  // Failsafe still wins: a shed fan-only unit is handed back in its real mode (failover invariant).
  void set_load_shed_sensor(binary_sensor::BinarySensor *s) { load_shed_sensor_ = s; }
  void set_load_shed_fan(int f) { shed_fan_ = f; }
  void set_unit_power_sensor(binary_sensor::BinarySensor *s) { unit_power_sensor_ = s; }
  void set_power_loss_time_ms(uint32_t ms) { power_loss_ms_ = ms; }
  void set_display_off_on_restore(bool b) { display_off_on_restore_ = b; }
  void set_display_off_delay_ms(uint32_t ms) { display_off_delay_ms_ = ms; }

  // ── External aux heat (2026-11-09) ────────────────────────────────────────────
  // Optional binary input: ON = another heater (not this unit) is heating the room right now. Without it,
  // COOL with no heat side of its own cools against that heater (its approach fires early on the heat-driven
  // rise). With it, the auxiliary heater plays the heat side of HEAT_COOL:
  //   ON  → cooling is blocked (incl. approach); a unit in cool goes OFF at once. Latches.
  //   OFF → the latch holds until the HEAT_COOL changeover rule says the day has turned: room past the heat
  //         target by mode_switch_temp_offset, aux off ≥ mode_switch_idle + changeover_trend_window, and a
  //         sustained rise (deep backstop: room past the cool target by the offset). Then cool runs as usual.
  // The heat side is untouched. In HEAT_COOL a cool latch is dropped while the aux runs (arbitration then
  // picks heat by temperature), and the aux latch itself is cleared whenever this unit has its own heat side
  // (HEAT_COOL, not outdoor-locked) — the native changeover supervisor owns heat↔cool there. First report after boot: ON = latched; OFF = no latch, so a summer COOL
  // with the aux heaters idle behaves exactly as before. Left out = feature off.
  void set_aux_heat_sensor(binary_sensor::BinarySensor *s) { aux_heat_sensor_ = s; }
  // Optional companion (2026-11-20): ON = at least one aux heater is switched on in HA (running or idle).
  // OFF (all switched off) → no aux latch at all. Left out, or no report yet = treated as ON (the 11-09
  // behaviour). Used by apply_user_reeval_ (re-set the latch only while enabled) and apply_aux_heat_gate_.
  void set_aux_heat_enabled_sensor(binary_sensor::BinarySensor *s) { aux_enabled_sensor_ = s; }

  // Diagnostic sensor setters
  void set_heat_gear_sensor(sensor::Sensor *s) { heat_gear_sensor_ = s; }
  void set_cool_gear_sensor(sensor::Sensor *s) { cool_gear_sensor_ = s; }
  void set_compressor_output_sensor(sensor::Sensor *s) { compressor_output_sensor_ = s; }
  void set_comfort_sense_sensor(sensor::Sensor *s) { cs_value_sensor_ = s; }

  // Debug sensor setters
  void set_debug_active_ir_mode_sensor(sensor::Sensor *s) { debug_active_ir_mode_sensor_ = s; }
  void set_debug_last_active_mode_sensor(sensor::Sensor *s) { debug_last_active_mode_sensor_ = s; }
  void set_debug_kick_phase_sensor(sensor::Sensor *s) { debug_kick_phase_sensor_ = s; }
  void set_debug_gear_diff_sensor(sensor::Sensor *s) { debug_gear_diff_sensor_ = s; }
  void set_debug_time_in_gear_sensor(sensor::Sensor *s) { debug_time_in_gear_sensor_ = s; }
  void set_debug_idle_duration_sensor(sensor::Sensor *s) { debug_idle_duration_sensor_ = s; }
  void set_debug_mode_switch_cooldown_sensor(sensor::Sensor *s) { debug_mode_switch_cooldown_sensor_ = s; }
  void set_debug_fan_clamp_remaining_sensor(sensor::Sensor *s) { debug_fan_clamp_remaining_sensor_ = s; }
  void set_debug_heater_locked_out_sensor(sensor::Sensor *s) { debug_heater_locked_out_sensor_ = s; }
  void set_debug_failsafe_active_sensor(sensor::Sensor *s) { debug_failsafe_active_sensor_ = s; }
  void set_debug_boot_ready_sensor(sensor::Sensor *s) { debug_boot_ready_sensor_ = s; }
  void set_debug_adaptive_bias_c_sensor(sensor::Sensor *s) { debug_adaptive_bias_c_sensor_ = s; }
  void set_debug_room_drift_sensor(sensor::Sensor *s) { debug_room_drift_sensor_ = s; }
  void set_debug_fan_feedforward_sensor(sensor::Sensor *s) { debug_fan_feedforward_sensor_ = s; }
  void set_debug_effective_fan_sensor(sensor::Sensor *s) { debug_effective_fan_sensor_ = s; }
  void set_debug_raise_freeze_sensor(sensor::Sensor *s) { debug_raise_freeze_sensor_ = s; }
  void set_debug_regime_sensor(text_sensor::TextSensor *s) { debug_regime_sensor_ = s; }

  // IR commands (public for button access)
  void send_display_toggle();
  void send_turbo_on();
  void send_turbo_off();
  void send_swing_on();
  void send_swing_off();
  // Manual uniform vane nudge: pulse the physical swing ON, then OFF after
  // vane_step_duration_ms_ (non-blocking). Each press = one fixed-size step.
  void send_vane_step();
  // Code-space probe: transmit B9 46 F5 0A <code> <~code> — the Toshiba-family raw
  // 6-byte frame the turbo/swing/display commands above belong to. Operator mapping
  // tool; the unit ignores unknown codes.
  void send_probe_6byte(uint8_t code);
  // Re-assert the full current IR state (CS→MODE→CS bracket at the held mode/SP/fan/
  // gear). Recovery endpoint when the UNIT power-cycles but this controller doesn't
  // (split power domains): the unit reboots into its EEPROM state and any in-flight
  // mode/fan frame is lost, while the controller's state stays authoritative.
  void resync_ir_state();

  // ── Bench test harness hooks (active only when test_mode is set) ─────────────
  // While test_mode_ is set, loop() is INERT (no gear controller / kickstart / maneuver /
  // heartbeat) and the transmit sensor-availability gates are bypassed — the unit is driven
  // ENTIRELY by these hooks from the YAML sequencer. Deliberately overrides the failover
  // anchor (see project_failover_invariant): this is an operator-present bench test. On
  // set_test_mode(false) the next production gear pass re-anchors the unit's setpoint to the
  // real HA target, so failover is restored on exit.
  void set_test_mode(bool t);
  bool is_test_mode() const { return test_mode_; }   // single source of truth for the sequencer
  // Send one full test frame: mode (0=OFF,1=COOL,2=HEAT,3=FAN_ONLY), °C setpoint, raw CS byte, fan
  // as a board percent (0=AUTO, 20/40/60/80/100; other values → AUTO). Sets state + transmits the
  // CS→MODE→CS bracket (or OFF / fan-only Main).
  void test_frame(int mode, int setpoint_c, int cs, int fan);
  // Re-assert the current CS only (keep-alive tick; no-op when the held mode is OFF).
  void test_resend_cs();
  void test_off();

  // ── Gear-script mode (2026-09-05) ─────────────────────────────────────────────
  // The middle regime between production and the frame-level harness above: a SCRIPTED gear
  // replaces the LOGIC ladder's pick (demand signal, bias, approach, rate gate, natural-off
  // gates) while the full production CONTROL ladder executes the move unchanged — quirk rows,
  // maneuver holds/escape-up, frame ordering, CS heartbeat, mode reinforcement, HVAC on/off,
  // the 1-min OFF wind-down and the cold-start floor. Lets prod gear moves be tested directly
  // without engineering the room conditions that would make the ladder pick them.
  // Logic-side state is FROZEN for the duration (bias held at its entry value, holds/stalls/
  // freezes cleared); exit re-picks the gear bias-aware (resume_from_test_) like a test exit.
  // Mutually exclusive with test_mode_ (whichever is set last wins). A scripted gear EXPIRES
  // script_timeout_ms_ after the last set_script_gear() (re-asserting the same gear restamps)
  // so a dead sequencer/HA link can never park the unit. Requires an active HA mode (inert
  // under HA mode OFF / failsafe). See design-gear-script-mode-2026-09-05.
  // mode: 0 = follow the HA mode (arbitration as production), 1 = COOL, 2 = HEAT — a bound mode makes
  // the script own the mode for the run (HA mode ignored until exit; cool↔heat goes through the normal
  // forced-OFF + dwell). Stephen 2026-09-05. (Fan-only = future work: the component has no fan-only regime.)
  void set_script_gear(int gear, int mode = 0);   // -1 = OFF, 0 = idle, 1..max gear; (re)arms the expiry
  void clear_script_gear();         // back to production (bias-justified re-pick next pass)
  bool is_script_mode() const { return script_gear_ != SCRIPT_NONE; }
  int script_gear() const { return script_gear_; }
  // Configured ladder tops (from the YAML gear lists) — lets the sequencer bound script gears to
  // what production actually supports instead of a hardcoded count.
  int cool_max_gear() const { return cool_max_gear_; }
  int heat_max_gear() const { return heat_max_gear_; }
  void set_script_timeout_ms(uint32_t ms) { script_timeout_ms_ = ms; }

 protected:
  // Climate interface
  climate::ClimateTraits traits() override;
  void control(const climate::ClimateCall &call) override;

  // IR protocol
  void encode_(remote_base::RemoteTransmitData *data, const uint8_t *msg, uint8_t len, uint8_t repeat);
  bool transmit_mode_command_();  // false = suppressed by the no-valid-setpoint gate (nothing sent)
  void transmit_mode_with_cs_();
  void transmit_cs_update_();
  void transmit_raw_6byte_(const uint8_t *msg, const char *label = "RAW");
  // Wire log (2026-09-05): one INFO line per IR frame, emitted just before transmit.perform().
  // Transmits are blocking + sequential, so log order == wire order; t= is millis() at emit.
  // Consumed by HA's ESPHome "Subscribe to logs from the device" option -> home-assistant.log.
  void log_frame_(const char *kind, const uint8_t *msg, uint8_t len, const char *decoded);
  static const char *mode_name_(climate::ClimateMode m);
  static const char *fan_name_(int f);   // "auto" / "20".."100" / "off" (-1)
  static bool fan_valid_(int f);         // 0 (auto) or one of the five board percents
  static constexpr int FAN_AUTO = 0;
  uint32_t tx_seq_{0};  // wire-log frame counter (wraps; only used to make lines distinct)

  // Unit power / load shed (see set_load_shed_sensor). update_power_state_ runs every loop (also in
  // test mode): confirms an outage after power_loss_ms_ and fires the display toggle. run_power_and_shed_
  // runs in the gear pass right after the failsafe check; true = this pass is suspended.
  void update_power_state_();
  bool run_power_and_shed_(uint32_t now);
  void enter_power_down_(uint32_t now);
  void run_shed_(uint32_t now);
  void suspend_teardown_(uint32_t now);   // shared by outage + shed: park bias, drop holds/maneuvers, gears −1
  uint8_t unit_on_side_();                // MODE_NONE / MODE_HEAT / MODE_COOL the unit is physically running

  // Gear controller
  void run_gear_controller_();
  bool check_failsafe_(uint32_t now, float room);
  void update_outside_lockout_();
  void arbitrate_mode_(float room, bool &do_heat, bool &do_cool);
  void apply_aux_heat_gate_(float room, uint32_t now, bool &do_cool);
  void apply_user_reeval_(float room, uint32_t now);
  bool run_heat_mode_(float room, uint32_t now, bool user_input, bool from_test, float &gear_diff);
  bool run_cool_mode_(float room, uint32_t now, bool user_input, bool from_test, float &gear_diff);
  void run_idle_mode_(uint32_t now);
  uint32_t time_in_gear_(uint32_t now);
  float get_heat_target_();
  float get_cool_target_();
  float get_active_ir_target_();
  void seed_last_tx_target_f_();   // sync last_tx_target_f_ to the active target (boot restore)
  int compute_gear_cs_(bool is_heat, int gear);   // CS for a gear from its configured offset
  int gear_cs_with_clamp_(bool is_heat, int offset);  // SP + offset (no range shift since 2026-11-30)
  void set_gear_offset_(bool is_heat, int gear, int cs_offset, int fan);  // codegen: register a gear
  void build_ladders_();                          // build modulation up/dn trips from spacing (setup)
  void compute_cold_start_floors_();              // derive OFF-start floor from the -1 quirks (setup)
  bool gear_in_band_heat_(int gear, float diff);
  bool gear_in_band_cool_(int gear, float diff);

  // Phase 2 adaptive (cool): advance the integral bias with anti-windup, then return
  // the effective diff (real_diff + bias_c + fan feedforward) the cool ladder selects on.
  // Returns real_diff unchanged when adaptive is disabled. time_in_gear gates the
  // conditional-integration anti-windup (freeze positive accumulation behind a hold-blocked
  // upshift). Must be called once per cool pass so the integral advances/decays.
  float adaptive_cool_eff_diff_(float real_diff, uint32_t now, uint32_t time_in_gear);
  // Approach-side prediction: true when a sustained fresh drift toward the setpoint predicts a
  // crossing within lead_ms (cool: room below SP drifting up; heat: above, drifting down). The
  // caller passes the entry-state lead: approach_off_lead_ms_() from OFF, approach_lead_ms_ from
  // idle (and the natural-off suppressor). False when the feature is off (approach_lead_ms_ == 0,
  // regardless of lead_ms), drift is stale/weak, or the retry cooldown is active.
  bool approach_predict_cool_(float diff, uint32_t now, uint32_t lead_ms);
  bool approach_predict_heat_(float diff, uint32_t now, uint32_t lead_ms);
  // Crossing preload: one-shot bias floor from the ENGAGEMENT-snapshotted free-rise drift (see
  // set_crossing_preload_kd — sampling point reversed 2026-08-14). Called only at the four
  // approach-hold → ladder handover sites (atomic-clamp complete + band release, cool and heat);
  // consumes approach_entry_drift_cpm_/_at_ (one-shot — reset on use). No-op unless adaptive
  // is on, the gain is set, the snapshot runs in the demand direction, and the snapshot is no
  // older than 2× the larger approach lead (marathon idle holds: the integral is the safer
  // authority); the sample is capped at CROSSING_PRELOAD_DRIFT_CAP_CPM (door-transient guard).
  // freeze_intact (the handover found the raise freeze armed and released it): consume the
  // snapshot but SKIP the floor — the freeze-preserved bias is a direct load measurement the
  // cap-clipped estimator must not overwrite (bug-check round 2). Returns the applied bias
  // delta (0 on no-op); the call site patches eff_diff with the delta — or with the FULL live
  // bias when the pass's eff was computed bias-blind under the just-released freeze.
  float apply_crossing_preload_(bool is_heat, uint32_t now, bool freeze_intact);
  // Heat landing: the gear the landing wants this pass (≤ gear), or gear itself when it doesn't
  // apply (feature off, not rising, not below the band, no real recovery, a clamp in flight).
  int heat_landing_gear_(int gear, float diff, uint32_t now);
  uint32_t heat_landing_lead_(int gear) const {
    if (heat_landing_n_ == 0 || gear < 1) return 0;
    return heat_landing_lead_ms_[gear <= heat_landing_n_ ? gear : heat_landing_n_];
  }
  // Effective OFF-entry lead: the override when set, else the shared lead.
  uint32_t approach_off_lead_ms_() const {
    return approach_lead_off_ms_ != 0 ? approach_lead_off_ms_ : approach_lead_ms_;
  }
  // Displacement arming ring (incident 2026-08-05) — approach eligibility. See the member block
  // + APPROACH_ARM_RISE_C in the .cpp.
  void arm_ring_record_(float temp_c, uint32_t now);
  void arm_ring_reset_();
  float arm_rise_c_(uint32_t now);   // current − windowed trough (NAN until history exists)
  float arm_fall_c_(uint32_t now);   // windowed peak − current (heat mirror)
  // HEAT_COOL auto-changeover supervisor (2026-09-30). See the member block + changeover_ready_.
  void trend_ring_record_(float temp_c, uint32_t now);
  void trend_ring_reset_();
  bool changeover_trend_ok_(bool rising, bool deep, uint32_t now);
  bool changeover_ready_(bool from_heat, float room, float other_target, uint32_t since, uint32_t now);
  void clear_mode_latch_() { latched_mode_ = MODE_NONE; latched_at_ = 0; }
  // Phase 2 adaptive (heat): mirror of the cool integral with inverted sign (heat demand = -diff).
  // Advances bias_h_ with anti-windup and returns eff_diff (real_diff - bias_h_); more-negative
  // eff selects a higher heat gear. Returns real_diff unchanged when adaptive is disabled. Must be
  // called once per heat pass so the integral advances/decays.
  float adaptive_heat_eff_diff_(float real_diff, uint32_t now, uint32_t time_in_gear);
  float update_room_drift_(uint32_t now);  // push sample + return 3-min windowed slope (°C/min)
  bool vent_fan_on_();

  // "IR override active" — a transition maneuver (which now also runs the OFF→gear clamped start)
  // currently owns the CS/mode/fan, so the normal gear-pass CS writes and OFF→ON mode command must
  // stand down. (Name kept for the many existing call sites.) maneuver_phase_ / ManeuverPhase are
  // declared in the config-members section below; an inline body may reference them (the class is
  // fully parsed before inline bodies are compiled).
  bool kickstart_active_() { return maneuver_phase_ != ManeuverPhase::IDLE; }

  // Unified transition maneuver engine (path-dependent quirk). Absorbs the old clamped kickstart:
  // a quirk with from_gear == -1 runs the OFF→gear start (PRE_CS lead → mode-on with via_fan);
  // from_gear >= 0 is a running-unit maneuver. In all cases: hold via CS (and, if set, via_fan) for
  // the window, re-asserting at the quirk interval, then release + re-evaluate the gear. escape_up
  // releases early if the demanded gear rises above to_gear. See design_gear_engine_v2.
  // Nested QuirkDef is fully defined in the config-members section below; forward-declare it HERE so
  // the pointer parameter / find_quirk_ return type bind to FurrionChillCube::QuirkDef.
  struct QuirkDef;
  void start_maneuver_(const QuirkDef *q, uint32_t now);
  void enter_maneuver_hold_(uint32_t now);   // PRE_CS→HOLD (or immediate HOLD for a running unit)
  void advance_maneuver_(uint32_t now);
  void end_maneuver_(uint32_t now);
  // Look up a configured quirk for a (mode, from_gear→to_gear) transition; nullptr if none.
  const QuirkDef *find_quirk_(bool is_heat, int from_gear, int to_gear);
  void maybe_apply_gear_fan_(uint32_t now);           // emit a mode frame if the current gear's fan changed

  // Timed vane positioning (open-loop IR homing off the power-on anchor).
  // On an OFF->active start the unit re-homes the vane to a fixed default; we then
  // wait <delay>, pulse the physical swing ON for <interval>, and stop it — landing
  // the vane at a known mode-specific position (heat=down, cool=ceiling). Runtime-only:
  // it sends RAW swing IR and NEVER touches this->swing_mode, so the HA swing switch
  // stays "off" throughout (the homing is invisible to the user). Any user swing toggle,
  // unit-off, or mode change exits it cleanly.
  enum class VentPhase : uint8_t {
    IDLE,
    WAIT_DELAY,   // unit just started; waiting <delay> for the vane to reach its anchor
    MOVING,       // swing pulsed ON; waiting <interval> before stopping at target
  };
  void maybe_start_vent_positioning_(bool is_heat);
  // Self-clocks on millis() — NOT the loop's cached `now`. Unlike kickstart/keepalive
  // (armed inside the gear pass where `now` is valid), the vane is armed from
  // set_active_ir_mode_(), so vent_phase_start_ is a millis() value NEWER than the loop's
  // cached `now`; comparing against the stale `now` underflows the unsigned elapsed and
  // fires the move instantly. Keep it parameter-less so the wrong clock can't be passed.
  void advance_vent_positioning_();
  void abort_vent_positioning_();
  bool vent_positioning_active_() { return vent_phase_ != VentPhase::IDLE; }

  // Per-mode vane memory internals (see set_vane_memory_enabled).
  bool vane_ctx_is_heat_();
  void apply_vane_memory_();                        // on a context change: load that mode's swing
  void store_vane_memory_(bool is_heat, bool swing);
  void save_vane_pref_();

  // Force a real OFF + off-dwell on a heat<->cool transition (compressor safety +
  // the vane's known OFF->ON anchor). Stamps off_since_ so the dwell gate then holds
  // the new mode off until mode_switch_off_ms_ elapses.
  void force_off_for_mode_switch_(uint32_t now);

  // Fan mode
  int get_effective_fan_mode_();   // board percent for the next mode frame (FAN_AUTO or 20..100)

  // Dynamic setpoint
  int compute_setpoint_c_(bool is_heat);
  void update_furrion_setpoint_(bool is_heat);

  // Helpers
  void set_cs_value_(int cs, uint32_t now);
  // Frame ORDER on a within-setpoint gear change (bare change, quirk entry, quirk exit — one rule
  // for all; design-frame-ordering-2026-09-05). See the definition for the rule.
  void apply_gear_frames_(int new_cs, uint32_t now);
  // Gear-script mode internals (see the public API above).
  static constexpr int SCRIPT_NONE = -2;
  int script_gear_pick_(bool is_heat, int gear, uint32_t now);
  void enter_script_mode_();
  void update_action_();
  void send_swing_state_();
  void set_active_ir_mode_(climate::ClimateMode mode);
  void publish_debug_state_(float diff);
  void save_gear_pref_();

  // Hardware
  remote_transmitter::RemoteTransmitterComponent *transmitter_{nullptr};
  sensor::Sensor *inside_temp_sensor_{nullptr};
  sensor::Sensor *outside_temp_sensor_{nullptr};

  // Diagnostic output sensors
  sensor::Sensor *heat_gear_sensor_{nullptr};
  sensor::Sensor *cool_gear_sensor_{nullptr};
  sensor::Sensor *compressor_output_sensor_{nullptr};
  sensor::Sensor *cs_value_sensor_{nullptr};

  // Debug sensors (registered when debug: true)
  sensor::Sensor *debug_active_ir_mode_sensor_{nullptr};
  sensor::Sensor *debug_last_active_mode_sensor_{nullptr};
  sensor::Sensor *debug_kick_phase_sensor_{nullptr};
  sensor::Sensor *debug_gear_diff_sensor_{nullptr};
  sensor::Sensor *debug_time_in_gear_sensor_{nullptr};
  sensor::Sensor *debug_idle_duration_sensor_{nullptr};
  sensor::Sensor *debug_mode_switch_cooldown_sensor_{nullptr};
  sensor::Sensor *debug_fan_clamp_remaining_sensor_{nullptr};
  sensor::Sensor *debug_heater_locked_out_sensor_{nullptr};
  sensor::Sensor *debug_failsafe_active_sensor_{nullptr};
  sensor::Sensor *debug_boot_ready_sensor_{nullptr};
  sensor::Sensor *debug_adaptive_bias_c_sensor_{nullptr};
  sensor::Sensor *debug_room_drift_sensor_{nullptr};
  sensor::Sensor *debug_fan_feedforward_sensor_{nullptr};
  sensor::Sensor *debug_effective_fan_sensor_{nullptr};   // last-transmitted fan (0 auto / 20..100 %, -1 off)
  sensor::Sensor *debug_raise_freeze_sensor_{nullptr};    // 0 = none, 1 = cool freeze armed, 2 = heat freeze armed
  text_sensor::TextSensor *debug_regime_sensor_{nullptr}; // engine regime word (see publish_debug_state_)

  // Phase 2 adaptive input
  binary_sensor::BinarySensor *vent_fan_sensor_{nullptr};

  // Unit power / load shed inputs, display-off option + state (2026-11-09). Polled every loop (update_power_state_);
  // timers self-clock on millis() (reference_furrion_millis_now_footgun).
  binary_sensor::BinarySensor *load_shed_sensor_{nullptr};
  binary_sensor::BinarySensor *unit_power_sensor_{nullptr};
  int shed_fan_{20};
  uint32_t power_loss_ms_{1000};
  bool display_off_on_restore_{false};
  uint32_t display_off_delay_ms_{10000};
  bool shed_known_{false};          // first load_shed report since boot received
  bool shed_req_{false};            // input: shed requested
  bool shed_active_{false};         // the controller is in its shed suspension (state applied)
  bool shed_fan_only_{false};       // active_ir_mode_ == FAN_ONLY because of a shed (not the bench harness)
  bool shed_resume_heat_{false};    // side the unit ran before the shed (persisted with FAN_ONLY: pref 3/4)
  bool power_known_{false};         // first unit_power report since boot received (init only, never an edge)
  bool power_raw_{true};            // last unit_power value
  uint32_t power_false_at_{0};      // millis() of the last ON→OFF (or first-report OFF)
  bool power_lost_{false};          // outage confirmed (OFF ≥ power_loss_ms_)
  bool power_down_applied_{false};  // the outage teardown has run
  bool power_restore_pending_{false};   // power back: the first full pass owes the unit an explicit command
  uint8_t power_loss_side_{0};      // unit_on_side_() at the loss; 3 = unknown (loss seen at boot)
  bool power_loss_at_boot_{false};  // the first report after boot was OFF (pre-outage side unknown)
  // External aux heat (see set_aux_heat_sensor). Polled in update_power_state_; gate applied in the gear pass.
  binary_sensor::BinarySensor *aux_heat_sensor_{nullptr};
  bool aux_known_{false};           // first report since boot received
  bool aux_running_{false};         // last input value
  bool aux_latched_{false};         // cooling held off until the changeover rule releases it
  uint32_t aux_off_since_{0};       // millis() of the last aux ON→OFF (0 = none since the latch)
  bool aux_blocking_{false};        // this pass: cooling blocked by the aux heat (regime label)
  binary_sensor::BinarySensor *aux_enabled_sensor_{nullptr};   // see set_aux_heat_enabled_sensor
  bool aux_enabled_known_{false};
  bool aux_enabled_last_{true};
  bool aux_heat_enabled_() const {
    return aux_enabled_sensor_ == nullptr || !aux_enabled_sensor_->has_state() || aux_enabled_sensor_->state;
  }
  bool display_off_pending_{false};
  uint32_t display_off_at_{0};
  // Failsafe handed control to the unit while it was running (mode side, ActiveMode). Our model says
  // OFF but the unit runs its own thermostat — a shed must still reach it. Cleared by any main frame.
  uint8_t self_run_side_{0};
  static constexpr uint32_t INPUT_WAIT_MS = 30000;   // boot: wait this long at most for the first input reports

  // Configuration
  float outside_lockout_temp_c_{1.67f};   // 35°F default
  bool inside_temp_fahrenheit_{false};
  bool outside_temp_fahrenheit_{false};

  // Gear state
  enum ActiveMode : uint8_t { MODE_NONE = 0, MODE_HEAT = 1, MODE_COOL = 2 };
  int heat_gear_{-1};
  int cool_gear_{-1};
  ActiveMode last_active_mode_{MODE_NONE};
  int current_cs_{22};
  int furrion_setpoint_c_{22}; // Dynamic Furrion setpoint in °C anchor (16-30; F-protocol heat 15-30). Updated
                               // IMMEDIATELY on a target change (even mid-debounce) so
                               // compute_gear_cs_() always anchors to the live target.
  int last_tx_setpoint_c_{22}; // Last °C setpoint actually transmitted. Baseline for sp_changed
                               // detection (furrion_setpoint_c_ tracks live, so can't be it).
  int last_tx_target_f_{0};   // Last °F target byte actually transmitted (F-protocol);
                              // lets update_furrion_setpoint_() catch sub-°C changes
  int last_tx_fan_{-1};       // Last fan (board percent, 0 auto) put on the wire via a mode frame (-1 = none/OFF).
                              // Set inside transmit_mode_command_(); gates the per-gear fan resend.
  climate::ClimateMode active_ir_mode_{climate::CLIMATE_MODE_OFF};

  // Timing (all uint32_t for millis())
  uint32_t boot_time_{0};
  uint32_t last_temp_update_{0};
  uint32_t last_gear_change_{0};
  uint32_t idle_since_{0};
  uint32_t last_cs_heartbeat_{0};
  uint32_t last_gear_run_{0};
  uint32_t off_since_{0};               // timestamp when gear transitioned to -1 (for 1-min off lockout)

  // Mode switch tunables (configurable via YAML; defaults = 10min/20min/1°F/1min)
  uint32_t mode_switch_idle_ms_{600000};    // 10 min at gear 0 before mode switch allowed
  uint32_t mode_switch_event_ms_{1200000};  // 20 min since last fresh start
  float mode_switch_temp_offset_c_{0.556f}; // room must be this far past setpoint (°C delta)
  uint32_t mode_switch_off_ms_{60000};      // 1 min minimum in -1 before fresh start
  // HEAT_COOL auto-changeover supervisor (Stephen 2026-09-30). A mode in charge that is idle (or
  // latched and still OFF) hands over to the other mode only when the room is past ITS OWN setpoint
  // by mode_switch_temp_offset_c_, after mode_switch_idle_ms_, with the wrong-way trend sustained
  // over changeover_window_ms_. The new mode is LATCHED so its own from-OFF logic (pick / approach)
  // runs even while the room is still between the setpoints. latched_mode_ uses ActiveMode.
  uint32_t changeover_window_ms_{600000};   // 10 min trend window
  float changeover_trend_min_c_{0.0556f};   // 0.1 °F minimum net wrong-way move over the window
  uint8_t latched_mode_{0};                 // MODE_NONE / MODE_HEAT / MODE_COOL
  uint32_t latched_at_{0};                  // millis() the latch was set (changeover time gate)
  uint32_t last_mode_event_at_{0};  // last mode switch or fresh start (time-based lockout)
  uint32_t ha_disconnect_time_{0};
  uint32_t temp_nan_since_{0};

  // Unified transition maneuver (path-dependent quirk) — also runs the OFF→gear clamped start.
  // from_gear == -1: PRE_CS (set via CS ~500ms before mode-on) → HOLD (unit on, hold via_cs and,
  // if set, via_fan; re-assert every quirk_transmit_interval_ms_; release + re-evaluate the gear at
  // duration, or when the demanded gear escapes above to_gear). from_gear >= 0 enters HOLD directly.
  enum class ManeuverPhase : uint8_t { IDLE, PRE_CS, HOLD };
  ManeuverPhase maneuver_phase_{ManeuverPhase::IDLE};
  uint32_t maneuver_start_{0};         // HOLD start (times the duration window)
  uint32_t maneuver_phase_start_{0};   // current phase start (PRE_CS 500ms lead)
  uint32_t maneuver_last_tx_{0};       // last via-CS re-assert (for quirk_transmit_interval_ms_)
  int maneuver_via_cs_{0};             // CS held during the maneuver
  int16_t maneuver_via_fan_{-1};       // fan held during HOLD (-1 = leave fan as-is; else board percent)
  uint32_t maneuver_duration_ms_{0};   // this maneuver's HOLD window
  bool maneuver_is_heat_{false};
  int8_t maneuver_from_gear_{0};       // -1 = OFF→gear entry (PRE_CS + mode-on path)
  int8_t maneuver_to_gear_{0};
  bool maneuver_escape_up_{false};     // release early if the demanded gear > to_gear

  // Timed vane positioning config (ms; 0 = unset → feature off for that mode)
  uint32_t heat_vent_move_delay_ms_{0};
  uint32_t heat_vent_interval_ms_{0};
  uint32_t cool_vent_move_delay_ms_{0};
  uint32_t cool_vent_interval_ms_{0};
  // Timed vane positioning runtime state
  VentPhase vent_phase_{VentPhase::IDLE};
  uint32_t vent_phase_start_{0};         // when the current phase began
  uint32_t vent_active_delay_ms_{0};     // delay for the in-progress run (heat or cool)
  uint32_t vent_active_interval_ms_{0};  // interval for the in-progress run

  // Manual vane step (uniform nudge). Self-clocks on millis() (started from a button
  // press, outside the loop-now context — see reference_furrion_millis_now_footgun).
  uint32_t vane_step_duration_ms_{500};  // swing-ON hold per press (YAML, default 0.5s)
  bool vane_step_active_{false};
  uint32_t vane_step_start_{0};

  // Per-mode vane memory. true = auto (CLIMATE_SWING_VERTICAL), false = fixed (SWING_OFF).
  // YAML defaults apply until the first save; persisted as one byte (bit0 heat, bit1 cool,
  // bit2 context is heat, bit7 valid).
  bool vane_memory_enabled_{false};
  bool heat_vane_swing_{false};
  bool cool_vane_swing_{true};
  bool vane_ctx_heat_{false};            // context the current swing_mode belongs to
  ESPPreferenceObject vane_pref_;
  uint8_t last_saved_vane_{0};           // 0 = nothing saved this boot (bit7 is always set once saved)
  switch_::Switch *heat_vane_switch_{nullptr};
  switch_::Switch *cool_vane_switch_{nullptr};

  // Target encoding (F vs C) — configurable via YAML, default Fahrenheit.
  // Selects whether transmit_mode_command_() encodes the target temperature
  // byte using the Toshiba RAC-PT1411HWRU F-protocol (60–86 °F) or
  // C-protocol (16–30 °C). Gear-CS math anchors on furrion_setpoint_c_ in both:
  // the °C-rounded target, except F-protocol heat = the unit's floored 0.5 °C
  // setpoint (compute_setpoint_c_; 15 at ≤60°F).
  bool use_fahrenheit_{true};

  // ── Configurable gear ladders + transition quirks (populated by codegen) ─────
  // Gear COUNT is dynamic (v2, 2026-07-18): the YAML gear list drives cool_max_gear_/heat_max_gear_
  // and the run_*_mode_ selection loops + ladder auto-derive from it. MAX_GEARS is a compile ceiling
  // only. Each gear also carries an optional commanded fan; each quirk an optional via_fan + escape_up
  // and may start from OFF (from_gear -1). Defaults below reproduce the shipped 2026-07-08 3-gear
  // ladder bit-identically. See design_gear_engine_v2.
  static constexpr int MAX_GEARS = 8;    // compile ceiling; actual count = *_max_gear_ (indices 0..7)
  static constexpr int MAX_QUIRKS = 16;
  struct QuirkDef {
    bool is_heat;
    int8_t from_gear;     // -1 = OFF, 0 = idle, 1.. = active
    int8_t to_gear;
    int8_t via_offset;    // CS offset (°C) from setpoint anchor, held during the maneuver
    int16_t via_fan;      // fan held during the maneuver: -1 unset, 0 AUTO, else board percent 20..100
    bool escape_up;       // release early if the demanded gear rises above to_gear
    uint32_t duration_ms; // 0 = use quirk_duration_ms_
  };
  int cool_gear_offset_[MAX_GEARS] = {-5, -2, 0, 3, 0, 0, 0, 0};    // idle, LOW, MED, MAX (defaults)
  int heat_gear_offset_[MAX_GEARS] = {5, 1, 0, -1, 0, 0, 0, 0};     // idle, g1, g2, g3
  int cool_gear_fan_[MAX_GEARS] = {-1, -1, -1, -1, -1, -1, -1, -1}; // per-gear commanded fan % (-1 = auto)
  int heat_gear_fan_[MAX_GEARS] = {-1, -1, -1, -1, -1, -1, -1, -1};
  int cool_max_gear_{3};
  int heat_max_gear_{3};
  int cool_cold_start_floor_{1};   // lowest gear pickable from OFF; derived from OFF quirks in setup()
  int heat_cold_start_floor_{1};
  QuirkDef quirks_[MAX_QUIRKS];
  int quirk_count_{0};
  // Ladder params (defaults = shipped values). Modulation rungs auto-built in build_ladders_().
  float cool_spacing_{0.55f}, cool_span_{1.65f}, cool_hyst_{0.0f};   // spacing <= 0 → derived from span
  float cool_start_{0.35f}, cool_stop_{0.15f}, cool_idle_{-0.30f};
  float heat_spacing_{0.55f}, heat_span_{1.10f}, heat_hyst_{0.0f};
  float heat_start_{-0.35f}, heat_stop_{-0.15f}, heat_idle_{0.30f};
  // Modulation trips built from spacing (index n = boundary between gear n and n+1)
  float cool_up_[MAX_GEARS] = {0};     // cool_up_[n]: upshift n→n+1  (= start + n·S)
  float cool_dn_[MAX_GEARS] = {0};     // cool_dn_[n]: downshift n+1→n (= start + n·S − h)
  float heat_up_[MAX_GEARS] = {0};     // heat_up_[n]: upshift n→n+1  (= start − n·S)
  float heat_dn_[MAX_GEARS] = {0};     // heat_dn_[n]: downshift n+1→n (= start − n·S + h)
  // CS transmit cadence + quirk timing (all YAML-configurable)
  uint32_t cs_transmit_interval_ms_{10000};    // normal heartbeat (was fixed 30s)
  uint32_t quirk_transmit_interval_ms_{5000};  // denser re-assert during a maneuver
  uint32_t quirk_duration_ms_{60000};          // default maneuver hold (per-quirk override)
  float gear_step_c_{0.25f};                   // fan feedforward: °C eff_diff per fan-gear

  // One-shot mode-frame reinforcement: every mode frame re-sends itself once after this delay
  // (0 = disabled, the default — preserves bit-identical default IR traffic). Mode/fan frames
  // have no heartbeat, unlike CS frames; a single missed frame on a fan-only gear shift sticks
  // the unit at the old operating point (2026-07-27 overcool).
  uint32_t mode_resend_delay_ms_{0};
  uint32_t mode_resend_armed_at_{0};   // millis() stamp of the arming frame (self-clocked timer)
  bool mode_resend_pending_{false};
  bool mode_resending_{false};         // reinforcement in flight — suppresses re-arm in transmit_mode_command_
  // The reinforcement REPLAYS the original command sequence (Stephen 2026-09-05): shape recorded at arming.
  enum class MainShape : uint8_t { MAIN, MAIN_CS, CS_MAIN_CS };
  MainShape mode_resend_shape_{MainShape::MAIN};
  void fire_mode_resend_();

  // Flags
  bool boot_ready_{false};
  bool failsafe_active_{false};
  bool failsafe_fan_release_tx_{false};   // true only while check_failsafe_ transmits the fan-AUTO release frame
  bool test_mode_{false};   // bench test harness: loop() inert, unit driven only by test_* hooks
  int test_fan_{-1};        // fan override for test frames (-1 = none; else board percent, 0 = auto)
  bool user_changed_{false};
  bool resume_from_test_{false};  // set on test-exit → gear re-pick uses eff_diff (bias-aware), not real diff
  int script_gear_{SCRIPT_NONE};     // gear-script mode: SCRIPT_NONE = production; -1 OFF, 0 idle, 1..max
  int script_mode_{0};               // 0 follow HA, 1 COOL, 2 HEAT (see set_script_gear)
  bool resync_on_resume_{false};     // test/script exit: fire a full CS→Main→CS for the evaluated gear on the first pass
  bool bracket_sent_this_pass_{false};   // transmit_mode_with_cs_ ran during the current gear pass
  uint32_t script_set_at_{0};        // millis() of the last set_script_gear (expiry clock; callback-armed → self-clocked)
  uint32_t script_timeout_ms_{900000}; // script gear expires this long after its last (re)assert (schema min 60 s)
  bool script_off_logged_{false};    // one LOGW per scripted OFF→idle refusal (per scripted gear)
  bool script_idle_logged_{false};   // one LOGW per script for "armed but no mode active" (run_idle_mode_)
  bool temp_dirty_{false};
  bool heater_locked_out_{false};
  // Setpoint debounce (see SETPOINT_SETTLE_MS): a temp change arms this; loop() commits it
  // (sets user_changed_) once SETPOINT_SETTLE_MS of steady state has elapsed.
  bool setpoint_pending_{false};
  uint32_t setpoint_pending_since_{0};
  // User re-evaluation (Stephen 2026-11-19, re-decide rule 2026-11-20): a mode change, or a settled change
  // to ANY target (either side — the idle side included), re-decides the latches from the room against the
  // new setpoints (see apply_user_reeval_): room > cool target → cool now (latches dropped, engaged heat
  // hands over); aux running or room < heat target → heat latched; in between → latches kept. Protections
  // stay: a RUNNING aux heater, the off lockout, outdoor lockout, shed.
  // Mode change → due at once; target change → due after the same SETPOINT_SETTLE_MS debounce.
  bool reeval_pending_{false};
  uint32_t reeval_pending_since_{0};
  bool reeval_due_{false};
  // Set by apply_user_reeval_ for THIS pass only: the engaged side must hand over now (room past the
  // other side's new setpoint). Consumed by run_heat/cool_mode_.
  uint8_t reeval_handover_{0};   // MODE_NONE / MODE_HEAT / MODE_COOL (target side)
  // Targets as they stood when the current debounce episode armed. The commit re-picks the gear only
  // if the RUNNING side's target differs from these (setpoint_commit_moves_running_side_()).
  float sp_base_target_{NAN};
  float sp_base_low_{NAN};
  float sp_base_high_{NAN};
  bool setpoint_commit_moves_running_side_();

  // Phase 2 adaptive equilibrium-gear controller (cool mode) — see PHASE2_ADAPTIVE_DESIGN.md
  bool adaptive_enable_{false};          // master switch (set true via YAML on the phase2 branch)
  int fan_feedforward_gears_{1};         // gear-equivalents of feedforward while vent fan runs
  float bias_c_{0.0f};                   // integral bias (°C) added to the diff the cool ladder sees
  uint32_t adaptive_last_advance_{0};    // last integral advance (for dt)
  uint32_t vent_fan_changed_at_{0};      // last vent-fan edge (for the integral freeze window)
  float room_drift_cpm_{NAN};            // inside dT/dt (°C/min): 3-min windowed slope — observability + upshift gate
  float cool_eff_up_diff_{NAN};          // eff_diff for UPSHIFT decisions (bias gated out while not warming)
  // Phase 2 adaptive (heat mode) — mirror of the cool state above. bias_h_ is a SIGNED heat-demand
  // integral (+ = persistently cold = push toward a higher heat gear). Only one of bias_c_/bias_h_ is
  // ever live at a time (the inactive mode's bias is zeroed each pass), so they never interfere.
  float bias_h_{0.0f};                   // integral bias (°C): eff_diff = real_diff - bias_h_ for heat
  uint32_t heat_adaptive_last_advance_{0}; // last heat integral advance (for dt) — separate from cool's
  float heat_eff_up_diff_{NAN};          // eff_diff for heat UPSHIFT decisions (bias gated out while not cooling)
  // Setpoint-transition preload (fix-setpoint-transition-integral). last_committed_* track the
  // last COMMITTED (post-debounce) target seen by the active mode's pass; NAN = no baseline (boot,
  // mode re-entry, failsafe, test session) → next pass records only, never preloads. Not persisted
  // to NVS (a reboot just re-records; the preloaded bias itself rides the existing bias save).
  float sp_preload_factor_{0.0f};        // 0 = preload disabled (default; bit-identical) — cool SP drop
  float heat_sp_preload_factor_{0.0f};   // heat SP raise (0 = off); codegen defaults it to sp_preload_factor_
  float last_committed_cool_target_c_{NAN};
  float last_committed_heat_target_c_{NAN};
  // Raise-side bias freeze (Stephen 2026-08-14): a committed demand-REMOVING setpoint change
  // (cool raise / heat drop) with the room outside the deadband on the satisfied side parks the
  // unit below (above) the new SP while the load is unchanged — the retained bias IS the load
  // measurement, so freeze it until the room re-crosses into the band, where normal integration
  // resumes. While armed the bias is STORED, NOT LIVE (bug-check round 1): no idle decay, no
  // integration either direction, the ladder's eff runs bias-BLIND (else the eff-based cool 0→1
  // re-engage would hunt sub-SP on the frozen value with its unwind suspended), and the
  // natural-off gate counts the frozen bias as unwound so the unit can go properly OFF.
  // THREE release points (bug-check round 2): (1) the crossing — room back in the band, bias
  // re-lives that pass; (2) an approach HANDOVER — demand re-established, bias re-lives with a
  // full-bias eff patch and the preload floor suppressed (freeze-intact bias is the trusted
  // measurement); (3) the RAISE_FREEZE_MAX_MS horizon from the FIRST arm (re-raises don't
  // restamp) — the horizon DISCARDS the stale bias (round 5); late returns re-enter via
  // approach + crossing preload. Arms only over a bias >
  // NATURAL_OFF_BIAS_EPS_C: near-zero has nothing to protect, and a NEGATIVE bias must stay
  // live (blinding it would RAISE eff right after a demand-removing command). Deliberately NOT
  // gated on sp_preload_factor_ — the freeze is integral correctness, not preload magnitude
  // (a behavior change for adaptive configs with sp_preload unset — intended).
  // Cleared everywhere the SP-transition baselines die (mode switch,
  // failsafe, test, !do_* pass clears). ⚠️ Usually short-circuited in HEAT_COOL: a raise big
  // enough to route to gear −1 hits deadband arbitration, whose !do_cool clear zeroes bias_c_
  // AND this freeze one pass later (pre-existing bias contract; logged since round 3). But a
  // raise landing diff in [−USER_TAP_OFF_MIN_PAST_C, −deadband) parks at gear 0, which PINS
  // do_cool (round-5 note: the 1.5 door widened this band ~5× vs the old C_IDLE door, so a
  // HEAT_COOL cool-raise can hold heat locked out for the ≥10-min natural-off wait + fall time
  // — bounded, shoulder-season only, watch item) — that
  // freeze runs its full course even in HEAT_COOL. Fully protective in pure COOL / pure HEAT.
  // Not NVS-persisted: a reboot mid-freeze
  // restores the saved bias but resumes normal decay — conservative, self-correcting. 0 = inactive.
  uint32_t raise_freeze_c_at_{0};        // cool-side freeze armed at (cached-now ms)
  uint32_t raise_freeze_h_at_{0};        // heat mirror — ⚠️ winter-unvalidated
  // Stalled-above/below-band rate-gate escape (2026-08-15, see ADAPT_STALL_FALL_CPM /
  // ADAPT_STALL_DWELL_MS in the .cpp): stamp = when the persistent-stall condition began
  // (0 = not stalling); logged flag = rising-edge LOGI latch. Not NVS-persisted — a reboot
  // restarts the dwell, which is the conservative direction. Accepted edge: the stamp is NOT
  // cleared on mode teardown, so a mode gap that returns with the stall condition still true
  // opens the escape without a fresh 6-min dwell (the condition itself must hold NOW — fresh
  // drift, above band); bounded by HOLD_MS pacing + eff-based downshifts.
  uint32_t stall_above_since_c_{0};
  uint32_t stall_below_since_h_{0};
  bool stall_logged_c_{false};
  bool stall_logged_h_{false};
  // User-OFF bias parking (Stephen 2026-08-14, pool incident 13:50→13:57: a 7-min user OFF
  // zeroed a 1.5 bias into a max-load afternoon — gear 4 reached only at +3°F): climate mode
  // OFF PARKS the biases (values kept, this stamp set) instead of zeroing; the first pass back
  // in a mode applies the elapsed τ=ADAPT_DECAY_TAU_MIN blind-idle decay one-shot, so long
  // absences converge to the old zero-restart naturally (3 h → ×0.37). Shared single stamp —
  // consumed by whichever mode runs first; cross-clears zero the other bias regardless.
  // Parks only a bias > NATURAL_OFF_BIAS_EPS_C (round 5): negative/near-zero biases keep the
  // old zeroing — "it's cold in here" OFFs carry a negative bias, and resuming one sabotages
  // the from-OFF cold start. Stamp cleared at failsafe + force-off (which also zero the biases),
  // at the test teardowns (stamp only), and at any !do_* wipe with the mode not OFF. A reboot
  // while OFF LOSES the parked bias (the OFF pass saved mode 0, so setup() skips the whole
  // restore; ESP8266 persists nothing regardless) — same as the pre-parking zeroing, fail-safe
  // direction. 0 = not parked.
  uint32_t bias_parked_at_{0};
  // Crossing-preload drift snapshot: room_drift_cpm_ captured at approach ENGAGEMENT (the
  // trailing 3-min free-rise slope — compressor-free load signal; gear 0 is fan-only and OFF is
  // off, so both entry states qualify), with its capture time in _at_ (0 = none; age-bounded at
  // consumption). SHARED between cool and heat (single value, unlike approach_hold_*_) and
  // deliberately NOT cleared at the !do_*/cross-mode pass clears — clearing it there would wipe
  // an ACTIVE opposite-mode hold's snapshot. Stale-consumption safety rests on two legs
  // (bug-check round 1 — preserve BOTH if adding an engagement path): (a) every site that sets
  // approach_hold_*_ = true writes this snapshot in the same block, and (b) the handover
  // (consume) check precedes the engagement block within a pass. Consumed one-shot by
  // apply_crossing_preload_; also cleared at force_off/failsafe/test teardowns.
  float approach_entry_drift_cpm_{NAN};
  uint32_t approach_entry_drift_at_{0};  // capture time of the snapshot (cached-now ms; 0 = none)
  // Approach-side predictive re-engagement state (see set_approach_lead_ms). Holds are transient
  // (not NVS-persisted; a reboot mid-approach just re-fires the prediction on fresh drift data).
  uint32_t approach_lead_ms_{0};         // 0 = feature disabled (default; bit-identical)
  uint32_t approach_lead_off_ms_{0};     // OFF-entry lead override; 0 = unset → approach_lead_ms_
  float crossing_preload_kd_{0.0f};      // handover bias-floor gain (min); 0 = disabled (default)
  bool approach_hold_cool_{false};       // gear-1 early-engagement hold active (cool approach)
  bool approach_hold_heat_{false};       // mirror (heat approach) — ⚠️ winter-unvalidated
  // Heat landing state (see set_heat_landing_lead_ms). Active from the first landing step until
  // the room reaches the band, the rise stalls, the time cap, a user change or the unit going OFF.
  // While active: no heat upshift, no idle 0→1 re-engage, heat integral frozen.
  uint32_t heat_landing_lead_ms_[MAX_GEARS] = {0};   // [n] = lead to leave gear n (index 0 unused)
  int heat_landing_n_{0};                            // highest configured index (0 = feature off)
  bool heat_landing_active_{false};
  uint32_t heat_landing_at_{0};                      // first landing step (cached-now ms)
  // Atomic clamp commitment (Stephen 2026-08-06): true while the active hold was OFF-fired. Such a
  // hold IS its OFF-entry clamp — it lives exactly as long as the maneuver (no maintenance exits)
  // and releases without a retry cooldown when the clamp ends. Always freshly written by both
  // engagement sites (true from OFF, false from idle), so a stale value is never read.
  bool approach_hold_from_off_{false};
  uint32_t approach_started_at_{0};      // hold start (for the duration cap)
  uint32_t approach_abort_at_{0};        // last abort (retry cooldown); 0 = none. Shared across
                                         // modes (a cool abort also cools heat retries) — benign:
                                         // the heat↔cool off-dwell dominates any real switch.
  // Displacement arming ring (incident 2026-08-05): trailing ~60 min (12 × 5-min) of inside °C.
  // Approach is ELIGIBLE only when the room has genuinely TRAVELED — cool: risen
  // ≥ APPROACH_ARM_RISE_C above the windowed trough (heat: fallen that far below the peak).
  // Quantization noise is zero-mean and cannot accumulate displacement, so this separates
  // parked-room noise from the two real approach regimes (post-SP-raise recovery, natural sun
  // ramp) categorically — unlike any instantaneous-drift floor (2026-08-05 replay: noise rate
  // tail 0.077 °C/min overlaps the ~0.09 design regime, but noise displacement caps ~±0.2 °C).
  // Not NVS-persisted (like the drift ring): a reboot re-arms only on fresh real travel.
  static constexpr uint8_t ARM_RING_N = 12;
  uint32_t arm_ring_at_[ARM_RING_N] = {0};
  float    arm_ring_temp_[ARM_RING_N] = {0};
  uint8_t  arm_ring_head_{0};            // next write slot
  uint8_t  arm_ring_count_{0};           // valid samples currently in the ring
  uint32_t arm_ring_last_sample_{0};     // millis() of last recorded sample (0 = none yet)
  // Changeover trend ring (2026-09-30): inside °C at a 30 s cadence, 34 slots ≈ 17 min — covers the
  // trend window (schema max 15 min) plus a baseline sample at or before its start. Read as a step
  // function (a quiet sensor holds its last value). Reset on sensor gaps / machine-made travel.
  static constexpr uint8_t TREND_RING_N = 34;
  uint32_t trend_ring_at_[TREND_RING_N] = {0};
  float    trend_ring_temp_[TREND_RING_N] = {0};
  uint8_t  trend_ring_head_{0};
  uint8_t  trend_ring_count_{0};
  uint32_t trend_ring_last_sample_{0};
  // Room-drift estimator: ring buffer of recent (timestamp ms, inside °C) samples for the
  // trailing-window slope (see DRIFT_WINDOW_MS in the .cpp). Sized to hold ~6 min at normal cadence.
  static constexpr uint8_t DRIFT_BUF_N = 48;
  uint32_t drift_buf_at_[DRIFT_BUF_N] = {0};
  float    drift_buf_temp_[DRIFT_BUF_N] = {0};
  uint8_t  drift_buf_head_{0};           // next write slot
  uint8_t  drift_buf_count_{0};          // valid samples currently in the ring

  // Cached temperatures (Celsius)
  float inside_temp_c_{NAN};
  float outside_temp_c_{NAN};

  // Persisted mode (survives reboot)
  ESPPreferenceObject mode_pref_;

  // Persisted gear + adaptive bias (restored only on a WARM reset — ESP-only reboot
  // such as OTA/crash, where the Furrion kept power and is still running the last
  // commanded gear CS. A cold boot means the unit power-cycled too and resumed at
  // the user target, so the pre-outage gear is NOT the unit's state — gear 0 is.)
  struct GearPrefData {
    int8_t gear;    // gear of the active IR mode at save time (-1..5)
    float bias;     // adaptive integral bias of the ACTIVE mode (bias_c_ if cool, bias_h_ if heat;
                    // quantized before save). One field: only one mode is active at reboot. Field
                    // order/type unchanged from the old `bias_c` → NVS layout stable, no re-init.
  };
  ESPPreferenceObject gear_pref_;
  int8_t last_saved_gear_{-128};   // -128 = nothing saved this boot (forces first save)
  float last_saved_bias_c_{0.0f};  // last saved bias value (any mode), for the no-op write guard
};

// Button sub-entities
class DisplayToggleButton : public button::Button, public Parented<FurrionChillCube> {
 protected:
  void press_action() override { this->parent_->send_display_toggle(); }
};

class TurboOnButton : public button::Button, public Parented<FurrionChillCube> {
 protected:
  void press_action() override { this->parent_->send_turbo_on(); }
};

class TurboOffButton : public button::Button, public Parented<FurrionChillCube> {
 protected:
  void press_action() override { this->parent_->send_turbo_off(); }
};

class SwingOnButton : public button::Button, public Parented<FurrionChillCube> {
 protected:
  void press_action() override { this->parent_->send_swing_on(); }
};

class SwingOffButton : public button::Button, public Parented<FurrionChillCube> {
 protected:
  void press_action() override { this->parent_->send_swing_off(); }
};

class VaneStepButton : public button::Button, public Parented<FurrionChillCube> {
 protected:
  void press_action() override { this->parent_->send_vane_step(); }
};

// Per-mode vane memory switch (one per mode). Not a Component, so ESPHome never runs a boot-time
// restore write_state() on it (cf. the template-switch ALWAYS_OFF boot action) — the climate
// component owns the persisted value and publishes it at setup.
class VaneMemorySwitch : public switch_::Switch, public Parented<FurrionChillCube> {
 public:
  void set_is_heat(bool is_heat) { is_heat_ = is_heat; }

 protected:
  void write_state(bool state) override { this->parent_->set_vane_memory(is_heat_, state); }
  bool is_heat_{false};
};

}  // namespace furrion_chill_cube
}  // namespace esphome
