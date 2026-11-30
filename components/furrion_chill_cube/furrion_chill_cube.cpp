#include "furrion_chill_cube.h"
#include "esphome/core/log.h"
#include <cmath>  // expf, isnan (adaptive integral decay)
#include <cstdio>  // snprintf (wire log)

#ifdef USE_API
#include "esphome/components/api/api_server.h"
#endif

#ifdef USE_ESP32
#include <esp_system.h>  // esp_reset_reason() — gates the gear restore on warm vs cold boot
#endif

namespace esphome {
namespace furrion_chill_cube {

static const char *const TAG = "furrion_chill_cube";

// ============================================================
// IR Protocol Constants — RAC-PT1411HWRU
// ============================================================

static const uint16_t IR_HEADER_MARK = 4380;
static const uint16_t IR_HEADER_SPACE = 4370;
static const uint16_t IR_BIT_MARK = 540;
static const uint16_t IR_ZERO_SPACE = 540;
static const uint16_t IR_ONE_SPACE = 1620;
static const uint16_t IR_GAP_SPACE = 5480;
static const uint16_t IR_PACKET_SPACE = 10500;
static const uint16_t IR_CARRIER_FREQ = 38000;
// Inter-MESSAGE guard idle, prepended to each CS / mode frame. Distinct from
// IR_GAP_SPACE (5480µs, the INTRA-message gap between a frame's repeats) and
// larger than the 10500µs that already delimits the swing frame reliably. With
// non_blocking:false, consecutive transmit.perform() calls leave no idle between
// them, so a CS→MODE-ON→CS bracket (or the quick-kickstart's CS→MODE-ON) arrives
// jammed at ~intra-message spacing and the unit can merge/misparse the mode-on.
// That is invisible on a running unit (the mode frame is redundant there) but
// makes a cold OFF→ON power-on intermittently fail — the mode-on is its only
// shot. A leading idle on every frame guarantees a clean message boundary.
//
// 2026-06-20: raised 25ms → 100ms. 25ms reliably fixed the OFF→ON case but a
// running setpoint change (CS→MODE→CS bracket, where the new setpoint rides the
// middle MODE frame sandwiched between two CS frames) still intermittently failed
// to register — confirmed from the camper's recorder DB by repeated up/down
// jiggling on climate.camper_ac. 100ms is closer to the idle a physical remote
// leaves between distinct commands; the unit parses each frame cleanly. With
// non_blocking:false the CPU idle-waits while the RMT peripheral clocks each frame
// out in hardware (so IR timing is unaffected — only CPU responsiveness): a full
// CS→MODE→CS bracket is ~430ms (CS + MODE + the MODE's swing sub-frame + CS, each
// with a 100ms lead), and a fresh-start pass that also hits the HVAC-on path can
// stack two brackets (~0.8s) in one loop iteration. Acceptable on this ESP32-C3
// (RMT-driven IR, no hard real-time work; ESPHome feeds the task WDT) but worth a
// hardware check that a worst-case pass doesn't hiccup the API. A bracket only fires
// on a settled setpoint/mode change; the 30s heartbeat is a single frame.
static const uint32_t IR_INTER_MSG_GAP = 100000;  // 100ms

// Temperature encoding: non-linear Gray code lookup
// RAC-PT1411HWRU Celsius table (index 0=16°C, 14=30°C)
// Bits: [5]=FRAC, [4]=NEG, [3:0]=temp nibble
static const uint8_t TEMP_C_TABLE[] = {
    0x10, 0x00, 0x01, 0x03, 0x02, 0x06, 0x07, 0x05,
    0x04, 0x0C, 0x0D, 0x09, 0x08, 0x0A, 0x0B};

// RAC-PT1411HWRU Fahrenheit table (index 0=60°F, 26=86°F)
// Same flag bits as the C table. Source: esphome PR #14666
// (esphome/components/toshiba/toshiba.cpp RAC_PT1411HWRU_TEMPERATURE_F).
// In F-mode, message[9] also gets bit 0x01 (FLAG_FAH) set so the unit's
// panel displays in °F.
static const uint8_t TEMP_F_TABLE[] = {
    0x10, 0x30, 0x00, 0x20, 0x01, 0x21, 0x03, 0x23, 0x02,
    0x22, 0x06, 0x26, 0x07, 0x05, 0x25, 0x04, 0x24, 0x0C,
    0x2C, 0x0D, 0x2D, 0x09, 0x08, 0x28, 0x0A, 0x2A, 0x0B};

// Celsius setpoint range (Furrion accepts 16-30°C)
static const int FURRION_MIN_TEMP_C = 16;
static const int FURRION_MAX_TEMP_C = 30;

// Fahrenheit setpoint range (Toshiba F-protocol bounds, 60-86°F).
// Approximately equivalent to the C range; F resolution is 1°F.
static const int FURRION_MIN_TEMP_F = 60;
static const int FURRION_MAX_TEMP_F = 86;

// Gear controller constants — no fixed anchors; setpoint is dynamic

// Per-gear upshift hold times (ms) — indexed by target gear number.
// Standard name: MINIMUM DWELL TIMES (move constraints) for the stage sequencer —
// the upshift-side inter-stage timers of classic staged-equipment control.
// HOLD_MS[0] is unused (gear 0 never upshifts via can_upshift_to) but
// kept for direct array indexing by gear number without offset.
//                        0      1       2       3        4        5        6        7
static const uint32_t HOLD_MS[] = {0, 180000, 180000, 300000, 300000, 600000, 600000, 600000};
// (v2: the OFF→gear clamp duration is now the from_gear:-1 quirk's own duration — default 305s in
// climate.py — so the old fixed CLAMP_DURATION_MS constant is gone.)
// Idle→LOW/MED restart is now a configurable transition quirk (idle→Cool1 via SP+0), held for
// quirk_duration_ms_ and re-asserted every quirk_transmit_interval_ms_ so the restart CS outlasts
// the compressor's anti-short-cycle lockout (~3 min). See session_log 2026-05-20 (a 10s idle kick
// died inside the lockout shadow) and the 2026-07-09 quirk-engine redesign. The from-idle Cool2
// restart quirk was dropped: the shorter cs_transmit_interval_ms_ (10s) re-asserts SP+0 densely
// enough to cross the lockout on its own. CS heartbeat cadence is cs_transmit_interval_ms_.
static const uint32_t GEAR_INTERVAL_MS = 60000;  // 60s fallback gear-pass cadence
// Setpoint debounce: a temperature change is held this long (steady state, no further
// change) before it is committed to IR. Coalesces a rapid multi-step adjustment (user
// holding temp-down: 68→67→66→65→64→63 as 5 separate control() calls) into ONE transmit
// of the final value, instead of a burst of overlapping CS→MODE→CS brackets that collide
// on the wire and cause steps to be missed. Only the final setpoint matters to the
// open-loop unit. Tune here: long enough to swallow a button-mash, short enough that a
// single deliberate change still acts promptly. Does NOT delay HA's display (the climate
// state updates immediately in control()); only the IR is deferred. Mode/fan changes are
// NOT debounced — they flush immediately.
static const uint32_t SETPOINT_SETTLE_MS = 2500;  // 2.5s
// Mode switch lockouts are now configurable member variables (mode_switch_*_ms_, mode_switch_temp_offset_c_)

// Heating deadbands (diff = room - target, negative = cold; more negative = higher heat gear)
//
// ── 2026-07-08 SYMMETRIC 1°F LADDER (mirror of cool; heat side WINTER-VALIDATED, not field-tested) ──
// The MIRROR of the cool redesign below. The GEAR-modulation boundaries (1↔2, 2↔3) are now SYMMETRIC
// single lines — up-trip == down-trip, i.e. ZERO programmed hysteresis — spaced ~1°F (0.55°C) apart.
// Rationale (2026-07-08 design discussion, full thread in session_log): in THIS system short-cycling
// cannot occur (the Furrion's own ~5-min min-cycle gates the compressor; large cabin thermal inertia +
// low-noise sensors mean the temp signal never chatters across a line), so programmed h earns nothing
// and only widens the swing. The 1°F rung is RUNWAY, not anti-chatter: it gives each modulation gear
// ~1°F (symmetric) to arrest a climb / catch a descent — e.g. MED catching MAX's ~9A wind-down
// momentum instead of dropping straight through to LOW. The slow integral (bias_h_) is UNCHANGED and
// still centers whichever boundary the load selects on the heat setpoint.
//   • 0↔1 (start/stop) + idle: NOT on the 1°F grid. H_DN_10 is PINNED near setpoint by the heat→cool
//     pong constraint (2026-04-13). Since 2026-09-30 1→0 runs on eff_diff (mirror of cool) — see run_heat_mode_.
//   • Asymmetric runway (descent ≠ ascent) is NOT used — no data yet shows descent needs more room.
//     Re-add only if a symmetric 1°F descent runway still drops MAX→MED→LOW on the hottest days
//     (momentum is the one directional asymmetry; that drop-through is its signature).
// 2026-09-30: the grid is now offset by the start pin (mirror of cool iter-1 #1) and auto-scaled from
// modulation_span; with the camper's span 1.10 / hysteresis 0.1 the rails are
// Up-rail (start/upshift): -0.35 / -0.90 / -1.45 ; Down-rail (stop/downshift): -0.15 / -0.80 / -1.35.
// Monotonic (more negative = higher gear).
// Ladder thresholds are now CONFIGURABLE members (heat_start_/heat_stop_/heat_idle_ pins +
// heat_up_[]/heat_dn_[] modulation trips auto-built from heat_spacing_/heat_hyst_ in
// build_ladders_()). Each run_*_mode_ / gear_in_band_* aliases them back to the old H_*/C_*
// names at function entry so the selection logic stays byte-identical. Defaults reproduce the
// 2026-07-08 symmetric-1°F ladder. NOTE the two PINNED boundaries kept off the uniform grid:
//   • start/stop (0↔1): compressor start/stop hysteresis; stop (H_DN_10=-0.15) stops heat 0.27°F
//     below setpoint so the ~0.85°F post-stop run-on carry peaks near +0.6°F. (Was pinned on REAL
//     diff for the 2026-04-13 heat→cool pong margin; since 2026-09-30 the HEAT_COOL auto-changeover
//     supervisor's sustained-trend gate rejects a run-on carry, and 1→0 runs on eff_diff like cool.)
//   • idle (0→-1).

// Cooling deadbands (diff = room - target, positive = hot)
//
// ── 2026-07-08 SYMMETRIC 1°F LADDER (PROVISIONAL — pending a real hot cool-day cycle) ──
// The GEAR-modulation boundaries (1↔2 = LOW↔MED, 2↔3 = MED↔MAX) are now SYMMETRIC single lines —
// up-trip == down-trip, ZERO programmed hysteresis — spaced ~1°F (0.55°C) apart. Replaces the
// 2026-07-07 S=0.25 / h=0.20 hysteretic ladder (and the 07-08 asymmetric 3→2 early-handoff hack).
// Rationale (2026-07-08 design discussion — full thread in session_log):
//   • Short-cycling CANNOT occur here: we don't drive the compressor directly (the Furrion's internal
//     ~5-min min-cycle gates it), and cabin thermal inertia + low-noise sensors mean the temp signal
//     never chatters across a line. So programmed hysteresis earns nothing and only WIDENS the swing.
//   • The 1°F rung is RUNWAY, not anti-chatter: it gives MED a full ~1°F (both directions) to arrest a
//     climb before punting to MAX, and to catch MAX's ~9A wind-down momentum on the descent instead of
//     overshooting through MED to LOW (the 07-08 hot-day 1↔3 thrash). Ascent == descent (symmetric).
//   • The slow integral (bias_c_) is UNCHANGED — it centers whichever boundary the load selects on
//     setpoint (~1°F / 9-18 min). No rate-trigger / rate-adaptive gain was added: a fast upshift that
//     doesn't recenter buys ~0.5°F off the peak for a self-decaying offset — not worth the machinery.
//   • Effective hysteresis still exists for free: upshift uses rate-gated up_diff (bias stripped when
//     not warming) while downshift uses full eff_diff, so a wound bias holds the higher gear a bit —
//     load-adaptive, no constant needed.
// 0↔1 (compressor start/stop) + idle KEPT off the 1°F grid: preserves the tight overnight LOW↔idle
// hunt (0.6°F band) and the stop pin (carry lands at setpoint; mirror of heat's pong-pinned -0.15).
// Asymmetric-runway is shelved (no data shows it's needed); re-add only if 1°F symmetric still drops
// through on hot days. Up-rail 0.35 / 0.55 / 1.10 ; Down-rail 0.15 / 0.55 / 1.10 — monotonic, mirror heat.
// (cool ladder values moved to configurable members — see the heat note above; defaults
// reproduce the symmetric-1°F cool ladder: start 0.35 / stop 0.15 / idle -0.30, rungs 0.55·n).

// ── Phase 2 adaptive equilibrium-gear controller (cool mode) ────────────────────
// A slow integral floats the cool ladder's operating point to the gear that sustains
// the current load (which is NOT observable from outside temp — bodies, the CO2 vent
// fan, solar gain). PI control: the static ladder is the proportional inner loop; this
// integral removes its steady-state offset. See PHASE2_ADAPTIVE_DESIGN.md.
static const float ADAPT_KI = 0.06f;          // integral gain: bias_c (°C) per (°C-error · min). Primary tuning knob.
static const float ADAPT_BIAS_C_MAX = 2.0f;   // authority clamp (~2-3 gears) + runaway backstop
static const float ADAPT_DEADBAND_C = 0.15f;  // don't integrate noise / tiny offset
// Idle decay time constant. Idle is BLIND: the compressor is off, so unlike an active gear (where a
// stale bias self-corrects the instant load moves — the room drifts, e flips sign, the integrator
// unwinds) there is NO feedback to catch a bias that has gone stale. This decay is the only stand-in
// for that missing feedback, so it must run on the timescale over which the real load actually changes
// while we're blind (HOURS), NOT the timescale of a normal cooling cycle (minutes). It is emphatically
// NOT anti-windup. A natural glide to idle (2↔1↔0 hunts) already unwinds the bias via e<0 on the way
// down, so the ONLY path that reaches idle with a heavily-wound bias is a discontinuity — SP jumped or
// the unit was toggled off mid-load — where the physical load is UNCHANGED and the bias should be kept.
// τ=30 was pathological: it sat on the cycle timescale and shed ~1/3 of a still-valid bias across a
// ~12-min SP-nudge idle (2026-07-20 incident: re-engaged underpowered → ~1°F overshoot for ~25 min).
// τ=180 makes short idles near-lossless (~6%/12min) while still fully forgetting an overnight idle.
static const float ADAPT_DECAY_TAU_MIN = 180.0f; // idle memory-fade; hours, not minutes (see note above)

// Approach-side predictive re-engagement (fix-setpoint-transition-integral §Deferred design).
// APPROACH_DRIFT_MIN_CPM: minimum sustained drift magnitude (°C/min) treated as a real approach —
// below this the room is considered parked (storage: no fire). 0.02 °C/min ≈ 0.036 °F/min, well
// under the observed morning free-warm (~0.09 °C/min) and above sensor jitter on the 3-min window.
// APPROACH_RETRY_MS: cooldown after an aborted approach (drift died) before re-arming, so a
// transient gust can't cycle the compressor in storage. Hold caps are multiples of the lead:
// abort when the recomputed crossing recedes past 2× lead (setpoint moved away / cloud), and
// hard-cap the hold at 3× lead (drift overestimated).
static const float APPROACH_DRIFT_MIN_CPM = 0.02f;
static const uint32_t APPROACH_RETRY_MS = 600000;  // 10 min
// Heat landing (2026-11-26, see set_heat_landing_lead_ms). Fires only on a real recovery: the room
// has risen HEAT_LANDING_ARM_RISE_C above its ~60-min trough (half the approach arming — a 4 °F
// raise must arm well before the crossing; quantization noise caps ~±0.2 °C) and is rising faster
// than HEAT_LANDING_DRIFT_MIN_CPM (≈0.09 °F/min; steady gear-1 hunts sit below it). Released when
// the rise falls to HEAT_LANDING_STALL_CPM (≈0.036 °F/min — stalled short: the ladder takes over)
// or after HEAT_LANDING_MAX_MS.
static constexpr float HEAT_LANDING_ARM_RISE_C = 0.6f;
static constexpr float HEAT_LANDING_DRIFT_MIN_CPM = 0.05f;
static constexpr float HEAT_LANDING_STALL_CPM = 0.02f;
static const uint32_t HEAT_LANDING_MAX_MS = 1200000;  // 20 min
// Crossing-preload guards (bug-check 2026-08-10; re-derived for engagement sampling 2026-08-14).
// DRIFT_CAP: the 3-min drift window can catch a door/cooking transient on the sampled pass —
// uncapped, 0.25 °C/min × kd 15 pegs the bias at the full ±2.0 authority clamp on a mild day
// (~20-35 min gear-climb + 1.8-2.7 °F undershoot, a small cousin of the 08-05 incident shape).
// NOTE the cap now guards ENGAGEMENT free-rise drift, which runs HIGHER than the old handover
// sample (trip mornings fired at 0.18-0.28 free vs 0.111 max handover) — so 0.12 clips routinely
// on fast rises, making floor = kd 15 × 0.12 = 1.8 the operative value there. Accepted
// deliberately (bug-check round 1): the k_d≈20 calibration pairs were handover-based, so kd 15
// against the larger free-rise drift is less conservative than the 0.75 derate suggests; the cap
// is what re-bounds it, an over-floored crossing self-corrects in minutes via the e<0 unwind
// (live post-handover — the handover releases any armed raise freeze, and the freeze-intact
// suppression skips the floor entirely over a preserved bias), and max() still under-serves the
// drained-bias case the floor exists for. Revisit kd AND the cap
// together against trip engagement-drift pairs (the old MIN_HOLD gate died with handover
// sampling — its "engage-time flux over-predicts ~2×" rationale is now the design, bounded here).
static const float CROSSING_PRELOAD_DRIFT_CAP_CPM = 0.12f;
// Raise-side bias freeze horizon (Stephen 2026-08-14). A comfort raise re-crosses in tens of
// minutes (08-14 live: 5°F raise = 40 min at ~0.07 °C/min free rise) — freeze fully across it.
// Past this cap the interlude is an away-raise: the measurement is stale AND demand never
// returned — the horizon release DISCARDS the bias (round 5; a live bias at gear 0 sub-band is
// the 0→1 pin); a late return re-enters via the approach + crossing preload, whose charter is
// exactly the drained-bias entry.
static const uint32_t RAISE_FREEZE_MAX_MS = 90UL * 60UL * 1000UL;  // 90 min
// User-tap full-OFF threshold (Stephen 2026-08-14, after the 13:28 1°F-raise incident: a raise
// leaving the room 0.8°F below the new SP full-OFF'd via the old C_IDLE door, the displacement
// gate then blocked the approach — 0.8°F travel < 1.2 °C — and the unit sat OFF through the
// crossing to a naked +0.63°F kickstart, peaking +1.2°F). A user SP change goes full OFF only
// when it leaves the room MORE than this past the new setpoint; anything closer parks at gear 0
// on the normal ladder (fan on, 30 s idle re-engage at the crossing — with the raise freeze the
// bias is preserved and re-lives there). 1.5 = largest single UI step (1.0 °C) + hunt-band depth
// (~0.5 °C): a single-step adjustment can NEVER full-OFF the unit, in °F or °C. ⚠️ INVARIANT:
// must stay ≥ APPROACH_ARM_RISE_C (1.2) — an OFF this deep guarantees ≥1.2 °C of return travel,
// so the displacement gate always arms and every user-tap OFF is approach-covered. Full OFF for
// extended parks is the natural-off gate's job, not this door's (Stephen: "off is for extended
// periods, not a 1-step raise on a max-cooling afternoon").
static constexpr float USER_TAP_OFF_MIN_PAST_C = 1.5f;
// Displacement arming gate (incident 2026-08-05): approach may fire only after the room has
// genuinely TRAVELED — risen ≥ APPROACH_ARM_RISE_C above its trailing-window trough (cool;
// heat mirrors as fall-below-peak). Both real approach regimes clear it fast (the 08-05 midday
// SP-raise recovery hit +1.2 °C ten minutes in, 39 min before its crossing; a morning sun ramp
// clears within ~20–60 min), while parked-room quantization noise is zero-mean (~±0.2 °C) and
// cannot accumulate it at ANY rate floor — rate distributions overlap (noise tail 0.077 vs
// design ~0.09 °C/min), displacement distributions do not. Replay 2026-08-05: blocks all 15
// evening churn engagements AND the 4 off→blast cycles. 1.2 (not 1.0) so the ~1.03 °C warm-back
// an OFF-entry blast manufactures for itself can never re-arm the loop that made it.
static constexpr float APPROACH_ARM_RISE_C = 1.2f;
// Enforce the door/arm-gate coverage invariant (see USER_TAP_OFF_MIN_PAST_C). Caveat (round 5):
// the arm gate measures rise above a SLIDING 65-min trough, so depth guarantees the distance,
// not that it is traversed inside the window — at drift ≳ APPROACH_DRIFT_MIN_CPM the margin is
// thin but positive (0.02 × 65 = 1.3 > 1.2); a stop-start return near the drift floor can still
// miss displacement and take a naked (+C_UP_01) start — bounded, at that drift barely an
// overshoot.
static_assert(USER_TAP_OFF_MIN_PAST_C >= APPROACH_ARM_RISE_C,
              "user-tap OFF must guarantee arm-gate travel (approach-covered OFFs)");
static const uint32_t APPROACH_ARM_SAMPLE_MS = 300000;   // 5-min ring cadence (12 slots ≈ 60 min)
static const uint32_t APPROACH_ARM_WINDOW_MS = 3900000;  // 65-min validity horizon per sample
// Natural-off gate (incident 2026-08-05, semantics settled by Stephen 2026-08-06): idle→OFF fires
// once the integral has wound down near zero AND the room sits past SP by the mode-switch offset
// (~1 °F) — a wound integral marks the sub-SP room as self-inflicted (integral lag): hold at idle
// while it unwinds rather than going OFF, whose only road back is a 305 s clamped cold start. No
// drift condition: a room PARKED below SP−1°F with an unwound bias goes properly OFF (an early
// "still falling" leg made never-OFF the parked-room default — rejected). A room caught mid
// warm-back goes OFF too and re-enters through the normal above-SP clamped start — the
// pre-approach status quo, accepted. Unwind at gear 0 is the τ=180 min idle DECAY (the e<0
// integration path only runs at active gears; a very large bias ≳0.9 instead bleeds off fast
// through sub-SP gear-1 pulses via the eff-based 0→1 re-engage), so the hold can still last a
// few hours after a heavy day regime. (Both unwind paths are suspended while a raise freeze is
// armed — which is why the bias leg below treats a frozen bias as unwound; see raise_freeze_c_at_.)
// OFF also fires on any user tap past SP and through the
// HEAT_COOL handoff door (opposite-mode demand bypasses the bias leg — see the gate blocks).
// One NVS quantum (GEAR_PREF_BIAS_QUANTUM_C): a warm-reset-restored "effectively zero" bias
// floors at 0.1, so a smaller eps would block OFF for ~2 h after every reboot.
static const float NATURAL_OFF_BIAS_EPS_C = 0.1f;
static const float ADAPT_DT_CAP_MIN = 5.0f;   // clamp dt across stalls/reboots
// Fan feedforward scale (°C eff_diff per fan-gear) is now the configurable member gear_step_c_
// (default 0.25 = behavior-parity). ⚠️ Latent inconsistency preserved: its comment historically
// claimed "= modulation spacing S", but S moved to 0.55 on 2026-07-08 while this stayed 0.25, so
// fan feedforward is ~2.2× under-scaled vs a real gear rung. Left at 0.25 for parity; retune via
// YAML (gear_step_c) if the vent-fan feedforward proves too weak in testing.
static const uint32_t FAN_EDGE_FREEZE_MS = 180000; // freeze integral 3 min after a vent-fan edge
// Quantum for persisting bias_c_ to flash: the integral drifts a tiny amount every
// pass, so saving it raw would queue an NVS write per pass. Quantized to 0.1°C a
// write happens only every few minutes even while the bias is actively ramping
// (ADAPT_KI=0.06 → ≥~28 min per step at typical sub-deadband-adjacent errors),
// and a restore lands within half a quantum of the true equilibrium.
static const float GEAR_PREF_BIAS_QUANTUM_C = 0.1f;
// Room-drift estimator: 3-minute trailing-window slope of inside temp (°C/min), consumed by the
// rate-gated upshift below. Replaces an EMA of per-sample instantaneous rates that (a) froze at a
// stale positive value when a plateau went quiet (a flat room stops emitting samples exactly when
// we need drift≈0) and (b) lagged the thermal turnaround — both let a wound-up bias grab gear 5
// into an overshoot (2026-07-02 incident). The windowed slope is less noisy (a large ΔT washes out
// the 0.06 °F sensor quantization) and reads ≤0 within ~1 min of a turnaround. The baseline is the
// buffered sample nearest DRIFT_WINDOW_MS old, accepted anywhere in [MIN, MAX]; the wide MAX makes
// the slope robust to reporting gaps instead of freezing.
static const uint32_t DRIFT_WINDOW_MS       = 180000;  // target baseline age (3 min)
static const uint32_t DRIFT_BASELINE_MIN_MS =  90000;  // reject baselines younger than this (dt too small/noisy)
static const uint32_t DRIFT_BASELINE_MAX_MS = 360000;  // ignore baselines older than this; also the gap tolerance (6 min)
// The windowed slope is refreshed ONLY when a sample arrives. A room that plateaus can then go
// quiet (a flat room emits no state change) exactly when we need drift≈0, leaving room_drift_cpm_
// frozen at its last climbing value. So the gate trusts a POSITIVE (warming) reading only while a
// sample no older than this backs it; a stale positive is treated as not-warming. Chosen well above
// the ~2-min normal inter-sample gap (a genuinely warming room updates fast) and below the 5.5-min
// gap that fooled the old EMA on 2026-07-02.
static const uint32_t DRIFT_STALE_MS        = 240000;  // 4 min
// Rate-gated upshift (derivative action). The learned integral bias may DRIVE an upshift only while
// the room is strictly WARMING (drift > this). When the current gear is already holding or cooling
// the room, a stronger gear isn't needed, so upshift decisions fall back to the unbiased real diff —
// a wound-up integral can't grab a higher gear straight into an overshoot. This is the fix for the
// hot-day "gear-5 windup": the integral would wind to ~0.6°C and leap to the 13 A top gear while
// gear 4 was already holding/cooling the room, overshoot ~1°F, then collapse back down through 3+
// gears (analysis 2026-06-30). Effect, by closed-loop sim sweep (tests/adaptive_test.cpp):
//   • load < gear-4 capacity → collapses the "gear-3 + gear-5 pulses" pattern into a clean 3↔4 pair
//     (fewer transitions, tighter swing, SAME steady offset);
//   • load > gear-4 capacity → no effect: the room keeps warming at gear 4 (drift > 0) so the gate
//     stays open and the genuinely-needed gear 5 / 4↔5 hunt is untouched.
// Threshold is exactly 0, NOT positive: a positive value locks gear 4 and rides a large steady
// offset at the gear-4-capacity knife-edge (it suppresses the corrective top-gear pulses too — the
// sweep showed +0.01 → +1.45°F offset). 0 stays permeable there. Negative values are inert
// (equilibrium warming is ≥ 0). Downshifts and the integral's own error term are NOT gated.
static const float ADAPT_UPSHIFT_DRIFT_MIN_CPM = 0.0f;
// Stalled-above-band escape for the rate gate (incident 2026-08-15 04:45, Stephen's call: "bias
// is the load — it should position the ladder"). The gate's premise — "an insufficient gear lets
// the room warm, which re-opens the gate" — fails at EQUILIBRIUM ABOVE the band: a gear that
// exactly cancels the load holds the room flat above SP (drift ≈ 0 → gate shut → upshift never
// fires → indefinite sub-gear stall; live case: g2+turbo held 66.0°F over SP 64 with bias at cap,
// eff ≈ 3.0, for 9 min until a user tap broke it — it would have lasted all night). Escape: while
// the room sits ABOVE the band (cool; below, heat) and is NOT closing on SP — sustained for
// ADAPT_STALL_DWELL_MS — the biased upshift is allowed: in that regime the bias is not "stale
// climb data", it is a live measurement of exactly the load holding the room off SP.
// ADAPT_STALL_FALL_CPM: "closing" means moving toward SP faster than this (cool: drift ≤ -0.02;
// heat mirror: drift ≥ +0.02). 0.02 C/min = 2.2°F/h — the 08-15 livelock crept at ~0.013 C/min
// (87 min to close), which must count as stalled; genuine descents (the 06-30 hot-day windup
// case ran ≥0.05) stay gated by the anti-overshoot damping. Drift quantization is 0.06°F over
// the 3-6 min baseline ≈ 0.006-0.011 C/min, so 0.02 is ~2 quanta — a deliberate "too slow to
// matter" line, not a noise floor.
// ADAPT_STALL_DWELL_MS: the stall must PERSIST before the escape opens (bug-check 2026-08-15:
// hunt-cycle swing tops park the 3-min windowed slope inside ±0.02 for ~2 min every cycle — a
// dwell-free escape re-admitted the wound bias at exactly the moment the 06-30 gate was built
// for, reproducing the ungated top-gear pathology under tight ladder geometry, and could add a
// 1→2 upshift to mild-night hunts at bias ≳0.6). 6 min = 2× the drift window: transients can't
// accumulate it; the live livelock (9+ min) clears it with time to spare. The stamp resets the
// moment the room starts genuinely closing or drops into the band. Everything at/below the band
// is untouched (the 2026-07-02 stale-bias top-gear grab lives there).
static const float ADAPT_STALL_FALL_CPM = 0.02f;
static const uint32_t ADAPT_STALL_DWELL_MS = 360000;  // 6 min sustained stall before the escape opens

// Mode-switching protection lives in the 0→-1 gate and -1→active gate
// (see mode_switch_idle_ms_, mode_switch_event_ms_, mode_switch_temp_offset_c_, mode_switch_off_ms_)

// Diagnostic compressor-output percentage for a gear. Single source for the
// gear-pass publishes AND setup()'s boot-restore publish, so a restored gear
// can't show a mismatched percentage.
// Compressor output % for the diagnostic sensor: linear gear/max_gear. Reproduces the old 3-gear
// 33.3/66.6/100 (max_gear 3) exactly and scales to any N (e.g. 4 gears → 25/50/75/100).
static float gear_output_pct(int gear, int max_gear) {
  if (gear <= 0 || max_gear <= 0) return 0.0f;
  return 100.0f * (float)gear / (float)max_gear;
}

// ============================================================
// Configuration Setters
// ============================================================

void FurrionChillCube::set_outside_lockout_temp(float temp_f) {
  // Convert Fahrenheit to Celsius
  outside_lockout_temp_c_ = (temp_f - 32.0f) * (5.0f / 9.0f);
}

void FurrionChillCube::set_mode_switch_idle_min(int min) {
  mode_switch_idle_ms_ = (uint32_t)min * 60000;
}
void FurrionChillCube::set_mode_switch_event_min(int min) {
  mode_switch_event_ms_ = (uint32_t)min * 60000;
}
void FurrionChillCube::set_mode_switch_temp_offset(float offset_c) {
  // Value already converted to °C at config time (Python validator handles F/C suffix)
  mode_switch_temp_offset_c_ = offset_c;
}
// set_mode_switch_off_ms is inline in the header (time-typed via YAML).

// ============================================================
// Active IR Mode Persistence
// ============================================================

// A "warm" reset is one where only the ESP rebooted (OTA, esp_restart, crash/WDT):
// the Furrion kept power and is still running the last IR-commanded mode/gear/CS,
// so the saved gear IS the unit's true state. A cold boot (power-on, brownout)
// means the camper likely lost power too — the unit's internal board resumed at
// the user's real target (the failover anchor, see project_failover_invariant),
// so gear 0 — not the saved gear — matches the hardware. Default cold when unsure.
static bool is_warm_reset_() {
#ifdef USE_ESP32
  switch (esp_reset_reason()) {
    case ESP_RST_SW:
    case ESP_RST_PANIC:
    case ESP_RST_INT_WDT:
    case ESP_RST_TASK_WDT:
    case ESP_RST_WDT:
      return true;
    default:
      return false;
  }
#else
  return false;
#endif
}

void FurrionChillCube::set_active_ir_mode_(climate::ClimateMode mode) {
  climate::ClimateMode prev = active_ir_mode_;
  if (prev == mode) return;
  active_ir_mode_ = mode;
  // FAN_ONLY reaches this setter only from a load shed (the bench harness assigns active_ir_mode_
  // directly), so it is the shed's fan-only: persist it as 3 (resume cool) / 4 (resume heat) so a reboot
  // mid-shed still knows the unit is running fan-only. Older firmware reads 3/4 as "nothing saved".
  shed_fan_only_ = (mode == climate::CLIMATE_MODE_FAN_ONLY);
  uint8_t m = (mode == climate::CLIMATE_MODE_HEAT) ? 1 :
              (mode == climate::CLIMATE_MODE_COOL) ? 2 :
              (mode == climate::CLIMATE_MODE_FAN_ONLY) ? (shed_resume_heat_ ? 4 : 3) : 0;
  mode_pref_.save(&m);

  // Timed vane positioning hook. The ONLY known vane anchor is the unit's power-on
  // re-home, so we trigger strictly on an OFF->active transition (Stephen's call).
  // Leaving an active mode (-> OFF, or a mode change that routes through OFF) aborts
  // any in-progress homing. Note: setup()'s boot-restore assigns active_ir_mode_
  // DIRECTLY (not via this setter), so a reboot never spuriously re-homes the vane.
  // Per-mode vane memory: load the new context's swing BEFORE the homing check (it arms only
  // on swing OFF) and before the caller's main frame, whose swing trailer then carries it.
  apply_vane_memory_();
  if (mode == climate::CLIMATE_MODE_OFF) {
    abort_vent_positioning_();
  } else if (prev == climate::CLIMATE_MODE_OFF) {
    maybe_start_vent_positioning_(mode == climate::CLIMATE_MODE_HEAT);
  }
}

// Persist the active mode's gear + the adaptive bias for the warm-reboot restore.
// Called at the end of every gear pass: every gear mutation inside the pass funnels
// through here, and the paths that zero the gear OUTSIDE a pass (failsafe, forced
// OFF, user OFF, kickstart abort) all save mode OFF via set_active_ir_mode_() —
// which makes the gear pref irrelevant on restore — so one call site suffices.
// No-op when neither field moved, so steady state costs zero flash writes; on the
// ESP32's wear-leveled NVS even the worst case (a gear change every HOLD_MS plus a
// bias quantum step every few minutes) is decades below the flash endurance budget.
// ESP32-only, matching is_warm_reset_(): on other platforms (ESP8266) preferences
// live in a single fixed flash sector with NO wear leveling — these writes would be
// real sector wear — and is_warm_reset_() always reports cold there, so the saved
// gear would never be read back anyway. Skip the writes; behavior = pre-persistence.
void FurrionChillCube::save_gear_pref_() {
#ifdef USE_ESP32
  int8_t g = -1;
  float bias_active = bias_c_;  // default cool; overridden for heat below
  if (active_ir_mode_ == climate::CLIMATE_MODE_HEAT) {
    g = (int8_t) heat_gear_;
    bias_active = bias_h_;
  } else if (active_ir_mode_ == climate::CLIMATE_MODE_COOL) {
    g = (int8_t) cool_gear_;
  }
  float bias_q = isnan(bias_active)
                     ? 0.0f
                     : roundf(bias_active / GEAR_PREF_BIAS_QUANTUM_C) * GEAR_PREF_BIAS_QUANTUM_C;
  if (g == last_saved_gear_ && bias_q == last_saved_bias_c_) return;
  GearPrefData d{g, bias_q};
  gear_pref_.save(&d);
  last_saved_gear_ = g;
  last_saved_bias_c_ = bias_q;
#endif
}

// ============================================================
// IR Protocol Encoding
// ============================================================

void FurrionChillCube::encode_(remote_base::RemoteTransmitData *data,
                                const uint8_t *msg, uint8_t len, uint8_t repeat) {
  data->set_carrier_frequency(IR_CARRIER_FREQ);
  for (uint8_t copy = 0; copy <= repeat; copy++) {
    data->item(IR_HEADER_MARK, IR_HEADER_SPACE);
    for (uint8_t byte = 0; byte < len; byte++) {
      for (uint8_t bit = 0; bit < 8; bit++) {
        data->mark(IR_BIT_MARK);
        if (msg[byte] & (1 << (7 - bit))) {
          data->space(IR_ONE_SPACE);
        } else {
          data->space(IR_ZERO_SPACE);
        }
      }
    }
    data->item(IR_BIT_MARK, IR_GAP_SPACE);
  }
}

// ============================================================
// IR Transmission Methods
// ============================================================

// ============================================================
// Wire log — one line per IR frame, in wire order. Format:
//   TX #<seq> t=<millis> <KIND> <hex bytes> | <decoded>
// KIND: MAIN (B2 mode/fan/SP frame, 6 or 12 bytes), SWING (B9 trailer sent with every MAIN),
// CS (BA Comfort-Sense frame), or the raw-command label (DISPLAY/TURBO_ON/.../PROBE).
// ============================================================
const char *FurrionChillCube::mode_name_(climate::ClimateMode m) {
  switch (m) {
    case climate::CLIMATE_MODE_OFF: return "off";
    case climate::CLIMATE_MODE_COOL: return "cool";
    case climate::CLIMATE_MODE_HEAT: return "heat";
    case climate::CLIMATE_MODE_FAN_ONLY: return "fan_only";
    case climate::CLIMATE_MODE_HEAT_COOL: return "heat_cool";
    default: return "?";
  }
}
// Fan vocabulary (2026-09-07): a fan is a Midea board PERCENT — 0 = auto, 20/40/60/80/100 = the
// five fixed speeds, -1 = unset/OFF. Gears, quirks, the test harness and the wire all speak this one
// vocabulary; the HA climate entity no longer exposes a fan control (the controller owns the fan).
const char *FurrionChillCube::fan_name_(int f) {
  switch (f) {
    case FAN_AUTO: return "auto";
    case 20: return "20";
    case 40: return "40";
    case 60: return "60";
    case 80: return "80";
    case 100: return "100";
    case -1: return "off";
    default: return "?";
  }
}
bool FurrionChillCube::fan_valid_(int f) {
  return f == FAN_AUTO || f == 20 || f == 40 || f == 60 || f == 80 || f == 100;
}
void FurrionChillCube::log_frame_(const char *kind, const uint8_t *msg, uint8_t len, const char *decoded) {
  char hex[3 * 12 + 1] = {0};  // frames are 6 or 12 bytes
  if (len > 12) len = 12;
  for (uint8_t i = 0; i < len; i++) {
    snprintf(hex + 3 * i, sizeof(hex) - 3 * i, "%02X%s", msg[i], (i + 1 < len) ? " " : "");
  }
  ESP_LOGI(TAG, "TX #%u t=%u %s %s | %s", (unsigned) ++tx_seq_, (unsigned) millis(), kind, hex, decoded);
}

bool FurrionChillCube::transmit_mode_command_() {
  // Don't broadcast a mode/setpoint command for an active mode without a valid
  // setpoint — incomplete info. The OFF command carries no setpoint and is
  // always allowed. A transient gap is harmless (the unit coasts); a gap longer
  // than the unit's ~7-min CS-mode timeout hands control back to its internal
  // controller. See project_failover_invariant.
  // FAN_ONLY (load shed) carries no setpoint either (0x0E) — exempt like OFF.
  if (!test_mode_ && active_ir_mode_ != climate::CLIMATE_MODE_OFF &&
      active_ir_mode_ != climate::CLIMATE_MODE_FAN_ONLY && isnan(get_active_ir_target_())) {
    return false;
  }

  auto transmit = this->transmitter_->transmit();
  auto *data = transmit.get_data();
  // Inter-message guard idle so this mode frame is never jammed against a
  // preceding CS frame (CS→MODE-ON bracket / kickstart power-on). See IR_INTER_MSG_GAP.
  data->space(IR_INTER_MSG_GAP);

  uint8_t message[12] = {0};

  // Packet 1 header
  message[0] = 0xB2;
  message[1] = ~message[0];

  // Temperature code (dynamic setpoint → Gray code lookup).
  // F-mode encodes the user's precise °F target (1°F resolution, ranges
  // 60–86°F). C-mode encodes furrion_setpoint_c_ (the °C-rounded HA target,
  // ranges 16–30°C). Gear-CS math elsewhere always uses furrion_setpoint_c_
  // regardless of which path runs here — the only difference is what gets
  // shown on the unit's panel and which protocol the byte rides on.
  uint8_t temp_code;
  if (active_ir_mode_ == climate::CLIMATE_MODE_OFF || active_ir_mode_ == climate::CLIMATE_MODE_FAN_ONLY) {
    temp_code = 0x0E;  // OFF / FAN-ONLY special value (RAC_PT1411HWRU_TEMPERATURE_FAN_ONLY; same for both protocols)
  } else if (use_fahrenheit_) {
    // target_c is guaranteed non-NaN — the gate at the top of this function
    // returns early for an active mode without a valid setpoint.
    float target_c = test_mode_ ? (float) furrion_setpoint_c_ : get_active_ir_target_();   // bench frames carry the bench SP
    int target_f = (int)roundf(target_c * 1.8f + 32.0f);
    target_f = std::max(FURRION_MIN_TEMP_F, std::min(FURRION_MAX_TEMP_F, target_f));
    temp_code = TEMP_F_TABLE[target_f - FURRION_MIN_TEMP_F];
    last_tx_target_f_ = target_f;  // record the °F target actually put on the wire
  } else {
    int temp_c = std::max(FURRION_MIN_TEMP_C, std::min(FURRION_MAX_TEMP_C, furrion_setpoint_c_));
    temp_code = TEMP_C_TABLE[temp_c - FURRION_MIN_TEMP_C];
  }
  // Record the °C anchor actually put on the wire (both protocols ride furrion_setpoint_c_ as
  // the anchor). This is the baseline update_furrion_setpoint_() diffs against for sp_changed.
  if (active_ir_mode_ != climate::CLIMATE_MODE_OFF && active_ir_mode_ != climate::CLIMATE_MODE_FAN_ONLY) {
    last_tx_setpoint_c_ = furrion_setpoint_c_;   // (a fan-only frame carries no setpoint)
  }

  // Fan speed — Midea board percent (captured byte-exact from a Midea U-shape remote 2026-09-02;
  // ir-codes-catalog.md). msg[7] is the literal percent (auto = 0x66 = 102); msg[2] is the coarse
  // code and 80/100 share 0x3F. Same table for production gears, quirks and bench frames.
  int fan = get_effective_fan_mode_();
  if (active_ir_mode_ == climate::CLIMATE_MODE_OFF) {
    message[2] = 0x7B;  // FAN_OFF
    message[7] = 0x00;
  } else {
    switch (fan) {
      case 20:  message[2] = 0xFF; message[7] = 0x14; break;
      case 40:  message[2] = 0x9F; message[7] = 0x28; break;
      case 60:  message[2] = 0x5F; message[7] = 0x3C; break;
      case 80:  message[2] = 0x3F; message[7] = 0x50; break;
      case 100: message[2] = 0x3F; message[7] = 0x64; break;
      case FAN_AUTO:
      default:  message[2] = 0xBF; message[7] = 0x66; break;   // auto (and any unmapped value)
    }
  }
  message[3] = ~message[2];

  // Temperature (upper nibble) + Mode (lower nibble)
  message[4] = (temp_code & 0x0F) << 4;
  switch (active_ir_mode_) {
    case climate::CLIMATE_MODE_HEAT:
      message[4] |= 0x0C;
      break;
    case climate::CLIMATE_MODE_FAN_ONLY:
      message[4] |= 0x04;  // RAC_PT1411HWRU_MODE_FAN (test harness only)
      break;
    case climate::CLIMATE_MODE_COOL:
    case climate::CLIMATE_MODE_OFF:
    default:
      message[4] |= 0x00;
      break;
  }
  message[5] = ~message[4];

  // Packet 2 (only if not OFF)
  if (active_ir_mode_ != climate::CLIMATE_MODE_OFF) {
    message[6] = 0xD5;
    // message[7] already set (fan code2)
    if (temp_code & 0x20) message[8] |= 0x20;  // FRAC flag
    if (temp_code & 0x10) message[9] |= 0x10;  // NEG flag
    if (use_fahrenheit_) message[9] |= 0x01;   // FAH flag — F-mode display
    message[10] = 0x00;
    message[11] = 0;
    for (int i = 6; i <= 10; i++) message[11] += message[i];
  }

  // === Transmission 1: Mode command (B2 + D5) ===
  this->encode_(data, &message[0], 6, 1);
  bool send_packet2 = (active_ir_mode_ != climate::CLIMATE_MODE_OFF);
  if (send_packet2) {
    this->encode_(data, &message[6], 6, 0);
  }
  {
    char dec[64];
    if (active_ir_mode_ == climate::CLIMATE_MODE_OFF) {
      snprintf(dec, sizeof(dec), "mode=off");
    } else if (use_fahrenheit_) {
      snprintf(dec, sizeof(dec), "mode=%s fan=%s sp=%dF%s", mode_name_(active_ir_mode_), fan_name_(fan),
               last_tx_target_f_, test_mode_ ? " test" : "");
    } else {
      snprintf(dec, sizeof(dec), "mode=%s fan=%s sp=%dC%s", mode_name_(active_ir_mode_), fan_name_(fan),
               furrion_setpoint_c_, test_mode_ ? " test" : "");
    }
    log_frame_("MAIN", message, send_packet2 ? 12 : 6, dec);
  }
  transmit.perform();

  // === Transmission 2: Swing (B9) — separate transmit call for clean state ===
  // Suppressed while the vane positioner is MOVING or a manual step is in flight: those
  // own the physical swing during their window, and a swing frame here (SWING_OFF, since
  // swing_mode stays OFF) would stop the vane early. Each sends its own stop frame.
  if (vent_phase_ != VentPhase::MOVING && !vane_step_active_) {
    auto swing_tx = this->transmitter_->transmit();
    auto *swing_data = swing_tx.get_data();
    swing_data->space(IR_PACKET_SPACE);
    if (this->swing_mode == climate::CLIMATE_SWING_VERTICAL) {
      static const uint8_t SWING_ON[] = {0xB9, 0x46, 0xF5, 0x0A, 0x04, 0xFB};
      this->encode_(swing_data, SWING_ON, 6, 1);
      log_frame_("SWING", SWING_ON, 6, "swing=on (main trailer)");
    } else {
      static const uint8_t SWING_OFF[] = {0xB9, 0x46, 0xF5, 0x0A, 0x05, 0xFA};
      this->encode_(swing_data, SWING_OFF, 6, 1);
      log_frame_("SWING", SWING_OFF, 6, "swing=off (main trailer)");
    }
    swing_data->space(IR_PACKET_SPACE);
    swing_tx.perform();
  }

  ESP_LOGD(TAG, "IR mode=%d fan=%d swing=%d", (int)active_ir_mode_, fan, (int)this->swing_mode);

  // Track the fan actually put on the wire (v2): every mode frame funnels through here (including
  // transmit_mode_with_cs_), so this is the single point that keeps last_tx_fan_ current — which
  // maybe_apply_gear_fan_() diffs against to decide whether a per-gear fan change needs a new frame.
  last_tx_fan_ = (active_ir_mode_ == climate::CLIMATE_MODE_OFF) ? -1 : fan;
  // A main frame puts the unit back under the controller's model (failsafe hand-off over).
  if (!failsafe_fan_release_tx_) self_run_side_ = MODE_NONE;

  // Arm the one-shot reinforcement (fired in loop() step 3d): re-send this frame once,
  // mode_resend_delay_ms_ later (0 = disabled). Any newer mode frame re-arms, so the
  // reinforcement always carries the LATEST state (it re-reads mode/setpoint/fan at fire
  // time). mode_resending_ keeps the reinforcement itself from re-arming — at most two
  // frames per change, never a chain.
  if (mode_resend_delay_ms_ > 0 && !mode_resending_ && !test_mode_) {
    mode_resend_pending_ = true;
    mode_resend_armed_at_ = millis();
    mode_resend_shape_ = MainShape::MAIN;   // wrappers that bracket this frame with CS override the shape
  }
  return true;
}

void FurrionChillCube::transmit_cs_update_() {
  if (active_ir_mode_ == climate::CLIMATE_MODE_OFF) return;
  if (active_ir_mode_ == climate::CLIMATE_MODE_FAN_ONLY) return;  // no CS demand in fan-only (test harness)
  // Don't broadcast a CS demand on incomplete info: the gear-CS signal needs
  // both a valid inside temperature and a valid setpoint. On a transient gap
  // the unit just coasts; on a gap longer than its ~7-min CS-mode timeout it
  // hands control back to its internal sensor. See project_failover_invariant.
  // In bench test mode the CS stream is operator-driven, independent of the room sensor —
  // bypass the failover sensor gates so a sensor dropout can't stall the test CS stream.
  if (!test_mode_) {
    if (isnan(inside_temp_c_)) return;
    if (isnan(get_active_ir_target_())) return;
  }

  auto transmit = this->transmitter_->transmit();
  auto *data = transmit.get_data();
  // Inter-message guard idle so this CS frame never jams the frame before/after
  // it in a CS→MODE-ON→CS bracket. See IR_INTER_MSG_GAP.
  data->space(IR_INTER_MSG_GAP);

  uint8_t message[6] = {0};
  message[0] = 0xBA;
  message[1] = ~message[0];  // 0x45

  // CS temperature — transmitted raw. Empirically the Furrion accepts
  // out-of-nominal-range values and treats them as stronger signals in
  // the same direction (tested on similar Midea units up to 55-95°F).
  // Every CS is setpoint + gear offset with no range shift (2026-11-30): e.g. heat g3 /
  // OFF→1 via at the 60°F anchor (16) = CS 13, cool idle at 16 = CS 11, heat
  // idle at 30 = CS 35 — all transmitted unmodified (offsets ±15 keep CS in 0..45 < 64).
  message[2] = (uint8_t)current_cs_;

  // Feature flags: always CS_ENABLED + CS_DATA. The value-bearing frame is the
  // only CS packet the unit acts on — a CS_DATA-clear frame is inert — and it
  // implicitly keeps the unit in Comfort Sense mode. No separate "enable" frame.
  message[2] |= 0xC0;  // CS_ENABLED + CS_DATA
  message[3] = ~message[2];

  // Mode footer
  switch (active_ir_mode_) {
    case climate::CLIMATE_MODE_HEAT:
      message[4] = 0x7E;
      break;
    case climate::CLIMATE_MODE_COOL:
      message[4] = 0x72;
      break;
    default:
      message[4] = 0x7A;  // AUTO footer
      break;
  }
  message[5] = ~message[4];

  this->encode_(data, message, 6, 1);
  {
    char dec[48];
    snprintf(dec, sizeof(dec), "cs=%d mode=%s%s", current_cs_, mode_name_(active_ir_mode_), test_mode_ ? " test" : "");
    log_frame_("CS", message, 6, dec);
  }
  transmit.perform();
}

// Bracket a mode/setpoint command with real CS_DATA frames so the unit is never
// left holding a stale CS against a new setpoint. On a running setpoint change
// the pre-CS makes the change atomic; on OFF→ON the pre-CS is transmitted but
// ignored by the unit (a CS before mode-on has no effect) — the post-CS is the
// one that matters there. transmit_cs_update_() no-ops only while active_ir_mode_
// is OFF.
void FurrionChillCube::transmit_mode_with_cs_() {
  // Deliberately NOT gated on boot_ready_: the OFF→ON mode command must still go
  // out on the first gear-controller pass, and boot_ready_ is not set until the
  // end of that pass. transmit_cs_update_() has its own isnan(inside_temp_c_)
  // gate against a boot-time CS leak, so a boot_ready_ gate here would be both
  // unnecessary and harmful — it would silently drop the first mode-on.
  if (failsafe_active_) return;  // no IR during failsafe — unit runs on its own sensor
  transmit_cs_update_();
  transmit_mode_command_();
  transmit_cs_update_();
  if (mode_resend_pending_) mode_resend_shape_ = MainShape::CS_MAIN_CS;   // replay the whole bracket
  bracket_sent_this_pass_ = true;
  last_cs_heartbeat_ = millis();  // a CS just went out — restart the 30s heartbeat clock
}

// Fire the one-shot reinforcement as a REPLICA of the original command sequence (Stephen 2026-09-05):
// the same CS/Main shape that went out at arming, re-read from current state. CS frames self-gate on
// mode OFF / NaN, so an OFF frame's replay is Main only regardless of shape.
void FurrionChillCube::fire_mode_resend_() {
  mode_resending_ = true;
  bool sent = false;
  switch (mode_resend_shape_) {
    case MainShape::CS_MAIN_CS:
      transmit_cs_update_();
      sent = transmit_mode_command_();
      transmit_cs_update_();
      break;
    case MainShape::MAIN_CS:
      sent = transmit_mode_command_();
      transmit_cs_update_();
      break;
    default:
      sent = transmit_mode_command_();
      break;
  }
  mode_resending_ = false;
  if (mode_resend_shape_ != MainShape::MAIN && active_ir_mode_ != climate::CLIMATE_MODE_OFF)
    last_cs_heartbeat_ = millis();
  if (sent) {
    ESP_LOGI(TAG, "Mode frame reinforced (%s) mode=%d fan=%d",
             mode_resend_shape_ == MainShape::CS_MAIN_CS ? "CS,MAIN,CS" :
             mode_resend_shape_ == MainShape::MAIN_CS ? "MAIN,CS" : "MAIN",
             (int) active_ir_mode_, last_tx_fan_);
  }
}

void FurrionChillCube::transmit_raw_6byte_(const uint8_t *msg, const char *label) {
  auto transmit = this->transmitter_->transmit();
  auto *data = transmit.get_data();
  // Inter-message guard idle so a raw command (swing/turbo/display) is never jammed
  // against an adjacent CS/mode frame. See IR_INTER_MSG_GAP.
  data->space(IR_INTER_MSG_GAP);
  this->encode_(data, msg, 6, 1);
  log_frame_(label, msg, 6, "raw 6-byte command");
  transmit.perform();
}

// ============================================================
// Button IR Commands
// ============================================================

void FurrionChillCube::send_display_toggle() {
  static const uint8_t CMD[] = {0xB9, 0x46, 0xF5, 0x0A, 0x09, 0xF6};
  this->transmit_raw_6byte_(CMD, "DISPLAY");
}
void FurrionChillCube::send_turbo_on() {
  static const uint8_t CMD[] = {0xB9, 0x46, 0xF5, 0x0A, 0x01, 0xFE};
  this->transmit_raw_6byte_(CMD, "TURBO_ON");
}
void FurrionChillCube::send_turbo_off() {
  static const uint8_t CMD[] = {0xB9, 0x46, 0xF5, 0x0A, 0x02, 0xFD};
  this->transmit_raw_6byte_(CMD, "TURBO_OFF");
}
void FurrionChillCube::send_swing_on() {
  static const uint8_t CMD[] = {0xB9, 0x46, 0xF5, 0x0A, 0x04, 0xFB};
  this->transmit_raw_6byte_(CMD, "SWING_ON");
}
void FurrionChillCube::send_swing_off() {
  static const uint8_t CMD[] = {0xB9, 0x46, 0xF5, 0x0A, 0x05, 0xFA};
  this->transmit_raw_6byte_(CMD, "SWING_OFF");
}

void FurrionChillCube::send_probe_6byte(uint8_t code) {
  const uint8_t cmd[] = {0xB9, 0x46, 0xF5, 0x0A, code, (uint8_t) ~code};
  ESP_LOGI(TAG, "Probe TX: B9 46 F5 0A %02X %02X", cmd[4], cmd[5]);
  this->transmit_raw_6byte_(cmd, "PROBE");
}

void FurrionChillCube::resync_ir_state() {
  if (power_lost_) {
    ESP_LOGI(TAG, "Resync: skipped (unit has no power)");
    return;
  }
  if (failsafe_active_) {
    ESP_LOGI(TAG, "Resync: skipped (failsafe active — unit runs on its own sensor)");
    return;
  }
  ESP_LOGI(TAG, "Resync: re-asserting CS/mode/CS bracket");
  this->transmit_mode_with_cs_();
}

void FurrionChillCube::send_vane_step() {
  // Step is a manual-positioning tool: meaningless while the unit is off (the vane
  // re-homes on power-on anyway, wiping any step) and while swing oscillation owns
  // the vane — a pulse there is a no-op SWING_ON followed by a SWING_OFF that stops
  // the user's oscillation while swing_mode (and the HA switch) still shows ON.
  // Same active-mode convention as send_swing_state_().
  if (active_ir_mode_ == climate::CLIMATE_MODE_OFF) {
    ESP_LOGI(TAG, "Vane: step ignored (unit off)");
    return;
  }
  if (this->swing_mode != climate::CLIMATE_SWING_OFF) {
    ESP_LOGI(TAG, "Vane: step ignored (swing active)");
    return;
  }
  // One uniform manual nudge: SWING_ON now, SWING_OFF after vane_step_duration_ms_
  // (completed non-blocking in loop()). Abort any in-progress auto-positioning so a
  // manual step takes over and the positioner's later SWING_OFF can't clip this pulse.
  abort_vent_positioning_();
  send_swing_on();
  vane_step_active_ = true;
  vane_step_start_ = millis();  // self-clock on millis() — pressed outside the loop-now context
  ESP_LOGI(TAG, "Vane: step ON (%lums)", (unsigned long) vane_step_duration_ms_);
}

// ============================================================
// Component Lifecycle
// ============================================================

void FurrionChillCube::setup() {
  // Build the modulation ladder trips from the configured spacing/hysteresis before any gear
  // pass can read them (defaults reproduce the shipped symmetric-1°F ladder), then derive each
  // mode's cold-start floor from its OFF (from_gear:-1) quirks.
  build_ladders_();
  compute_cold_start_floors_();

  // Restore mode, targets, fan, swing from flash
  auto restore = this->restore_state_();
  if (restore.has_value()) {
    restore->apply(this);
    ESP_LOGI(TAG, "Restored state: mode=%d temp=%.1f lo=%.1f hi=%.1f swing=%d",
             (int)this->mode, this->target_temperature,
             this->target_temperature_low, this->target_temperature_high,
             (int)this->swing_mode);
  }

  // Restore active IR mode from flash (survives reboot)
  mode_pref_ = global_preferences->make_preference<uint8_t>(this->get_object_id_hash() ^ 0x4D4F4445);
  // Gear + adaptive bias, saved by save_gear_pref_() at the end of every gear pass.
  gear_pref_ = global_preferences->make_preference<GearPrefData>(this->get_object_id_hash() ^ 0x47454152);
  uint8_t saved_mode = 0;
  bool have_mode = mode_pref_.load(&saved_mode);
  if (have_mode && (saved_mode == 3 || saved_mode == 4)) {
    // Rebooted during a load shed: the unit is running fan-only (compressor off) — model exactly that,
    // so the shed carries on without a frame (a reboot must not touch the unit) and a shed that ended
    // during the reboot resumes through the normal FAN_ONLY → mode start. Gears −1: no compressor.
    active_ir_mode_ = climate::CLIMATE_MODE_FAN_ONLY;
    shed_fan_only_ = true;
    shed_resume_heat_ = (saved_mode == 4);
    heat_gear_ = -1;
    cool_gear_ = -1;
    last_active_mode_ = shed_resume_heat_ ? MODE_HEAT : MODE_COOL;
    furrion_setpoint_c_ = compute_setpoint_c_(shed_resume_heat_);
    last_tx_setpoint_c_ = furrion_setpoint_c_;
    current_cs_ = furrion_setpoint_c_;
    last_tx_fan_ = shed_fan_;
    boot_ready_ = true;
    ESP_LOGI(TAG, "Restored prior mode: FAN_ONLY (load shed, resumes %s) — no frame",
             shed_resume_heat_ ? "HEAT" : "COOL");
  } else if (have_mode && (saved_mode == 1 || saved_mode == 2)) {
    bool is_heat = (saved_mode == 1);
    // The saved gear is the unit's true state only on a WARM reset (ESP-only reboot:
    // the Furrion kept power and is still at the last commanded gear CS) — resume
    // there directly instead of re-climbing from idle, and resume the adaptive bias
    // so the cool ladder doesn't immediately collapse the restored gear (bias 0 at
    // equilibrium diff≈0 reads as "no demand"). On a cold boot, with no saved gear,
    // or an inconsistent pair (gear -1 under an active saved mode — crash between
    // the two pref saves), fall back to gear 0: the pre-change behavior.
    int g = 0;
    GearPrefData saved_gear{};
    if (is_warm_reset_() && gear_pref_.load(&saved_gear)) {
      int max_gear = is_heat ? heat_max_gear_ : cool_max_gear_;  // the configured gear count for this
                         // mode; a saved gear above it (e.g. a stale gear from a different config)
                         // is out of range → falls through to gear 0 (cold-start path) rather than
                         // restoring an invalid gear whose CS would resolve to idle.
      if (saved_gear.gear >= 0 && saved_gear.gear <= max_gear) {
        g = saved_gear.gear;
        // Bias only when the adaptive controller is actually running: with adaptive
        // disabled the bias never integrates OR decays, so a restored value would sit
        // frozen across reboots and spring back stale (≤±2.0°C) whenever adaptive is
        // re-enabled — possibly a season later, against a different equilibrium.
        // The saved bias belongs to the ACTIVE mode at save time → restore it to that
        // mode's member (bias_h_ for heat, bias_c_ for cool).
        if (adaptive_enable_ && !isnan(saved_gear.bias)) {
          float b = std::max(-ADAPT_BIAS_C_MAX, std::min(ADAPT_BIAS_C_MAX, saved_gear.bias));
          if (is_heat) bias_h_ = b; else bias_c_ = b;
        }
      }
    }
    // Restore active_ir_mode_ to match the gear state — otherwise the first
    // controller run sees gear≥0 with active_ir_mode_=OFF and sends a spurious
    // MODE_ON IR command, waking the Furrion from idle.
    // Also sync furrion_setpoint_c_ and current_cs_ to the restored target +
    // gear CS, so update_furrion_setpoint_() and the CS check on first run
    // don't detect a bogus mismatch (default 22 vs. actual) and transmit a
    // spurious MODE_ON / CS frame the unit didn't ask for.
    if (is_heat) {
      heat_gear_ = g;
      active_ir_mode_ = climate::CLIMATE_MODE_HEAT;
      last_active_mode_ = MODE_HEAT;
    } else {
      cool_gear_ = g;
      active_ir_mode_ = climate::CLIMATE_MODE_COOL;
      last_active_mode_ = MODE_COOL;
    }
    furrion_setpoint_c_ = compute_setpoint_c_(is_heat);
    last_tx_setpoint_c_ = furrion_setpoint_c_;  // seed sp_changed baseline (avoid spurious 1st-pass tx)
    current_cs_ = compute_gear_cs_(is_heat, g);
    // Publish the restored CS so the diagnostic doesn't sit "unknown" until the
    // next CS change (no IR goes out — this is state-tracking only).
    if (cs_value_sensor_) cs_value_sensor_->publish_state(current_cs_);
    seed_last_tx_target_f_();   // F-protocol: avoid a bogus f_changed on first pass
    // Seed the fan baseline too (v2): active_ir_mode_ + gear are restored now,
    // so get_effective_fan_mode_() is valid. Without this, last_tx_fan_ stays -1 and maybe_apply_
    // gear_fan_() would emit a spurious mode-on frame on the first post-warm-reboot pass.
    last_tx_fan_ = get_effective_fan_mode_();
    boot_ready_ = true;          // restored state is valid — skip imm_off
    if (g == 0) {
      idle_since_ = millis();    // 10-min lockout before mode switch allowed
    }
    ESP_LOGI(TAG, "Restored prior mode: %s (gear=%d%s, skip kickstart, sp=%d°C cs=%d bias=%.2f)",
             is_heat ? "HEAT" : "COOL", g,
             g == 0 ? " → idle" : " (warm reset — resume gear)",
             furrion_setpoint_c_, current_cs_, bias_c_);
  }

  // Per-mode vane memory. Runs after the mode restore so active_ir_mode_ is the restored wire mode.
  // The restored swing_mode is the wire truth (a reboot never re-sends or re-homes the vane), so
  // it wins for the boot context — this also migrates the first boot, when no pref exists yet
  // and the other mode takes its YAML default.
  if (vane_memory_enabled_) {
    vane_pref_ = global_preferences->make_preference<uint8_t>(this->get_object_id_hash() ^ 0x56414E45);
    uint8_t v = 0;
    if (vane_pref_.load(&v) && (v & 0x80)) {
      heat_vane_swing_ = v & 0x01;
      cool_vane_swing_ = v & 0x02;
      vane_ctx_heat_ = v & 0x04;
      last_saved_vane_ = v;
    }
    vane_ctx_heat_ = vane_ctx_is_heat_();
    bool swing = (this->swing_mode == climate::CLIMATE_SWING_VERTICAL);
    if (vane_ctx_heat_) heat_vane_swing_ = swing; else cool_vane_swing_ = swing;
    save_vane_pref_();
    if (heat_vane_switch_) heat_vane_switch_->publish_state(heat_vane_swing_);
    if (cool_vane_switch_) cool_vane_switch_->publish_state(cool_vane_swing_);
    ESP_LOGI(TAG, "Vane memory: heat=%s cool=%s (context %s)", heat_vane_swing_ ? "auto" : "fixed",
             cool_vane_swing_ ? "auto" : "fixed", vane_ctx_heat_ ? "HEAT" : "COOL");
  }

  // Register temperature sensor callbacks
  if (inside_temp_sensor_) {
    inside_temp_sensor_->add_on_state_callback([this](float value) {
      uint32_t cb_now = millis();
      if (isnan(value)) {
        inside_temp_c_ = NAN;
        // Sensor unavailable → drop the drift history so we never compute a slope across the gap.
        drift_buf_head_ = 0;
        drift_buf_count_ = 0;
        room_drift_cpm_ = NAN;
        arm_ring_reset_();  // same rule for the displacement ring: never measure travel across a gap
        trend_ring_reset_();  // and for the changeover trend ring
      } else {
        inside_temp_c_ = inside_temp_fahrenheit_ ? (value - 32.0f) * (5.0f / 9.0f) : value;
        room_drift_cpm_ = update_room_drift_(cb_now);  // 3-min windowed slope (°C/min)
        arm_ring_record_(inside_temp_c_, cb_now);      // ~60-min displacement history (approach arming)
        trend_ring_record_(inside_temp_c_, cb_now);    // ~17-min trend history (HEAT_COOL changeover)
      }
      this->current_temperature = inside_temp_c_;
      this->last_temp_update_ = cb_now;
      this->temp_dirty_ = true;
      this->publish_state();
    });
  }

  // Vent-fan disturbance input: record each edge so the adaptive integral can freeze
  // across it (the burst is handled by feedforward, not by re-learning the equilibrium).
  if (vent_fan_sensor_) {
    // Leave vent_fan_changed_at_ at 0 until a REAL edge fires — the freeze window is gated on
    // (!= 0) so boot doesn't look like a fan edge.
    vent_fan_sensor_->add_on_state_callback([this](bool state) {
      this->vent_fan_changed_at_ = millis();
      // Re-run the controller promptly on a fan edge — but only when adaptive is enabled, so a
      // disabled build is strictly identical to main (no extra prompted passes).
      if (this->adaptive_enable_) this->temp_dirty_ = true;
    });
  }
  // Load shed / unit power / display inputs are POLLED in loop() (update_power_state_), not callback-
  // driven: ESPHome binary sensors default to trigger_on_initial_state = false, so a state callback never
  // sees the first report after boot — exactly the one that must initialise without being an edge.

  if (outside_temp_sensor_) {
    outside_temp_sensor_->add_on_state_callback([this](float value) {
      if (isnan(value)) {
        outside_temp_c_ = NAN;
      } else {
        outside_temp_c_ = outside_temp_fahrenheit_ ? (value - 32.0f) * (5.0f / 9.0f) : value;
      }
    });
  }

  // Initialize boot time and diagnostic sensors. Compressor output reflects the
  // restored gear (a warm reset can resume at gear N — 0% there would contradict
  // the gear sensor until the next gear change).
  boot_time_ = millis();
  if (heat_gear_sensor_) heat_gear_sensor_->publish_state(heat_gear_);
  if (cool_gear_sensor_) cool_gear_sensor_->publish_state(cool_gear_);
  if (compressor_output_sensor_) {
    float pct = (heat_gear_ > 0) ? gear_output_pct(heat_gear_, heat_max_gear_)
              : (cool_gear_ > 0) ? gear_output_pct(cool_gear_, cool_max_gear_)
                                 : 0.0f;
    compressor_output_sensor_->publish_state(pct);
  }
}

void FurrionChillCube::loop() {
  uint32_t now = millis();

  // 0. Unit power: confirm an outage after power_loss_ms_ and fire the post-outage display toggle.
  // Runs in every regime (test mode included) — the teardown/re-command itself happens in the gear pass.
  update_power_state_();

  // Bench test harness: while test_mode_ is set the production controller is fully inert —
  // no gear pass, kickstart, maneuver, vane, or heartbeat. The unit is driven ONLY by the
  // test_* hooks (from the YAML sequencer). set_test_mode(false) re-anchors on the next pass.
  if (test_mode_) return;

  // 1a. Gear-script expiry: a scripted gear dies script_timeout_ms_ after its last (re)assert so a
  // dead sequencer / HA link can never park the unit on a scripted gear. Self-clocked on millis()
  // (script_set_at_ is stamped from a callback — reference_furrion_millis_now_footgun).
  if (script_gear_ != SCRIPT_NONE && script_timeout_ms_ > 0 &&   // (>0 is belt-and-braces: schema min 60 s)
      (millis() - script_set_at_) >= script_timeout_ms_) {
    ESP_LOGW(TAG, "Script gear %d expired (%lu min without re-assert) — back to production",
             script_gear_, (unsigned long) (script_timeout_ms_ / 60000UL));
    clear_script_gear();
  }

  // 1b. Commit a settled setpoint change (debounce). A temp change arms setpoint_pending_
  // in control() but does NOT transmit; once the user stops stepping (SETPOINT_SETTLE_MS of
  // no further change) we commit here by setting user_changed_, so the gear controller runs
  // once on the FINAL value and emits a single clean transmit.
  // Self-clock on millis() (NOT loop's cached `now`): setpoint_pending_since_ is armed in
  // control(), outside the loop-`now` context, so per reference_furrion_millis_now_footgun a
  // timer armed from a callback must compare against its own clock to avoid any underflow.
  // Only a change to the RUNNING side's target is a user event for the gear pass (2026-10-14: a
  // HEAT_COOL heat-SP tap 70→69 while cooling at g2 with the room at SP re-ran the cool user-event
  // pick on the real diff, collapsed g2→0 and cost a +0.8°F overrun). A tap on the idle side, or a
  // net-zero tap pair, commits nothing: the wire setpoint is keyed on the running side and is
  // unchanged, and the changeover supervisor reads the other SP on the next routine pass.
  if (setpoint_pending_ && (millis() - setpoint_pending_since_) >= SETPOINT_SETTLE_MS) {
    setpoint_pending_ = false;
    if (setpoint_commit_moves_running_side_()) {
      user_changed_ = true;
    } else {
      ESP_LOGI(TAG, "Setpoint commit: running side's target unchanged — no gear re-pick");
    }
  }
  // Same debounce for the user re-evaluation (see reeval_pending_), armed for a change on either side.
  if (reeval_pending_ && (millis() - reeval_pending_since_) >= SETPOINT_SETTLE_MS) {
    reeval_pending_ = false;
    reeval_due_ = true;
  }

  // 2. Run gear controller if triggered. Not blocked by an active override (clamped kickstart or
  // transition maneuver) — those suppress the gear pass's CS writes but the pass still runs so the
  // gear re-evaluates (a maneuver restores whatever gear the pass settled on when it ends).
  bool should_run = false;
  if (temp_dirty_) should_run = true;
  if (last_gear_run_ == 0 || (now - last_gear_run_) >= GEAR_INTERVAL_MS) should_run = true;
  if (user_changed_) should_run = true;
  if (reeval_due_) should_run = true;

  if (should_run) {
    temp_dirty_ = false;  // only consume when gear controller actually runs
    run_gear_controller_();
    last_gear_run_ = now;
  }

  // Re-sample the clock after the gear pass. run_gear_controller_() reads its OWN
  // millis() and may spend hundreds of ms in blocking IR transmits; the timers it
  // arms (kickstart/keepalive) and last_cs_heartbeat_ (stamped at the END of a mode
  // bracket, after those transmits) are therefore NEWER than the `now` captured at
  // loop entry. Comparing steps 3-5 below against that stale `now` underflows:
  // a redundant CS fires after every bracket, and a kickstart armed this pass can
  // collapse instantly. Re-reading keeps the comparator >= any gear-pass stamp.
  // See reference_furrion_millis_now_footgun.
  now = millis();

  // 3. Advance the active IR override (after the gear pass so it can read the latest gear).
  // One unified maneuver engine now handles both the OFF→gear clamped start and running-unit quirks.
  if (maneuver_phase_ != ManeuverPhase::IDLE) {
    advance_maneuver_(now);
  }

  // 3b. Advance timed vane positioning (independent state machine; raw swing IR).
  // Aborted via set_active_ir_mode_(OFF) / user swing toggle, so it only runs while
  // the unit is on; the failsafe guard is belt-and-suspenders. It self-clocks on
  // millis() (does NOT take loop's cached `now`) — see advance_vent_positioning_.
  if (vent_positioning_active_() && !failsafe_active_) {
    advance_vent_positioning_();
  }

  // 3c. Complete a manual vane-step pulse: SWING_OFF after vane_step_duration_ms_.
  // Self-clocked on millis() (vane_step_start_ was set on the button press); runs to
  // completion even across a failsafe so the swing is never left stuck ON.
  if (vane_step_active_ && (millis() - vane_step_start_) >= vane_step_duration_ms_) {
    send_swing_off();
    vane_step_active_ = false;
    ESP_LOGI(TAG, "Vane: step OFF");
  }

  // 3d. Fire the one-shot mode-frame reinforcement armed by transmit_mode_command_(). Mode/fan
  // frames are fire-and-forget with no ack and no heartbeat (unlike CS): one missed frame on a
  // fan-only gear shift (g3↔g4, same CS) leaves fan AND compressor at the old operating point with
  // nothing to correct it (2026-07-27 15:36 overcool). Self-clocked on millis(), NOT loop's cached
  // `now` — the arming transmit can happen AFTER the step-2/3 re-sample (e.g. end_maneuver_'s
  // release resend), see reference_furrion_millis_now_footgun. Covers OFF frames too (a missed OFF
  // is the worst miss: the unit keeps running). Dropped, not deferred, under failsafe/boot — it is
  // reinforcement only, and a stale late resend is worse than none. DEFERRED (pending kept) while
  // an uncommitted setpoint is in flight — BOTH the debounce (setpoint_pending_) AND the converted
  // commit (user_changed_, which a NaN-room grace hold preserves across passes while CS frames
  // can't transmit): firing then would put the uncommitted target on the wire and stamp
  // last_tx_setpoint_c_/last_tx_target_f_, making the eventual commit see "unchanged" and skip its
  // deliberate CS→MODE→CS bracket (up to the full grace, ~5 min, of new-setpoint-vs-stale-CS).
  // Also deferred through a maneuver's 500ms PRE_CS lead so a large-delay config can't inject a
  // frame into the CS→mode-on choreography. NOT deferred during HOLD: a mid-HOLD fire re-reads
  // via_fan and usefully reinforces the maneuver's own frames. Accepted leak: during an OFF-start
  // kickstart whose quirk leaves via_fan unset, a fire can carry a user fan change that control()
  // deliberately withholds mid-wake — all shipped OFF-entry quirks pin via_fan, so unreachable in
  // practice. The commit's own transmit re-arms with a fresh stamp; if a deferred window ends with
  // no transmit, the resend fires then with committed state.
  uint32_t resend_elapsed = millis() - mode_resend_armed_at_;
  if (mode_resend_pending_ && !setpoint_pending_ && !user_changed_ &&
      maneuver_phase_ != ManeuverPhase::PRE_CS && resend_elapsed >= mode_resend_delay_ms_) {
    mode_resend_pending_ = false;
    if (boot_ready_ && !failsafe_active_) fire_mode_resend_();   // replica of the original sequence
  }

  // 4. CS heartbeat every cs_transmit_interval_ms_ (default 10s; current_cs_ is the override CS
  // during a clamp/maneuver — correct). The shorter interval replaces the old keep-alive pulse:
  // re-asserting the gear's CS this often sustains the compressor at low gears and crosses the
  // anti-short-cycle lockout on a restart, so no separate pulse machinery is needed. During an
  // active override the clamp/maneuver re-assert already stamps last_cs_heartbeat_, so this stays
  // quiet then.
  if (boot_ready_ && !failsafe_active_ &&
      active_ir_mode_ != climate::CLIMATE_MODE_OFF &&
      (now - last_cs_heartbeat_) >= cs_transmit_interval_ms_) {
    transmit_cs_update_();
    last_cs_heartbeat_ = now;
  }
}

climate::ClimateTraits FurrionChillCube::traits() {
  auto traits = climate::ClimateTraits();
  traits.add_feature_flags(climate::CLIMATE_SUPPORTS_CURRENT_TEMPERATURE |
                           climate::CLIMATE_SUPPORTS_TWO_POINT_TARGET_TEMPERATURE |
                           climate::CLIMATE_SUPPORTS_ACTION);
  traits.add_supported_mode(climate::CLIMATE_MODE_OFF);
  traits.add_supported_mode(climate::CLIMATE_MODE_HEAT);
  traits.add_supported_mode(climate::CLIMATE_MODE_COOL);
  traits.add_supported_mode(climate::CLIMATE_MODE_HEAT_COOL);
  traits.set_visual_min_temperature(4.4f);    // 40°F
  traits.set_visual_max_temperature(30.0f);   // 86°F
  traits.set_visual_current_temperature_step(0.1f);
  traits.set_visual_target_temperature_step(1.0f);
  // No fan modes (2026-09-07): the fan is a GEAR AXIS now (20/40/60/80/100 % per gear / quirk), so
  // the HA climate entity exposes no fan control — a user fan pick and a gear fan can't both own
  // the wire. A stale fan_mode restored from flash is ignored by the climate base (unsupported).
  traits.add_supported_swing_mode(climate::CLIMATE_SWING_OFF);
  traits.add_supported_swing_mode(climate::CLIMATE_SWING_VERTICAL);
  return traits;
}

void FurrionChillCube::control(const climate::ClimateCall &call) {
  // Track whether each field *actually* changed. user_changed_ is set only for
  // real, mode-relevant changes — not for redundant HA re-syncs after reconnect
  // (which send the same values we already have) and not for tweaks to the
  // inactive endpoint (low in cool mode, high in heat mode).
  bool mode_changed = false;
  bool temp_changed = false;
  // Pre-call targets: the baseline a new debounce episode compares its commit against.
  const float pre_target = this->target_temperature;
  const float pre_low = this->target_temperature_low;
  const float pre_high = this->target_temperature_high;

  if (call.get_mode().has_value()) {
    auto new_mode = *call.get_mode();

    // Ensure two-point values valid for first boot (BEFORE sync to avoid NaN copy)
    if (isnan(this->target_temperature_low)) this->target_temperature_low = 20.0f;
    if (isnan(this->target_temperature_high)) this->target_temperature_high = 25.0f;

    // Sync target_temperature for HA single-slider display in HEAT/COOL modes
    if (new_mode == climate::CLIMATE_MODE_HEAT) {
      this->target_temperature = this->target_temperature_low;
    } else if (new_mode == climate::CLIMATE_MODE_COOL) {
      this->target_temperature = this->target_temperature_high;
    }

    mode_changed = (new_mode != this->mode);
    this->mode = new_mode;
    if (mode_changed) clear_mode_latch_();   // a HEAT_COOL changeover latch belongs to that mode only

    if (mode_changed) {
      // Abort an active IR override (clamped kickstart OR transition maneuver) only if the new
      // mode is incompatible with the active IR mode. Clear state directly (don't call end_*_
      // which would re-send the old mode).
      if (kickstart_active_()) {
        // The maneuver's mode is authoritative even during PRE_CS (active_ir_mode_ still OFF then).
        bool kick_is_heat = maneuver_is_heat_;
        bool kick_is_cool = !maneuver_is_heat_;
        bool compatible = false;
        if (kick_is_cool) {
          compatible = (new_mode == climate::CLIMATE_MODE_COOL || new_mode == climate::CLIMATE_MODE_HEAT_COOL);
        } else if (kick_is_heat) {
          compatible = (new_mode == climate::CLIMATE_MODE_HEAT || new_mode == climate::CLIMATE_MODE_HEAT_COOL);
        }
        if (!compatible) {
          uint32_t now = millis();
          ESP_LOGI(TAG, "IR override aborted — mode %d incompatible with IR mode %d",
                   (int)new_mode, (int)active_ir_mode_);
          // Clear override state, force to OFF. All mode changes (including
          // COOL↔HEAT and to OFF) now go through -1 with 1-min off_since_ lockout.
          maneuver_phase_ = ManeuverPhase::IDLE;
          heat_gear_ = -1;
          cool_gear_ = -1;
          off_since_ = now;  // start 1-min off lockout
          if (heat_gear_sensor_) heat_gear_sensor_->publish_state(-1);
          if (cool_gear_sensor_) cool_gear_sensor_->publish_state(-1);
          if (active_ir_mode_ != climate::CLIMATE_MODE_OFF) {
            set_active_ir_mode_(climate::CLIMATE_MODE_OFF);
            transmit_mode_command_();
          }
        }
      }
    }
  }

  // Target temperature changes. Only flag as user-relevant when:
  //   (a) the value actually changed (idempotent re-sync from HA is a no-op), AND
  //   (b) the endpoint drives the active mode's gear math:
  //         target_temperature_low  → heat target (HEAT, HEAT_COOL)
  //         target_temperature_high → cool target (COOL, HEAT_COOL)
  //         target_temperature      → active target in HEAT or COOL single modes
  bool is_heat_mode = (this->mode == climate::CLIMATE_MODE_HEAT ||
                       this->mode == climate::CLIMATE_MODE_HEAT_COOL);
  bool is_cool_mode = (this->mode == climate::CLIMATE_MODE_COOL ||
                       this->mode == climate::CLIMATE_MODE_HEAT_COOL);
  bool is_single_active_mode = (this->mode == climate::CLIMATE_MODE_HEAT ||
                                this->mode == climate::CLIMATE_MODE_COOL);

  if (call.get_target_temperature().has_value()) {
    float v = *call.get_target_temperature();
    bool changed = isnan(this->target_temperature) || v != this->target_temperature;
    if (changed && is_single_active_mode) temp_changed = true;
    this->target_temperature = v;
  }
  if (call.get_target_temperature_low().has_value()) {
    float v = *call.get_target_temperature_low();
    bool changed = isnan(this->target_temperature_low) || v != this->target_temperature_low;
    if (changed && is_heat_mode) temp_changed = true;
    this->target_temperature_low = v;
  }
  if (call.get_target_temperature_high().has_value()) {
    float v = *call.get_target_temperature_high();
    bool changed = isnan(this->target_temperature_high) || v != this->target_temperature_high;
    if (changed && is_cool_mode) temp_changed = true;
    this->target_temperature_high = v;
  }
  // Sync target_temperature when low/high change in single modes.
  // Without this, get_heat/cool_target_() returns a stale value in HEAT/COOL modes.
  if (call.get_target_temperature_low().has_value() &&
      this->mode == climate::CLIMATE_MODE_HEAT) {
    this->target_temperature = this->target_temperature_low;
  }
  if (call.get_target_temperature_high().has_value() &&
      this->mode == climate::CLIMATE_MODE_COOL) {
    this->target_temperature = this->target_temperature_high;
  }

  // Fan mode: NOT user-settable (2026-09-07) — the controller owns the fan (per-gear / via_fan
  // percents). The traits advertise no fan modes, so HA never sends one; an unexpected fan_mode in a
  // call is ignored here (never transmitted, never flagged as a user change).

  // Swing mode change — standalone swing frame, works during kickstart
  // Does NOT set user_changed_: vent direction is cosmetic and must never
  // trigger gear recalculation, timer resets, or immediate-off logic.
  // A mode change while the unit is off moves the vane context (a running unit keeps its wire
  // mode's context until the forced OFF, which re-applies from set_active_ir_mode_).
  apply_vane_memory_();
  if (call.get_swing_mode().has_value()) {
    this->swing_mode = *call.get_swing_mode();
    // User took manual vane control — exit any in-progress timed homing cleanly and
    // immediately. abort is a pure state reset (no IR); send_swing_state_() below puts
    // the vane in the user's requested state, so there is no competing frame.
    abort_vent_positioning_();
    // Also cancel an in-flight manual step pulse: the user's swing frame supersedes
    // it, and the pulse's deferred SWING_OFF (loop 3c) would otherwise stop a
    // just-enabled oscillation ~vane_step_duration later while HA shows it ON.
    vane_step_active_ = false;
    send_swing_state_();
    ESP_LOGI(TAG, "User swing change → %d", (int)*call.get_swing_mode());
    if (vane_memory_enabled_)
      store_vane_memory_(vane_ctx_heat_, this->swing_mode == climate::CLIMATE_SWING_VERTICAL);
  }

  // Flag gear recalculation for real, gear-relevant changes. Swing is cosmetic;
  // same-value re-syncs from HA are filtered above.
  //
  // Mode changes are discrete, single-shot actions → act immediately, and flush any
  // pending setpoint (the immediate gear run commits the latest target too). A pure temp
  // change is DEBOUNCED instead: arm setpoint_pending_ and let loop() commit it after the
  // user stops stepping (SETPOINT_SETTLE_MS). target_temperature is already updated above,
  // so HA's card shows the new value instantly — only the IR transmit is deferred.
  // User re-evaluation (see reeval_pending_): ANY real target change counts here — the idle side too
  // (unlike temp_changed, which feeds the running side's gear re-pick). NaN→value (first sync after
  // boot) is not a user instruction.
  auto target_moved = [](float now_v, float pre_v) { return !isnan(pre_v) && now_v != pre_v; };
  bool any_target_moved = target_moved(this->target_temperature, pre_target) ||
                          target_moved(this->target_temperature_low, pre_low) ||
                          target_moved(this->target_temperature_high, pre_high);
  if (mode_changed) {
    this->reeval_due_ = true;           // mode change: re-evaluate on the immediate pass
    this->reeval_pending_ = false;
  } else if (any_target_moved) {
    this->reeval_pending_ = true;       // target change: after the setpoint debounce (one decision per sweep)
    this->reeval_pending_since_ = millis();
  }

  if (mode_changed) {
    this->user_changed_ = true;
    this->setpoint_pending_ = false;  // flush: the immediate run handles the current target
  } else if (temp_changed) {
    if (!this->setpoint_pending_) {
      // First change of a new episode: snapshot the targets it started from.
      this->sp_base_target_ = pre_target;
      this->sp_base_low_ = pre_low;
      this->sp_base_high_ = pre_high;
    }
    this->setpoint_pending_ = true;
    this->setpoint_pending_since_ = millis();
  }
  this->publish_state();
}

// ============================================================
// Helpers
// ============================================================

// Settle-commit relevance (loop 1b). Keyed on active_ir_mode_ — the same key the wire setpoint uses
// (get_active_ir_target_) — so a commit judged irrelevant never owes a transmit. Unit OFF (or no
// baseline): any target change counts, as before. The single-mode target_temperature is included
// for the matching single mode only.
bool FurrionChillCube::setpoint_commit_moves_running_side_() {
  auto moved = [](float now_v, float base_v) { return isnan(base_v) || now_v != base_v; };
  bool single_moved = moved(this->target_temperature, sp_base_target_);
  bool low_moved = moved(this->target_temperature_low, sp_base_low_);
  bool high_moved = moved(this->target_temperature_high, sp_base_high_);
  if (active_ir_mode_ == climate::CLIMATE_MODE_COOL)
    return high_moved || (this->mode == climate::CLIMATE_MODE_COOL && single_moved);
  if (active_ir_mode_ == climate::CLIMATE_MODE_HEAT)
    return low_moved || (this->mode == climate::CLIMATE_MODE_HEAT && single_moved);
  return single_moved || low_moved || high_moved;
}

float FurrionChillCube::get_heat_target_() {
  return this->target_temperature_low;
}

float FurrionChillCube::get_cool_target_() {
  return this->target_temperature_high;
}

// Target for whichever mode the unit's IR state is in. Keyed on active_ir_mode_
// (distinct from get_heat/cool_target_, which are keyed on the user's climate
// mode). Returns NAN when OFF — an OFF command carries no setpoint.
float FurrionChillCube::get_active_ir_target_() {
  if (active_ir_mode_ == climate::CLIMATE_MODE_HEAT) return get_heat_target_();
  if (active_ir_mode_ == climate::CLIMATE_MODE_COOL) return get_cool_target_();
  return NAN;
}

// Seed last_tx_target_f_ to the °F byte a real transmit would put on the wire for
// the currently active target — same math as transmit_mode_command_()'s F path.
// Called from setup()'s restore branches: without it last_tx_target_f_ stays 0, and
// update_furrion_setpoint_()'s f_changed check (target_f != 0, always true in the
// default use_fahrenheit_ build) fires a spurious MODE-ON+CS bracket on the first
// gear pass after every reboot — the exact un-commanded wake the restore setpoint/CS
// sync exists to prevent. NaN target (no restored climate state) → leave 0; the
// isnan gates downstream already suppress the transmit in that case.
void FurrionChillCube::seed_last_tx_target_f_() {
  float t = get_active_ir_target_();
  if (isnan(t)) return;
  int tf = (int) roundf(t * 1.8f + 32.0f);
  last_tx_target_f_ = std::max(FURRION_MIN_TEMP_F, std::min(FURRION_MAX_TEMP_F, tf));
}

// Returns true iff the given heat gear's hysteresis band covers `diff`.
// Used on user_input events to avoid collapsing a stable hunting gear when
// the user change doesn't actually move the room out of the current gear's band.
bool FurrionChillCube::gear_in_band_heat_(int gear, float diff) {
  // Gear N stays between its own transition trips. Heat: diff negative when cold, so the upshift
  // trip (heat_up_[N] = start − N·S) is the LOWER bound and the downshift trip is the UPPER bound. Pins:
  // gear 0 sits in [start, idle]; gear 1's downshift is the pinned stop. Generalized over N gears;
  // reproduces the old case 0/1/2/3 for heat_max_gear_ == 3.
  int M = heat_max_gear_;
  if (gear < 0 || gear > M) return false;
  if (gear == 0) return diff >= heat_start_ && diff <= heat_idle_;
  float up = heat_up_[gear];                                   // upshift gear→gear+1 (lower bound)
  float dn = (gear == 1) ? heat_stop_ : heat_dn_[gear - 1];    // downshift gear→gear-1 (upper bound)
  if (gear == M) return diff <= dn;                            // top heat gear: no lower bound
  return diff >= up && diff <= dn;
}

bool FurrionChillCube::gear_in_band_cool_(int gear, float diff) {
  // Gear N stays between its own transition trips. Cool: diff positive when hot, so the downshift
  // trip is the LOWER bound and the upshift trip (cool_up_[N] = N·S) the UPPER bound. Pins: gear 0
  // sits in [idle, start]; gear 1's downshift is the pinned stop. Generalized over N gears;
  // reproduces the old case 0/1/2/3 for cool_max_gear_ == 3.
  int M = cool_max_gear_;
  if (gear < 0 || gear > M) return false;
  if (gear == 0) return diff >= cool_idle_ && diff <= cool_start_;
  float dn = (gear == 1) ? cool_stop_ : cool_dn_[gear - 1];    // downshift gear→gear-1 (lower bound)
  if (gear == M) return diff >= dn;                            // top cool gear: no upper bound
  return diff >= dn && diff <= cool_up_[gear];                 // upshift gear→gear+1 (upper bound)
}

bool FurrionChillCube::vent_fan_on_() {
  return vent_fan_sensor_ != nullptr && vent_fan_sensor_->state;
}

// Push the current inside temp into the drift ring and return the 3-min trailing-window slope
// (°C/min), or NAN when no baseline sample yet sits in the [MIN, MAX] age band (warmup / just after
// a sensor-unavailable reset). The gate treats NAN as warming (legacy-permissive). Baseline = the
// buffered sample whose age is nearest DRIFT_WINDOW_MS, chosen from the [MIN, MAX] band; the wide
// MAX (6 min) means a quiet plateau or a reporting gap still yields a correct ~0 slope instead of a
// frozen stale value. See DRIFT_WINDOW_MS above.
float FurrionChillCube::update_room_drift_(uint32_t now) {
  // Record this sample into the ring.
  drift_buf_at_[drift_buf_head_] = now;
  drift_buf_temp_[drift_buf_head_] = inside_temp_c_;
  drift_buf_head_ = (uint8_t)((drift_buf_head_ + 1) % DRIFT_BUF_N);
  if (drift_buf_count_ < DRIFT_BUF_N) drift_buf_count_++;

  // Pick the baseline: valid entries occupy indices [0, count_) whether or not the ring has wrapped
  // (pre-wrap they were written there in order; once full, count_ == N covers every slot).
  float base_temp = NAN;
  uint32_t base_at = 0;
  uint32_t best_err = 0xFFFFFFFFu;
  for (uint8_t i = 0; i < drift_buf_count_; i++) {
    uint32_t age = now - drift_buf_at_[i];           // monotonic within a boot; just-pushed = 0 → skipped
    if (age < DRIFT_BASELINE_MIN_MS || age > DRIFT_BASELINE_MAX_MS) continue;
    uint32_t err = (age > DRIFT_WINDOW_MS) ? (age - DRIFT_WINDOW_MS) : (DRIFT_WINDOW_MS - age);
    if (err < best_err) { best_err = err; base_temp = drift_buf_temp_[i]; base_at = drift_buf_at_[i]; }
  }
  if (isnan(base_temp)) return NAN;                  // no baseline in band yet
  float dt_min = (now - base_at) / 60000.0f;
  return (inside_temp_c_ - base_temp) / dt_min;
}

// Phase 2 adaptive (cool) — standard name: INPUT-DISTURBANCE ESTIMATOR via integral action
// (a crude disturbance observer with conditional-integration anti-windup); its output added to
// the raw error forms the DEMAND SIGNAL the stage sequencer quantizes.
// Advance the integral bias (bias_c_) with anti-windup, then return
// the effective diff the cool ladder's ACTIVE-gear thresholds select on
// (real_diff + bias_c_ + vent-fan feedforward). Returns real_diff unchanged when adaptive is
// disabled. The caller uses this ONLY for switch cases 1-5 — re-engage/idle decisions stay on
// real diff. Must be called once per cool pass (even at gear 0) so the integral advances/decays.
// See PHASE2_ADAPTIVE_DESIGN.md §2-3.
float FurrionChillCube::adaptive_cool_eff_diff_(float real_diff, uint32_t now, uint32_t time_in_gear) {
  if (!adaptive_enable_) {
    adaptive_last_advance_ = now;  // keep dt fresh so a later enable doesn't see a huge gap
    cool_eff_up_diff_ = real_diff; // no bias → upshift path is the static ladder (bit-identical)
    return real_diff;
  }

  // User-OFF bias parking resume (see bias_parked_at_): first cool pass after a mode-OFF gap
  // applies the elapsed blind-idle decay one-shot — 7 min → ×0.96, 3 h → ×0.37, so long parks
  // converge to the old zero-restart naturally. millis wrap beyond ~49.7 days under-decays;
  // bounded by the live e<0 unwind (the entry pick is positive-bias-aware since 2026-08-15, so
  // an under-decayed bias can position the entry gear high for the first passes), accepted.
  if (bias_parked_at_ != 0) {
    float off_min = (now - bias_parked_at_) / 60000.0f;
    float pre = bias_c_;
    bias_c_ *= expf(-off_min / ADAPT_DECAY_TAU_MIN);
    bias_parked_at_ = 0;
    adaptive_last_advance_ = now;  // the one-shot covered the whole gap — don't decay it twice
    if (pre > NATURAL_OFF_BIAS_EPS_C)
      ESP_LOGI(TAG, "Bias (cool) resumed after %.0f min OFF: %.2f -> %.2f", off_min, pre, bias_c_);
  }

  // dt since last advance, clamped (first pass, stalls, mode gaps, millis wrap-after-reboot)
  float dt_min = 0.0f;
  if (adaptive_last_advance_ != 0) {
    dt_min = (now - adaptive_last_advance_) / 60000.0f;
    if (dt_min < 0.0f) dt_min = 0.0f;
    if (dt_min > ADAPT_DT_CAP_MIN) dt_min = ADAPT_DT_CAP_MIN;
  }
  adaptive_last_advance_ = now;

  // Error with deadband (+ = room too warm = need more cooling). REAL diff drives the integral.
  float e = real_diff;
  if (e > -ADAPT_DEADBAND_C && e < ADAPT_DEADBAND_C) e = 0.0f;

  // Freeze the 3-min window after a vent-fan state publish. The (sensor != null && != 0) guard
  // fully suppresses the case with NO fan configured (callback never fires → stays 0). With a
  // fan configured, the binary_sensor's initial-state publish does set this at boot, so the
  // window can be active for the first ~3 min of uptime — harmless, since bias_c_ starts at 0
  // and there is nothing to freeze.
  bool fan_edge_freeze = (vent_fan_sensor_ != nullptr) && (vent_fan_changed_at_ != 0) &&
                         ((now - vent_fan_changed_at_) < FAN_EDGE_FREEZE_MS);
  bool idle = (cool_gear_ <= 0);  // compressor off/idle — error not controllable

  // Conditional integration anti-windup: freeze POSITIVE accumulation only when the gear cannot
  // rise right now — at gear 5, or while an upshift is hold-blocked (can_upshift_to). NEGATIVE
  // accumulation is never rail-blocked because gear 0/idle is always reachable (downshifts are
  // not hold-gated). This also lets a stale positive bias unwind at gear 1 (e<0 is not frozen
  // — except during an approach hold or an armed raise freeze, both deliberate suspensions),
  // fixing the prior sat_low trap, and stops windup behind a held upshift from cascading gears.
  bool upshift_held = (cool_gear_ < cool_max_gear_) && (time_in_gear < HOLD_MS[cool_gear_ + 1]);
  // Rate gate: the room is "warming" (gear-raising allowed) only when dT/dt clears the threshold AND
  // a recent sample backs the reading. room_drift_cpm_ is recomputed only on a sample, so a plateau
  // that goes quiet freezes it at its last climbing value; trusting a POSITIVE reading only while
  // fresh stops a wound-up bias from grabbing a top gear off frozen climb data (2026-07-02). Unknown
  // drift (NaN — warmup / a buffer rebuilding after a gap) stays legacy-permissive.
  bool drift_fresh = (last_temp_update_ != 0) && (now - last_temp_update_ <= DRIFT_STALE_MS);
  bool warming = isnan(room_drift_cpm_) ||
                 (room_drift_cpm_ > ADAPT_UPSHIFT_DRIFT_MIN_CPM && drift_fresh);
  // Freeze positive accumulation only when the gear physically can't rise — at max gear or while an
  // upshift is hold-blocked. The `!warming` clause was REMOVED (iter-1 #4, 2026-07-20): it froze
  // accumulation whenever the room wasn't actively rising, which during a steady above-SP hunt gated
  // out ~7 of every 8 minutes of integration → the integral ran at ~1/8 speed and lagged the diurnal
  // load by HOURS (room sat +0.5-0.75°F above SP all afternoon, then overcooled all evening). The
  // upshift itself is still protected against grabbing a top gear off stale climb data by the
  // `warming ? eff : fminf(...)` gate on cool_eff_up_diff_ below — so a wound bias can accumulate but
  // still can't force an upshift unless the room is genuinely warming. Accepted trade: a mild
  // wind-then-step as the room ticks warm, bounded by HOLD_MS (one gear/pass). Tuning this empirically.
  // NOTE (fix-setpoint-transition-integral, 2026-08-02): a "pulldown windup window" that exempted
  // this max-gear freeze during user SP drops was implemented and CUT in the same session's bug
  // check: at pulldown-scale errors (e ≈ 3 °C) KI integrates at ~0.2 °C/min — a clamp-pegger, not
  // a trim — pinning max gear until the room passes BELOW the new SP, and its arrival-close
  // (real_diff < deadband) is unreachable on exactly the hot nights that motivated it (Fri
  // 2026-07-31 bottomed at +0.17 °C). The SP-drop bias PRELOAD (see run_cool_mode_) is the whole
  // fix: it supplies the bias this freeze was starving, and the freeze then correctly prevents
  // the double-count. Do not re-add a windup exemption without a rate cap + non-arrival close.
  bool block_up = (e > 0.0f) && (cool_gear_ >= cool_max_gear_ || upshift_held);
  // Raise-side bias freeze maintenance (Stephen 2026-08-14, see the member note). THREE release
  // points: (1) here at the CROSSING (room back in the band from below); (2) an approach
  // HANDOVER (in the hold-maintenance blocks — demand re-established, bias re-lives with a
  // full-bias eff patch); (3) here at the horizon. Post-handover the e<0 unwind is deliberately
  // LIVE while the compressor runs on the re-lived bias (bug-check round 3, settled): once the
  // ladder acts on the bias below SP, the unwind is the anti-pin safety valve — if the gear
  // arrests the rise, the bias was oversized for the NEW setpoint and the drain is genuine
  // correction, not loss. The freeze protects only the no-compressor interlude, where drain is
  // pure loss. Horizon release DISCARDS the bias (round 5, superseding round 3's decay-parity):
  // by construction the horizon only fires with the room still below the band (else the crossing
  // release won), and any live bias at gear 0 there re-engages sub-SP via the eff-based 0→1 —
  // the exact pin this freeze exists to prevent — while also blocking natural-off. Expired ⇒
  // the measurement is stale AND demand never returned: zero it; a late return re-enters through
  // the approach + crossing preload, whose charter is exactly the drained-bias entry. Both
  // checks run BEFORE the freeze is applied, so a released pass integrates/decays normally.
  if (raise_freeze_c_at_ != 0) {
    if (real_diff >= -ADAPT_DEADBAND_C) {
      ESP_LOGI(TAG, "Raise freeze (cool): crossing reached — bias %.2f preserved", bias_c_);
      raise_freeze_c_at_ = 0;
    } else if ((now - raise_freeze_c_at_) >= RAISE_FREEZE_MAX_MS) {
      ESP_LOGI(TAG, "Raise freeze (cool): horizon expired sub-band — stale bias %.2f discarded", bias_c_);
      bias_c_ = 0.0f;
      raise_freeze_c_at_ = 0;
    }
  }
  bool raise_frozen = (raise_freeze_c_at_ != 0);
  // approach_hold_cool_: gear 1 deliberately runs BELOW SP during an approach hold — e<0 there is
  // engineered, not overcooling, and integrating it would strip the retained bias the coming day
  // regime needs (~1.2 C in 20 min at these errors). Freeze both directions for the hold.
  bool freeze = kickstart_active_() || fan_edge_freeze || block_up || approach_hold_cool_ ||
                raise_frozen;

  if (idle) {
    // Idle is blind (no feedback) — slowly fade the stored bias on the load-change timescale (hours).
    // A natural descent already unwound it via e<0; this only meaningfully bites a long blind idle,
    // and near-freezes a short one so a mid-load SP-nudge/off keeps its still-valid bias. See ADAPT_DECAY_TAU_MIN.
    // A raise-freeze suspends even this fade — the raise interlude is measured in minutes and the
    // load is unchanged; the horizon release above discards the bias entirely for genuine long parks.
    if (dt_min > 0.0f && !raise_frozen) bias_c_ *= expf(-dt_min / ADAPT_DECAY_TAU_MIN);
  } else if (!freeze && dt_min > 0.0f) {
    bias_c_ += ADAPT_KI * e * dt_min;
    if (bias_c_ > ADAPT_BIAS_C_MAX) bias_c_ = ADAPT_BIAS_C_MAX;
    if (bias_c_ < -ADAPT_BIAS_C_MAX) bias_c_ = -ADAPT_BIAS_C_MAX;
  }

  float ff_c = vent_fan_on_() ? (fan_feedforward_gears_ * gear_step_c_) : 0.0f;
  // A raise-frozen bias is STORED, not live (bug-check round 1, all three reviewers): if the
  // ladder saw it, the eff-based 0→1 re-engage would fire ~(bias − C_UP_01) BELOW the raised SP
  // and — with the e<0 unwind suspended by this very freeze — hunt 1↔0 there for the whole
  // horizon, actively defeating the raise. While frozen the ladder runs bias-BLIND (eff = real +
  // ff only); the crossing release above re-lives the bias on the same pass the room reaches the
  // band, so the ladder regains it exactly when demand returns.
  float live_bias = raise_frozen ? 0.0f : bias_c_;
  float eff = real_diff + live_bias + ff_c;
  // Upshift decisions see the learned bias while warming OR while PERSISTENTLY stalled above the
  // band (room above SP+deadband, fresh drift, not closing on SP, sustained ADAPT_STALL_DWELL_MS
  // — equilibrium above the band is the gate's premise failure, incident 2026-08-15; the dwell
  // keeps hunt-cycle swing tops from re-opening the gate, bug-check 2026-08-15). Otherwise fall
  // back to the unbiased diff (+ the fast fan feedforward, which is anticipatory and must still
  // act) — on that fallback leg, fminf guarantees the gate can only ever SUPPRESS an upshift,
  // never enable one: a stale NEGATIVE bias (eff < real_diff) keeps eff, so the fallback never
  // makes an upshift easier than the static ladder. stalled_above requires a FRESH drift sample:
  // a quiet buffer proves nothing about a plateau, and NaN drift already routes through
  // warming's permissive leg.
  // PLATEAU only (|drift| < threshold, verifier 2026-08-15): a live RISE must not pre-charge the
  // dwell — rising is the warming leg's job, and a rise-charged stamp latched the escape with
  // ~0 min of demonstrated stall right as the drift window lagged through engagement (the exact
  // mild-night 1→2 the dwell exists to prevent).
  bool stall_cond = (real_diff > ADAPT_DEADBAND_C) && drift_fresh &&
                    !isnan(room_drift_cpm_) && (room_drift_cpm_ > -ADAPT_STALL_FALL_CPM) &&
                    (room_drift_cpm_ < ADAPT_STALL_FALL_CPM);
  if (stall_cond) {
    if (stall_above_since_c_ == 0) stall_above_since_c_ = (now != 0) ? now : 1;
  } else {
    stall_above_since_c_ = 0;
    stall_logged_c_ = false;
  }
  bool stalled_above = (stall_above_since_c_ != 0) &&
                       (now - stall_above_since_c_ >= ADAPT_STALL_DWELL_MS);
  if (stalled_above && !stall_logged_c_) {
    stall_logged_c_ = true;
    ESP_LOGI(TAG, "Rate gate (cool): stalled above band %lu min (diff %.2f, drift %.3f C/min) — biased upshift enabled",
             (unsigned long)((now - stall_above_since_c_) / 60000UL), real_diff, room_drift_cpm_);
  }
  cool_eff_up_diff_ = (warming || stalled_above) ? eff : fminf(eff, real_diff + ff_c);
  return eff;
}

// Phase 2 adaptive (heat): the SIGN-MIRROR of adaptive_cool_eff_diff_. Heat "demand" is -real_diff
// (room below target = need heat), so the integral bias_h_ winds POSITIVE when persistently cold and
// eff = real_diff - bias_h_ (more negative → higher heat gear). Anti-windup freezes POSITIVE demand
// accumulation when the gear can't rise (gear 3 = max heat, an upshift is hold-blocked, OR the room
// isn't cooling per the rate gate). The rate gate's "raise allowed" condition is the room getting
// COLDER (drift < -threshold) — the mirror of cool's "warming". No fan feedforward on the heat side
// (the vent-fan FF is a cooling-load model; heat FF is a separate unmeasured question — omitted).
// Since 2026-09-30 bias_h_ shifts the WHOLE heat ladder (0→1 re-engage and 1→0 stop included) —
// the mirror of cool iter-1 #2. First heat nights on this: watch the run-on overshoot (the integral
// is blind during the post-stop run-on, which happens at gear 0).
float FurrionChillCube::adaptive_heat_eff_diff_(float real_diff, uint32_t now, uint32_t time_in_gear) {
  if (!adaptive_enable_) {
    heat_adaptive_last_advance_ = now;  // keep dt fresh so a later enable doesn't see a huge gap
    heat_eff_up_diff_ = real_diff;      // no bias → upshift path is the static ladder (bit-identical)
    return real_diff;
  }

  // User-OFF bias parking resume — mirror of the cool block (the shared stamp is consumed by
  // whichever mode runs first after the OFF; the cross-clears zero the other bias anyway).
  // ⚠️ winter-unvalidated.
  if (bias_parked_at_ != 0) {
    float off_min = (now - bias_parked_at_) / 60000.0f;
    float pre = bias_h_;
    bias_h_ *= expf(-off_min / ADAPT_DECAY_TAU_MIN);
    bias_parked_at_ = 0;
    heat_adaptive_last_advance_ = now;  // gap covered by the one-shot — no double decay
    if (pre > NATURAL_OFF_BIAS_EPS_C)
      ESP_LOGI(TAG, "Bias (heat) resumed after %.0f min OFF: %.2f -> %.2f", off_min, pre, bias_h_);
  }

  // dt since last advance, clamped (first pass, stalls, mode gaps, millis wrap-after-reboot)
  float dt_min = 0.0f;
  if (heat_adaptive_last_advance_ != 0) {
    dt_min = (now - heat_adaptive_last_advance_) / 60000.0f;
    if (dt_min < 0.0f) dt_min = 0.0f;
    if (dt_min > ADAPT_DT_CAP_MIN) dt_min = ADAPT_DT_CAP_MIN;
  }
  heat_adaptive_last_advance_ = now;

  // Heat-demand error (+ = room too COLD = need more heat). Mirror of cool's e = real_diff.
  float e = -real_diff;
  if (e > -ADAPT_DEADBAND_C && e < ADAPT_DEADBAND_C) e = 0.0f;

  bool idle = (heat_gear_ <= 0);  // heat off/idle — error not controllable
  // Conditional-integration anti-windup: freeze POSITIVE (more-heat) accumulation only when the gear
  // physically cannot rise — at max heat gear or while an upshift is hold-blocked. NEGATIVE
  // (less-heat) accumulation is never rail-blocked (gear 0/idle is always reachable), so a stale
  // positive bias can always unwind (suspended, deliberately, during an approach hold or an armed
  // raise freeze). Mirror of the cool anti-windup.
  bool upshift_held = (heat_gear_ < heat_max_gear_) && (time_in_gear < HOLD_MS[heat_gear_ + 1]);
  bool drift_fresh = (last_temp_update_ != 0) && (now - last_temp_update_ <= DRIFT_STALE_MS);
  // "cooling" = room getting colder = raising the heat gear is warranted (mirror of cool's "warming").
  // A POSITIVE-magnitude drift reading is trusted only while fresh; NaN stays legacy-permissive.
  bool cooling = isnan(room_drift_cpm_) ||
                 (room_drift_cpm_ < -ADAPT_UPSHIFT_DRIFT_MIN_CPM && drift_fresh);
  // The `!cooling` clause was REMOVED 2026-09-30 (mirror of cool iter-1 #4, 2026-07-20): freezing
  // accumulation whenever the room isn't actively falling gates out most of a steady below-SP hunt,
  // so the integral runs at a fraction of its speed and lags the load by hours. The upshift itself
  // stays protected against a wound bias by the `cooling ? eff : fmaxf(...)` gate on heat_eff_up_diff_.
  // NOTE: the cut "pull-up windup window" (see the cool-side note in adaptive_cool_eff_diff_)
  // applied here too — same reasoning, sign-mirrored. The SP-raise preload replaces it.
  bool block_up = (e > 0.0f) && (heat_gear_ >= heat_max_gear_ || upshift_held);
  // Raise-side bias freeze maintenance — SIGN-MIRROR of the cool block (armed by a heat SP DROP
  // that removes demand; released when the room falls back into the band from above, at an
  // approach handover (see the hold-maintenance blocks), or at the
  // horizon). ⚠️ winter-unvalidated. e for heat is -real_diff, so "inside the band from the
  // satisfied side" is e >= -ADAPT_DEADBAND_C, i.e. real_diff <= ADAPT_DEADBAND_C.
  if (raise_freeze_h_at_ != 0) {
    if (real_diff <= ADAPT_DEADBAND_C) {
      ESP_LOGI(TAG, "Raise freeze (heat): crossing reached — bias %.2f preserved", bias_h_);
      raise_freeze_h_at_ = 0;
    } else if ((now - raise_freeze_h_at_) >= RAISE_FREEZE_MAX_MS) {
      // Horizon discards the stale bias — mirror of cool (round 5). ⚠️ winter-unvalidated.
      ESP_LOGI(TAG, "Raise freeze (heat): horizon expired sub-band — stale bias %.2f discarded", bias_h_);
      bias_h_ = 0.0f;
      raise_freeze_h_at_ = 0;
    }
  }
  bool raise_frozen = (raise_freeze_h_at_ != 0);
  // approach_hold_heat_: mirror of the cool approach freeze (gear 1 deliberately above SP).
  // heat_landing_active_: the landing holds a deliberately low gear below SP — not a load signal.
  bool freeze = kickstart_active_() || block_up || approach_hold_heat_ || heat_landing_active_ ||
                raise_frozen;  // no fan-edge freeze (no heat fan feedforward)

  if (idle) {
    // Idle is blind — slow memory-fade on the load-change timescale (hours); mirror of cool. See
    // ADAPT_DECAY_TAU_MIN. ⚠️ WINTER-UNVALIDATED: shares the cool τ; not independently tuned for heat.
    // A raise-freeze suspends the fade (mirror of cool; released by crossing or horizon above).
    if (dt_min > 0.0f && !raise_frozen) bias_h_ *= expf(-dt_min / ADAPT_DECAY_TAU_MIN);
  } else if (!freeze && dt_min > 0.0f) {
    bias_h_ += ADAPT_KI * e * dt_min;
    if (bias_h_ > ADAPT_BIAS_C_MAX) bias_h_ = ADAPT_BIAS_C_MAX;
    if (bias_h_ < -ADAPT_BIAS_C_MAX) bias_h_ = -ADAPT_BIAS_C_MAX;
  }

  // Raise-frozen bias is STORED, not live — bias-blind eff while frozen, mirror of cool: the eff-based
  // 0→1 re-engage (since 2026-09-30) would otherwise fire below a lowered SP off the stored bias and
  // hunt 1↔0 there for the whole horizon, and the downshift/hold legs must not act on it either.
  float live_bias = raise_frozen ? 0.0f : bias_h_;
  float eff = real_diff - live_bias;  // bias_h_ > 0 (cold demand) → more negative → higher heat gear
  // Upshift decisions see the learned bias while cooling OR while PERSISTENTLY stalled below the
  // band (sign-mirror of cool's stalled_above; see ADAPT_STALL_FALL_CPM / ADAPT_STALL_DWELL_MS).
  // Otherwise fall back to the unbiased diff — on that fallback leg, fmaxf (mirror of cool's
  // fminf) guarantees the gate can only SUPPRESS an upshift, never enable one: a stale POSITIVE
  // bias (eff < real_diff) is clamped up to real_diff. (The 2026-08-15 asymmetry — heat's block_up
  // still carrying `!cooling`, freezing the integral during the very stall this escape targets —
  // is gone since 2026-09-30: the heat integral now grows at a stall exactly like cool's.)
  // PLATEAU only (|drift| < threshold) — mirror of cool; a live FALL is the cooling leg's job.
  bool stall_cond = (real_diff < -ADAPT_DEADBAND_C) && drift_fresh &&
                    !isnan(room_drift_cpm_) && (room_drift_cpm_ < ADAPT_STALL_FALL_CPM) &&
                    (room_drift_cpm_ > -ADAPT_STALL_FALL_CPM);
  if (stall_cond) {
    if (stall_below_since_h_ == 0) stall_below_since_h_ = (now != 0) ? now : 1;
  } else {
    stall_below_since_h_ = 0;
    stall_logged_h_ = false;
  }
  bool stalled_below = (stall_below_since_h_ != 0) &&
                       (now - stall_below_since_h_ >= ADAPT_STALL_DWELL_MS);
  if (stalled_below && !stall_logged_h_) {
    stall_logged_h_ = true;
    ESP_LOGI(TAG, "Rate gate (heat): stalled below band %lu min (diff %.2f, drift %.3f C/min) — biased upshift enabled",
             (unsigned long)((now - stall_below_since_h_) / 60000UL), real_diff, room_drift_cpm_);
  }
  heat_eff_up_diff_ = (cooling || stalled_below) ? eff : fmaxf(eff, real_diff);
  return eff;
}

int FurrionChillCube::compute_setpoint_c_(bool is_heat) {
  float target_c = is_heat ? get_heat_target_() : get_cool_target_();
  if (isnan(target_c)) return 22;  // safe default
  int rounded = (int)roundf(target_c);
  if (is_heat && use_fahrenheit_) {
    // F-protocol heat: anchor on the unit's own setpoint, rounded DOWN. The unit holds the °F byte
    // as a 0.5 °C setpoint and compares it with the whole-°C CS, so a half-degree setpoint acts
    // like the °C above it in cool and the °C below it in heat. 69°F = 20.5 °C: roundf gave 21,
    // the unit heats as if SP = 20 → the heat ladder sat one °C warm (g1 CS 22 = hold band, never
    // starts from idle; g2 ran at g1 output — 2026-10-16). Cool keeps roundf (= round-up there,
    // cool sweep 2026-05-17). Same °F derivation as the wire byte in transmit_mode_command_().
    int tf = (int) roundf(target_c * 1.8f + 32.0f);
    tf = std::max(FURRION_MIN_TEMP_F, std::min(FURRION_MAX_TEMP_F, tf));
    // The unit's 0.5 °C setpoint for each °F comes from Midea's own F→C table, not arithmetic
    // (2026-11-30; empirically derived for our midea use_fahrenheit fork, project_midea_fahrenheit):
    // 0.5 °C per °F from 60°F = 16.0 with +0.5 catch-ups at 72→73 and 81→82. (°F−32)/1.8 matches it
    // at 64–86°F but is 0.5 low at 60–63 (60°F = 15.5 vs 16.0). ⚠️ Furrion heat is verified only at
    // 69°F (both agree); first 60°F setback night = check (g1 CS 17 should start ≈1 min).
    static const uint8_t MIDEA_F_TO_HALF_C[] = {   // index = °F − 60, value = 2 × °C
        32, 33, 34, 35, 36, 37, 38, 39, 40, 41, 42, 43, 44,   // 60–72
        46, 47, 48, 49, 50, 51, 52, 53, 54,                   // 73–81
        56, 57, 58, 59, 60};                                  // 82–86
    static_assert(sizeof(MIDEA_F_TO_HALF_C) == FURRION_MAX_TEMP_F - FURRION_MIN_TEMP_F + 1,
                  "Midea F→C table must cover the F-protocol range");
    int half_c = MIDEA_F_TO_HALF_C[tf - FURRION_MIN_TEMP_F];   // unit setpoint in 0.5 °C steps
    // floor (positive): 60–86°F → 16–30. tf is clamped to the unit's F range, so below-floor
    // (extended) targets anchor on the unit's 60°F setpoint (16).
    return half_c / 2;
  }
  return std::max(FURRION_MIN_TEMP_C, std::min(FURRION_MAX_TEMP_C, rounded));
}

void FurrionChillCube::update_furrion_setpoint_(bool is_heat) {
  // NaN target → hold the last good setpoint. A NaN target can briefly arrive
  // from an unavailable HA sensor; never let compute_setpoint_c_()'s safe
  // default silently clobber furrion_setpoint_c_.
  float target_c = is_heat ? get_heat_target_() : get_cool_target_();
  if (isnan(target_c)) return;

  int new_sp = compute_setpoint_c_(is_heat);
  int gear = is_heat ? heat_gear_ : cool_gear_;

  // Update the °C anchor IMMEDIATELY — even mid-debounce. furrion_setpoint_c_ is the anchor
  // compute_gear_cs_() reads; deferring it would let a gear pass during the settle window emit
  // a CS frame whose gear was chosen for the new target but whose CS value is still anchored to
  // the OLD setpoint (a transient new-gear/old-anchor inconsistency). Updating it here is cheap
  // and IR-free — only the setpoint-display TRANSMIT is debounced (below). Because the anchor
  // now tracks the live target, change detection diffs against last_tx_setpoint_c_ (the last °C
  // actually put on the wire), NOT furrion_setpoint_c_.
  if (new_sp != furrion_setpoint_c_) {
    ESP_LOGI(TAG, "Furrion setpoint %d°C → %d°C (%s)",
             furrion_setpoint_c_, new_sp, is_heat ? "heat" : "cool");
    furrion_setpoint_c_ = new_sp;
    // A setpoint change ABORTS an in-flight RUNNING maneuver (from_gear >= 0): the target moved, so a
    // stale dip/hold is no longer meaningful — clear it and let the re-anchor below (now unguarded)
    // re-evaluate the gear's CS against the new setpoint. The OFF→gear clamped start (from_gear == -1)
    // is NOT aborted — its compressor-wake stimulus must survive a setpoint change, and end_maneuver_
    // re-derives the gear CS at release (see the transmit note below).
    if (maneuver_phase_ != ManeuverPhase::IDLE && maneuver_from_gear_ >= 0) {
      maneuver_phase_ = ManeuverPhase::IDLE;
      maneuver_start_ = 0;
      ESP_LOGI(TAG, "Maneuver aborted — setpoint changed");
    }
    // Re-anchor current_cs_ to the new setpoint for the current gear so CS frames stay
    // consistent with it. Skip during a kickstart: current_cs_ is then the kickstart CS and the
    // kickstart state machine must keep owning it (end_kickstart_ re-derives the gear CS).
    if (gear >= 0 && !kickstart_active_()) {
      current_cs_ = compute_gear_cs_(is_heat, gear);
      if (cs_value_sensor_) cs_value_sensor_->publish_state(current_cs_);
    }
  }

  // Debounce: defer ONLY the IR transmit while a setpoint change is still settling. The anchor
  // above already tracks the live target; loop() clears setpoint_pending_ + sets user_changed_
  // when the settle window elapses, and this runs again to fire the single coalesced transmit.
  if (setpoint_pending_) return;

  // sp_changed = whole-°C change vs the last transmitted setpoint. f_changed = sub-°C (1°F)
  // change (e.g. 73→74°F both round to 23°C) so the F-protocol panel display stays in sync.
  bool sp_changed = (furrion_setpoint_c_ != last_tx_setpoint_c_);
  bool f_changed = false;
  if (use_fahrenheit_ && active_ir_mode_ != climate::CLIMATE_MODE_OFF) {
    int target_f = (int) roundf(target_c * 1.8f + 32.0f);
    target_f = std::max(FURRION_MIN_TEMP_F, std::min(FURRION_MAX_TEMP_F, target_f));
    f_changed = (target_f != last_tx_target_f_);
  }
  // Retransmit so the unit gets the new setpoint / panel target — but only when
  // there is an active gear to anchor the CS to; otherwise the gear controller's
  // own HVAC-on path handles the transmit a few lines later. transmit_mode_with_
  // cs_() brackets the mode command with real CS frames so the new setpoint never
  // lands against a stale CS, and a CS always follows a mode change.
  if ((sp_changed || f_changed) && gear >= 0 &&
      active_ir_mode_ != climate::CLIMATE_MODE_OFF) {
    // Transmit even during a kickstart. The old `!kickstart_active_()` guard here silently
    // dropped setpoint changes for the whole 90s/5:30 wake window — a confirmed cause of
    // "the setpoint won't take". We do NOT re-anchor current_cs_: it is already the kickstart
    // CS, and transmit_mode_with_cs_() brackets the new MODE/setpoint frame with that SAME
    // kickstart CS — so the new setpoint reaches the panel while the compressor-wake stimulus
    // is preserved exactly. (Re-deriving the kickstart CS from the new setpoint could WEAKEN
    // it below the compressor's restart threshold and stall the wake — the failure the
    // kickstart exists to prevent. end_kickstart_ recomputes the correct gear CS for the new
    // setpoint at release.) furrion_setpoint_c_ was already updated above, so the C-mode temp
    // byte and the post-kickstart CS both pick up the new anchor.
    transmit_mode_with_cs_();
  }
}

// The fan to put on the next mode frame, as a board percent (FAN_AUTO = 0, else 20..100).
int FurrionChillCube::get_effective_fan_mode_() {
  // 0. Failsafe fan release (see check_failsafe_): the hands-off frame carries AUTO so the unit's own
  //    thermostat is not left driving a fixed blower speed.
  if (failsafe_fan_release_tx_) return FAN_AUTO;
  // 1. Bench-test operator override.
  if (test_mode_ && test_fan_ >= 0) return test_fan_;
  // 1b. Load shed: the fan-only hold runs at load_shed_fan.
  if (!test_mode_ && active_ir_mode_ == climate::CLIMATE_MODE_FAN_ONLY && shed_fan_only_) return shed_fan_;
  // 2. An active maneuver's via_fan (e.g. the heat OFF→gear clamp) overrides all. end_maneuver_
  //    clears maneuver_phase_ BEFORE calling apply_gear_frames_, so the release frames pick up the
  //    settled gear's fan below rather than the maneuver's via_fan.
  if (maneuver_phase_ != ManeuverPhase::IDLE && maneuver_via_fan_ >= 0)
    return maneuver_via_fan_;
  // 3. The current gear's commanded fan, if set. Gear 0 (idle, in-mode) may carry one too (2026-09-07:
  //    cool idle = SP-5 at 20 %) — the compressor is stopped by the CS, the blower still needs a speed.
  bool is_heat = (active_ir_mode_ == climate::CLIMATE_MODE_HEAT);
  int gear = is_heat ? heat_gear_ : cool_gear_;
  const int *fans = is_heat ? heat_gear_fan_ : cool_gear_fan_;
  if (gear >= 0 && gear < MAX_GEARS && fans[gear] >= 0) return fans[gear];
  // 4. No fan configured for this gear → AUTO (the unit picks). There is no HA fan entity any more.
  return FAN_AUTO;
}

int FurrionChillCube::compute_gear_cs_(bool is_heat, int gear) {
  // CS for a gear = the unit's own setpoint anchor + the gear's configured offset, at EVERY
  // setpoint (gear_cs_with_clamp_). Gear 0 (idle) is the same SP + offs[0] "stop compressor"
  // signal (SP-5 cool / SP+5 heat).
  const int *offs = is_heat ? heat_gear_offset_ : cool_gear_offset_;
  if (gear <= 0 || gear >= MAX_GEARS) {
    return furrion_setpoint_c_ + offs[0];   // gear 0 (idle)
  }
  return gear_cs_with_clamp_(is_heat, offs[gear]);
}

// SP + offset — NO range shift (2026-11-30). The old version shifted the whole active ladder to
// keep it inside CS 15-30. That range was never a unit limit (it was the Phase 5 test input's
// range); the CS byte carries 6 bits and out-of-15-30 values are honored (Midea U-shaped tests;
// see transmit_cs_update_). The shift broke the gear deltas: heat 60-63°F sent g1/g2/g3 =
// 19/18/15 at every SP, g1 +2..+3 °C over the unit's setpoint → no start from idle (setback
// nights 11-06/07/28); cool shifted DOWN at SP ≥ 28 °C. The SP itself stays in the unit's
// native range (compute_setpoint_c_), so CS = anchor + offset spans 0..45 (offsets are
// validated to ±15) — always inside the 6-bit field. Used for active-gear CS and quirk
// via-CS alike. is_heat kept for the call sites' signature.
int FurrionChillCube::gear_cs_with_clamp_(bool is_heat, int offset) {
  (void) is_heat;
  return furrion_setpoint_c_ + offset;
}

// Set + transmit a CS with no fan consideration. Since 2026-09-05 the gear-change sites use
// apply_gear_frames_ (fan/CS ordering); this remains for the unit-OFF neutral CS in run_idle_mode_.
void FurrionChillCube::set_cs_value_(int cs, uint32_t now) {
  current_cs_ = cs;
  if (boot_ready_ && !failsafe_active_ && active_ir_mode_ != climate::CLIMATE_MODE_OFF) {
    transmit_cs_update_();
    last_cs_heartbeat_ = now;
  }
  if (cs_value_sensor_) cs_value_sensor_->publish_state(cs);
}

// Frame ORDER on a within-setpoint gear change — ONE rule for bare gear changes, quirk entries and
// quirk exits (Stephen, 2026-09-05; design-frame-ordering-2026-09-05). Physics: a FIXED fan is what
// governs the compressor (the g3↔g4 pair proves it — same CS, the fan setting alone moves ~4 A), so
// a fixed fan must be on the wire BEFORE the CS changes; under AUTO the CS governs, so the new CS
// must be established BEFORE the fan is released to pick its own speed.
//   fan unchanged                     → CS only (if it changed; the heartbeat is the reinforcement)
//   CS unchanged                      → Main only (fan-only shift, e.g. g3↔g4; + the 5 s reinforce)
//   fixed → auto, CS changed          → CS, Main, CS  (new CS first; the trailing CS lands the
//                                        release on the new value in case the Main frame resets it)
//   auto → fixed / fixed → fixed, CS changed → Main, CS (the fan cap first, then the drive)
// No exceptions: with fan and CS monotonic in gear (every table we have), no transition can need
// the other order. Caller contract: the engine state that determines the NEW fan is already in
// place (gear updated / maneuver phase set or cleared), so get_effective_fan_mode_() returns it;
// `new_cs` is the CS to hold afterwards. No-op on the wire when neither changed. A Main frame is
// DEFERRED (not sent) while a setpoint change is debouncing — same reason as
// maybe_apply_gear_fan_ — so in that ≤2.5 s window a CS may precede its fan (accepted). The retry:
// bare site / maneuver exit → maybe_apply_gear_fan_ on the next pass; maneuver ENTRY →
// advance_maneuver_'s reinforce (maybe_apply_gear_fan_ is inert during a hold).
void FurrionChillCube::apply_gear_frames_(int new_cs, uint32_t now) {
  bool cs_changed = (new_cs != current_cs_);
  current_cs_ = new_cs;
  // FAN_ONLY (bench harness mode left behind by a fan-only test step) is excluded exactly as in
  // transmit_cs_update_(): without it the first production pass after such a step would put a
  // spurious FAN_ONLY Main frame on the wire (bug-check R1) — the HVAC-on bracket owns that pass.
  bool can_tx = boot_ready_ && !failsafe_active_ && active_ir_mode_ != climate::CLIMATE_MODE_OFF &&
                active_ir_mode_ != climate::CLIMATE_MODE_FAN_ONLY;
  int new_fan = get_effective_fan_mode_();
  bool fan_changed = can_tx && !setpoint_pending_ && (new_fan != last_tx_fan_);
  if (can_tx) {
    if (!fan_changed) {
      if (cs_changed) {
        transmit_cs_update_();
        last_cs_heartbeat_ = now;
      }
    } else if (!cs_changed) {
      transmit_mode_command_();       // shape MAIN (default)
    } else if (new_fan == FAN_AUTO) {
      transmit_cs_update_();          // fixed → auto: CS, Main, CS
      transmit_mode_command_();
      transmit_cs_update_();
      if (mode_resend_pending_) mode_resend_shape_ = MainShape::CS_MAIN_CS;
      last_cs_heartbeat_ = now;
    } else {
      transmit_mode_command_();       // auto/fixed → fixed: Main, CS
      transmit_cs_update_();
      if (mode_resend_pending_) mode_resend_shape_ = MainShape::MAIN_CS;
      last_cs_heartbeat_ = now;
    }
    if (cs_changed || fan_changed)
      ESP_LOGD(TAG, "Gear frames: cs %s%d fan %s%d order=%s", cs_changed ? "->" : "=", new_cs,
               fan_changed ? "->" : "=", new_fan,
               !fan_changed ? "CS" : !cs_changed ? "MAIN" :
               (new_fan == FAN_AUTO) ? "CS,MAIN,CS" : "MAIN,CS");
  }
  if (cs_changed && cs_value_sensor_) cs_value_sensor_->publish_state(new_cs);
}

void FurrionChillCube::update_action_() {
  climate::ClimateAction action;
  if (this->mode == climate::CLIMATE_MODE_OFF) {
    action = climate::CLIMATE_ACTION_OFF;
  } else if (power_lost_) {
    action = climate::CLIMATE_ACTION_OFF;       // no power: not heating/cooling, whatever the mode says
  } else if (active_ir_mode_ == climate::CLIMATE_MODE_FAN_ONLY && shed_fan_only_) {
    action = climate::CLIMATE_ACTION_FAN;       // load shed: fan-only hold
  } else if (heat_gear_ >= 1) {
    action = climate::CLIMATE_ACTION_HEATING;
  } else if (cool_gear_ >= 1) {
    action = climate::CLIMATE_ACTION_COOLING;
  } else {
    action = climate::CLIMATE_ACTION_IDLE;
  }
  if (this->action != action) {
    this->action = action;
    this->publish_state();
  }
}

void FurrionChillCube::send_swing_state_() {
  if (active_ir_mode_ == climate::CLIMATE_MODE_OFF) return;
  if (this->swing_mode == climate::CLIMATE_SWING_VERTICAL) {
    send_swing_on();
  } else {
    send_swing_off();
  }
}

// ============================================================
// Transition Maneuver (unified path-dependent quirk engine)
// ============================================================
// One engine runs every quirk, INCLUDING the OFF→gear clamped start (from_gear == -1) that v1 had as
// a separate ClampPhase machine. A from_gear == -1 quirk runs PRE_CS (set the via CS ~500ms before
// mode-on) → HOLD (mode on with via_fan); from_gear >= 0 enters HOLD directly on the running unit.
// See design_gear_engine_v2.

// Emit a mode frame if the CURRENT gear's commanded fan differs from what was last put on the wire.
// A pure gear change otherwise only re-sends CS (no fan), so a per-gear fan (e.g. gear 3 = med,
// gear 4 = high) needs this to reach the unit. No-op in v1-style configs (no gear sets a fan →
// get_effective_fan_mode_() == the HA fan, which the last mode frame already carried).
void FurrionChillCube::maybe_apply_gear_fan_(uint32_t now) {
  // setpoint_pending_ defers, not drops: a mid-debounce transmit would stamp last_tx_setpoint_c_/
  // last_tx_target_f_ with the uncommitted target and suppress the settle commit's CS→MODE→CS
  // bracket (unit holds new setpoint against stale CS for up to a heartbeat). This runs every
  // gear pass and self-retries on the last_tx_fan_ diff, so the fan goes out right after the
  // commit — or rides the commit's own bracket.
  if (!boot_ready_ || failsafe_active_ || active_ir_mode_ == climate::CLIMATE_MODE_OFF ||
      kickstart_active_() || setpoint_pending_)
    return;
  if (get_effective_fan_mode_() != last_tx_fan_) {
    transmit_mode_command_();   // carries the new fan; updates last_tx_fan_
  }
}

// Arm a maneuver from a matched quirk. from_gear == -1 → OFF→gear start (PRE_CS lead); else the unit
// is running and we enter HOLD immediately.
void FurrionChillCube::start_maneuver_(const QuirkDef *q, uint32_t now) {
  bool is_heat = q->is_heat;
  int via_cs = gear_cs_with_clamp_(is_heat, q->via_offset);
  uint32_t dur = q->duration_ms > 0 ? q->duration_ms : quirk_duration_ms_;
  maneuver_is_heat_ = is_heat;
  maneuver_from_gear_ = q->from_gear;
  maneuver_to_gear_ = q->to_gear;
  maneuver_via_cs_ = via_cs;
  maneuver_via_fan_ = q->via_fan;
  maneuver_escape_up_ = q->escape_up;
  maneuver_duration_ms_ = dur;
  maneuver_last_tx_ = now;

  if (q->from_gear == -1) {
    // OFF→gear: pre-set the via CS ~500ms before mode-on (the unit ignores a CS before mode-on, but
    // this lead matches the v1 clamp's frame ordering). Mode-on happens when PRE_CS elapses.
    current_cs_ = via_cs;
    maneuver_phase_ = ManeuverPhase::PRE_CS;
    maneuver_phase_start_ = now;
    if (boot_ready_ && !failsafe_active_) {
      transmit_cs_update_();
      last_cs_heartbeat_ = now;
    }
    if (cs_value_sensor_) cs_value_sensor_->publish_state(via_cs);
    ESP_LOGI(TAG, "Maneuver PRE_CS: %s off->%d via_cs=%d fan=%d",
             is_heat ? "HEAT" : "COOL", (int) q->to_gear, via_cs, (int) q->via_fan);
  } else {
    enter_maneuver_hold_(now);   // running unit → HOLD immediately
  }
}

// Enter HOLD. For an OFF→gear start this turns the unit on with via_fan; for a running maneuver it
// asserts the via CS and, if via_fan changes the fan, re-sends the mode frame.
void FurrionChillCube::enter_maneuver_hold_(uint32_t now) {
  maneuver_phase_ = ManeuverPhase::HOLD;
  maneuver_start_ = now;
  maneuver_last_tx_ = now;
  if (maneuver_from_gear_ == -1) {
    current_cs_ = maneuver_via_cs_;
    // Mode ON with via_fan. maneuver_phase_ is HOLD, so get_effective_fan_mode_() returns via_fan
    // when transmit_mode_command_() builds the frame (v1 ordering: fan set BEFORE the frame).
    set_active_ir_mode_(maneuver_is_heat_ ? climate::CLIMATE_MODE_HEAT : climate::CLIMATE_MODE_COOL);
    transmit_mode_command_();   // carries via_fan; updates last_tx_fan_
    transmit_cs_update_();
    if (mode_resend_pending_) mode_resend_shape_ = MainShape::MAIN_CS;
    last_cs_heartbeat_ = now;
    ESP_LOGI(TAG, "Maneuver HOLD (off-start): %s cs=%d fan=%d hold=%lus",
             maneuver_is_heat_ ? "HEAT" : "COOL", maneuver_via_cs_, (int) maneuver_via_fan_,
             (unsigned long) (maneuver_duration_ms_ / 1000));
  } else {
    // Running unit: the via fan/CS pair goes out in the order the fan direction dictates
    // (apply_gear_frames_ — maneuver_phase_ is HOLD, so get_effective_fan_mode_() returns via_fan).
    // A via CS equal to the current CS sends no CS frame here; the hold re-asserts it at
    // quirk_transmit_interval anyway.
    apply_gear_frames_(maneuver_via_cs_, now);
    ESP_LOGI(TAG, "Maneuver HOLD: %s via_cs=%d fan=%d hold=%lus", maneuver_is_heat_ ? "HEAT" : "COOL",
             maneuver_via_cs_, (int) maneuver_via_fan_, (unsigned long) (maneuver_duration_ms_ / 1000));
  }
}

void FurrionChillCube::advance_maneuver_(uint32_t now) {
  if (maneuver_phase_ == ManeuverPhase::PRE_CS) {
    // Mode-on waits for a valid room reading: a NaN-room grace return skips the gear pass but not this
    // engine, and waking the unit while every CS frame is suppressed (isnan gate) would leave it running
    // blind with no CS behind it (bug-check R3). The lead simply extends; failsafe clears the phase.
    // Target gate = the target of the mode this maneuver is ABOUT to turn on (maneuver_is_heat_), NOT
    // get_active_ir_target_(): during PRE_CS the active IR mode is still OFF, so that returns NaN and
    // the lead can never end — every OFF→g1/g2 cool start and the heat OFF→1 start deadlocked in
    // PRE_CS with the unit off (bug-check R4 regression, found live 2026-09-06 01:05 on the first
    // gear-script start from OFF; the ladder is frozen while a maneuver is armed, so nothing else
    // could turn the unit on either).
    float target = maneuver_is_heat_ ? get_heat_target_() : get_cool_target_();
    if ((now - maneuver_phase_start_) >= 500 && !isnan(inside_temp_c_) && !isnan(target))
      enter_maneuver_hold_(now);   // both gates transmit_cs_update_/transmit_mode_command_ need (R4)
    return;
  }
  if (maneuver_phase_ != ManeuverPhase::HOLD) return;
  // Escape up: release early if the demanded gear rose above to_gear (the v1 clamp's drop-early rule,
  // drop_gear == to_gear + 1). The gear pass runs during the maneuver, so the demanded gear moves.
  if (maneuver_escape_up_) {
    int cur = maneuver_is_heat_ ? heat_gear_ : cool_gear_;
    if (cur > maneuver_to_gear_) {
      ESP_LOGI(TAG, "Maneuver: escape up — gear %d > to %d", cur, (int) maneuver_to_gear_);
      end_maneuver_(now);
      return;
    }
  }
  if ((now - maneuver_start_) >= maneuver_duration_ms_) {
    ESP_LOGI(TAG, "Maneuver: ended — %lus", (unsigned long) (maneuver_duration_ms_ / 1000));
    end_maneuver_(now);
    return;
  }
  // Re-assert the via CS so it stays continuously asserted across the compressor's lockout / any
  // dropped frame. Running quirks (from >= 0) re-assert densely at quirk_transmit_interval_ms_ (5s);
  // the OFF→gear clamped start (from == -1) uses cs_transmit_interval_ms_ (10s) to reproduce v1's
  // cadence EXACTLY — v1's ClampPhase never re-asserted CS itself, leaving it to the 10s loop()
  // heartbeat. (Keeps the bit-identical-defaults invariant on IR bus traffic.)
  uint32_t reassert_ms = (maneuver_from_gear_ == -1) ? cs_transmit_interval_ms_
                                                     : quirk_transmit_interval_ms_;
  if ((now - maneuver_last_tx_) >= reassert_ms) {
    maneuver_last_tx_ = now;
    if (boot_ready_ && !failsafe_active_ && active_ir_mode_ != climate::CLIMATE_MODE_OFF) {
      // Self-heal a via_fan Main that entry had to DEFER (apply_gear_frames_ withholds Main frames
      // while a setpoint change is debouncing, and maybe_apply_gear_fan_ is inert during a maneuver
      // — bug-check R1): if the wire fan still isn't the hold's fan, send it now, BEFORE the CS
      // re-assert (fan cap first, then drive — the same order entry would have used).
      // Scoped to the hold's OWN via_fan (a via_fan-unset row must not push the ladder's / HA's fan
      // mid-hold — control() deliberately withholds those until release) and gated like the other
      // two transmit doors (setpoint_pending_ AND user_changed_, the settled-but-unconsumed commit a
      // NaN-room grace hold can pin) — bug-check R2.
      if (maneuver_via_fan_ >= 0 && !setpoint_pending_ && !user_changed_ &&
          maneuver_via_fan_ != last_tx_fan_) {
        if (transmit_mode_command_())
          ESP_LOGI(TAG, "Maneuver: deferred via_fan sent on reinforce (fan=%d)", last_tx_fan_);
        if (mode_resend_pending_) mode_resend_shape_ = MainShape::MAIN_CS;
      }
      transmit_cs_update_();
      last_cs_heartbeat_ = now;
    }
    ESP_LOGI(TAG, "Maneuver: reinforce via_cs=%d", maneuver_via_cs_);
  }
}

// Release the maneuver → land on the CS + fan of whatever gear the controller now holds ("evaluate
// the correct gear when done"), frames ordered by apply_gear_frames_ (a via_fan clamp releasing to
// auto = CS, Main, CS; a release that changes nothing sends nothing — the old unconditional Main
// re-send is gone, 2026-09-05). maneuver_phase_ is cleared BEFORE so get_effective_fan_mode_()
// returns the gear's fan, not the maneuver's via_fan. Also serves as the teardown for the
// run_*_mode_ OFF paths (mode already OFF → the helper transmits nothing).
void FurrionChillCube::end_maneuver_(uint32_t now) {
  bool is_heat = maneuver_is_heat_;
  maneuver_phase_ = ManeuverPhase::IDLE;
  maneuver_start_ = 0;
  int gear = is_heat ? heat_gear_ : cool_gear_;
  if (gear >= 0) {
    apply_gear_frames_(compute_gear_cs_(is_heat, gear), now);
  }
  ESP_LOGI(TAG, "Maneuver released: cs=%d gear=%d", current_cs_, gear);
}

const FurrionChillCube::QuirkDef *FurrionChillCube::find_quirk_(bool is_heat, int from_gear, int to_gear) {
  for (int i = 0; i < quirk_count_; i++) {
    const QuirkDef &q = quirks_[i];
    if (q.is_heat == is_heat && q.from_gear == from_gear && q.to_gear == to_gear) {
      return &q;
    }
  }
  return nullptr;
}

void FurrionChillCube::add_quirk(bool is_heat, int from_gear, int to_gear, int via_offset,
                                 int via_fan, bool escape_up, uint32_t duration_ms) {
  if (quirk_count_ >= MAX_QUIRKS) return;
  quirks_[quirk_count_++] = QuirkDef{is_heat, (int8_t)from_gear, (int8_t)to_gear,
                                     (int8_t)via_offset, (int16_t)via_fan, escape_up, duration_ms};
}

void FurrionChillCube::set_gear_offset_(bool is_heat, int gear, int cs_offset, int fan) {
  if (gear < 0 || gear >= MAX_GEARS) return;
  if (is_heat) {
    heat_gear_offset_[gear] = cs_offset;
    heat_gear_fan_[gear] = fan;
    if (gear > heat_max_gear_) heat_max_gear_ = gear;
  } else {
    cool_gear_offset_[gear] = cs_offset;
    cool_gear_fan_[gear] = fan;
    if (gear > cool_max_gear_) cool_max_gear_ = gear;
  }
}

// Build the modulation up/down trips from spacing S + hysteresis h. Boundary n (gear n↔n+1)
// upshift trip = ±n·S; downshift trip = ±(n·S − h). Sign is + for cool (positive=hot),
// − for heat (negative=cold). start/stop/idle pins are stored as-is (not on the grid).
void FurrionChillCube::build_ladders_() {
  // Derived spacing (spacing <= 0): span / (max_gear − 1). The span is the °C of demand between the
  // gear-1 grid origin and the trip INTO the top gear, so the top gear's shift point is invariant
  // to the gear count and extra gears tighten the rungs between. 4 cool gears at 0.55 ⇔ span 1.65.
  if (cool_spacing_ <= 0.0f) cool_spacing_ = cool_span_ / (float) std::max(1, cool_max_gear_ - 1);
  if (heat_spacing_ <= 0.0f) heat_spacing_ = heat_span_ / (float) std::max(1, heat_max_gear_ - 1);
  ESP_LOGI(TAG, "Ladders: cool S=%.3f (max gear %d, top trip %+.2f) heat S=%.3f (max gear %d, top trip %+.2f)",
           cool_spacing_, cool_max_gear_, cool_start_ + (cool_max_gear_ - 1) * cool_spacing_,
           heat_spacing_, heat_max_gear_, heat_start_ - (heat_max_gear_ - 1) * heat_spacing_);
  for (int n = 1; n < MAX_GEARS; n++) {
    // Offset the modulation grid by the 0↔1 start pin so gear 1 gets a FULL-spacing runway from its
    // entry (start) to its upshift (up[1] = start ± S), matching every other rung. Without the offset
    // gear 1's runway is only (S − |start|) ≈ 0.20°C — the narrowest rung and the first to collapse
    // under a residual adaptive bias (cool: the overnight 0↔1→2 popping diagnosed 2026-07-20,
    // iter-1 #1). Trade: shifts the whole ladder top out by |start| (~0.35°C), so MAX needs a touch
    // more demand — acceptable once the bias tracks.
    // HEAT sign-mirror (2026-09-30): the 3-min compressor start latency let the room fall through the
    // 0.20°C g1 runway every cold-night cycle (0→1→2→1→0, g2 blips of 1-2 min); heat_start_ is
    // negative, so the heat grid extends downward from it.
    cool_up_[n] = cool_start_ + n * cool_spacing_;
    cool_dn_[n] = cool_start_ + n * cool_spacing_ - cool_hyst_;
    heat_up_[n] = heat_start_ - n * heat_spacing_;
    heat_dn_[n] = heat_start_ - n * heat_spacing_ + heat_hyst_;
  }
}

// Derive the cold-start floor per mode = the lowest to_gear among that mode's from_gear:-1 (OFF)
// quirks (default 1 = no floor). The compressor can't cold-start below the lowest gear you gave an
// OFF-entry clamp for; from OFF the selection is max(ladder_demand, floor). See design_gear_engine_v2.
void FurrionChillCube::compute_cold_start_floors_() {
  cool_cold_start_floor_ = 1;
  heat_cold_start_floor_ = 1;
  int cool_min = 0, heat_min = 0;   // 0 = none seen yet
  for (int i = 0; i < quirk_count_; i++) {
    const QuirkDef &q = quirks_[i];
    if (q.from_gear != -1 || q.to_gear < 1) continue;
    if (q.is_heat) { if (heat_min == 0 || q.to_gear < heat_min) heat_min = q.to_gear; }
    else           { if (cool_min == 0 || q.to_gear < cool_min) cool_min = q.to_gear; }
  }
  if (cool_min > 0) cool_cold_start_floor_ = cool_min;
  if (heat_min > 0) heat_cold_start_floor_ = heat_min;
}

// ============================================================
// Timed Vane Positioning
// ============================================================

// Called on an OFF→active transition (from set_active_ir_mode_). Starts the timed
// homing only when the mode's (delay, interval) are BOTH configured AND the user has
// the vane switch OFF (swing_mode == OFF). When swing is ON the user wants oscillation,
// so there is no fixed position to seek and we leave the vane alone.
void FurrionChillCube::maybe_start_vent_positioning_(bool is_heat) {
  uint32_t delay_ms = is_heat ? heat_vent_move_delay_ms_ : cool_vent_move_delay_ms_;
  uint32_t interval_ms = is_heat ? heat_vent_interval_ms_ : cool_vent_interval_ms_;
  if (delay_ms == 0 || interval_ms == 0) return;                     // feature unset for this mode
  if (this->swing_mode != climate::CLIMATE_SWING_OFF) return;        // user wants oscillation
  vent_active_delay_ms_ = delay_ms;
  vent_active_interval_ms_ = interval_ms;
  vent_phase_ = VentPhase::WAIT_DELAY;
  vent_phase_start_ = millis();
  ESP_LOGI(TAG, "Vane: %s positioning armed — wait %lus then move %lus",
           is_heat ? "HEAT" : "COOL",
           (unsigned long)(delay_ms / 1000), (unsigned long)(interval_ms / 1000));
}

// Non-blocking state machine. Sends ONLY raw swing IR and never touches this->swing_mode,
// so the HA swing switch stays "off" the whole time (the homing is invisible to the user).
void FurrionChillCube::advance_vent_positioning_() {
  // Self-clock on millis(): vent_phase_start_ is set (in maybe_start_/below) to a millis()
  // value that is newer than loop()'s cached `now`, so using the cached `now` here would
  // underflow `elapsed` and fire the move instantly. See the header note.
  uint32_t now = millis();
  uint32_t elapsed = now - vent_phase_start_;
  switch (vent_phase_) {
    case VentPhase::WAIT_DELAY:
      if (elapsed >= vent_active_delay_ms_) {
        send_swing_on();                       // raw SWING_ON — start the vane moving
        vent_phase_ = VentPhase::MOVING;
        vent_phase_start_ = now;
        ESP_LOGI(TAG, "Vane: move ON (hold %lus)", (unsigned long)(vent_active_interval_ms_ / 1000));
      }
      break;
    case VentPhase::MOVING:
      if (elapsed >= vent_active_interval_ms_) {
        send_swing_off();                      // raw SWING_OFF — stop at the target position
        vent_phase_ = VentPhase::IDLE;
        ESP_LOGI(TAG, "Vane: move OFF — positioned");
      }
      break;
    default:
      vent_phase_ = VentPhase::IDLE;
      break;
  }
}

// Pure state reset (no IR). Every abort trigger — unit OFF (the OFF command's own swing
// frame stops the vane) or a user swing toggle (send_swing_state_() sets the requested
// state) — already emits the correct swing frame, so emitting one here would only fight it.
void FurrionChillCube::abort_vent_positioning_() {
  if (vent_phase_ != VentPhase::IDLE) {
    ESP_LOGI(TAG, "Vane: positioning aborted (phase=%d)", (int)vent_phase_);
    vent_phase_ = VentPhase::IDLE;
  }
}

// Vane context = the mode whose saved swing applies: the running wire mode, else the climate
// mode (e.g. the off-dwell of a heat↔cool switch, or a mode picked while off), else the last one
// (OFF, failsafe, or HEAT_COOL between sides).
bool FurrionChillCube::vane_ctx_is_heat_() {
  if (active_ir_mode_ == climate::CLIMATE_MODE_HEAT) return true;
  if (active_ir_mode_ == climate::CLIMATE_MODE_COOL) return false;
  if (this->mode == climate::CLIMATE_MODE_HEAT) return true;
  if (this->mode == climate::CLIMATE_MODE_COOL) return false;
  return vane_ctx_heat_;
}

// On a context change, load that mode's saved swing into swing_mode and publish it. No IR here:
// a change happens with the unit off (nothing to move) or on an OFF→active start, whose main
// frame follows and carries the swing trailer.
void FurrionChillCube::apply_vane_memory_() {
  if (!vane_memory_enabled_) return;
  bool heat = vane_ctx_is_heat_();
  if (heat == vane_ctx_heat_) return;
  vane_ctx_heat_ = heat;
  save_vane_pref_();
  bool swing = heat ? heat_vane_swing_ : cool_vane_swing_;
  ESP_LOGI(TAG, "Vane memory: %s context → %s", heat ? "HEAT" : "COOL", swing ? "auto" : "fixed");
  auto want = swing ? climate::CLIMATE_SWING_VERTICAL : climate::CLIMATE_SWING_OFF;
  if (this->swing_mode == want) return;
  this->swing_mode = want;
  this->publish_state();
}

void FurrionChillCube::store_vane_memory_(bool is_heat, bool swing) {
  if (is_heat) heat_vane_swing_ = swing; else cool_vane_swing_ = swing;
  save_vane_pref_();
  switch_::Switch *sw = is_heat ? heat_vane_switch_ : cool_vane_switch_;
  if (sw) sw->publish_state(swing);
}

void FurrionChillCube::save_vane_pref_() {
  uint8_t v = 0x80 | (heat_vane_swing_ ? 0x01 : 0) | (cool_vane_swing_ ? 0x02 : 0) | (vane_ctx_heat_ ? 0x04 : 0);
  if (v == last_saved_vane_) return;
  vane_pref_.save(&v);
  last_saved_vane_ = v;
}

// Switch write path. The live context's switch drives the vane exactly like a climate swing
// toggle (same call path: homing/step aborts, swing frame, publish, and the save-back); the
// other mode's switch only edits what that mode will load next time.
void FurrionChillCube::set_vane_memory(bool is_heat, bool swing) {
  // Refresh the context first: the bench harness assigns active_ir_mode_ directly (no setter), so
  // vane_ctx_heat_ can lag; the refresh inside control() would then land AFTER this store and
  // write the value into the other mode's memory.
  apply_vane_memory_();
  store_vane_memory_(is_heat, swing);
  ESP_LOGI(TAG, "Vane memory: %s set to %s%s", is_heat ? "HEAT" : "COOL", swing ? "auto" : "fixed",
           is_heat == vane_ctx_heat_ ? " (live)" : "");
  if (is_heat != vane_ctx_heat_) return;
  auto want = swing ? climate::CLIMATE_SWING_VERTICAL : climate::CLIMATE_SWING_OFF;
  if (this->swing_mode == want) return;
  auto call = this->make_call();
  call.set_swing_mode(want);
  call.perform();
}

// Force a real OFF + off-dwell on a heat↔cool transition. Turns the unit OFF, stamps
// off_since_ so the fresh-start off_long_enough gate then holds the new mode off for
// mode_switch_off_ms_, and tears down any IR override (kickstart/maneuver). The OFF→ON that
// follows the dwell re-homes the vane. set_active_ir_mode_(OFF) also aborts any vane sequence.
void FurrionChillCube::force_off_for_mode_switch_(uint32_t now) {
  set_active_ir_mode_(climate::CLIMATE_MODE_OFF);
  transmit_mode_command_();   // OFF on the wire; its swing frame parks the vane
  heat_gear_ = -1;
  cool_gear_ = -1;
  off_since_ = now;
  bias_c_ = 0.0f;
  bias_h_ = 0.0f;
  // Mode switch ends both control episodes: drop SP-transition baselines with the biases
  // (a target change observed across the OFF dwell must not preload onto a zeroed bias),
  // any raise freeze (nothing left to freeze), and any approach hold (the forced OFF
  // supersedes an early engagement).
  last_committed_cool_target_c_ = NAN;
  last_committed_heat_target_c_ = NAN;
  raise_freeze_c_at_ = 0;
  raise_freeze_h_at_ = 0;
  bias_parked_at_ = 0;   // biases zeroed above — nothing left to park
  approach_hold_cool_ = false;
  approach_hold_heat_ = false;
  approach_hold_from_off_ = false;
  heat_landing_active_ = false;
  approach_entry_drift_cpm_ = NAN;
  approach_entry_drift_at_ = 0;
  approach_abort_at_ = 0;   // stale retry cooldowns don't survive a mode switch
  maneuver_phase_ = ManeuverPhase::IDLE;
  if (heat_gear_sensor_) heat_gear_sensor_->publish_state(-1);
  if (cool_gear_sensor_) cool_gear_sensor_->publish_state(-1);
  if (compressor_output_sensor_) compressor_output_sensor_->publish_state(0.0f);
  update_action_();
  // Both callers return immediately after this teardown, skipping the pass-end debug publish —
  // publish here so the freeze/bias clears above are HA-visible this pass (bug-check round 3).
  publish_debug_state_(NAN);
}

// ============================================================
// Unit power / load shed (2026-11-09) — see set_load_shed_sensor in the header
// ============================================================

// Every loop, every regime. Polls the inputs (see setup) and runs the self-clocked outage confirmation
// + display timer on millis() (reference_furrion_millis_now_footgun). Every input change prompts a gear
// pass. HA's unavailable/unknown never reach the sensors (the homeassistant platform drops them).
void FurrionChillCube::update_power_state_() {
  uint32_t now = millis();
  if (load_shed_sensor_ != nullptr && load_shed_sensor_->has_state()) {
    bool on = load_shed_sensor_->state;
    if (!shed_known_ || on != shed_req_) {
      ESP_LOGI(TAG, "Load shed input %s%s", on ? "ON" : "OFF", shed_known_ ? "" : " (first report)");
      shed_known_ = true;
      shed_req_ = on;
      temp_dirty_ = true;
    }
  }
  if (aux_heat_sensor_ != nullptr && aux_heat_sensor_->has_state()) {
    bool on = aux_heat_sensor_->state;
    if (!aux_known_ || on != aux_running_) {
      bool first = !aux_known_;
      aux_known_ = true;
      aux_running_ = on;
      if (on) {
        aux_latched_ = true;
        aux_off_since_ = 0;
      } else if (!first) {
        aux_off_since_ = (now != 0) ? now : 1;
      }
      ESP_LOGI(TAG, "Aux heat input %s%s%s", on ? "ON" : "OFF", first ? " (first report)" : "",
               on ? " — cooling held off (latched)" : (aux_latched_ ? " — latch holds until the changeover rule" : ""));
      temp_dirty_ = true;
    }
  }
  if (aux_enabled_sensor_ != nullptr && aux_enabled_sensor_->has_state()) {
    bool on = aux_enabled_sensor_->state;
    if (!aux_enabled_known_ || on != aux_enabled_last_) {
      ESP_LOGI(TAG, "Aux heat enabled input %s%s", on ? "ON" : "OFF", aux_enabled_known_ ? "" : " (first report)");
      aux_enabled_known_ = true;
      aux_enabled_last_ = on;
      temp_dirty_ = true;
    }
  }
  if (unit_power_sensor_ == nullptr) return;
  if (unit_power_sensor_->has_state()) {
    bool on = unit_power_sensor_->state;
    if (!power_known_) {
      // First report after boot: initialise only — a reboot is never an outage. OFF = the unit really is
      // unpowered now: start the confirmation (its pre-outage side is unknown).
      power_known_ = true;
      power_raw_ = on;
      if (!on) {
        power_false_at_ = now;
        power_loss_at_boot_ = true;
        ESP_LOGW(TAG, "Unit power: first report OFF — confirming outage");
      } else {
        ESP_LOGI(TAG, "Unit power: first report ON (initial state, not an edge)");
      }
    } else if (on != power_raw_) {
      power_raw_ = on;
      if (!on) {
        power_false_at_ = now;
        ESP_LOGW(TAG, "Unit power: OFF — confirming (%lums)", (unsigned long) power_loss_ms_);
      } else if (!power_lost_) {
        ESP_LOGI(TAG, "Unit power: back after %lums (< threshold) — ignored",
                 (unsigned long) (now - power_false_at_));
      } else {
        power_lost_ = false;
        power_restore_pending_ = true;
        temp_dirty_ = true;
        ESP_LOGW(TAG, "Unit power: RESTORED after %lus — re-commanding from OFF",
                 (unsigned long) ((now - power_false_at_) / 1000));
        if (display_off_on_restore_) {
          display_off_pending_ = true;
          display_off_at_ = now;
        }
      }
    }
  }
  if (power_known_ && !power_raw_ && !power_lost_ && (now - power_false_at_) >= power_loss_ms_) {
    power_lost_ = true;
    power_down_applied_ = false;     // the next gear pass runs the teardown
    power_restore_pending_ = false;  // a new outage supersedes an unfinished restore
    display_off_pending_ = false;
    temp_dirty_ = true;
    ESP_LOGW(TAG, "Unit power: OUTAGE confirmed (off >= %lums) — controller stands down",
             (unsigned long) power_loss_ms_);
  }
  if (display_off_pending_ && (now - display_off_at_) >= display_off_delay_ms_) {
    display_off_pending_ = false;
    if (power_raw_ && !power_lost_) {
      ESP_LOGI(TAG, "Power restore: display toggle (unit powers up with the display lit)");
      send_display_toggle();
    } else {
      ESP_LOGI(TAG, "Power restore: display toggle skipped (power dropped again)");
    }
  }
}

// Side (ActiveMode) the unit is physically running, best knowledge: the wire mode; a shed fan-only unit
// = its resume side; a unit failsafe handed to its own thermostat; or, on the first pass after an
// outage, the side it ran before the loss (it restarts in that EEPROM mode; 3 = unknown).
uint8_t FurrionChillCube::unit_on_side_() {
  if (active_ir_mode_ == climate::CLIMATE_MODE_HEAT) return MODE_HEAT;
  if (active_ir_mode_ == climate::CLIMATE_MODE_COOL) return MODE_COOL;
  if (active_ir_mode_ == climate::CLIMATE_MODE_FAN_ONLY) return shed_resume_heat_ ? MODE_HEAT : MODE_COOL;
  if (self_run_side_ != MODE_NONE) return self_run_side_;
  if (power_restore_pending_) return power_loss_side_;
  return MODE_NONE;
}

// Shared outage / shed teardown — the episode is SUSPENDED, exactly like a user OFF: positive biases
// parked (the first pass back applies the elapsed τ decay), negative / near-zero ones zeroed, SP
// baselines + raise freezes + stall dwells + approach holds dropped, any maneuver and pending
// reinforcement dropped, gears −1. Wire mode and off_since_ are the callers' business.
void FurrionChillCube::suspend_teardown_(uint32_t now) {
  if (bias_c_ <= NATURAL_OFF_BIAS_EPS_C) bias_c_ = 0.0f;
  if (bias_h_ <= NATURAL_OFF_BIAS_EPS_C) bias_h_ = 0.0f;
  if (bias_parked_at_ == 0 && (bias_c_ > 0.0f || bias_h_ > 0.0f)) {
    bias_parked_at_ = (now != 0) ? now : 1;
    ESP_LOGI(TAG, "Suspend: bias parked (cool %.2f / heat %.2f)", bias_c_, bias_h_);
  }
  last_committed_cool_target_c_ = NAN;
  last_committed_heat_target_c_ = NAN;
  raise_freeze_c_at_ = 0;
  raise_freeze_h_at_ = 0;
  stall_above_since_c_ = 0; stall_logged_c_ = false;
  stall_below_since_h_ = 0; stall_logged_h_ = false;
  approach_hold_cool_ = false;
  approach_hold_heat_ = false;
  approach_hold_from_off_ = false;
  heat_landing_active_ = false;
  approach_entry_drift_cpm_ = NAN;
  approach_entry_drift_at_ = 0;
  maneuver_phase_ = ManeuverPhase::IDLE;
  maneuver_start_ = 0;
  mode_resend_pending_ = false;
  if (heat_gear_ != -1 || cool_gear_ != -1) last_gear_change_ = now;
  heat_gear_ = -1;
  cool_gear_ = -1;
  idle_since_ = 0;
  if (heat_gear_sensor_) heat_gear_sensor_->publish_state(-1);
  if (cool_gear_sensor_) cool_gear_sensor_->publish_state(-1);
  if (compressor_output_sensor_) compressor_output_sensor_->publish_state(0.0f);
}

// Outage teardown (once per outage). No frame: the unit can't hear one. active_ir_mode_ → OFF (pref
// saved, so a reboot mid-outage also starts from OFF) — the unit restarts with its compressor stopped,
// so the restore pass is an honest start from OFF.
void FurrionChillCube::enter_power_down_(uint32_t now) {
  power_down_applied_ = true;
  uint8_t side = unit_on_side_();
  power_loss_side_ = (side != MODE_NONE) ? side : (power_loss_at_boot_ ? 3 : MODE_NONE);
  ESP_LOGW(TAG, "Unit power lost — no IR until it returns (unit was %s)",
           power_loss_side_ == MODE_HEAT ? "heating side" : power_loss_side_ == MODE_COOL ? "cooling side" :
           power_loss_side_ == 3 ? "unknown (outage seen at boot)" : "off");
  suspend_teardown_(now);
  shed_active_ = false;        // a shed hold is gone with the power — re-applied fresh on restore
  self_run_side_ = MODE_NONE;
  set_active_ir_mode_(climate::CLIMATE_MODE_OFF);   // state + pref only
  off_since_ = 0;              // the restore bypasses the off-dwell (unit's own power-on delay)
  update_action_();
  publish_debug_state_(NAN);
}

// Gear-pass gate, right after check_failsafe_. true = suspended this pass.
bool FurrionChillCube::run_power_and_shed_(uint32_t now) {
  // Boot: hold (bounded) until every configured input has reported once, so the first pass can't act on
  // a default (e.g. resume from a shed that is still on). After INPUT_WAIT_MS: shed off / powered.
  if (((unit_power_sensor_ != nullptr && !power_known_) || (load_shed_sensor_ != nullptr && !shed_known_)) &&
      (now - boot_time_) < INPUT_WAIT_MS) {
    publish_debug_state_(NAN);
    return true;
  }
  if (power_lost_) {
    if (!power_down_applied_) enter_power_down_(now);
    // Events are consumed, not queued: the restore pass re-picks from OFF with the live mode/targets.
    user_changed_ = false;
    resume_from_test_ = false;
    resync_on_resume_ = false;
    return true;
  }
  if (power_restore_pending_) {
    // Power came back before any pass ran the outage teardown (e.g. inside a NaN-room hold): the unit
    // still rebooted — tear down now so this pass is a real start from OFF.
    if (!power_down_applied_) enter_power_down_(now);
    off_since_ = 0;   // immediate re-command (see enter_power_down_)
  }
  if (load_shed_sensor_ != nullptr && shed_req_) {
    run_shed_(now);
    return true;
  }
  if (shed_active_) {
    // A shed shorter than the compressor-restart dwell: keep the fan-only hold until the dwell is over —
    // resuming now would only read "gear −1 (dwell)" and switch the fan fully OFF for the rest of it.
    if (active_ir_mode_ == climate::CLIMATE_MODE_FAN_ONLY && shed_fan_only_ && off_since_ != 0 &&
        (now - off_since_) < mode_switch_off_ms_) {
      user_changed_ = false;
      resume_from_test_ = false;
      resync_on_resume_ = false;
      publish_debug_state_(NAN);
      return true;
    }
    shed_active_ = false;
    ESP_LOGI(TAG, "Load shed ended — resuming as a start from OFF");
  }
  return false;
}

// Shed pass. Applied once on entry (and again when power returns mid-shed); afterwards only a user
// mode-OFF changes anything. The logic ladder stays suspended for the whole shed.
void FurrionChillCube::run_shed_(uint32_t now) {
  user_changed_ = false;      // consumed — the resume pass re-picks from OFF
  resume_from_test_ = false;
  resync_on_resume_ = false;
  bool ha_off = (this->mode == climate::CLIMATE_MODE_OFF) && !(is_script_mode() && script_mode_ != 0);
  bool restore = power_restore_pending_;
  if (!shed_active_ || restore) {
    uint8_t side = unit_on_side_();
    power_restore_pending_ = false;
    if (side == 3) {   // outage seen at boot: side unknown — take the side the mode would run
      side = (this->mode == climate::CLIMATE_MODE_HEAT ||
              (this->mode == climate::CLIMATE_MODE_HEAT_COOL && last_active_mode_ == MODE_HEAT)) ? MODE_HEAT
                                                                                                  : MODE_COOL;
    }
    shed_active_ = true;
    suspend_teardown_(now);
    self_run_side_ = MODE_NONE;
    if (side != MODE_NONE) off_since_ = now;   // compressor stops now: a short shed still gets the dwell
    if (side != MODE_NONE && !ha_off) {
      shed_resume_heat_ = (side == MODE_HEAT);
      if (active_ir_mode_ != climate::CLIMATE_MODE_FAN_ONLY || restore) {   // reboot mid-shed: already there
        set_active_ir_mode_(climate::CLIMATE_MODE_FAN_ONLY);
        transmit_mode_command_();   // fan-only at load_shed_fan (+ the 5 s reinforcement)
      }
      ESP_LOGW(TAG, "Load shed: unit -> fan-only %d%% (resumes %s)", shed_fan_, shed_resume_heat_ ? "HEAT" : "COOL");
    } else {
      if (active_ir_mode_ != climate::CLIMATE_MODE_OFF) set_active_ir_mode_(climate::CLIMATE_MODE_OFF);
      if (side != MODE_NONE) transmit_mode_command_();   // running (self-run / restarted) but HA says OFF
      ESP_LOGW(TAG, "Load shed: unit stays OFF");
    }
  } else if (ha_off && active_ir_mode_ == climate::CLIMATE_MODE_FAN_ONLY) {
    set_active_ir_mode_(climate::CLIMATE_MODE_OFF);   // user switched off mid-shed: fan off too
    transmit_mode_command_();
    off_since_ = now;
    ESP_LOGI(TAG, "Load shed: mode OFF — unit OFF");
  }
  update_action_();
  publish_debug_state_(NAN);
}

// ============================================================
// Gear Controller
// ============================================================

// Hold time in the current gear. The 999999999 sentinel ("no gear change yet
// this boot session") reads as effectively-infinite so any can_upshift_to()
// check passes on the first computation.
uint32_t FurrionChillCube::time_in_gear_(uint32_t now) {
  return (last_gear_change_ == 0) ? 999999999 : (now - last_gear_change_);
}

void FurrionChillCube::run_gear_controller_() {
  float room = inside_temp_c_;
  uint32_t now = millis();

  // Failsafe scenarios + NaN-room grace (also clears a stale failsafe). Returns
  // true if a failsafe/grace path was taken — stop this pass.
  if (check_failsafe_(now, room)) return;

  // Unit power / load shed: an outage or a shed suspends the pass (also the bounded boot wait for the
  // first input reports). Returns false when the pass should run normally — including the first pass
  // after an outage or shed, which is an ordinary start from OFF.
  if (run_power_and_shed_(now)) return;

  // Fix: seed idle_since_ if gear is 0 but timer was never set (post-boot recovery)
  if ((heat_gear_ == 0 || cool_gear_ == 0) && idle_since_ == 0) {
    idle_since_ = now;
  }

  bracket_sent_this_pass_ = false;
  bool user_input = user_changed_;
  if (user_input) user_changed_ = false;
  // Test-exit re-anchor: land the gear on the bias-justified value (eff_diff pick), not a real-diff
  // drop that discards the wound-up integral. Latched/cleared with user_input; preserved across a
  // NaN-target hold below, exactly like user_input.
  bool from_test = resume_from_test_;
  if (from_test) resume_from_test_ = false;

  // Captured before dispatch so the periodic state log reports the hold time the
  // gear logic actually saw (a gear change this pass resets last_gear_change_).
  uint32_t time_in_gear = time_in_gear_(now);

  update_outside_lockout_();

  // User re-evaluation (see reeval_pending_): drop the decision holds BEFORE arbitration so this very
  // pass picks from the room against the new setpoints. reeval_handover_ lives for this pass only.
  reeval_handover_ = MODE_NONE;
  if (reeval_due_) {
    reeval_due_ = false;
    apply_user_reeval_(room, now);
  }

  bool do_heat = false, do_cool = false;
  arbitrate_mode_(room, do_heat, do_cool);
  apply_aux_heat_gate_(room, now, do_cool);
  // Gear-script with a BOUND mode owns the mode for the run (Stephen 2026-09-05): HA's mode is ignored
  // until exit; the passes' own cool↔heat handling (forced OFF + dwell) still applies; the outdoor heat
  // lockout still wins (→ idle pass, one-shot LOGW there).
  if (is_script_mode() && script_mode_ != 0) {
    do_cool = (script_mode_ == 1);
    do_heat = (script_mode_ == 2) && !heater_locked_out_;
  }

  // Dispatch to the active mode. run_heat/cool_mode_ return true if they took an
  // early (NaN-target) hold-return — propagate it so this pass stops cleanly.
  float gear_diff = NAN;  // active diff, for debug publishing
  if (do_heat) {
    if (run_heat_mode_(room, now, user_input, from_test, gear_diff)) return;
  } else if (do_cool) {
    if (run_cool_mode_(room, now, user_input, from_test, gear_diff)) return;
  } else {
    run_idle_mode_(now);
  }

  // First full pass after an outage: the unit restarted in its pre-outage mode (EEPROM). A pass that
  // turned it on has already said so; one that leaves it OFF must say OFF explicitly, or the unit runs
  // on in its old mode (skipped when it was known to be OFF at the loss). A pending OFF→gear start
  // (PRE_CS) turns it on 500 ms from now — nothing to add.
  if (power_restore_pending_) {
    power_restore_pending_ = false;
    if (active_ir_mode_ == climate::CLIMATE_MODE_OFF && !kickstart_active_() && power_loss_side_ != MODE_NONE) {
      ESP_LOGI(TAG, "Power restore: unit stays OFF — explicit OFF frame (it restarted in its old mode)");
      transmit_mode_command_();
    }
  }

  // Phase 2: each mode's adaptive bias only exists while that mode is active. Clear the inactive
  // mode's bias every pass so a mode switch (or a return from full-off) starts fresh rather than
  // inheriting a stale equilibrium. (Within-mode gear-0 idle is handled by the decay in
  // adaptive_*_eff_diff_, which still runs because do_cool/do_heat stays true at gear 0.)
  // EXCEPTION — user-OFF bias PARKING (Stephen 2026-08-14, pool incident 13:50→13:57: a 7-min
  // user OFF zeroed bias 1.5 and the max-load re-entry climbed from gear 1, hitting gear 4 only
  // at +3°F): mode OFF is a SUSPENDED episode, not a new one — park the biases (keep values,
  // stamp the time) and let the first pass back apply the elapsed blind-idle decay one-shot (see
  // adaptive_*_eff_diff_). Heat↔cool cross-clears, HEAT_COOL deadband idle, failsafe and test
  // keep zeroing as before — only a true mode-OFF parks.
  // Log a freeze wiped by mode exit (bug-check round 3): otherwise a HEAT_COOL raise logs an arm
  // with no matching release and reads as a freeze that vanished mid-flight in the watch data.
  bool user_off = (this->mode == climate::CLIMATE_MODE_OFF);
  // Park only a bias worth preserving (bug-check round 5, mirror of the raise-freeze arm gate):
  // "it's cold in here" is the most common user-OFF trigger — exactly when the bias is NEGATIVE
  // — and resuming a negative bias sabotages the from-OFF cold start (eff drops below the gear-1
  // stop rail one pass into the 305 s clamp). Negative/near-zero biases keep the old zeroing.
  if (user_off && bias_parked_at_ == 0 &&
      (bias_c_ > NATURAL_OFF_BIAS_EPS_C || bias_h_ > NATURAL_OFF_BIAS_EPS_C)) {
    bias_parked_at_ = (now != 0) ? now : 1;
    ESP_LOGI(TAG, "Mode OFF: bias parked (cool %.2f / heat %.2f) — resumes with elapsed decay",
             bias_c_, bias_h_);
  }
  bool parked = user_off && (bias_parked_at_ != 0);
  if (!do_cool) {
    if (raise_freeze_c_at_ != 0)
      ESP_LOGI(TAG, "Raise freeze (cool): mode left cool — freeze cleared, bias %s",
               parked ? "parked" : "cleared");
    if (!parked) bias_c_ = 0.0f;
    last_committed_cool_target_c_ = NAN; approach_hold_cool_ = false; raise_freeze_c_at_ = 0;
    stall_above_since_c_ = 0; stall_logged_c_ = false;  // stall dwell dies with the episode
  }
  if (!do_heat) {
    if (raise_freeze_h_at_ != 0)
      ESP_LOGI(TAG, "Raise freeze (heat): mode left heat — freeze cleared, bias %s",
               parked ? "parked" : "cleared");
    if (!parked) bias_h_ = 0.0f;
    last_committed_heat_target_c_ = NAN; approach_hold_heat_ = false; raise_freeze_h_at_ = 0;
    heat_landing_active_ = false;
    stall_below_since_h_ = 0; stall_logged_h_ = false;  // stall dwell dies with the episode
  }
  // Fifth stamp-clear site (round 5): a HEAT_COOL deadband wipe (user_off false) zeroes the
  // biases above — a surviving stamp would be consumed later against a zeroed bias (harmless
  // today, but only by coincidence of ordering; make it structural).
  if (!user_off) bias_parked_at_ = 0;

  // Boot gate: first successful gear computation enables IR
  if (!boot_ready_) {
    boot_ready_ = true;
    ESP_LOGI(TAG, "Boot ready — first gear computation complete, IR enabled");
  }

  // Persist gear + bias for the warm-reboot restore (no-op unless one changed). Also under a gear
  // script: the warm-restore premise is "saved gear = the unit's TRUE wire state" (setup() seeds
  // last_tx_fan_ from it); a scripted gear IS that state, and the frozen bias is what it was. (R1 skipped
  // the save under a script; R2/R3 showed the pre-script gear would restore the wrong fan — reverted.)
  save_gear_pref_();

  // Debug sensor publishing
  publish_debug_state_(gear_diff);

  // Periodic state log
  ESP_LOGD(TAG, "state: heat=%d cool=%d room=%.2f cs=%d hold=%lus idle=%lum mode=%d biasC=%.2f biasH=%.2f drift=%.3f",
           heat_gear_, cool_gear_, room, current_cs_,
           time_in_gear / 1000,
           idle_since_ > 0 ? (now - idle_since_) / 60000 : 0,
           (int)last_active_mode_, bias_c_, bias_h_, room_drift_cpm_);
}

// Failsafe detection + NaN-room grace. Returns true if the caller should stop
// this pass (a failsafe or NaN-grace path was taken). On the normal path it
// also clears a stale failsafe_active_ flag.
bool FurrionChillCube::check_failsafe_(uint32_t now, float room) {
  // === Failsafe scenario 1: Boot, HA never connects (5 min) ===
  bool never_got_update = (last_temp_update_ == 0 && (now - boot_time_) > 300000);

  // === Failsafe scenario 2: HA API disconnected (7 min; was 15 until 2026-09-07) ===
  // The room reading does NOT go NaN when HA drops (the homeassistant sensor keeps its last value),
  // so this timer bounds how long a stale room temperature — and, since the fan-percent ladder, a
  // FIXED blower speed — keeps driving the unit. 7 min ≈ the unit's own CS timeout and still clears a
  // normal HA restart (~2 min).
#ifdef USE_API
  bool api_connected = (api::global_api_server != nullptr &&
                        api::global_api_server->is_connected());
  if (api_connected) {
    ha_disconnect_time_ = 0;
  } else if (ha_disconnect_time_ == 0 && last_temp_update_ > 0) {
    ha_disconnect_time_ = now;
    ESP_LOGW(TAG, "HA API disconnected — 7-min failsafe timer started");
  }
  bool ha_disconnected = (ha_disconnect_time_ > 0 &&
                          (now - ha_disconnect_time_) > 420000);
#else
  bool ha_disconnected = false;
#endif

  // === Failsafe scenario 3: Room temp NaN (5 min grace) ===
  if (isnan(room)) {
    if (temp_nan_since_ == 0) {
      temp_nan_since_ = now;
      ESP_LOGW(TAG, "Room temp NaN — 5-min grace period started");
    }
  } else {
    temp_nan_since_ = 0;
  }
  bool temp_unavailable = (temp_nan_since_ > 0 && (now - temp_nan_since_) > 300000);

  // === Failsafe trigger ===
  if (never_got_update || ha_disconnected || temp_unavailable) {
    ESP_LOGW(TAG, "FAILSAFE — CS stopped, unit will revert to internal sensor (boot=%d ha_dc=%d nan=%d)",
             never_got_update, ha_disconnected, temp_unavailable);
    heat_gear_ = -1;
    cool_gear_ = -1;
    bias_c_ = 0.0f;   // drop the adaptive equilibrium on failsafe — re-engage learns fresh
    bias_h_ = 0.0f;
    last_committed_cool_target_c_ = NAN;  // SP-transition baselines die with the biases
    last_committed_heat_target_c_ = NAN;
    raise_freeze_c_at_ = 0;               // raise freezes die with them (zeroed bias, nothing to hold)
    raise_freeze_h_at_ = 0;
    stall_above_since_c_ = 0; stall_logged_c_ = false;  // stall dwells die too (learn fresh)
    stall_below_since_h_ = 0; stall_logged_h_ = false;
    bias_parked_at_ = 0;                  // parked bias dies too (failsafe = hands off, learn fresh)
    approach_hold_cool_ = false;          // approach holds die with them (failsafe = hands off)
    approach_hold_heat_ = false;
    heat_landing_active_ = false;
    approach_entry_drift_cpm_ = NAN;
    approach_entry_drift_at_ = 0;
    approach_hold_from_off_ = false;
    approach_abort_at_ = 0;
    arm_ring_reset_();  // unit ran itself during failsafe — its travel is machine-made, don't
                        // let the post-recovery warm-back arm approach off it (NaN path already
                        // resets via the callback; this covers the HA-disconnect/boot triggers)
    trend_ring_reset_();  // same for the changeover trend — and the latch dies with the episode
    clear_mode_latch_();
    idle_since_ = 0;
    last_active_mode_ = MODE_NONE;
    last_mode_event_at_ = 0;
    off_since_ = 0;
    heater_locked_out_ = false;
    setpoint_pending_ = false;  // drop any in-flight debounce — no deferred commit after failsafe
    // Drop a pending mode-frame reinforcement at failsafe ENTRY, not just at fire time. The
    // fire-time !failsafe_active_ gate misses the enter-and-exit-within-the-window race: a
    // resend armed pre-failsafe would otherwise fire right after a quick failsafe clear with
    // active_ir_mode_ == OFF and transmit the very OFF frame this block deliberately withholds
    // (shutting down a unit that is running on its internal sensor).
    mode_resend_pending_ = false;
    maneuver_phase_ = ManeuverPhase::IDLE;
    if (heat_gear_sensor_) heat_gear_sensor_->publish_state(-1);
    if (cool_gear_sensor_) cool_gear_sensor_->publish_state(-1);
    if (compressor_output_sensor_) compressor_output_sensor_->publish_state(0.0f);
    // Fan release (2026-09-07): the gears now drive FIXED blower speeds (20..100 %), and a fixed fan
    // is a persistent setting on the unit — unlike the CS, it never times out. Handing the unit back
    // to its own thermostat at, say, 20 % would leave it starved (or at 100 %, blasting) for as long
    // as the outage lasts. So the last thing we say before going quiet is one mode frame at the
    // current mode / setpoint with fan = AUTO (sent twice — no reinforcement runs under failsafe).
    // Only when the wire fan is fixed and the unit is on; the mode-frame gate (valid target) still
    // applies — a NaN target simply skips it (nothing sensible to say). No CS frames are sent, so
    // the unit's ~7-min CS timeout still returns it to its internal sensor exactly as before.
    // Load shed fan-only: hand the unit back in its REAL mode, or its own thermostat would sit in
    // fan-only (no heat/cool) for the whole HA outage — the failover invariant beats the shed. Direct
    // assign (no vane hook / pref save); the OFF sync below saves the pref.
    if (active_ir_mode_ == climate::CLIMATE_MODE_FAN_ONLY && shed_fan_only_) {
      active_ir_mode_ = shed_resume_heat_ ? climate::CLIMATE_MODE_HEAT : climate::CLIMATE_MODE_COOL;
      ESP_LOGW(TAG, "FAILSAFE during load shed — unit handed back in %s (shed can't be honoured without HA)",
               shed_resume_heat_ ? "HEAT" : "COOL");
    }
    shed_active_ = false;   // re-applied fresh (via self_run_side_) if HA comes back with the shed still on
    if (active_ir_mode_ == climate::CLIMATE_MODE_HEAT) self_run_side_ = MODE_HEAT;
    else if (active_ir_mode_ == climate::CLIMATE_MODE_COOL) self_run_side_ = MODE_COOL;
    if (active_ir_mode_ != climate::CLIMATE_MODE_OFF && last_tx_fan_ > 0) {
      failsafe_fan_release_tx_ = true;
      bool sent = transmit_mode_command_();
      if (sent) transmit_mode_command_();
      failsafe_fan_release_tx_ = false;
      mode_resend_pending_ = false;   // transmit_mode_command_ re-arms the reinforcement — drop it again
      ESP_LOGW(TAG, "FAILSAFE fan release: %s (mode=%d) — unit's own thermostat gets fan=auto",
               sent ? "sent x2" : "SKIPPED (no valid target)", (int) active_ir_mode_);
    }
    // Sync active_ir_mode_ (and mode_pref_) to OFF to match gear state.
    // No IR is transmitted — set_active_ir_mode_() only updates state + saves flash.
    // Without this, mode_pref_ stays at HEAT/COOL and a reboot during failsafe
    // causes setup() to restore gear=0, producing a spurious MODE_ON IR command
    // on the next controller run (6A compressor spike).
    if (active_ir_mode_ != climate::CLIMATE_MODE_OFF) {
      set_active_ir_mode_(climate::CLIMATE_MODE_OFF);
    }
    // Stop all IR transmission — failsafe_active_ gates CS heartbeat.
    // Unit's setpoint is already near the desired target (dynamic setpoint).
    // After ~7 min with no CS, unit reverts to its own internal sensor.
    failsafe_active_ = true;
    clear_mode_latch_();   // hands off — the latch dies with the controller's authority
    boot_ready_ = true;
    update_action_();
    // Publish from the post-teardown state (bug-check round 3): without this the debug sensors
    // freeze at their pre-failsafe values for the whole episode — debug_raise_freeze would show
    // a phantom armed freeze, and debug_failsafe_active could never publish 1 at all (set above,
    // cleared before the next publish-reaching pass).
    publish_debug_state_(NAN);
    return true;
  }

  // NaN grace: hold current state
  if (isnan(room)) {
    ESP_LOGD(TAG, "Room temp NaN — holding (%lus left)",
             (300000 - (now - temp_nan_since_)) / 1000);
    publish_debug_state_(NAN);
    return true;
  }

  // Clear failsafe if normal operation
  if (failsafe_active_) {
    failsafe_active_ = false;
    ESP_LOGI(TAG, "Failsafe cleared — normal operation resumed");
  }
  return false;
}

// Outside-temperature lockout for heating (1°F hysteresis; fail-open if the
// outside sensor is unavailable).
void FurrionChillCube::update_outside_lockout_() {
  if (!isnan(outside_temp_c_)) {
    float lockout_low = outside_lockout_temp_c_ - 0.556f;  // 1°F hysteresis
    if (outside_temp_c_ < lockout_low && !heater_locked_out_) {
      heater_locked_out_ = true;
      ESP_LOGW(TAG, "Outside %.1f°C < lockout — heating locked out", outside_temp_c_);
    } else if (outside_temp_c_ >= outside_lockout_temp_c_ && heater_locked_out_) {
      heater_locked_out_ = false;
      ESP_LOGI(TAG, "Outside %.1f°C >= lockout — heating re-enabled", outside_temp_c_);
    }
  } else if (heater_locked_out_) {
    // Outside sensor unavailable — fail-open to allow heating
    heater_locked_out_ = false;
    ESP_LOGW(TAG, "Outside temp unavailable — heating lockout cleared (fail-open)");
  }
}

// Picks the active mode for this pass. At most one of do_heat / do_cool is true.
void FurrionChillCube::arbitrate_mode_(float room, bool &do_heat, bool &do_cool) {
  // Determine active modes from user's climate mode
  bool heater_on = !heater_locked_out_ &&
                   (this->mode == climate::CLIMATE_MODE_HEAT ||
                    this->mode == climate::CLIMATE_MODE_HEAT_COOL);
  bool cooler_on = (this->mode == climate::CLIMATE_MODE_COOL ||
                    this->mode == climate::CLIMATE_MODE_HEAT_COOL);

  // When both modes enabled, decide based on room temp vs targets
  do_heat = heater_on;
  do_cool = cooler_on;
  if (heater_on && cooler_on) {
    float h_target = get_heat_target_();
    float c_target = get_cool_target_();
    // Guard: if targets are inverted (low >= high), swap to prevent stuck mode
    if (!isnan(h_target) && !isnan(c_target) && h_target > c_target) {
      float tmp = h_target; h_target = c_target; c_target = tmp;
    }

    // Mode change protection now lives in the 0→-1 gate (idle/event/temp lockouts)
    // and -1→active gate (1-min off lockout). Here we just pick the active mode
    // based on current gear state and temperature.
    if (heat_gear_ >= 0) {
      do_cool = false;  // heat already engaged — stay in heat
    } else if (cool_gear_ >= 0) {
      do_heat = false;  // cool already engaged — stay in cool
    } else if (latched_mode_ == MODE_HEAT) {
      // Both OFF, but an auto-changeover latched heat (see changeover_ready_): heat's own from-OFF logic
      // (pick / approach) runs even while the room is still between the setpoints.
      do_cool = false;
    } else if (latched_mode_ == MODE_COOL) {
      do_heat = false;  // mirror — cool's approach can fire early on a sun-driven morning rise
    } else {
      // Both gears -1 (fully off). Pick based on temperature.
      if (room <= h_target) { do_cool = false; }
      else if (room >= c_target) { do_heat = false; }
      else {
        // Room in deadband — neither mode should engage. Stay off.
        do_heat = false;
        do_cool = false;
      }
    }
  }
}

// External aux heat gate (see set_aux_heat_sensor). Runs right after arbitrate_mode_, before a bound gear
// script (a script still owns the mode for its run). Only ever clears do_cool.
void FurrionChillCube::apply_aux_heat_gate_(float room, uint32_t now, bool &do_cool) {
  aux_blocking_ = false;
  if (aux_heat_sensor_ == nullptr) return;
  if (aux_running_ && this->mode == climate::CLIMATE_MODE_HEAT_COOL && latched_mode_ == MODE_COOL) {
    // The aux heater decided the room needs heat: a cool latch must not keep this unit's own heat side
    // from engaging (the cool pass that would hand it back doesn't run while cooling is blocked).
    clear_mode_latch_();
    ESP_LOGI(TAG, "Aux heat running — HEAT_COOL cool latch dropped");
  }
  // This unit has its own heat side (HEAT_COOL, not outdoor-locked, heat target set): the native changeover
  // supervisor owns heat↔cool. The aux latch only stands in for a missing heat side (COOL-only), so drop it
  // here — otherwise a recent aux run could hold cool after the supervisor already latched cool (unit OFF,
  // neither mode running). A running aux heater still blocks cool below.
  if (aux_latched_ && this->mode == climate::CLIMATE_MODE_HEAT_COOL && !heater_locked_out_ &&
      !isnan(get_heat_target_())) {
    aux_latched_ = false;
    ESP_LOGI(TAG, "Aux heat latch cleared — HEAT_COOL with own heat side (native changeover owns it)");
  }
  // Every aux heater switched off in HA (Stephen 2026-11-20): no aux latch — plain COOL.
  if (aux_latched_ && !aux_running_ && !aux_heat_enabled_()) {
    aux_latched_ = false;
    aux_off_since_ = 0;
    ESP_LOGI(TAG, "Aux heaters all off — aux heat latch cleared");
  }
  if (!do_cool) return;
  if (aux_running_) {
    do_cool = false;
    aux_blocking_ = true;
    return;
  }
  if (!aux_latched_) return;
  float c = get_cool_target_();
  float h = get_heat_target_();
  if (isnan(c) || isnan(room)) {   // nothing to release against — keep holding
    do_cool = false;
    aux_blocking_ = true;
    return;
  }
  float h_ref = (!isnan(h) && h < c) ? h : c;
  uint32_t since = aux_off_since_;
  if (since != 0 && (now - since) > 0x80000000u) since = now;   // stamped after this pass's cached now
  if (room > h_ref + mode_switch_temp_offset_c_ && changeover_ready_(true, room, c, since, now)) {
    aux_latched_ = false;
    ESP_LOGI(TAG, "Aux heat latch released: room %.2f, aux off %lus, sustained rise — cooling allowed", room,
             (unsigned long) ((now - since) / 1000));
    return;
  }
  do_cool = false;
  aux_blocking_ = true;
}

// User re-evaluation (Stephen 2026-11-19, after the 11-19 night: Auto with the Furrion's heat side handed
// to the resistive heater, sleep SP drop 73→63 at 22:31, room 71 — cooling waited until 23:10 on the
// aux latch's "sustained rise" rule while the room fell naturally). Runs once per mode change / settled
// target change, before arbitration: the latches are re-decided from the room against the NEW setpoints,
// not dropped for good (Stephen 2026-11-20, after the 11-20 morning: a 63→69 heat raise cleared the aux
// latch while the resistive heater ran; when it reached SP the cool approach fired at room 69.2 against
// cool 70 on the heater-driven rise).
//   room > cool target            → calls for cool: latches cleared, the engaged heat side hands over now
//   aux heater running, or room < heat target → calls for heat: latched again (cool waits for the
//                                    normal release rule, so a heater-driven overshoot stays held)
//   in between (inclusive)        → whatever was latched stays latched
// No margin here: the setpoint spread is already ≥ 1 °F, and natural drifts go through the release rule.
// The aux latch is only re-set while an aux heater is switched on in HA (aux_heat_enabled_()).
// Protections stay as they were: a running aux heater still blocks cool in apply_aux_heat_gate_, the
// off lockout still paces the restart, outdoor lockout and load shed still apply.
void FurrionChillCube::apply_user_reeval_(float room, uint32_t now) {
  if (isnan(room)) return;
  float h = get_heat_target_();
  float c = get_cool_target_();
  bool calls_cool = !isnan(c) && room > c;

  // Aux-heat cool latch (COOL with the heat side handed to other heaters). Skipped when this unit has its own
  // heat side (HEAT_COOL, not outdoor-locked) — apply_aux_heat_gate_ drops the aux latch there anyway.
  bool own_heat_side = this->mode == climate::CLIMATE_MODE_HEAT_COOL && !heater_locked_out_ && !isnan(h);
  if (aux_heat_sensor_ != nullptr && !own_heat_side) {
    bool aux_heat_call = aux_running_ || (!isnan(h) && room < h);
    if (aux_running_) {
      // A running heater has the latch already (ON edge); keep it whatever the setpoints say.
      if (!aux_latched_) {
        aux_latched_ = true;
        aux_off_since_ = 0;
      }
      ESP_LOGI(TAG, "User change: aux heater running — aux heat latch kept");
    } else if (!aux_heat_enabled_()) {
      if (aux_latched_) {
        aux_latched_ = false;
        aux_off_since_ = 0;
        ESP_LOGI(TAG, "User change: aux heaters all off — aux heat latch cleared");
      }
    } else if (calls_cool) {
      if (aux_latched_) {
        aux_latched_ = false;
        aux_off_since_ = 0;
        ESP_LOGI(TAG, "User change: room %.2f > cool target %.2f — aux heat latch cleared, cooling decides now",
                 room, c);
      }
    } else if (aux_heat_call) {
      if (!aux_latched_) {
        aux_latched_ = true;
        // Release clock: from the heaters' last stop if there was one, else from now (0 never releases).
        if (aux_off_since_ == 0) aux_off_since_ = (now != 0) ? now : 1;
      }
      ESP_LOGI(TAG, "User change: room %.2f < heat target %.2f — aux heat latch set", room, h);
    } else if (aux_latched_) {
      ESP_LOGI(TAG, "User change: room %.2f between the setpoints — aux heat latch kept", room);
    }
  }

  // HEAT_COOL changeover latch + handover. Only the side the new setpoints call against is dropped.
  bool calls_heat = !heater_locked_out_ && !isnan(h) && room < h;
  if (latched_mode_ == MODE_HEAT && calls_cool) {
    ESP_LOGI(TAG, "User change: room %.2f > cool target %.2f — heat changeover latch cleared", room, c);
    clear_mode_latch_();
  } else if (latched_mode_ == MODE_COOL && calls_heat) {
    ESP_LOGI(TAG, "User change: room %.2f < heat target %.2f — cool changeover latch cleared", room, h);
    clear_mode_latch_();
  }
  // HEAT_COOL with a side engaged (running or idling at gear 0): arbitration would keep that side until the
  // changeover supervisor's idle + trend + event gates allow a handover. Hand over now if the new setpoints
  // call for the other side.
  if (this->mode != climate::CLIMATE_MODE_HEAT_COOL || is_script_mode()) return;
  if (heat_gear_ >= 0 && calls_cool) {
    reeval_handover_ = MODE_COOL;
    ESP_LOGI(TAG, "User change: room %.2f > cool target %.2f with heat engaged — handing over to cool", room, c);
  } else if (cool_gear_ >= 0 && calls_heat) {
    reeval_handover_ = MODE_HEAT;
    ESP_LOGI(TAG, "User change: room %.2f < heat target %.2f with cool engaged — handing over to heat", room, h);
  }
}

// ── Displacement arming ring (see APPROACH_ARM_RISE_C) ──────────────────────────────────────
// Recorded from the temp-sensor callback (self-clocks on the callback's millis(), like the drift
// ring — armed outside the gear pass, per the millis-vs-now convention). Read from the gear pass
// with its cached `now`: a sample recorded after that cache was taken underflows to a huge age and
// is skipped — harmless, the live side of the subtraction is inside_temp_c_ itself.
void FurrionChillCube::arm_ring_record_(float temp_c, uint32_t now) {
  if (arm_ring_last_sample_ != 0 && (now - arm_ring_last_sample_) < APPROACH_ARM_SAMPLE_MS) return;
  arm_ring_at_[arm_ring_head_] = now;
  arm_ring_temp_[arm_ring_head_] = temp_c;
  arm_ring_head_ = (uint8_t)((arm_ring_head_ + 1) % ARM_RING_N);
  if (arm_ring_count_ < ARM_RING_N) arm_ring_count_++;
  arm_ring_last_sample_ = now;
}

void FurrionChillCube::arm_ring_reset_() {
  arm_ring_head_ = 0;
  arm_ring_count_ = 0;
  arm_ring_last_sample_ = 0;
}

// Rise of the current room temp above the trailing-window trough (°C). NAN with no valid history
// (boot / post-sensor-gap) — every caller compares with >=, and NAN comparisons are false, so the
// gate FAILS CLOSED (approach stays unarmed until real history exists). A partial ring is fine: a
// shorter window only makes the gate stricter, and noise cannot fake displacement at any length.
// The age filter also retires stale samples if recording ever stalls (test_mode, sensor quiet).
float FurrionChillCube::arm_rise_c_(uint32_t now) {
  if (isnan(inside_temp_c_)) return NAN;
  float trough = NAN;
  for (uint8_t i = 0; i < arm_ring_count_; i++) {
    if (now - arm_ring_at_[i] > APPROACH_ARM_WINDOW_MS) continue;
    if (isnan(trough) || arm_ring_temp_[i] < trough) trough = arm_ring_temp_[i];
  }
  if (isnan(trough)) return NAN;
  return inside_temp_c_ - trough;
}

// ── HEAT_COOL auto-changeover supervisor (Stephen 2026-09-30) ───────────────────────────────
// Standard auto-changeover structure (single-setpoint AUTO / changeover supervisor): the supervisor
// picks the mode; the mode's own controller runs until the next changeover. Gates, all required:
//   1. wrong side: room past the CURRENT mode's own setpoint by mode_switch_temp_offset_c_ (caller),
//   2. delay: mode_switch_idle_ms_ since the mode went idle (or was latched while OFF) — longer than
//      the heat compressor's 3.5–5 min run-on after gear 0,
//   3. persistence + trend: the wrong-way move is sustained over the FOLLOWING changeover_window_ms_
//      (net ≥ changeover_trend_min_c_, no pullback > TREND_PULLBACK_C) — a run-on overshoot peaks
//      6–12 min after gear 0 and is falling back by the time the window opens (09-27..30 replay: 7/7
//      blocked), while a sun-driven morning rise passes (09-28/29 replay: 12:19 / 12:22 at 68.1 °F),
//   4. no own-mode approach predicted (caller).
// DEEP backstop: once the room is also past the OTHER mode's setpoint by the offset, the trend
// requirement relaxes to "not recovering" (net ≥ −TREND_PULLBACK_C) so a room that plateaus deep on
// the wrong side can never lock the other mode out (the 2026-08-06 CRITICAL behind the old door).
static const uint32_t TREND_SAMPLE_MS = 30000;    // trend ring cadence
static constexpr float TREND_PULLBACK_C = 0.04f;  // ~1 cabin-sensor step (0.06 °F = 0.033 °C)

// Recorded from the temp-sensor callback on its own millis() (armed outside the gear pass — the
// millis-vs-now convention); read from the gear pass with its cached `now`, skipping samples newer
// than that cache (the live inside_temp_c_ covers them).
void FurrionChillCube::trend_ring_record_(float temp_c, uint32_t now) {
  if (trend_ring_last_sample_ != 0 && (now - trend_ring_last_sample_) < TREND_SAMPLE_MS) return;
  trend_ring_at_[trend_ring_head_] = now;
  trend_ring_temp_[trend_ring_head_] = temp_c;
  trend_ring_head_ = (uint8_t)((trend_ring_head_ + 1) % TREND_RING_N);
  if (trend_ring_count_ < TREND_RING_N) trend_ring_count_++;
  trend_ring_last_sample_ = now;
}

void FurrionChillCube::trend_ring_reset_() {
  trend_ring_head_ = 0;
  trend_ring_count_ = 0;
  trend_ring_last_sample_ = 0;
}

// Wrong-way trend over the trailing changeover window, read as a step function (a quiet sensor holds
// its value): baseline = the newest sample at or before the window start; then every in-window sample
// in order; then the live reading. rising = the heat→cool direction. Fails CLOSED without a baseline
// (boot / after a reset) — the mode just keeps idling until real history exists.
bool FurrionChillCube::changeover_trend_ok_(bool rising, bool deep, uint32_t now) {
  if (isnan(inside_temp_c_) || trend_ring_count_ == 0) return false;
  const float s = rising ? 1.0f : -1.0f;   // project every reading onto the wrong-way axis
  const uint32_t w = changeover_window_ms_;
  bool have_base = false;
  float base = 0.0f, extreme = 0.0f, pull = 0.0f;
  for (uint8_t k = 0; k < trend_ring_count_; k++) {
    uint8_t idx = (uint8_t)((trend_ring_head_ + TREND_RING_N - trend_ring_count_ + k) % TREND_RING_N);
    uint32_t age = now - trend_ring_at_[idx];
    if (age > 0x80000000u) break;            // recorded after this pass's cached now (chronological → rest too)
    float v = s * trend_ring_temp_[idx];
    if (age >= w) {                           // at/before the window start → candidate baseline
      base = v;
      extreme = v;
      have_base = true;
      continue;
    }
    if (!have_base) return false;             // ring doesn't reach back to the window start yet
    if (v > extreme) extreme = v;
    if (extreme - v > pull) pull = extreme - v;
  }
  if (!have_base) return false;
  float live = s * inside_temp_c_;
  if (live > extreme) extreme = live;
  if (extreme - live > pull) pull = extreme - live;
  float net = live - base;
  if (deep) return net >= -TREND_PULLBACK_C;
  return net >= changeover_trend_min_c_ && pull <= TREND_PULLBACK_C;
}

// Gates 2 + 3 (+ the deep backstop). `since` = idle_since_ for an idle mode, latched_at_ for a latched
// mode that is still OFF. The trend window must lie entirely AFTER the delay: earliest handover at
// delay + window (20 min at the defaults).
bool FurrionChillCube::changeover_ready_(bool from_heat, float room, float other_target, uint32_t since,
                                         uint32_t now) {
  if (since == 0 || (now - since) < mode_switch_idle_ms_ + changeover_window_ms_) return false;
  bool deep = from_heat ? (room > other_target + mode_switch_temp_offset_c_)
                        : (room < other_target - mode_switch_temp_offset_c_);
  return changeover_trend_ok_(from_heat, deep, now);
}

// Heat mirror: fall of the current room temp below the trailing-window peak. ⚠️ winter-unvalidated.
float FurrionChillCube::arm_fall_c_(uint32_t now) {
  if (isnan(inside_temp_c_)) return NAN;
  float peak = NAN;
  for (uint8_t i = 0; i < arm_ring_count_; i++) {
    if (now - arm_ring_at_[i] > APPROACH_ARM_WINDOW_MS) continue;
    if (isnan(peak) || arm_ring_temp_[i] > peak) peak = arm_ring_temp_[i];
  }
  if (isnan(peak)) return NAN;
  return peak - inside_temp_c_;
}

// Heat landing (2026-11-26) — the stop-side counterpart of the approach (OPTIMUM STOP). Walks the
// gear down while the predicted crossing is inside each gear's lead: a 3-min-old 0.35 C/min rise at
// diff -2.0 (5.7 min) with leads 2.5/4.5/7 min leaves gear 3 for gear 2. The rate the decision sees
// lags the unit's response, so the walk can take two steps in one pass — that is the intent (the
// unit could not have wound down faster anyway). No hold timers on the way down (none on downshifts).
int FurrionChillCube::heat_landing_gear_(int gear, float diff, uint32_t now) {
  if (heat_landing_n_ == 0 || gear < 1) return gear;
  if (kickstart_active_()) return gear;              // OFF-entry clamp owns the wire
  if (!(diff < -ADAPT_DEADBAND_C)) return gear;      // in/above the band: the normal stop owns it
  bool drift_fresh = (last_temp_update_ != 0) && (now - last_temp_update_ <= DRIFT_STALE_MS);
  if (!drift_fresh || !(room_drift_cpm_ > HEAT_LANDING_DRIFT_MIN_CPM)) return gear;
  // Real recovery only (first step): a steady hunt never builds this displacement. NAN fails closed.
  if (!heat_landing_active_ && !(arm_rise_c_(now) >= HEAT_LANDING_ARM_RISE_C)) return gear;
  float ms_to_cross = (-diff) / room_drift_cpm_ * 60000.0f;
  int g = gear;
  while (g >= 1 && ms_to_cross <= (float) heat_landing_lead_(g)) g--;
  return g;
}

// Approach-side predictive re-engagement — standard name: OPTIMUM START (optimal start/stop
// recovery, classic building-automation technique: measure the drift rate, predict time-to-
// setpoint, start the equipment early enough to arrive at equilibrium).
// Fires only from off/idle via the callers below; all gear machinery (off-dwell lockout,
// OFF-entry clamps, HOLD_MS) still applies to the resulting entry. NaN drift (warmup) and NaN
// diff can't reach here true: NaN comparisons are false.
// lead_ms is the entry-state lead (OFF-entry: approach_off_lead_ms_(), ~clamp duration + latency;
// idle: approach_lead_ms_, the comfort lead) — see set_approach_lead_off_ms in the header.
bool FurrionChillCube::approach_predict_cool_(float diff, uint32_t now, uint32_t lead_ms) {
  if (approach_lead_ms_ == 0) return false;  // master enable, regardless of lead_ms
  if (approach_abort_at_ != 0 && (now - approach_abort_at_) < APPROACH_RETRY_MS) return false;
  // Displacement arming gate (incident 2026-08-05): the room must have genuinely traveled before
  // approach is eligible at all — see APPROACH_ARM_RISE_C. NAN rise (no history) fails closed.
  if (!(arm_rise_c_(now) >= APPROACH_ARM_RISE_C)) return false;
  // Fire only from meaningfully BELOW the setpoint: the release boundary lives at the ladder's
  // 1→0 rail, so firing inside the deadband would engage and release in back-to-back passes
  // (a wasted start). Bug-check round-1 finding.
  if (!(diff < -ADAPT_DEADBAND_C)) return false;
  bool drift_fresh = (last_temp_update_ != 0) && (now - last_temp_update_ <= DRIFT_STALE_MS);
  if (!drift_fresh || !(room_drift_cpm_ > APPROACH_DRIFT_MIN_CPM)) return false;
  float minutes_to_cross = (-diff) / room_drift_cpm_;
  return minutes_to_cross * 60000.0f <= (float) lead_ms;
}

// Sign-mirror: room ABOVE the heat setpoint, drifting DOWN toward it. ⚠️ winter-unvalidated.
bool FurrionChillCube::approach_predict_heat_(float diff, uint32_t now, uint32_t lead_ms) {
  if (approach_lead_ms_ == 0) return false;  // master enable, regardless of lead_ms
  if (approach_abort_at_ != 0 && (now - approach_abort_at_) < APPROACH_RETRY_MS) return false;
  // Displacement arming gate — mirror of the cool gate (fall below the windowed peak).
  if (!(arm_fall_c_(now) >= APPROACH_ARM_RISE_C)) return false;
  if (!(diff > ADAPT_DEADBAND_C)) return false;  // mirror of the cool deadband fire-gate
  bool drift_fresh = (last_temp_update_ != 0) && (now - last_temp_update_ <= DRIFT_STALE_MS);
  if (!drift_fresh || !(room_drift_cpm_ < -APPROACH_DRIFT_MIN_CPM)) return false;
  float minutes_to_cross = diff / (-room_drift_cpm_);
  return minutes_to_cross * 60000.0f <= (float) lead_ms;
}

// Crossing preload — one-shot bias floor at approach-hold → ladder handover (see the setter note
// in the header). The cheap special case of the review-mpc-alignment P2 disturbance observer:
// free-rise drift ∝ present load / thermal mass, and equilibrium bias is the same load in ladder
// units, so needed_bias ≈ k_d × drift with the mass cancelling (k_d ≈ 20 min, ±15% across four
// regimes; the 0.75 derate is folded into crossing_preload_kd_). The drift is the ENGAGEMENT
// snapshot (approach_entry_drift_cpm_) — the trailing 3-min slope of the compressor-free rise
// just before the maneuver, the cleanest available load signal (Stephen 2026-08-14; the prior
// handover-pass sample read ~0 whenever the clamp blast arrested the rise — total suppression,
// floor no-op'd in the first live payoff case). approach_predict_* validated the drift fresh and
// demand-directed at the moment the snapshot was taken; the cap bounds any door-transient spike.
// The hold freezes the integral, so bias here is exactly the retained value the hold entered with.
// Returns the bias delta applied (0 on no-op) so the call site can patch its cached eff_diff —
// eff was computed at the top of the pass, before the hold released, and the handover pass is
// the "single decision point"; without the patch the decision runs on the pre-floor bias and a
// spurious 1→0 stop there costs a compressor cycle + the 0→1 dwell gate (bug-check 2026-08-10).
float FurrionChillCube::apply_crossing_preload_(bool is_heat, uint32_t now, bool freeze_intact) {
  float snap = approach_entry_drift_cpm_;
  uint32_t snap_at = approach_entry_drift_at_;
  approach_entry_drift_cpm_ = NAN;  // one-shot: consumed at this handover regardless of outcome
  approach_entry_drift_at_ = 0;
  if (!adaptive_enable_ || crossing_preload_kd_ <= 0.0f) return 0.0f;
  if (isnan(snap) || snap_at == 0) return 0.0f;
  // Age bound (bug-check round 1; lead corrected round 2): an idle-fired hold can legally run to
  // its 3×-lead hard cap (~45 min at the 15-min lead) before the band release — a snapshot that
  // old is a stale load estimate. Bound on the LARGER of the two leads (an OFF-fired hold engages
  // on approach_lead_off, which a config may set above the idle lead; the ~305 s clamp ride is
  // comfortably inside 2× either lead in any sane config). 64-bit math so an absurd configured
  // lead cannot wrap the doubling.
  uint32_t bound_lead = (approach_lead_off_ms_ > approach_lead_ms_) ? approach_lead_off_ms_
                                                                    : approach_lead_ms_;
  if ((uint64_t)(now - snap_at) > 2ULL * (uint64_t) bound_lead) return 0.0f;
  // Demand-direction drift: cool = room rising toward the cool SP; heat = falling toward heat SP.
  float toward = is_heat ? -snap : snap;
  if (!(toward > 0.0f)) return 0.0f;
  if (toward > CROSSING_PRELOAD_DRIFT_CAP_CPM) toward = CROSSING_PRELOAD_DRIFT_CAP_CPM;
  float floor_b = crossing_preload_kd_ * toward;
  if (floor_b > ADAPT_BIAS_C_MAX) floor_b = ADAPT_BIAS_C_MAX;
  float &bias = is_heat ? bias_h_ : bias_c_;
  // Freeze-intact suppression (bug-check round 2; log placed AFTER the viability gates round 3
  // so it never claims the freeze blocked a floor that was stale/wrong-direction anyway): the
  // floor's charter is the DRAINED-bias entry (long park, unwound morning). A handover that
  // found the raise freeze armed carries the bias the freeze preserved — a direct measurement
  // of this load — and the cap-clipped estimator must not overwrite it via max(). Consume the
  // snapshot, skip the floor. (Residual accepted: a clamp landing 1+ pass AFTER the crossing
  // release sees freeze_intact=false and floors the still-intact bias — worst case
  // kd × cap − preserved ≈ 1.7 over a barely-armed 0.1 bias, ~0.3 in the 1.5 payoff shape;
  // self-corrects via the post-release e<0/e>0 integration.)
  if (freeze_intact) {
    ESP_LOGI(TAG, "Crossing preload (%s): floor %.2f skipped — freeze-preserved bias %.2f is the trusted measurement",
             is_heat ? "heat" : "cool", floor_b, bias);
    return 0.0f;
  }
  if (floor_b <= bias) return 0.0f;
  float delta = floor_b - bias;
  ESP_LOGI(TAG, "Crossing preload (%s): entry drift %.3f C/min -> bias %.2f -> %.2f",
           is_heat ? "heat" : "cool", toward, bias, floor_b);
  bias = floor_b;
  return delta;
}

// HEATING mode pass. Returns true if it took an early (NaN-target) hold-return.
bool FurrionChillCube::run_heat_mode_(float room, uint32_t now, bool user_input, bool from_test,
                                     float &gear_diff) {
  // The cool-mode adaptive bias is meaningless in heat; clear it here (not just in the
  // post-dispatch !do_cool clear) so it's cleared even if this pass early-returns on a NaN
  // heat target — guaranteeing a later heat→cool switch always starts from bias_c_ = 0.
  bias_c_ = 0.0f;
  last_committed_cool_target_c_ = NAN;  // cool SP-transition state dies with its bias
  raise_freeze_c_at_ = 0;
  approach_hold_cool_ = false;

  uint32_t time_in_gear = time_in_gear_(now);
  auto can_upshift_to = [&](int target_gear) -> bool {
    return user_input || (time_in_gear >= HOLD_MS[target_gear]);
  };

  // Cool→Heat MUST route through a real OFF held for the off-dwell — same rationale as
  // run_cool_mode_ (compressor safety + vane OFF→ON anchor). Catches a DIRECT switch while
  // the unit is still actively COOLing; the natural HEAT_COOL handoff already turned it OFF.
  // Also a shed that held a COOL unit in fan-only and now resumes into heat (mirror of the cool pass).
  if (active_ir_mode_ == climate::CLIMATE_MODE_COOL ||
      (active_ir_mode_ == climate::CLIMATE_MODE_FAN_ONLY && shed_fan_only_ && !shed_resume_heat_)) {
    ESP_LOGI(TAG, "Cool→Heat: force OFF + %lus dwell before heating",
             (unsigned long)(mode_switch_off_ms_ / 1000));
    force_off_for_mode_switch_(now);
    return true;  // hold; heat re-engages from -1 after the dwell (OFF→ON homes the vane)
  }
  // Defensive: clear a stale cool gear (unit already OFF via the natural path) — and a COOL maneuver
  // still pending with it (mirror of the cool pass; bug-check R4).
  if (cool_gear_ != -1) {
    cool_gear_ = -1;
    if (cool_gear_sensor_) cool_gear_sensor_->publish_state(-1);
  }
  if (maneuver_phase_ != ManeuverPhase::IDLE && !maneuver_is_heat_) {
    maneuver_phase_ = ManeuverPhase::IDLE;
    maneuver_start_ = 0;
    ESP_LOGI(TAG, "Maneuver (cool) dropped — heat pass active");
  }

  // Pinned ladder trips (start/stop/idle). Grid trips (gear n↔n+1) are read directly from
  // heat_up_[]/heat_dn_[] (built from spacing in build_ladders_()) by the generalized selection below.
  const float H_UP_01 = heat_start_, H_DN_10 = heat_stop_, H_IDLE = heat_idle_;

  update_furrion_setpoint_(true);
  float target = get_heat_target_();
  if (isnan(target)) {
    ESP_LOGW(TAG, "Heat target NaN — holding gear/CS");
    user_changed_ = user_input;  // don't consume a user event during a NaN hold
    resume_from_test_ = from_test;  // ditto: preserve the test-exit re-pick across the hold
    publish_debug_state_(NAN);
    return true;
  }
  float diff = room - target;
  gear_diff = diff;  // debug always reports REAL (unbiased) diff
  // HEAT_COOL auto-changeover supervisor inputs (see changeover_ready_). Cool is always available in
  // HEAT_COOL; a NaN cool target degrades to the pure-HEAT behavior.
  float co_other = get_cool_target_();
  bool auto_co = (this->mode == climate::CLIMATE_MODE_HEAT_COOL) && !isnan(co_other);
  bool changeover_this_pass = false;

  // Setpoint-transition detector — SIGN-MIRROR of the cool one (see run_cool_mode_ for the full
  // rationale + accepted edges). Heat demand rises on a setpoint RAISE: preload bias_h_ with a
  // fraction (heat_sp_preload_factor_, own knob since 2026-11-17) of the raise, gated on real heating demand (room below the NEW target by more than
  // the deadband). A demand-removing DROP freezes the bias until the crossing (see below).
  // ⚠️ WINTER-UNVALIDATED like the rest of the heat adaptive path — structurally symmetric only.
  if (!setpoint_pending_ && !is_script_mode()) {   // script: bias frozen → no preload / raise freeze
    if (isnan(last_committed_heat_target_c_)) {
      last_committed_heat_target_c_ = target;
    } else if (target != last_committed_heat_target_c_) {
      float delta_c = target - last_committed_heat_target_c_;
      last_committed_heat_target_c_ = target;
      if (delta_c > 0.0f && adaptive_enable_ && heat_sp_preload_factor_ > 0.0f &&
          diff < -ADAPT_DEADBAND_C) {
        float preload = heat_sp_preload_factor_ * delta_c;
        bias_h_ += preload;
        if (bias_h_ > ADAPT_BIAS_C_MAX) bias_h_ = ADAPT_BIAS_C_MAX;
        if (bias_h_ < -ADAPT_BIAS_C_MAX) bias_h_ = -ADAPT_BIAS_C_MAX;
        ESP_LOGI(TAG, "Heat SP raise %.2fC: bias preloaded +%.2f -> %.2fC", delta_c, preload, bias_h_);
      } else if (delta_c < 0.0f && adaptive_enable_ && diff > ADAPT_DEADBAND_C &&
                 (bias_h_ > NATURAL_OFF_BIAS_EPS_C || raise_freeze_h_at_ != 0)) {
        // Demand-REMOVING heat SP drop (room now above the new target): freeze the retained heat
        // bias until the room falls back to the band — sign-mirror of the cool raise freeze
        // (Stephen 2026-08-14). Positive-bias arm gate + first-arm time kept on re-drops (see
        // the cool site). ⚠️ winter-unvalidated.
        // Expired-but-unreleased freeze settled inline — mirror of the cool site (rounds 3-5):
        // stale bias discarded, no re-arm over the zeroed value.
        if (raise_freeze_h_at_ != 0 && (now - raise_freeze_h_at_) >= RAISE_FREEZE_MAX_MS) {
          ESP_LOGI(TAG, "Heat SP drop %.2fC at expired freeze — stale bias %.2f discarded",
                   -delta_c, bias_h_);
          bias_h_ = 0.0f;
          raise_freeze_h_at_ = 0;
        } else if (raise_freeze_h_at_ == 0) {
          raise_freeze_h_at_ = (now != 0) ? now : 1;
          ESP_LOGI(TAG, "Heat SP drop %.2fC: bias %.2f frozen until crossing (cap %lu min)",
                   -delta_c, bias_h_, (unsigned long)(RAISE_FREEZE_MAX_MS / 60000UL));
        } else {
          ESP_LOGI(TAG, "Heat SP drop %.2fC: freeze already armed %lu min ago — horizon unchanged",
                   -delta_c, (unsigned long)((now - raise_freeze_h_at_) / 60000UL));
        }
      }
    }
  }

  // Phase 2 adaptive (heat): advance the integral and get the effective diff for the active-gear
  // switch cases, the 0→1 re-engage and the 1→0 stop (all eff since 2026-09-30, mirror of cool).
  // Idle/mode-switch decisions stay on real diff. Called every heat pass so the integral advances/decays.
  float eff_diff, up_diff;
  if (is_script_mode()) {
    // Gear-script: heat integral FROZEN (mirror of the cool block).
    heat_adaptive_last_advance_ = now;
    eff_diff = diff;
    up_diff = diff;
  } else {
    eff_diff = adaptive_heat_eff_diff_(diff, now, time_in_gear);
    // Upshift comparisons use the rate-gated diff (bias removed while the room isn't cooling).
    up_diff = heat_eff_up_diff_;
  }
  int gear = heat_gear_;
  int new_gear = gear;

  bool approach_engaged_this_pass = false;  // set by the two engagement sites below

  if (is_script_mode()) {
    // Gear-script mode: scripted gear replaces the LOGIC ladder (see run_cool_mode_).
    new_gear = script_gear_pick_(true, gear, now);
  } else {
    // Approach-hold maintenance — sign-mirror of the cool block (see run_cool_mode_ for the full
    // rationale; ⚠️ winter-unvalidated). Release = the heat ladder's own gear-1 band.
    if (approach_hold_heat_ && approach_hold_from_off_) {
      // Atomic clamp commitment — sign-mirror of the cool block (see run_cool_mode_ for the full
      // rationale; ⚠️ winter-unvalidated): an OFF-fired heat approach rides its full OFF-entry clamp,
      // then releases without a retry cooldown on the next pass as the single decision point.
      if (!kickstart_active_()) {
        approach_hold_heat_ = false;
        approach_hold_from_off_ = false;
        ESP_LOGI(TAG, "Approach (heat): OFF-entry clamp complete — handing off to ladder");
        // Handover preload from the engagement drift snapshot — mirror of the cool site (same-pass
        // eff patch; heat eff = real − bias_h_, so a raised bias_h_ LOWERS eff_diff). Handover
        // releases an armed freeze; full-bias patch while it was frozen. ⚠️ winter-unvalidated.
        {
          bool was_frozen = (raise_freeze_h_at_ != 0);
          if (was_frozen) {
            raise_freeze_h_at_ = 0;
            ESP_LOGI(TAG, "Raise freeze (heat): released at approach handover — bias %.2f live", bias_h_);
          }
          float pd = apply_crossing_preload_(true, now, was_frozen);
          eff_diff -= was_frozen ? bias_h_ : pd;
        }
      }
    } else if (approach_hold_heat_) {
      bool drift_fresh = (last_temp_update_ != 0) && (now - last_temp_update_ <= DRIFT_STALE_MS);
      float mins = (room_drift_cpm_ < 0.0f) ? diff / (-room_drift_cpm_) : 1e9f;
      if (eff_diff <= H_DN_10) {
        // Release at the heat ladder's OWN gear-1 hold boundary — eff-based like the heat 1→0 rail
        // since 2026-09-30 (mirror of cool): the handover lands where the ladder keeps gear 1 running,
        // no release-pass downshift.
        approach_hold_heat_ = false;
        ESP_LOGI(TAG, "Approach (heat): reached ladder band — hold released, ladder takes over");
        // Handover preload from the engagement drift snapshot — mirror of the cool band-release
        // site (heat's band release is real-diff, so the freeze's crossing release always fires
        // first and the was_frozen leg is defensive only). ⚠️ winter-unvalidated.
        {
          bool was_frozen = (raise_freeze_h_at_ != 0);
          if (was_frozen) {
            raise_freeze_h_at_ = 0;
            ESP_LOGI(TAG, "Raise freeze (heat): released at approach handover — bias %.2f live", bias_h_);
          }
          float pd = apply_crossing_preload_(true, now, was_frozen);
          eff_diff -= was_frozen ? bias_h_ : pd;
        }
      } else if (!drift_fresh || !(room_drift_cpm_ < 0.0f) ||
                 mins * 60000.0f > 2.0f * (float) approach_lead_ms_ ||
                 (now - approach_started_at_) / 3 >= approach_lead_ms_) {
        approach_hold_heat_ = false;
        approach_abort_at_ = (now != 0) ? now : 1;  // 0 is the "no cooldown" sentinel
        ESP_LOGI(TAG, "Approach (heat): aborted (drift died/receded or hold cap) — standing down");
      }
    }

    // Heat landing maintenance (2026-11-26) — release before this pass's selection, so a released
    // landing hands the ladder its normal upshift / re-engage paths in the same pass.
    if (heat_landing_active_) {
      bool drift_fresh = (last_temp_update_ != 0) && (now - last_temp_update_ <= DRIFT_STALE_MS);
      const char *why = nullptr;
      if (gear < 0) why = "unit off";
      else if (user_input) why = "user change";
      else if (!(diff < -ADAPT_DEADBAND_C)) why = "reached the setpoint band";
      else if (!drift_fresh || !(room_drift_cpm_ > HEAT_LANDING_STALL_CPM)) why = "rise stalled short of the setpoint";
      else if ((now - heat_landing_at_) >= HEAT_LANDING_MAX_MS) why = "time cap";
      if (why != nullptr) {
        heat_landing_active_ = false;
        ESP_LOGI(TAG, "Landing (heat): released — %s (diff %.2f, drift %.3f C/min)", why, diff, room_drift_cpm_);
      }
    }

    // Generalized N-gear selection (sign-mirror of cool: diff negative = cold = higher heat gear).
    // M = highest configured heat gear. Grid trips come from heat_up_[]/heat_dn_[]; the 0↔1 boundary +
    // idle are the pinned H_UP_01/H_DN_10/H_IDLE.
    int M = heat_max_gear_;
    auto entry_thresh = [&](int g) -> float { return (g <= 1) ? H_UP_01 : heat_up_[g - 1]; };
    // Highest gear whose from-below (colder) entry threshold `d` clears (0 = none).
    auto pick_from_below = [&](float d) -> int {
      for (int g = M; g >= 1; g--) if (d < entry_thresh(g)) return g;
      return 0;
    };

    // Selection basis — sign-mirror of the cool block (see the cool basis note for the full
    // rationale: positive live bias only, demand-gated, ff/handover-patch/frozen-bias excluded,
    // negative bias floors at the static ladder). For heat, demand = room BELOW the band and the
    // bias SUBTRACTS (more negative = more heat). The demand gate also keeps user-event picks at/above
    // SP−deadband on the real diff, so bias_h_ cannot position gear 1 past the real stop on a user
    // event (bug-check 2026-08-15; identical to the cool basis).
    float pick_bias = (adaptive_enable_ && raise_freeze_h_at_ == 0) ? fmaxf(0.0f, bias_h_) : 0.0f;
    float pick_basis = (diff < -ADAPT_DEADBAND_C) ? (diff - pick_bias) : diff;
    float sel_basis = from_test ? eff_diff : pick_basis;

    if (gear == -1 || user_input) {
      // Fresh start from -1 requires the 1-min off lockout (hardware wind-down); no bypass.
      bool off_long_enough = (off_since_ == 0) || (now - off_since_ >= mode_switch_off_ms_);
      if (gear == -1 && !off_long_enough) {
        new_gear = -1;  // still in 1-min wind-down period
      } else if (user_input && gear >= 0 && gear_in_band_heat_(gear, sel_basis)) {
        // User event but the current gear is still valid for the selection basis — preserve
        // hunting state. Sign-mirror of cool. ⚠️ winter-unvalidated.
        new_gear = gear;
      } else {
        // From -1: floor at the derived cold-start floor (heat default 1 → no-op); never gear 0.
        // Positive-bias-aware pick on sel_basis (2026-08-15, sign-mirror of cool — see the cool
        // basis note for what is deliberately excluded). ⚠️ winter-unvalidated.
        int picked = pick_from_below(sel_basis);
        // OFF-entry rules — mirror of cool (2026-09-04): any active gear, quirk row applied if the
        // YAML has one, else bare; never idle directly from OFF. ⚠️ winter-unvalidated.
        if (picked >= 1) {
          new_gear = picked;
          if (gear == -1 && new_gear < heat_cold_start_floor_) new_gear = heat_cold_start_floor_;
        } else if (gear == -1 && approach_predict_heat_(diff, now, approach_off_lead_ms_())) {
          // Approach-side early engagement from OFF — through the normal heat OFF→1 clamp (mirror
          // of cool: kickstart quirks are REQUIRED for all OFF entries; see the cool comment).
          // OFF-entry lead is shared with cool (the heat OFF→1 clamp is also ~305s).
          new_gear = heat_cold_start_floor_;
          approach_hold_heat_ = true;
          approach_hold_from_off_ = true;   // atomic clamp commitment — see hold maintenance
          approach_engaged_this_pass = true;
          approach_started_at_ = now;
          // Snapshot the free-fall drift for the handover preload (mirror of cool; the clamp will
          // suppress the live value from here). ⚠️ winter-unvalidated.
          approach_entry_drift_cpm_ = room_drift_cpm_;
          approach_entry_drift_at_ = (now != 0) ? now : 1;
          ESP_LOGI(TAG, "Approach (heat): crossing predicted within lead — gear-%d engagement via clamp",
                   new_gear);
        } else if (gear == -1) {
          new_gear = -1;                               // stays off
          // Latched by a changeover but never engaged: the same supervisor can hand the latch back
          // (no frames — the unit is already OFF). `since` = the latch time.
          if (auto_co && latched_mode_ == MODE_HEAT && diff > mode_switch_temp_offset_c_ &&
              changeover_ready_(true, room, co_other, latched_at_, now)) {
            changeover_this_pass = true;
            latched_mode_ = MODE_COOL;
            latched_at_ = (now != 0) ? now : 1;
            ESP_LOGI(TAG, "Changeover HEAT→COOL (latched, unit OFF): room %.2f, sustained rise — cool latched", room);
          }
        } else if (user_input && diff > USER_TAP_OFF_MIN_PAST_C) {
          new_gear = -1;   // user tap FAR past setpoint → off (mirror; ⚠️ winter-unvalidated)
        } else {
          new_gear = 0;
        }
      }
    } else {
      if (gear == 0) {
        // First compute post-restore: jump straight to the correct gear (skip the HOLD_MS ladder).
        // Positive-bias-aware via pick_basis (2026-08-15, sign-mirror of cool: demand-gated, so a
        // restored idle at/above SP−deadband stays a no-op). ⚠️ winter-unvalidated.
        if (last_gear_change_ == 0) {
          new_gear = pick_from_below(pick_basis);
        } else if (can_upshift_to(1) && eff_diff < H_UP_01 && !heat_landing_active_) {
          // (Not during a heat landing: the early stop leaves the room below the start pin on purpose.)
          // Re-engage 0→1 on eff_diff (real − bias_h_), not real diff — mirror of cool iter-1 #2
          // (2026-07-20): the integral shifts the WHOLE heat ladder together, start pin included, so a
          // cold-night bias raises the cycle's floor instead of inverting gear 1's band. The 0→-1
          // off-decision below stays on REAL diff (failover / don't heat above SP on a stale bias).
          new_gear = 1;
        } else if (can_upshift_to(1) && approach_predict_heat_(diff, now, approach_lead_ms_)) {
          // Approach-side early engagement from idle (mirror of cool; idle quirk not bypassed).
          new_gear = 1;
          approach_hold_heat_ = true;
          approach_hold_from_off_ = false;  // idle-fired hold — normal 4-exit maintenance
          approach_engaged_this_pass = true;
          approach_started_at_ = now;
          // Snapshot the free-fall drift for the handover preload (mirror of cool idle site).
          approach_entry_drift_cpm_ = room_drift_cpm_;
          approach_entry_drift_at_ = (now != 0) ? now : 1;
          ESP_LOGI(TAG, "Approach (heat): crossing predicted within lead — early gear-1 from idle");
        }
        // 0→-1 gate (natural path only — user_input handled above). A predicted approach suppresses
        // the natural full-off (mirror of cool); imm_off is NOT suppressible.
        bool imm_off = !boot_ready_;
        bool idle_enough = (idle_since_ > 0) && (now - idle_since_ >= mode_switch_idle_ms_);
        bool event_ok = (last_mode_event_at_ == 0) || (now - last_mode_event_at_ >= mode_switch_event_ms_);
        bool past_setpoint = diff > mode_switch_temp_offset_c_;
        bool approach = approach_predict_heat_(diff, now, approach_lead_ms_);
        // Natural-off gate — sign-mirror of the cool block (see run_cool_mode_ + incident
        // 2026-08-05 + NATURAL_OFF_BIAS_EPS_C): heat full-off waits for the heat integral to be
        // unwound (no drift leg — Stephen 2026-08-06). Frozen heat bias counts as unwound.
        // HEAT_COOL (Stephen 2026-09-30): natural-off only OUTSIDE the interference zone — the room at
        // least the offset short of the cool target (storage 60/76: off anywhere 61..75 °F). Inside the
        // zone (67/69, same SP) heat idles indefinitely: an OFF there costs a clamped cold start, and
        // the only road out is the auto-changeover below.
        bool bias_unwound = bias_h_ <= NATURAL_OFF_BIAS_EPS_C || raise_freeze_h_at_ != 0;
        bool outside_zone = !auto_co || (room <= co_other - mode_switch_temp_offset_c_);
        bool natural_off = idle_enough && event_ok && past_setpoint && bias_unwound && outside_zone &&
                           !approach;
        // Auto-changeover heat → cool (replaces the old handoff door at cool target − offset, which
        // fired on the heat run-on carry every mild evening 09-27..30 with no bias requirement — the
        // sustained-trend gate now does that job and still covers the shoulder-morning sun ramp).
        bool changeover = auto_co && event_ok && past_setpoint && !approach &&
                          changeover_ready_(true, room, co_other, idle_since_, now);
        if (diff > H_IDLE) {
          if (imm_off) {
            new_gear = -1;
          } else if (changeover) {
            new_gear = -1;
            changeover_this_pass = true;
            latched_mode_ = MODE_COOL;
            latched_at_ = (now != 0) ? now : 1;
            ESP_LOGI(TAG, "Changeover HEAT→COOL: room %.2f diff %+.2f, sustained rise — heat OFF, cool latched",
                     room, diff);
          } else if (natural_off) {
            new_gear = -1;
          }
        }
      } else {
        // Active gears 1..M: upshift on the rate-gated up_diff (colder crosses heat_up_[gear]);
        // every downshift, the 1→0 stop included, on eff_diff. Downshift trip = heat_stop_ (gear 1)
        // else heat_dn_[gear-1].
        if (gear < M && can_upshift_to(gear + 1) && up_diff < heat_up_[gear] && !heat_landing_active_ &&
            !(approach_hold_heat_ &&
              (gear == 1 || (approach_hold_from_off_ && gear == heat_cold_start_floor_)))) {
          // Upshift suppressed during a hold — sign-mirror of the cool pin (see run_cool_mode_).
          new_gear = gear + 1;
        } else {
          float dn = (gear == 1) ? H_DN_10 : heat_dn_[gear - 1];
          // 1→0 STOP on eff_diff since 2026-09-30 (mirror of cool): the integral centers the whole
          // ladder, stop included. Was REAL diff, pinned against the heat→cool pong (2026-04-13: the
          // ~0.85°F post-stop run-on carry had to land short of the HEAT_COOL door at cool target −
          // 1°F). The door is gone: the auto-changeover supervisor (changeover_ready_) needs a
          // wrong-way trend sustained for a window that opens after the run-on has peaked, so a
          // bias-lifted carry can't trigger a heat→cool pong.
          // The approach hold pins gear 1 above SP; the hold-maintenance block owns its exits.
          if (eff_diff > dn &&
              !(approach_hold_heat_ &&
                (gear == 1 || (approach_hold_from_off_ && gear == heat_cold_start_floor_))))
            new_gear = gear - 1;
        }
        // Heat landing (2026-11-26): on a fast rise, step down by predicted time-to-crossing so the
        // unit's slow wind-down finishes by the setpoint. Only ever lowers this pass's pick.
        if (!approach_hold_heat_) {
          int land = heat_landing_gear_(gear, diff, now);
          if (land < new_gear) {
            if (!heat_landing_active_) {
              heat_landing_active_ = true;
              heat_landing_at_ = (now != 0) ? now : 1;
            }
            ESP_LOGI(TAG, "Landing (heat): crossing in %.1f min (diff %.2f, drift %.3f C/min) — gear %d -> %d",
                     (-diff) / room_drift_cpm_, diff, room_drift_cpm_, gear, land);
            new_gear = land;
          }
        }
      }
    }

  }  // end production logic ladder (heat)

  // User re-evaluation handover (see apply_user_reeval_): overrides this pass's ladder pick. Same shape as
  // the supervisor's changeover — heat OFF, cool latched (arbitration routes the next pass to cool, which
  // starts once the off lockout has run) — minus its idle / trend / event gates.
  if (reeval_handover_ == MODE_COOL && !is_script_mode() && auto_co && gear >= 0) {
    new_gear = -1;
    changeover_this_pass = true;
    latched_mode_ = MODE_COOL;
    latched_at_ = (now != 0) ? now : 1;
    approach_engaged_this_pass = false;   // an approach fired this pass is void — the cleanup below releases it
    ESP_LOGI(TAG, "Changeover HEAT→COOL (user change): room %.2f — heat OFF, cool latched", room);
  }

  // Track idle_since
  if (new_gear == 0 && gear != 0) {
    idle_since_ = now;
  } else if (new_gear != 0) {
    idle_since_ = 0;
  }

  // Track off_since_ for the 1-min off lockout
  if (new_gear == -1 && gear != -1) {
    off_since_ = now;
  }

  // HEAT_COOL latch bookkeeping: engaging (gear pins arbitration now) or any non-changeover OFF
  // (natural / user tap / boot) drops the latch → arbitration by setpoint as before.
  if (new_gear != gear && !changeover_this_pass &&
      ((gear == -1 && new_gear >= 0) || new_gear == -1)) {
    clear_mode_latch_();
  }

  // Publish gear and compressor on change
  if (new_gear != gear) {
    heat_gear_ = new_gear;
    last_gear_change_ = now;
    if (heat_gear_sensor_) heat_gear_sensor_->publish_state(new_gear);
    if (new_gear >= 1) last_active_mode_ = MODE_HEAT;
    if (compressor_output_sensor_)
      compressor_output_sensor_->publish_state(gear_output_pct(new_gear, heat_max_gear_));
    ESP_LOGI(TAG, "HEAT %d -> %d (room=%.2f target=%.2f diff=%.2f)",
             gear, new_gear, room, target, diff);
  }

  // CS + maneuver (quirk) logic — unified. A matching quirk (including the OFF→gear-1 clamped start,
  // from_gear == -1) runs the maneuver engine; otherwise set the gear CS directly. OFF→2+ has no
  // quirk by default → direct start. Any OFF→gear (gear == -1) is a fresh-start → stamp last_mode_event.
  // Selection-exit cleanup — mirror of the cool block (see run_cool_mode_).
  if (approach_hold_heat_ && !approach_engaged_this_pass && new_gear != 1 &&
      !(approach_hold_from_off_ && new_gear == heat_cold_start_floor_)) {
    // (mirror of the cool cleanup: floor exemption gated on the atomic flag)
    approach_hold_heat_ = false;
    approach_hold_from_off_ = false;
    ESP_LOGI(TAG, "Approach (heat): selection moved gear to %d — hold released", new_gear);
  }

  if (new_gear >= 0) {
    int cs = compute_gear_cs_(true, new_gear);
    if (!kickstart_active_()) {
      if (gear == -1) last_mode_event_at_ = now;
      const QuirkDef *q = find_quirk_(true, gear, new_gear);
      if (q != nullptr) {
        start_maneuver_(q, now);
      } else {
        apply_gear_frames_(cs, now);   // CS and/or per-gear fan, ordered by the fan direction; no-op if neither changed
      }
    }
  }

  // HVAC on/off
  if (new_gear >= 0 && active_ir_mode_ != climate::CLIMATE_MODE_HEAT && !kickstart_active_()) {
    set_active_ir_mode_(climate::CLIMATE_MODE_HEAT);
    transmit_mode_with_cs_();
  }
  if (new_gear == -1 && active_ir_mode_ != climate::CLIMATE_MODE_OFF) {
    set_active_ir_mode_(climate::CLIMATE_MODE_OFF);
    transmit_mode_command_();
    if (kickstart_active_()) end_maneuver_(now);
  } else if (new_gear <= 0 && maneuver_phase_ == ManeuverPhase::PRE_CS) {
    // OFF or IDLE decided while an OFF→gear start is still in its 500 ms PRE_CS lead (unit not yet
    // on): drop the pending mode-on instead of letting advance_maneuver_ turn the unit on against this
    // pass (pre-existing hole; reachable via two rapid gear-script writes — bug-check R1/R3). A pass
    // that landed on idle here is really "stay OFF": the unit never came on and OFF never enters idle.
    maneuver_phase_ = ManeuverPhase::IDLE;
    maneuver_start_ = 0;
    if (new_gear == 0) {
      heat_gear_ = -1;
      idle_since_ = 0;
      if (heat_gear_sensor_) heat_gear_sensor_->publish_state(-1);
    }
    ESP_LOGI(TAG, "Maneuver PRE_CS dropped — pass decided %s (unit stays OFF)", new_gear == 0 ? "idle" : "OFF");
  }

  // Test/script exit (item 7, Stephen 2026-09-05): the unit has been driven by the harness/script, so once
  // the production pick has landed, re-command it in full — CS→Main→CS for the evaluated gear, exactly as
  // a setpoint change would — unless this pass already sent a bracket (HVAC-on / SP change) or a maneuver
  // owns the wire (its own frames are authoritative; the bracket would carry the via CS).
  if (resync_on_resume_) {
    if (active_ir_mode_ != climate::CLIMATE_MODE_OFF && !kickstart_active_() && !bracket_sent_this_pass_) {
      transmit_mode_with_cs_();
      ESP_LOGI(TAG, "Resume from test/script: full CS/Main/CS re-command for heat gear %d", new_gear);
    }
    resync_on_resume_ = false;
  }

  // Apply a per-gear commanded fan (heat gears carry none by default → no-op).
  maybe_apply_gear_fan_(now);

  update_action_();
  return false;
}

// COOLING mode pass. Returns true if it took an early (NaN-target) hold-return.
bool FurrionChillCube::run_cool_mode_(float room, uint32_t now, bool user_input, bool from_test,
                                     float &gear_diff) {
  uint32_t time_in_gear = time_in_gear_(now);
  auto can_upshift_to = [&](int target_gear) -> bool {
    return user_input || (time_in_gear >= HOLD_MS[target_gear]);
  };

  // Heat→Cool MUST route through a real OFF held for the off-dwell: compressor safety
  // AND the vane's known OFF→ON re-home anchor. This catches a DIRECT switch — the unit
  // still actively HEATing when COOL is selected (user flip, or sync_mode handoff). The
  // natural HEAT_COOL drift already turns the unit OFF via the heat 0→-1 path, so by the
  // time it reaches here active_ir_mode_ is already OFF and this is skipped.
  // Also a shed that held a HEAT unit in fan-only and now resumes into cool: the vane needs the OFF→ON
  // re-home for the cool position (fan-only is not known to re-home it).
  if (active_ir_mode_ == climate::CLIMATE_MODE_HEAT ||
      (active_ir_mode_ == climate::CLIMATE_MODE_FAN_ONLY && shed_fan_only_ && shed_resume_heat_)) {
    ESP_LOGI(TAG, "Heat→Cool: force OFF + %lus dwell before cooling",
             (unsigned long)(mode_switch_off_ms_ / 1000));
    force_off_for_mode_switch_(now);
    return true;  // hold; cool re-engages from -1 after the dwell (OFF→ON homes the vane)
  }
  // Defensive: clear a stale heat gear (unit already OFF via the natural path) — and a HEAT maneuver
  // still pending with it (a heat OFF→1 PRE_CS whose lead outlived a NaN grace / outdoor lockout would
  // otherwise wake the unit in HEAT from loop step 3 while this pass runs cool — bug-check R4).
  if (heat_gear_ != -1) {
    heat_gear_ = -1;
    if (heat_gear_sensor_) heat_gear_sensor_->publish_state(-1);
  }
  if (maneuver_phase_ != ManeuverPhase::IDLE && maneuver_is_heat_) {
    maneuver_phase_ = ManeuverPhase::IDLE;
    maneuver_start_ = 0;
    ESP_LOGI(TAG, "Maneuver (heat) dropped — cool pass active");
  }
  // Cool pass: heat is not the active mode → drop its integral so a later cool→heat switch starts
  // from bias_h_ = 0 (mirror of the bias_c_ = 0 at the top of run_heat_mode_).
  bias_h_ = 0.0f;
  last_committed_heat_target_c_ = NAN;  // heat SP-transition state dies with its bias
  raise_freeze_h_at_ = 0;
  approach_hold_heat_ = false;
  heat_landing_active_ = false;

  // Pinned ladder trips (start/stop/idle). The grid trips (gear n↔n+1) are read directly from
  // cool_up_[]/cool_dn_[] (built from spacing in build_ladders_()) by the generalized selection below.
  const float C_UP_01 = cool_start_, C_DN_10 = cool_stop_, C_IDLE = cool_idle_;

  update_furrion_setpoint_(false);
  float target = get_cool_target_();
  if (isnan(target)) {
    ESP_LOGW(TAG, "Cool target NaN — holding gear/CS");
    user_changed_ = user_input;  // don't consume a user event during a NaN hold
    resume_from_test_ = from_test;  // ditto: preserve the test-exit re-pick across the hold
    publish_debug_state_(NAN);
    return true;
  }
  float diff = room - target;
  gear_diff = diff;  // debug always reports REAL (unbiased) diff
  // HEAT_COOL auto-changeover supervisor inputs (see changeover_ready_). Heat must be able to run: an
  // outdoor lockout or a NaN heat target degrades to the pure-COOL behavior (cool can never idle
  // forever waiting for a mode that can't engage).
  float co_other = get_heat_target_();
  bool auto_co = (this->mode == climate::CLIMATE_MODE_HEAT_COOL) && !heater_locked_out_ && !isnan(co_other);
  bool changeover_this_pass = false;

  // Setpoint-transition detector — standard name: REFERENCE FEEDFORWARD (two-degree-of-freedom
  // control / setpoint weighting; Åström & Hägglund). Compare the
  // COMMITTED target against the last committed one; skip while a debounce is in flight so a
  // mid-scroll intermediate never preloads (the settled pass then sees the full delta once).
  // A NAN baseline (boot restore, mode re-entry after the !do_cool clear, failsafe, test session)
  // records only — preload requires a real prior committed target within this control episode.
  // On a user SP DROP with real cooling demand (room above the NEW target by more than the
  // deadband): pre-load the integral with a fraction of the drop. Trip data 2026-07-30..08-02:
  // all 3 nights needed Δbias ≈ +0.3 °C per °C of drop; the factor is set BELOW that so
  // under-prediction — which the integral tops up at the ordinary rate — is the failure mode,
  // never overshoot. The demand gate stops a drop-while-already-satisfied (room at/below the new
  // SP) from banking bias that would spuriously trip the eff_diff-based 0→1 re-engage.
  // On a RAISE: retain the bias — and if the raise REMOVES demand (room now below the new target
  // beyond the deadband → the unit will idle down / go OFF and park below SP), FREEZE it until
  // the crossing (Stephen 2026-08-14; see raise_freeze_c_at_). "Retain untouched" alone (the
  // 08-10 design: Sat AM outperformed Fri AM because the bias survived the raise) only held while
  // the controller stayed engaged: a ≥~3°F raise routes through the past-SP OFF door, and the
  // 08-14 live raise (64→69) drained 1.51→1.09 through blind-idle decay + the post-clamp e<0
  // stretch before re-entry — the load hadn't changed, and the drained bias cost a ~1h integral
  // re-climb + 1.2°F overshoot. A demand-KEEPING raise (room still above the new target) arms
  // nothing — normal integration continues uninterrupted.
  // Accepted (bounded) edge: separately-committed drop→raise→drop re-preloads each drop (raises
  // never unload), so an oops-toggle can double a kick — clamped at ±ADAPT_BIAS_C_MAX and unwound
  // by the never-frozen e<0 path (a DEMAND-RESTORING drop mid-freeze — room above the new target
  // past the deadband — releases the freeze the same pass via the crossing test, whether or not
  // it preloads; a drop that leaves the room still below the new target keeps the freeze armed
  // against the new target, original arm time). NOTE: in HEAT_COOL, a both-gears-off
  // deadband idle wipes this baseline each pass (!do_cool clear), so a drop issued across such a
  // gap records-only; drops during an engaged cool episode preload normally, as in pure COOL.
  if (!setpoint_pending_ && !is_script_mode()) {   // script: bias frozen → no preload / raise freeze
    if (isnan(last_committed_cool_target_c_)) {
      last_committed_cool_target_c_ = target;
    } else if (target != last_committed_cool_target_c_) {
      float delta_c = target - last_committed_cool_target_c_;
      last_committed_cool_target_c_ = target;
      if (delta_c < 0.0f && adaptive_enable_ && sp_preload_factor_ > 0.0f &&
          diff > ADAPT_DEADBAND_C) {
        float preload = sp_preload_factor_ * (-delta_c);
        bias_c_ += preload;
        if (bias_c_ > ADAPT_BIAS_C_MAX) bias_c_ = ADAPT_BIAS_C_MAX;
        if (bias_c_ < -ADAPT_BIAS_C_MAX) bias_c_ = -ADAPT_BIAS_C_MAX;
        ESP_LOGI(TAG, "Cool SP drop %.2fC: bias preloaded +%.2f -> %.2fC", -delta_c, preload, bias_c_);
      } else if (delta_c > 0.0f && adaptive_enable_ && diff < -ADAPT_DEADBAND_C &&
                 (bias_c_ > NATURAL_OFF_BIAS_EPS_C || raise_freeze_c_at_ != 0)) {
        // Arm only over a bias worth preserving (bug-check round 2): the freeze's premise —
        // "the retained bias IS the load measurement" — holds only for a meaningful POSITIVE
        // bias. Near-zero has nothing to protect, and a NEGATIVE bias must stay live/decaying
        // (freezing it out would make eff HIGHER right after a make-it-warmer command). The
        // already-armed leg keeps re-raises inside an active freeze recognized (bias > EPS is
        // invariant while armed anyway — belt and suspenders).
        // Keep the FIRST arm time on a re-raise mid-freeze (bug-check round 1): the horizon
        // bounds the age of the frozen bias MEASUREMENT, which repeated raises don't refresh —
        // an unconditional restamp would let 1°F nudges extend the freeze indefinitely.
        // An EXPIRED-but-not-yet-released freeze is settled inline (rounds 3-5): the horizon
        // release runs later in this pass and would swallow the fresh raise otherwise. Expired ⇒
        // stale measurement — discard it (mirror of the horizon release) and DON'T re-arm over
        // the zeroed bias; the outer gate's already-armed leg no longer applies.
        if (raise_freeze_c_at_ != 0 && (now - raise_freeze_c_at_) >= RAISE_FREEZE_MAX_MS) {
          ESP_LOGI(TAG, "Cool SP raise %.2fC at expired freeze — stale bias %.2f discarded",
                   delta_c, bias_c_);
          bias_c_ = 0.0f;
          raise_freeze_c_at_ = 0;
        } else if (raise_freeze_c_at_ == 0) {
          raise_freeze_c_at_ = (now != 0) ? now : 1;
          ESP_LOGI(TAG, "Cool SP raise %.2fC: bias %.2f frozen until crossing (cap %lu min)",
                   delta_c, bias_c_, (unsigned long)(RAISE_FREEZE_MAX_MS / 60000UL));
        } else {
          ESP_LOGI(TAG, "Cool SP raise %.2fC: freeze already armed %lu min ago — horizon unchanged",
                   delta_c, (unsigned long)((now - raise_freeze_c_at_) / 60000UL));
        }
      }
    }
  }

  // Phase 2 adaptive: advance the integral and get the effective diff used ONLY for the
  // active-gear switch cases (1-5). Re-engage/idle/mode-switch decisions stay on real diff.
  // Called every cool pass so the integral advances (or decays while idle) consistently.
  float eff_diff, up_diff;
  if (is_script_mode()) {
    // Gear-script: the integral is FROZEN — bias_c_ untouched (Stephen 2026-09-05: freeze, don't
    // zero); the dt clock is kept fresh so the first production pass after exit doesn't integrate
    // the whole script as one step.
    adaptive_last_advance_ = now;
    eff_diff = diff;
    up_diff = diff;
  } else {
    eff_diff = adaptive_cool_eff_diff_(diff, now, time_in_gear);
    // Upshift comparisons use the rate-gated diff (bias removed while the room isn't warming);
    // downshifts and re-engage/idle decisions keep using eff_diff / real diff respectively.
    up_diff = cool_eff_up_diff_;
  }
  int gear = cool_gear_;
  int new_gear = gear;

  bool approach_engaged_this_pass = false;  // set by the two engagement sites below

  if (is_script_mode()) {
    // Gear-script mode: the scripted gear replaces the whole LOGIC ladder below (demand signal,
    // approach, rate gate, natural-off gates, dwell). Hardware guards stay (script_gear_pick_).
    // Everything after this block — the CONTROL ladder — runs unchanged.
    new_gear = script_gear_pick_(false, gear, now);
  } else {
    // Approach-hold maintenance (early gear-1 engagement below SP; see approach_predict_cool_).
    // Re-validated every pass from LIVE signals — no event wiring: (a) crossing (room within the
    // deadband of SP, from below) completes the mission and hands the ladder over; (b) drift dying
    // or going stale aborts with a retry cooldown (transient gust in storage → one quiet stand-down);
    // (c) the recomputed crossing receding past 2× lead aborts (SP moved away / cloud edge);
    // (d) a 3× lead hard cap bounds a mispredicted hold. After an abort the normal selection
    // downshifts 1→0→-1 naturally. The adaptive integral is FROZEN while a hold is active (see
    // adaptive_cool_eff_diff_) — gear 1 deliberately running below SP would otherwise read as
    // overcooling and rapidly unwind the retained bias the coming day regime needs.
    if (approach_hold_cool_ && approach_hold_from_off_) {
      // Atomic clamp commitment (Stephen 2026-08-06): an OFF-fired approach IS its OFF-entry clamp —
      // once committed, no maintenance exits. A mid-clamp release would unfreeze the integral and
      // unpin the ladder while the maneuver still holds the via-CS blast; with a wound bias, eff can
      // sit deep inside an active band at release, stacking a genuine gear-2+ start onto the clamp
      // (the gear-3/4-grade burst this rule exists to prevent). The hold lives exactly as long as
      // the maneuver; when the clamp ends, THIS pass becomes the single decision point — the ladder
      // takes whatever gear eff calls for, or drops to idle. No retry cooldown: a completed clamp is
      // not an abort, and the idle-side approach must be immediately eligible ("back to idle, ready
      // for an idle→1 firing"). Machine supersedes (user tap / mode switch / failsafe / test) still
      // clear the hold through their own paths, unchanged. If the engagement found no matching
      // OFF-entry quirk (kickstart never started), this releases on the next pass — plain start.
      if (!kickstart_active_()) {
        approach_hold_cool_ = false;
        approach_hold_from_off_ = false;
        ESP_LOGI(TAG, "Approach (cool): OFF-entry clamp complete — handing off to ladder");
        // Handover preload from the engagement drift snapshot (2026-08-14 — the former MIN_HOLD
        // gate guarded against sampling engage-time flux at the handover pass; the snapshot IS the
        // engage-time signal now, deliberately, so the gate is gone). eff_diff is patched so THIS
        // pass — the single decision point — selects on the live post-handover bias
        // (downshift/hold legs; up_diff untouched: upshifts wait a pass, dwell-gated anyway).
        // A handover RELEASES an armed raise freeze (bug-check round 2): the approach only fired
        // because a crossing is imminent — demand is re-established — and deciding this pass on
        // blind eff would spuriously downshift away the clamp the unit just spent 305 s on. eff was
        // computed bias-blind while frozen, so the patch adds the FULL live bias (not the floor
        // delta); the freeze-intact flag suppresses the estimator's floor over the preserved bias.
        {
          bool was_frozen = (raise_freeze_c_at_ != 0);
          if (was_frozen) {
            raise_freeze_c_at_ = 0;
            ESP_LOGI(TAG, "Raise freeze (cool): released at approach handover — bias %.2f live", bias_c_);
          }
          float pd = apply_crossing_preload_(false, now, was_frozen);
          eff_diff += was_frozen ? bias_c_ : pd;
        }
      }
    } else if (approach_hold_cool_) {
      bool drift_fresh = (last_temp_update_ != 0) && (now - last_temp_update_ <= DRIFT_STALE_MS);
      float mins = (room_drift_cpm_ > 0.0f) ? (-diff) / room_drift_cpm_ : 1e9f;
      if (eff_diff >= C_DN_10) {
        // Release at the ladder's OWN gear-1 hold boundary (eff-based, like the cool 1→0 rail):
        // the handover lands exactly where the ladder would keep gear 1 running — no release-pass
        // downshift, no extra compressor cycle, and no minimum-bias floor for a seamless handoff
        // (bug-check round-1: releasing at the raw deadband dropped 1→0 whenever bias < ~0.3).
        approach_hold_cool_ = false;
        ESP_LOGI(TAG, "Approach (cool): reached ladder band — hold released, ladder takes over");
        // Handover preload from the engagement drift snapshot (2026-08-14). eff_diff patched for
        // the same-pass decision; the release condition already fired on the old value. Handover
        // releases an armed freeze, mirroring the atomic site. The was_frozen leg is LIVE here
        // whenever the vent-fan feedforward exceeds C_DN_10 + deadband (blind eff = real + ff
        // reaches the band release before the crossing release) — stock ff 0.25 keeps it dormant,
        // fan_feedforward_gears: 2 or a retuned gear_step_c makes it real (bug-check round 3).
        {
          bool was_frozen = (raise_freeze_c_at_ != 0);
          if (was_frozen) {
            raise_freeze_c_at_ = 0;
            ESP_LOGI(TAG, "Raise freeze (cool): released at approach handover — bias %.2f live", bias_c_);
          }
          float pd = apply_crossing_preload_(false, now, was_frozen);
          eff_diff += was_frozen ? bias_c_ : pd;
        }
      } else if (!drift_fresh || !(room_drift_cpm_ > 0.0f) ||
                 mins * 60000.0f > 2.0f * (float) approach_lead_ms_ ||
                 (now - approach_started_at_) / 3 >= approach_lead_ms_) {
        // NOTE (bug-check round 2, accepted): under an armed raise freeze this abort leg is the
        // idle-fired hold's usual exit when gear 1 arrests a light-load rise (the band release
        // computes on blind eff and the crossing release needs the band). The follow-on — blind
        // 1→0, natural-off via the freeze bypass, full OFF below the raised SP — is the CORRECT
        // state for that situation (light load, user asked for less cooling); re-entry is the
        // OFF-entry approach, whose clamp lands at the crossing and whose handover releases the
        // freeze. No repeating clamp cycle: the freeze is gone after the first handover.
        approach_hold_cool_ = false;
        approach_abort_at_ = (now != 0) ? now : 1;  // 0 is the "no cooldown" sentinel
        ESP_LOGI(TAG, "Approach (cool): aborted (drift died/receded or hold cap) — standing down");
      }
    }

    // Generalized N-gear selection — standard name: STAGE SEQUENCER (staging differentials +
    // minimum dwell). (design_gear_engine_v2.) M = highest configured gear. Grid trips
    // come from cool_up_[]/cool_dn_[]; the 0↔1 boundary + idle are the pinned C_UP_01/C_DN_10/C_IDLE.
    int M = cool_max_gear_;
    auto entry_thresh = [&](int g) -> float { return (g <= 1) ? C_UP_01 : cool_up_[g - 1]; };
    auto dn_thresh    = [&](int g) -> float { return (g <= 1) ? C_DN_10 : cool_dn_[g - 1]; };
    // Highest gear whose from-below entry threshold `d` clears (0 = none).
    auto pick_from_below = [&](float d) -> int {
      for (int g = M; g >= 1; g--) if (d > entry_thresh(g)) return g;
      return 0;
    };

    // Selection basis for the user/fresh-start block (2026-08-15, hardened in the same session's
    // bug-check): real diff PLUS the positive LIVE bias, and only under REAL DEMAND (diff above
    // the deadband). Built from bias_c_ directly — NOT from eff_diff — so it deliberately excludes:
    // (a) the vent-fan feedforward (bias==0 stays bit-identical to the static ladder — with ff in
    //     the basis, ff alone could start the unit from OFF while the off-side gates stay real-diff);
    // (b) the approach-handover eff PATCH (a local eff_diff adjustment — never in this basis).
    //     Handover SIDE EFFECTS do reach it, deliberately: this basis is computed after the
    //     handover blocks, so a freeze released there is live here, and a crossing-preload floor
    //     written into bias_c_ is included. Reachable only on a late-clamp handover coinciding
    //     with a same-pass user event, and the demand gate covers the at/below-SP outcomes;
    //     the resulting pick is the load-justified gear (verifier 2026-08-15, accepted);
    // (c) a raise-frozen bias while STILL armed (stored-not-live) and any bias while adaptive is
    //     disabled (stale in-memory value after a mid-run toggle).
    // The demand gate (diff > deadband) keeps every at/below-SP decision on the real diff: the
    // freeze-release pass can't restart a below-SP unit off its just-released bias (stays OFF until
    // real demand), a user tap deep below SP still reaches the tap-OFF door (pre-2026-08-15
    // semantics exactly), and the restore pick stays a no-op at idle. A NEGATIVE bias never enters
    // (fmaxf 0) — the 2026-06-03 round-3 gear-collapse case stays structurally impossible.
    float pick_bias = (adaptive_enable_ && raise_freeze_c_at_ == 0) ? fmaxf(0.0f, bias_c_) : 0.0f;
    float pick_basis = (diff > ADAPT_DEADBAND_C) ? (diff + pick_bias) : diff;
    // Test-exit keeps the pure-eff pick (2026-07-20 semantics) on BOTH the in-band preserve check
    // and the pick, so the two can't shadow each other with different bases.
    float sel_basis = from_test ? eff_diff : pick_basis;

    if (gear == -1 || user_input) {
      // Fresh start from -1 requires the 1-min off lockout (hardware wind-down); no bypass.
      bool off_long_enough = (off_since_ == 0) || (now - off_since_ >= mode_switch_off_ms_);
      if (gear == -1 && !off_long_enough) {
        new_gear = -1;  // still in 1-min wind-down period
      } else if (user_input && gear >= 0 && gear_in_band_cool_(gear, sel_basis)) {
        // User event but the current gear is still valid for the selection basis — preserve
        // hunting state. (The preserve band [stop, next-up] is wider than the pick's entry
        // threshold by the start/stop hysteresis — that gap is deliberate.) Live case 2026-08-15
        // 04:56: g4 with real 0.99 / bias 2.0 now STAYS g4 instead of collapsing to the
        // real-diff pick.
        new_gear = gear;
      } else {
        // From -1: floor at the derived cold-start floor (compressor can't cold-start below it) and
        // never gear 0 (only reachable by downshift from 1). Running (user_input, gear>=0): no floor.
        // Positive-bias-aware pick (2026-08-15, Stephen: "bias is the load — it should position the
        // ladder, through upshifts AND through SP changes") on sel_basis — see the basis note above
        // for what is deliberately excluded (ff, handover patch, frozen bias, no-demand states).
        // Live case 2026-08-15 04:42: OFF re-entry at real 0.79 / bias 2.0 picked g1 and crawled;
        // this pick lands the load-justified gear (cold-start floor still applies as a MINIMUM).
        int picked = pick_from_below(sel_basis);
        // OFF-entry rules (Stephen, 2026-09-04): (1) OFF may enter ANY active gear the pick lands on;
        // the CS/maneuver block below looks up the (-1 → gear) quirk row like any other transition —
        // apply it if the YAML has one, else the gear's CS goes out bare. Which OFF entries need a
        // clamped start is a HARDWARE fact and lives in the quirk table (this unit: g1/g2 rows, since
        // from-OFF start needs CS >= SP+1); the engine must not encode it — a unit that cold-starts
        // bare simply has no OFF rows. (2) OFF never enters idle directly: OFF→ON only when the pick
        // calls for a compressor gear (the `picked >= 1` / "stays off" branches below).
        // (Replaces the 08-15 row-coverage walk-down and the 08-16 identity rows it forced.)
        if (picked >= 1) {
          new_gear = picked;
          if (gear == -1 && new_gear < cool_cold_start_floor_) new_gear = cool_cold_start_floor_;
        } else if (gear == -1 && approach_predict_cool_(diff, now, approach_off_lead_ms_())) {
          // Approach-side early engagement from OFF — through the NORMAL OFF-entry clamp, like every
          // other cold start. HARD RULE (Stephen, 2026-08-03, after a live failure): kickstart quirks
          // are REQUIRED for all OFF→gear changes INCLUDING approach entries. The 2026-07-07 CS
          // characterization is unambiguous: from-OFF compressor start needs CS ≥ SP+1 (from-idle
          // SP+0), and any start-capable CS saturates output upward — there is NO gentle cold start
          // on this hardware. A brief "direct entry" variant (mode-on at gear-1's SP−1 CS) shipped
          // 2026-08-03 and simply never started the compressor. The clamp's ~5-min burst below SP is
          // accepted BECAUSE it is timed to land at the crossing: this site fires on the OFF-entry
          // lead (~clamp duration + latency, see approach_off_lead_ms_), so the blast completes right
          // as the room reaches SP — not minutes-of-margin early (2026-08-06 12:54: the shared 15-min
          // lead put the blast at 66.4°F on a 69°F SP and arrested the climb occupant-noticeably).
          // The off-dwell lockout was enforced above.
          new_gear = cool_cold_start_floor_;
          approach_hold_cool_ = true;
          approach_hold_from_off_ = true;   // atomic clamp commitment — see hold maintenance
          approach_engaged_this_pass = true;
          approach_started_at_ = now;
          // Snapshot the free-rise drift for the handover preload — approach_predict_cool_ just
          // validated it fresh and positive; the clamp will suppress the live value from here.
          approach_entry_drift_cpm_ = room_drift_cpm_;
          approach_entry_drift_at_ = (now != 0) ? now : 1;
          ESP_LOGI(TAG, "Approach (cool): crossing predicted within lead — gear-%d engagement via clamp",
                   new_gear);
        } else if (gear == -1) {
          new_gear = -1;                               // stays off
          // Latched by a changeover but never engaged: hand the latch back through the same supervisor
          // (no frames — the unit is already OFF). Mirror of the heat site.
          if (auto_co && latched_mode_ == MODE_COOL && diff < -mode_switch_temp_offset_c_ &&
              changeover_ready_(false, room, co_other, latched_at_, now)) {
            changeover_this_pass = true;
            latched_mode_ = MODE_HEAT;
            latched_at_ = (now != 0) ? now : 1;
            ESP_LOGI(TAG, "Changeover COOL→HEAT (latched, unit OFF): room %.2f, sustained fall — heat latched", room);
          }
        } else if (user_input && diff < -USER_TAP_OFF_MIN_PAST_C) {
          new_gear = -1;   // user tap FAR past setpoint → off (approach-covered by construction)
        } else {
          new_gear = 0;
        }
      }
      // NOTE (history): this block used REAL diff only from 2026-06-03 (round-3 revert of a
      // bias-aware restructure — 3 bugs incl. negative-bias gear collapse) until 2026-08-15. The
      // demand-gated positive-bias basis above re-admits the bias as a value-only change: the June
      // collapse (negative bias) remains impossible by construction, the block structure is
      // untouched, and the off/tap-off/approach decisions in this chain still run on REAL diff —
      // and stay REACHABLE, because every at/below-deadband state collapses sel_basis to the real
      // diff (a tap deep below SP hits the door exactly as it did pre-change).
    } else {
      if (gear == 0) {
        // First compute post-restore: jump straight to the correct gear (skip the HOLD_MS ladder).
        // Positive-bias-aware via pick_basis (2026-08-15): demand-gated, so a restored gear-0 with
        // a wound NVS bias stays a no-op at/below SP (pre-change semantics) and only positions up
        // under real demand. Note this branch re-fires every pass until the first gear change
        // stamps last_gear_change_ (pre-existing).
        if (last_gear_change_ == 0) {
          new_gear = pick_from_below(pick_basis);
        } else if (can_upshift_to(1) && eff_diff > C_UP_01) {
          // iter-1 #2 (2026-07-20): re-engage 0→1 on eff_diff (real + bias), not real diff, so the
          // integral shifts the WHOLE ladder together — the 1→2 upshift already trips on eff_diff, so
          // matching the 0→1 entry to it stops the bias from inverting gear 1's narrow band overnight.
          // Made safe by iter-1 #4 (fast unwind → bias won't sit wound while the room is at SP). The
          // 0→-1 off-decision below deliberately stays on REAL diff (failover / don't cool below SP on
          // a stale bias). Summer/cool-only; revisit for heat↔cool mode hunting before fall.
          new_gear = 1;
        } else if (can_upshift_to(1) && approach_predict_cool_(diff, now, approach_lead_ms_)) {
          // Approach-side early engagement from idle. The idle→1 quick-kick quirk (CS=SP+0) is
          // harmless here (CS above the below-SP room → fan only), so it is NOT bypassed.
          new_gear = 1;
          approach_hold_cool_ = true;
          approach_hold_from_off_ = false;  // idle-fired hold — normal 4-exit maintenance
          approach_engaged_this_pass = true;
          approach_started_at_ = now;
          // Snapshot the free-rise drift for the handover preload (gear 0 is fan-only, so the
          // trailing slope here is compressor-free too).
          approach_entry_drift_cpm_ = room_drift_cpm_;
          approach_entry_drift_at_ = (now != 0) ? now : 1;
          ESP_LOGI(TAG, "Approach (cool): crossing predicted within lead — early gear-1 from idle");
        }
        // 0→-1 gate (natural path only — user_input handled above). A predicted approach also
        // suppresses the natural drop to full-off (going -1 only to restart within the lead time
        // wastes an off/on cycle); imm_off (!boot_ready_) is deliberately NOT suppressible.
        bool imm_off = !boot_ready_;
        bool idle_enough = (idle_since_ > 0) && (now - idle_since_ >= mode_switch_idle_ms_);
        bool event_ok = (last_mode_event_at_ == 0) || (now - last_mode_event_at_ >= mode_switch_event_ms_);
        bool past_setpoint = diff < -mode_switch_temp_offset_c_;
        bool approach = approach_predict_cool_(diff, now, approach_lead_ms_);
        // Natural-off gate (incident 2026-08-05, see NATURAL_OFF_BIAS_EPS_C): full-off waits for
        // the integral to be unwound — a wound bias marks the sub-SP room as self-inflicted
        // integral lag; hold at idle while the τ=180 idle decay fades it. No drift leg (Stephen
        // 2026-08-06): a parked or even recovering room below SP−offset with an unwound bias goes
        // properly OFF. A negative bias (over-satisfied) also counts as unwound. imm_off and the
        // user-tap-past-SP door above are deliberately NOT gated.
        // A raise-FROZEN bias counts as unwound (bug-check round 1): the freeze marks the sub-SP
        // room as user-inflicted (the raise), the bias is stored-not-live, and cooling below a
        // raised SP is pointless — go properly OFF; the OFF-entry approach handles re-entry.
        // HEAT_COOL (Stephen 2026-09-30): natural-off only OUTSIDE the interference zone — the room at
        // least the offset short of the heat target (storage 60/76: off anywhere 75..61 °F). Inside the
        // zone cool idles indefinitely; the only road out is the auto-changeover below.
        bool bias_unwound = bias_c_ <= NATURAL_OFF_BIAS_EPS_C || raise_freeze_c_at_ != 0;
        bool outside_zone = !auto_co || (room >= co_other + mode_switch_temp_offset_c_);
        bool natural_off = idle_enough && event_ok && past_setpoint && bias_unwound && outside_zone &&
                           !approach;
        // Auto-changeover cool → heat. Replaces the old HEAT_COOL handoff door (bug-check 2026-08-06
        // CRITICAL: 0→−1 is the ONLY road to the other mode — arbitrate_mode_ pins do_heat while
        // cool_gear_ >= 0 — so the bias legs must not stand in the way or cool idles forever while the
        // room goes arbitrarily cold). The supervisor has no bias requirement, and its DEEP backstop
        // (room past the heat target by the offset → trend only needs "not recovering") keeps a
        // sub-floor plateau from locking heat out.
        bool changeover = auto_co && event_ok && past_setpoint && !approach &&
                          changeover_ready_(false, room, co_other, idle_since_, now);
        if (diff < C_IDLE) {
          if (imm_off) {
            new_gear = -1;
          } else if (changeover) {
            new_gear = -1;
            changeover_this_pass = true;
            latched_mode_ = MODE_HEAT;
            latched_at_ = (now != 0) ? now : 1;
            ESP_LOGI(TAG, "Changeover COOL→HEAT: room %.2f diff %+.2f, sustained fall — cool OFF, heat latched",
                     room, diff);
          } else if (natural_off) {
            new_gear = -1;
          }
        }
      } else {
        // Active gears 1..M select on eff_diff (= diff + adaptive bias + fan feedforward); upshifts
        // use the rate-gated up_diff. eff_diff == up_diff == diff when adaptive is off → bit-identical
        // to the static ladder. Upshift trip = cool_up_[gear]; downshift trip = dn_thresh(gear).
        if (gear < M && can_upshift_to(gear + 1) && up_diff > cool_up_[gear] &&
            !(approach_hold_cool_ &&
              (gear == 1 || (approach_hold_from_off_ && gear == cool_cold_start_floor_)))) {
          // Upshift suppressed during an approach hold: the room is still below SP there, and
          // up_diff carries the retained bias (under an armed raise freeze up_diff is bias-BLIND
          // instead — suppressed either way) — letting it climb would run gear 2+ actively
          // cooling below setpoint off exactly the bias the hold's integral freeze protects
          // (bug-check round-1 BUG). The hold pins gear 1 in BOTH directions; the maintenance
          // block owns every exit.
          new_gear = gear + 1;
        } else if (eff_diff < dn_thresh(gear) &&
                   !(approach_hold_cool_ &&
                     (gear == 1 || (approach_hold_from_off_ && gear == cool_cold_start_floor_)))) {
          new_gear = gear - 1;
        }
      }
    }

  }  // end production logic ladder (cool)

  // User re-evaluation handover — mirror of the heat pass (auto_co already requires heat not locked out).
  if (reeval_handover_ == MODE_HEAT && !is_script_mode() && auto_co && gear >= 0) {
    new_gear = -1;
    changeover_this_pass = true;
    latched_mode_ = MODE_HEAT;
    latched_at_ = (now != 0) ? now : 1;
    approach_engaged_this_pass = false;   // mirror: void a same-pass approach so the cleanup releases it
    ESP_LOGI(TAG, "Changeover COOL→HEAT (user change): room %.2f — cool OFF, heat latched", room);
  }

  // Track idle_since
  if (new_gear == 0 && gear != 0) {
    idle_since_ = now;
  } else if (new_gear != 0) {
    idle_since_ = 0;
  }

  // Track off_since_ for the 1-min off lockout
  if (new_gear == -1 && gear != -1) {
    off_since_ = now;
  }

  // HEAT_COOL latch bookkeeping — mirror of the heat pass.
  if (new_gear != gear && !changeover_this_pass &&
      ((gear == -1 && new_gear >= 0) || new_gear == -1)) {
    clear_mode_latch_();
  }

  // Publish gear and compressor on change
  if (new_gear != gear) {
    cool_gear_ = new_gear;
    last_gear_change_ = now;
    if (cool_gear_sensor_) cool_gear_sensor_->publish_state(new_gear);
    if (new_gear >= 1) last_active_mode_ = MODE_COOL;
    if (compressor_output_sensor_)
      compressor_output_sensor_->publish_state(gear_output_pct(new_gear, cool_max_gear_));
    ESP_LOGI(TAG, "COOL %d -> %d (room=%.2f target=%.2f diff=%.2f)",
             gear, new_gear, room, target, diff);
  }

  // CS + maneuver (quirk) logic — unified. A matching quirk (including an OFF→gear clamped start,
  // from_gear == -1) runs the maneuver engine; otherwise set the gear CS directly. Default cool
  // quirks: OFF→MED clamp (SP+1, fan=LOW), idle→LOW (SP+0 hold), MAX→MED dip / 3→2 fan-clamp.
  // Any OFF→gear (gear == -1) is a fresh-start event → stamp last_mode_event_at_.
  // Selection-exit cleanup (bug-check round-1): if the pass moved the gear anywhere other than
  // the held gear (user re-pick to -1/0, etc.), the hold no longer describes reality — release it
  // plainly (no retry cooldown: a user action superseded it, and the deadband fire-gate prevents
  // an instant spurious re-fire). The engagement pass itself is exempt.
  if (approach_hold_cool_ && !approach_engaged_this_pass && new_gear != 1 &&
      !(approach_hold_from_off_ && new_gear == cool_cold_start_floor_)) {
    // (floor exemption gated on the atomic flag: an OFF-fired hold's entry gear is the cold-start
    // floor (may be >1) and must not self-release; an IDLE-fired hold moved to the floor gear by a
    // user re-pick must still release exactly as before the split — bug-check 2026-08-06.)
    approach_hold_cool_ = false;
    approach_hold_from_off_ = false;
    ESP_LOGI(TAG, "Approach (cool): selection moved gear to %d — hold released", new_gear);
  }

  if (new_gear >= 0) {
    int cs = compute_gear_cs_(false, new_gear);
    if (!kickstart_active_()) {
      if (gear == -1) last_mode_event_at_ = now;
      const QuirkDef *q = find_quirk_(false, gear, new_gear);
      if (q != nullptr) {
        start_maneuver_(q, now);
      } else {
        apply_gear_frames_(cs, now);   // CS and/or per-gear fan, ordered by the fan direction; no-op if neither changed
      }
    }
  }

  // HVAC on/off
  if (new_gear >= 0 && active_ir_mode_ != climate::CLIMATE_MODE_COOL && !kickstart_active_()) {
    set_active_ir_mode_(climate::CLIMATE_MODE_COOL);
    transmit_mode_with_cs_();
  }
  if (new_gear == -1 && active_ir_mode_ != climate::CLIMATE_MODE_OFF) {
    set_active_ir_mode_(climate::CLIMATE_MODE_OFF);
    transmit_mode_command_();
    if (kickstart_active_()) end_maneuver_(now);
  } else if (new_gear <= 0 && maneuver_phase_ == ManeuverPhase::PRE_CS) {
    // OFF or IDLE decided while an OFF→gear start is still in its 500 ms PRE_CS lead (unit not yet
    // on): drop the pending mode-on instead of letting advance_maneuver_ turn the unit on against this
    // pass (pre-existing hole; reachable via two rapid gear-script writes — bug-check R1/R3). A pass
    // that landed on idle here is really "stay OFF": the unit never came on and OFF never enters idle.
    maneuver_phase_ = ManeuverPhase::IDLE;
    maneuver_start_ = 0;
    if (new_gear == 0) {
      cool_gear_ = -1;
      idle_since_ = 0;
      if (cool_gear_sensor_) cool_gear_sensor_->publish_state(-1);
    }
    ESP_LOGI(TAG, "Maneuver PRE_CS dropped — pass decided %s (unit stays OFF)", new_gear == 0 ? "idle" : "OFF");
  }

  // Test/script exit (item 7): see the heat pass — full CS→Main→CS re-command of the evaluated gear.
  if (resync_on_resume_) {
    if (active_ir_mode_ != climate::CLIMATE_MODE_OFF && !kickstart_active_() && !bracket_sent_this_pass_) {
      transmit_mode_with_cs_();
      ESP_LOGI(TAG, "Resume from test/script: full CS/Main/CS re-command for cool gear %d", new_gear);
    }
    resync_on_resume_ = false;
  }

  // Apply a per-gear commanded fan (e.g. gear 3 = med → gear 4 = high, same CS): emit a mode frame
  // if the settled gear's fan differs from what's on the wire. No-op during a maneuver / when OFF /
  // in v1-style configs (no gear sets a fan). Runs after the mode-on above so a fresh start's fan
  // is already correct (this then no-ops).
  maybe_apply_gear_fan_(now);

  update_action_();
  return false;
}

// NEITHER-active pass: ensure the unit is OFF and both gears are -1.
void FurrionChillCube::run_idle_mode_(uint32_t now) {
  // A gear script is inert here (HA mode OFF, or HEAT_COOL with both gears -1 and the room inside the
  // deadband so arbitrate_mode_ picked neither) — say so once per script rather than silently holding
  // the unit OFF for the run (bug-check R1; HEAT_COOL script semantics = open design item).
  if (is_script_mode() && !script_idle_logged_) {
    script_idle_logged_ = true;
    ESP_LOGW(TAG, "Script gear %d armed but no mode active (HA mode %d, bound mode %d, heat lockout %d) — unit stays OFF",
             script_gear_, (int) this->mode, script_mode_, (int) heater_locked_out_);
  }
  resync_on_resume_ = false;   // HA says OFF: the OFF frame below IS the full re-command
  // Ensure HVAC is OFF. A PRE_CS maneuver (unit not yet on) is dropped too — otherwise
  // advance_maneuver_ would turn the unit on against this pass (e.g. a heat OFF→1 start armed
  // moments before the outdoor lockout tripped — bug-check R2).
  if (maneuver_phase_ == ManeuverPhase::PRE_CS) {
    maneuver_phase_ = ManeuverPhase::IDLE;
    maneuver_start_ = 0;
    ESP_LOGI(TAG, "Maneuver PRE_CS dropped — neither mode active");
  }
  if (active_ir_mode_ != climate::CLIMATE_MODE_OFF) {
    set_active_ir_mode_(climate::CLIMATE_MODE_OFF);
    transmit_mode_command_();
    maneuver_phase_ = ManeuverPhase::IDLE;
    maneuver_start_ = 0;
    if (compressor_output_sensor_) compressor_output_sensor_->publish_state(0.0f);
    // Start the absolute 60s off-lockout. This is the user-OFF (or both-off) path that
    // turns the unit off WITHOUT going through run_heat/cool_mode_'s -1 transition, so it
    // is the one active→OFF route that didn't stamp off_since_. Without this, heat→OFF→cool
    // (or any mode→OFF→mode) re-engaged immediately. The off_long_enough gate in the
    // fresh-start paths then holds ANY re-engage for mode_switch_off_ms_. Reboot is exempt:
    // setup() restores to gear 0 in the saved mode and never reaches here.
    off_since_ = now;
    ESP_LOGI(TAG, "NEITHER ACTIVE — HVAC OFF (60s lockout armed)");
  }

  // Enforce neutral CS (at setpoint — unit is OFF so doesn't matter much)
  if (current_cs_ != furrion_setpoint_c_) {
    set_cs_value_(furrion_setpoint_c_, now);
  }

  // Force gears to -1
  if (heat_gear_ != -1) {
    ESP_LOGI(TAG, "HEAT %d -> -1 (neither active)", heat_gear_);
    heat_gear_ = -1;
    if (heat_gear_sensor_) heat_gear_sensor_->publish_state(-1);
  }
  if (cool_gear_ != -1) {
    ESP_LOGI(TAG, "COOL %d -> -1 (neither active)", cool_gear_);
    cool_gear_ = -1;
    if (cool_gear_sensor_) cool_gear_sensor_->publish_state(-1);
  }
  idle_since_ = 0;

  update_action_();
}

// ============================================================
// Debug State Publishing
// ============================================================

void FurrionChillCube::publish_debug_state_(float diff) {
  // Skip if no debug sensors registered
  if (!debug_active_ir_mode_sensor_) return;

  uint32_t now = millis();

  // Helper: only publish if value changed (reduces HA state churn)
  auto pub = [](sensor::Sensor *s, float val) {
    if (s && (isnan(val) != isnan(s->state) || (!isnan(val) && val != s->state))) {
      s->publish_state(val);
    }
  };

  // Active IR mode: 0=OFF, 1=HEAT, 2=COOL
  float ir_mode = (active_ir_mode_ == climate::CLIMATE_MODE_HEAT) ? 1.0f :
                  (active_ir_mode_ == climate::CLIMATE_MODE_COOL) ? 2.0f :
                  (active_ir_mode_ == climate::CLIMATE_MODE_FAN_ONLY) ? 3.0f : 0.0f;   // 3 = fan-only (shed / bench)
  pub(debug_active_ir_mode_sensor_, ir_mode);
  pub(debug_last_active_mode_sensor_, (float)last_active_mode_);

  // 0 idle · 1 PRE_CS · 2 OFF-start clamp HOLD · 10 running-unit maneuver HOLD
  float phase = 0.0f;
  if (maneuver_phase_ == ManeuverPhase::PRE_CS) phase = 1.0f;
  else if (maneuver_phase_ == ManeuverPhase::HOLD) phase = (maneuver_from_gear_ == -1) ? 2.0f : 10.0f;
  pub(debug_kick_phase_sensor_, phase);

  pub(debug_gear_diff_sensor_, diff);

  float tig = (last_gear_change_ == 0) ? -1.0f : (float)((now - last_gear_change_) / 1000);
  pub(debug_time_in_gear_sensor_, tig);

  float idle = (idle_since_ == 0) ? -1.0f : (float)((now - idle_since_) / 1000);
  pub(debug_idle_duration_sensor_, idle);

  // Debug "mode_switch_cooldown" sensor now reflects off_since_ 1-min lockout
  float cd = 0.0f;
  if (off_since_ > 0) {
    uint32_t elapsed = now - off_since_;
    cd = (elapsed < mode_switch_off_ms_) ? (float)((mode_switch_off_ms_ - elapsed) / 1000) : 0.0f;
  }
  pub(debug_mode_switch_cooldown_sensor_, cd);

  float clamp = 0.0f;
  if (maneuver_phase_ == ManeuverPhase::HOLD && maneuver_via_fan_ >= 0 && maneuver_start_ > 0) {
    uint32_t elapsed = now - maneuver_start_;
    clamp = (elapsed < maneuver_duration_ms_) ? (float)((maneuver_duration_ms_ - elapsed) / 1000) : 0.0f;
  }
  pub(debug_fan_clamp_remaining_sensor_, clamp);

  pub(debug_heater_locked_out_sensor_, heater_locked_out_ ? 1.0f : 0.0f);
  pub(debug_failsafe_active_sensor_, failsafe_active_ ? 1.0f : 0.0f);
  pub(debug_boot_ready_sensor_, boot_ready_ ? 1.0f : 0.0f);

  // Phase 2 adaptive observability
  // Publish the ACTIVE mode's adaptive bias (the inactive mode's is held at 0). During heat this
  // shows bias_h_; during cool, bias_c_ — so the one debug sensor tracks whichever loop is live.
  // While OFF, fall back to the LAST active mode so a parked heat bias stays visible (round 5;
  // a parked cool bias was already visible via the else-branch default).
  pub(debug_adaptive_bias_c_sensor_,
      (active_ir_mode_ == climate::CLIMATE_MODE_HEAT ||
       (active_ir_mode_ == climate::CLIMATE_MODE_OFF && last_active_mode_ == MODE_HEAT))
          ? bias_h_
          : bias_c_);
  pub(debug_room_drift_sensor_, room_drift_cpm_);
  // Raise-freeze liveness (2026-08-14): while armed the bias sensor above shows the STORED value
  // but the ladder runs bias-blind — this sensor is the only HA-visible arm/release signal.
  pub(debug_raise_freeze_sensor_,
      (raise_freeze_c_at_ != 0) ? 1.0f : ((raise_freeze_h_at_ != 0) ? 2.0f : 0.0f));
  pub(debug_fan_feedforward_sensor_,
      (adaptive_enable_ && vent_fan_on_()) ? (float)fan_feedforward_gears_ : 0.0f);

  // Effective (last-transmitted) fan in the config `fan:` vocabulary (2026-09-07 = board percent):
  // -1 off / nothing transmitted · 0 auto · 20/40/60/80/100 fixed. Sourced from last_tx_fan_ (the
  // exact value put on the last mode frame), so it reflects the CONTROLLER-driven fan — a per-gear
  // fan or a maneuver via_fan clamp. (Scale changed from the 0-3 enum on 2026-09-07.)
  pub(debug_effective_fan_sensor_, (float) last_tx_fan_);

  // Engine regime label (2026-09-04, Phase 2 data labelling): one word per controller state so
  // recorder samples can be bucketed offline without reconstructing the state machine from the
  // timer sensors. Priority order is deliberate: harness/failsafe overlays first, then the
  // climate mode, then the engine's own phases. An approach hold outranks its own entry
  // maneuver (the OFF-fired hold IS its clamp — without this it would never read "approach";
  // kick_phase still shows the clamp). "unit_off" = a mode is selected but the unit is OFF
  // (natural-off park, or not yet started); "idle" = gear 0 in-mode (fan only); "running" =
  // gear >= 1 under the ladder/bias with no approach hold or maneuver in progress.
  if (debug_regime_sensor_) {
    const char *sub;
    int g = (active_ir_mode_ == climate::CLIMATE_MODE_HEAT) ? heat_gear_ : cool_gear_;
    bool script = is_script_mode() && !test_mode_ && !failsafe_active_;
    if (test_mode_)                                          sub = "test";
    else if (failsafe_active_)                               sub = "failsafe";
    else if (power_lost_)                                    sub = "no_power";
    else if (shed_active_)                                   sub = "shed";
    else if (!script && this->mode == climate::CLIMATE_MODE_OFF) sub = "off";
    else if (aux_blocking_)                                  sub = "aux_heat";
    else if (approach_hold_cool_ || approach_hold_heat_)     sub = "approach";
    else if (heat_landing_active_)                           sub = "landing";
    else if (maneuver_phase_ != ManeuverPhase::IDLE)         sub = "maneuver";
    else if (active_ir_mode_ == climate::CLIMATE_MODE_OFF)   sub = "unit_off";
    else if (g <= 0)                                         sub = "idle";
    else                                                     sub = "running";
    // Gear-script runs keep the engine substate visible: "script:<substate>" (Stephen 2026-09-05).
    std::string regime = script ? std::string("script:") + sub : std::string(sub);
    if (!debug_regime_sensor_->has_state() || debug_regime_sensor_->state != regime)
      debug_regime_sensor_->publish_state(regime);
  }
}

// ============================================================
// Diagnostics
// ============================================================

// ============================================================
// Bench Test Harness Hooks (active only when test_mode_ is set)
// ============================================================

void FurrionChillCube::set_test_mode(bool t) {
  if (test_mode_ && !t) {
    // Resuming production: clear the fan override and force a gear pass next loop so the unit's
    // setpoint/CS re-anchor to the real HA target (failover restored — project_failover_invariant).
    test_fan_ = -1;
    user_changed_ = true;
    resume_from_test_ = true;   // land on the bias-justified gear (eff_diff pick), not a real-diff drop
    resync_on_resume_ = true;   // item 7: full CS→Main→CS re-command of the evaluated gear on the first pass
    last_gear_run_ = 0;
    // Test sequences move the room themselves (overcool steps) — that travel is machine-made, not
    // free, so it must not arm the approach displacement gate on exit. Same rule as the sensor-NaN
    // reset: never measure travel across a discontinuity. First fresh sample re-seeds the trough.
    arm_ring_reset_();
    trend_ring_reset_();   // same rule for the changeover trend ring
    clear_mode_latch_();   // HA's mode is re-pulled on exit; arbitration starts fresh
    ESP_LOGI(TAG, "TEST mode OFF — resuming production controller (will re-anchor next pass)");
  } else if (!test_mode_ && t) {
    script_gear_ = SCRIPT_NONE;    // regimes are exclusive — the frame harness wins when set last
    maneuver_phase_ = ManeuverPhase::IDLE;   // a maneuver frozen through a bench session must not fire on exit (R4)
    maneuver_start_ = 0;
    mode_resend_pending_ = false;  // drop a pending reinforcement — stale late resends never cross a test session
    // test_frame rewrites target_temperature_high/low; a surviving baseline would read the
    // test-vs-real difference as a user SP change on exit and spuriously preload. Reset both
    // (first post-test pass records a fresh baseline). Bench note: the post-test pass records the
    // TEST setpoint, so the user's later restore of the real SP reads as a genuine drop and (with
    // demand) preloads onto the surviving §9d bias — bounded by the clamp, bench-only, accepted.
    last_committed_cool_target_c_ = NAN;
    last_committed_heat_target_c_ = NAN;
    raise_freeze_c_at_ = 0;   // raise freezes are SP-transition state — die with the baselines
    raise_freeze_h_at_ = 0;
    bias_parked_at_ = 0;
    approach_hold_cool_ = false;
    approach_hold_heat_ = false;
    approach_hold_from_off_ = false;
    heat_landing_active_ = false;
    approach_entry_drift_cpm_ = NAN;
    approach_entry_drift_at_ = 0;
    clear_mode_latch_();           // a HEAT_COOL changeover latch never survives into a bench session
    // Gear passes stop while test_mode_ is set — publish the cleared freeze/holds now so the
    // debug sensors don't show phantom state for the whole bench session (bug-check round 3).
    publish_debug_state_(NAN);
    ESP_LOGI(TAG, "TEST mode ON — production controller suspended");
  }
  test_mode_ = t;
}

// Send one full test frame. mode 0=OFF, 1=COOL, 2=HEAT; fan 0=AUTO,1=LOW,2=MED,3=HIGH (-1=AUTO)
// or a raw Midea fan percent 20/40/60/80/100 (test-only 5-speed access).
void FurrionChillCube::test_frame(int mode, int setpoint_c, int cs, int fan) {
  test_mode_ = true;          // a test frame always implies test mode
  if (script_gear_ != SCRIPT_NONE) {   // regimes are exclusive (bypasses set_test_mode() — clear here too)
    script_gear_ = SCRIPT_NONE;
    publish_debug_state_(NAN);        // gear passes stop in test mode — don't leave the regime on "script"
  }
  maneuver_phase_ = ManeuverPhase::IDLE;   // the harness owns the wire now; no maneuver may fire on exit (R4)
  maneuver_start_ = 0;
  mode_resend_pending_ = false;  // bypasses set_test_mode() — drop a pending production reinforcement here too
  last_committed_cool_target_c_ = NAN;  // bypasses set_test_mode() — reset SP-transition state here too
  last_committed_heat_target_c_ = NAN;
  raise_freeze_c_at_ = 0;
  raise_freeze_h_at_ = 0;
  bias_parked_at_ = 0;
  approach_hold_cool_ = false;
  approach_hold_heat_ = false;
  approach_hold_from_off_ = false;
  heat_landing_active_ = false;
  approach_entry_drift_cpm_ = NAN;
  approach_entry_drift_at_ = 0;
  failsafe_active_ = false;
  publish_debug_state_(NAN);  // bypasses set_test_mode() — publish the cleared state here too
  boot_ready_ = true;
  shed_fan_only_ = false;   // the harness owns FAN_ONLY now — not a shed hold
  test_fan_ = fan_valid_(fan) ? fan : FAN_AUTO;   // board percent (0 auto, 20..100); anything else → auto
  if (mode == 0) {
    active_ir_mode_ = climate::CLIMATE_MODE_OFF;
  } else if (mode == 3) {
    active_ir_mode_ = climate::CLIMATE_MODE_FAN_ONLY;   // fan-only: compressor off, fan at the requested speed
  } else if (mode == 2) {
    active_ir_mode_ = climate::CLIMATE_MODE_HEAT;
    furrion_setpoint_c_ = setpoint_c;   // bench SP rides furrion_setpoint_c_ ONLY — the HA-facing targets stay
  } else {                              // HA-live (attribute callbacks keep updating them during a test), so a
    active_ir_mode_ = climate::CLIMATE_MODE_COOL;   // test exit re-evaluates from HA's real SP (Stephen 09-05)
    furrion_setpoint_c_ = setpoint_c;
  }
  current_cs_ = cs;
  if (active_ir_mode_ == climate::CLIMATE_MODE_OFF || active_ir_mode_ == climate::CLIMATE_MODE_FAN_ONLY) {
    transmit_mode_command_();   // no CS bracket for OFF / fan-only
  } else {
    transmit_mode_with_cs_();   // CS → MODE/setpoint → CS bracket
  }
  last_cs_heartbeat_ = millis();
  if (cs_value_sensor_) cs_value_sensor_->publish_state(current_cs_);
  ESP_LOGI(TAG, "TEST frame: mode=%d sp=%dC cs=%d fan=%d", mode, setpoint_c, cs, fan);
}

// Keep-alive tick: re-assert the current CS (no-op when the held mode is OFF).
void FurrionChillCube::test_resend_cs() {
  transmit_cs_update_();
  last_cs_heartbeat_ = millis();
}

void FurrionChillCube::test_off() {
  test_mode_ = true;
  if (script_gear_ != SCRIPT_NONE) {   // regimes are exclusive
    script_gear_ = SCRIPT_NONE;
    publish_debug_state_(NAN);
  }
  maneuver_phase_ = ManeuverPhase::IDLE;   // (R4) see test_frame
  maneuver_start_ = 0;
  mode_resend_pending_ = false;  // bypasses set_test_mode() — drop a pending production reinforcement here too
  active_ir_mode_ = climate::CLIMATE_MODE_OFF;
  shed_fan_only_ = false;
  transmit_mode_command_();
  ESP_LOGI(TAG, "TEST: unit OFF");
}

// ============================================================
// Gear-script mode (see the header comment on set_script_gear)
// ============================================================

// Production → script: freeze the LOGIC side. Mirrors set_test_mode(true)'s bookkeeping, except the
// bias itself is deliberately untouched (held at its entry value — Stephen 2026-09-05: freeze, not
// zero) and the mode reinforcement keeps running (the control ladder stays live).
void FurrionChillCube::enter_script_mode_() {
  last_committed_cool_target_c_ = NAN;   // SP changes stay honoured (display + CS anchor) but never
  last_committed_heat_target_c_ = NAN;   // preload / raise-freeze inside a script (detector skipped)
  raise_freeze_c_at_ = 0;
  raise_freeze_h_at_ = 0;
  bias_parked_at_ = 0;
  approach_hold_cool_ = false;
  approach_hold_heat_ = false;
  approach_hold_from_off_ = false;
  heat_landing_active_ = false;
  approach_entry_drift_cpm_ = NAN;
  approach_entry_drift_at_ = 0;
  stall_above_since_c_ = 0;              // stale stall stamps must not fire on the first pass after exit
  stall_below_since_h_ = 0;
  stall_logged_c_ = false;
  stall_logged_h_ = false;
  script_off_logged_ = false;
  script_idle_logged_ = false;
  clear_mode_latch_();                   // a script binds its own mode; the HEAT_COOL latch doesn't apply
  publish_debug_state_(NAN);             // clear phantom hold/freeze state on the debug sensors now
  ESP_LOGI(TAG, "SCRIPT mode ON — scripted gears replace the logic ladder; control ladder live");
}

void FurrionChillCube::set_script_gear(int gear, int mode) {
  if (gear < -1) {
    clear_script_gear();
    return;
  }
  if (mode < 0 || mode > 2) mode = 0;
  if (test_mode_) set_test_mode(false);   // whichever regime is set last wins; leave the harness cleanly
  bool was = is_script_mode();
  script_set_at_ = millis();              // callback context → self-clocked expiry
  if (was && gear == script_gear_ && mode == script_mode_) return;   // same step: restamp only (keep-alive)
  script_gear_ = gear;                       // before enter_script_mode_ so its debug publish reads "script"
  script_mode_ = mode;
  script_off_logged_ = false;
  if (!was) enter_script_mode_();
  user_changed_ = true;                   // apply on the next loop pass, not the next 60 s interval
  last_gear_run_ = 0;
  if (mode == 0 && this->mode == climate::CLIMATE_MODE_OFF)
    ESP_LOGW(TAG, "Script gear %d set while HA mode is OFF (follow-HA) — inert until a mode is selected or bound", gear);
  ESP_LOGI(TAG, "Script gear -> %d (mode %s)", gear, mode == 1 ? "COOL" : mode == 2 ? "HEAT" : "follow-HA");
}

void FurrionChillCube::clear_script_gear() {
  if (!is_script_mode()) return;
  script_gear_ = SCRIPT_NONE;
  script_mode_ = 0;
  user_changed_ = true;
  resume_from_test_ = true;   // land on the bias-justified gear (eff_diff pick), not a real-diff drop
  resync_on_resume_ = true;   // item 7: re-evaluate from HA's live mode/SP and fire a full CS→Main→CS
  last_gear_run_ = 0;
  arm_ring_reset_();          // machine-made room travel must not arm the approach displacement gate
  trend_ring_reset_();        // ...nor feed the HEAT_COOL changeover trend
  clear_mode_latch_();
  ESP_LOGI(TAG, "SCRIPT mode OFF — production logic ladder resumes (bias-aware re-pick next pass)");
}

// The scripted pick with the HARDWARE guards production applies from OFF: the 1-min wind-down, and
// "OFF never enters idle" (production only turns the unit on for a compressor gear; the script may
// not either — Stephen 2026-09-05 — it stays OFF and logs once). Cold-start floor applies as a
// minimum, as in production; a scripted gear above the ladder's max is clamped to max.
int FurrionChillCube::script_gear_pick_(bool is_heat, int gear, uint32_t now) {
  int max_g = is_heat ? heat_max_gear_ : cool_max_gear_;
  int want = script_gear_;
  if (want > max_g) want = max_g;
  if (gear == -1 && want >= 0) {
    bool off_long_enough = (off_since_ == 0) || (now - off_since_ >= mode_switch_off_ms_);
    if (!off_long_enough) return -1;   // still in the 1-min wind-down
    if (want == 0) {
      if (!script_off_logged_) {
        ESP_LOGW(TAG, "Script gear 0 from OFF refused — OFF never enters idle; staying OFF");
        script_off_logged_ = true;
      }
      return -1;
    }
    int floor = is_heat ? heat_cold_start_floor_ : cool_cold_start_floor_;
    if (want < floor) want = floor;
  }
  return want;
}

void FurrionChillCube::dump_config() {
  ESP_LOGCONFIG(TAG, "Furrion Chill Cube:");
  ESP_LOGCONFIG(TAG, "  Outside Lockout: %.1f°F (%.1f°C)",
                outside_lockout_temp_c_ * 9.0f / 5.0f + 32.0f, outside_lockout_temp_c_);
  ESP_LOGCONFIG(TAG, "  Inside Temp Unit: %s", inside_temp_fahrenheit_ ? "°F" : "°C");
  if (outside_temp_sensor_) {
    ESP_LOGCONFIG(TAG, "  Outside Temp Unit: %s", outside_temp_fahrenheit_ ? "°F" : "°C");
  }
  const char *mode_str = (heat_gear_ >= 0) ? "HEAT (restored from prior session)" :
                         (cool_gear_ >= 0) ? "COOL (restored from prior session)" :
                         "none (fresh boot)";
  ESP_LOGCONFIG(TAG, "  Prior Mode: %s", mode_str);
  ESP_LOGCONFIG(TAG, "  Mode-switch off-dwell: %lus", (unsigned long)(mode_switch_off_ms_ / 1000));
  ESP_LOGCONFIG(TAG, "  HEAT_COOL changeover: offset %.2fC, delay %lu min, trend window %lu min, min move %.3fC",
                mode_switch_temp_offset_c_, (unsigned long)(mode_switch_idle_ms_ / 60000UL),
                (unsigned long)(changeover_window_ms_ / 60000UL), changeover_trend_min_c_);
  ESP_LOGCONFIG(TAG, "  CS transmit interval: %lus (quirk %lus)",
                (unsigned long)(cs_transmit_interval_ms_ / 1000),
                (unsigned long)(quirk_transmit_interval_ms_ / 1000));
  ESP_LOGCONFIG(TAG, "  Mode resend delay: %.1fs%s", mode_resend_delay_ms_ / 1000.0f,
                mode_resend_delay_ms_ == 0 ? " (disabled)" : "");
  ESP_LOGCONFIG(TAG, "  SP preload factor (cool): %.2f%s", sp_preload_factor_,
                sp_preload_factor_ == 0.0f ? " (off)" : "");
  ESP_LOGCONFIG(TAG, "  SP preload factor (heat): %.2f%s", heat_sp_preload_factor_,
                heat_sp_preload_factor_ == 0.0f ? " (off)" : "");
  ESP_LOGCONFIG(TAG, "  Approach lead: %lus%s", (unsigned long)(approach_lead_ms_ / 1000),
                approach_lead_ms_ == 0 ? " (off)" : "");
  ESP_LOGCONFIG(TAG, "  Quirks: %d (default hold %lus)", quirk_count_,
                (unsigned long)(quirk_duration_ms_ / 1000));
  ESP_LOGCONFIG(TAG, "  Cool gears: %d (cold-start floor %d); Heat gears: %d (floor %d)",
                cool_max_gear_ + 1, cool_cold_start_floor_, heat_max_gear_ + 1, heat_cold_start_floor_);
  for (int g = 0; g <= cool_max_gear_ && g < MAX_GEARS; g++)
    ESP_LOGCONFIG(TAG, "    cool gear %d: cs_off=%d fan=%d", g, cool_gear_offset_[g], cool_gear_fan_[g]);
  if (heat_vent_move_delay_ms_ && heat_vent_interval_ms_) {
    ESP_LOGCONFIG(TAG, "  Vane HEAT positioning: wait %lus, move %lus",
                  (unsigned long)(heat_vent_move_delay_ms_ / 1000),
                  (unsigned long)(heat_vent_interval_ms_ / 1000));
  }
  if (cool_vent_move_delay_ms_ && cool_vent_interval_ms_) {
    ESP_LOGCONFIG(TAG, "  Vane COOL positioning: wait %lus, move %lus",
                  (unsigned long)(cool_vent_move_delay_ms_ / 1000),
                  (unsigned long)(cool_vent_interval_ms_ / 1000));
  }
  ESP_LOGCONFIG(TAG, "  Load shed input: %s (fan-only %d%%)", load_shed_sensor_ ? "yes" : "no (off)", shed_fan_);
  ESP_LOGCONFIG(TAG, "  Unit power input: %s (outage after %lums)", unit_power_sensor_ ? "yes" : "no (always powered)",
                (unsigned long) power_loss_ms_);
  ESP_LOGCONFIG(TAG, "  Display off on power restore: %s (after %lus)", display_off_on_restore_ ? "yes" : "no",
                (unsigned long) (display_off_delay_ms_ / 1000));
}

}  // namespace furrion_chill_cube
}  // namespace esphome
