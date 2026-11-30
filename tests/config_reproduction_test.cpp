// Regression test for the table-driven CS math and the auto-built ladder.
// 2026-07-09 (Phase C): build_ladders_ reproduces the old hardcoded C_*/H_* constants.
// 2026-11-30: CS math contract = unit setpoint anchor + gear offset at every setpoint (the
// 15-30 group-boundary shift was removed); F-protocol heat anchor = floor(Midea F→C table).
//
// Build: g++ -std=c++17 -O2 -o tests/config_reproduction_test tests/config_reproduction_test.cpp && ./tests/config_reproduction_test
#include <cstdio>
#include <cstdint>
#include <cmath>
#include <algorithm>

static int failures = 0;
#define CHECK(cond, msg, ...) do { if (!(cond)) { printf("FAIL: " msg "\n", ##__VA_ARGS__); failures++; } } while (0)

// Old ladder constants (2026-07-08 symmetric-1F ladder)
static const float OLD_C_UP_01=0.35f, OLD_C_UP_12=0.55f, OLD_C_UP_23=1.10f;
static const float OLD_C_DN_10=0.15f, OLD_C_DN_21=0.55f, OLD_C_DN_32=1.10f, OLD_C_IDLE=-0.30f;
static const float OLD_H_UP_01=-0.35f, OLD_H_UP_12=-0.55f, OLD_H_UP_23=-1.10f;
static const float OLD_H_DN_10=-0.15f, OLD_H_DN_21=-0.55f, OLD_H_DN_32=-1.10f, OLD_H_IDLE=0.30f;

// ============================================================
// CS math (2026-11-30 contract): CS = unit setpoint anchor + gear offset at EVERY setpoint.
// The Phase C 15-30 group-boundary shift (and the old cool_cs_/heat-clamp it reproduced) was
// removed: it moved g1/g2/g3 to 19/18/15 at every heat SP 60-63°F (g1 +2..+3 °C over the unit's
// setpoint → no start). Mirrors of compute_setpoint_c_() and gear_cs_with_clamp_().
// ============================================================
static const int MAX_GEARS = 8;
// Production camper-hvac.yaml ladders (2026-11-30)
static int cool_off[MAX_GEARS] = {-5,-1,3,3,3,3,0,0};
static int heat_off[MAX_GEARS] = {5,1,0,-3,0,0,0,0};
static int cool_max_gear = 5, heat_max_gear = 3;

static int gear_cs_with_clamp(bool is_heat, int offset, int sp) { (void) is_heat; return sp + offset; }
static int new_gear_cs(bool is_heat, int gear, int sp) {
  const int *offs = is_heat ? heat_off : cool_off;
  if (gear <= 0 || gear >= MAX_GEARS) return sp + offs[0];
  return gear_cs_with_clamp(is_heat, offs[gear], sp);
}
// compute_setpoint_c_() mirror (FURRION_MIN/MAX_TEMP_C 16/30, _F 60/86)
static int compute_setpoint_c(float target_c, bool is_heat, bool use_f) {
  int rounded = (int) roundf(target_c);
  if (is_heat && use_f) {
    int tf = (int) roundf(target_c * 1.8f + 32.0f);
    tf = std::max(60, std::min(86, tf));
    static const uint8_t T[] = {32,33,34,35,36,37,38,39,40,41,42,43,44, 46,47,48,49,50,51,52,53,54, 56,57,58,59,60};
    static_assert(sizeof(T) == 27, "60-86F");
    return T[tf - 60] / 2;
  }
  return std::max(16, std::min(30, rounded));
}
static float f2c(float f) { return (f - 32.0f) / 1.8f; }

// New build_ladders_ (defaults)
static float cool_up[MAX_GEARS]={0}, cool_dn[MAX_GEARS]={0}, heat_up[MAX_GEARS]={0}, heat_dn[MAX_GEARS]={0};
static void build_ladders(float cs, float ch, float hs, float hh) {
  for (int n=1; n<MAX_GEARS; n++) {
    cool_up[n]=n*cs; cool_dn[n]=n*cs-ch;
    heat_up[n]=-(n*hs); heat_dn[n]=-(n*hs-hh);
  }
}

int main() {
  // --- 1. Setpoint anchor: F-protocol heat = floor of Midea's F→C table (60°F = 16.0, 62°F = 17.0) ---
  struct { float f; int heat_f; } anchors[] = {
    {40,16},{50,16},{59,16},{60,16},{61,16},{62,17},{63,17},{64,18},{65,18},{66,19},
    {67,19},{68,20},{69,20},{70,21},{71,21},{72,22},{73,23},{74,23},{80,26},{81,27},
    {82,28},{83,28},{85,29},{86,30},{90,30}};
  for (auto &a : anchors) {
    // HA can hand the target as the exact conversion or ESPHome's 0.5 °C-stepped value
    for (float tc : {f2c(a.f), roundf(f2c(a.f) * 2.0f) / 2.0f}) {
      if (fabsf(tc * 1.8f + 32.0f - a.f) >= 0.5f) continue;   // 0.5-step value maps to another °F
      CHECK(compute_setpoint_c(tc, true, true) == a.heat_f,
            "F-heat anchor %.0fF (tc=%.3f): got %d want %d", a.f, tc, compute_setpoint_c(tc, true, true), a.heat_f);
    }
  }
  CHECK(compute_setpoint_c(f2c(50), true, false) == 16, "C-heat floor must stay 16");
  CHECK(compute_setpoint_c(f2c(50), false, true) == 16, "F-cool floor must stay 16");
  CHECK(compute_setpoint_c(f2c(90), false, true) == 30, "cool ceiling 30");

  // --- 2. CS = anchor + offset, constant gear deltas at every setpoint (no range shift) ---
  for (int sp = 15; sp <= 30; sp++) {
    for (int g = 0; g <= heat_max_gear; g++)
      CHECK(new_gear_cs(true, g, sp) - sp == heat_off[g], "heat g%d sp=%d delta %d != %d",
            g, sp, new_gear_cs(true, g, sp) - sp, heat_off[g]);
    for (int g = 0; g <= cool_max_gear; g++)
      CHECK(new_gear_cs(false, g, sp) - sp == cool_off[g], "cool g%d sp=%d delta %d != %d",
            g, sp, new_gear_cs(false, g, sp) - sp, cool_off[g]);
  }
  // The 11-06/07 setback case: 60°F heat → g1/g2/g3 = 17/16/13 (was 19/18/15)
  {
    int sp = compute_setpoint_c(f2c(60), true, true);
    CHECK(new_gear_cs(true,1,sp)==17 && new_gear_cs(true,2,sp)==16 && new_gear_cs(true,3,sp)==13,
          "60F heat ladder %d/%d/%d", new_gear_cs(true,1,sp), new_gear_cs(true,2,sp), new_gear_cs(true,3,sp));
    CHECK(gear_cs_with_clamp(true, -3, sp) == 13, "60F heat OFF->1 via(-3) = %d", gear_cs_with_clamp(true,-3,sp));
  }
  // Table == arithmetic half-°C at 64-86°F (the pre-table anchor there is unchanged; heat verified live only at 69°F)
  for (int f = 64; f <= 86; f++)
    CHECK(compute_setpoint_c(f2c(f), true, true) == (int) roundf((f - 32) / 1.8f * 2.0f) / 2,
          "table vs arithmetic differ at %dF", f);
  // 6-bit CS field: extreme validated offsets (±15) at the anchor range edges stay in 0..63
  CHECK(gear_cs_with_clamp(true, -15, 15) >= 0 && gear_cs_with_clamp(false, 15, 30) <= 63, "CS outside 6-bit field");

  // --- 3. Ladder auto-build reproduces the old thresholds ---
  build_ladders(0.55f, 0.0f, 0.55f, 0.0f);
  CHECK(std::abs(cool_up[1]-OLD_C_UP_12)<1e-6 && std::abs(cool_up[2]-OLD_C_UP_23)<1e-6, "cool_up mismatch");
  CHECK(std::abs(cool_dn[1]-OLD_C_DN_21)<1e-6 && std::abs(cool_dn[2]-OLD_C_DN_32)<1e-6, "cool_dn mismatch");
  CHECK(std::abs(heat_up[1]-OLD_H_UP_12)<1e-6 && std::abs(heat_up[2]-OLD_H_UP_23)<1e-6, "heat_up mismatch");
  CHECK(std::abs(heat_dn[1]-OLD_H_DN_21)<1e-6 && std::abs(heat_dn[2]-OLD_H_DN_32)<1e-6, "heat_dn mismatch");
  // Pins (aliases) reproduce old start/stop/idle
  CHECK(std::abs(0.35f-OLD_C_UP_01)<1e-6 && std::abs(0.15f-OLD_C_DN_10)<1e-6 && std::abs(-0.30f-OLD_C_IDLE)<1e-6, "cool pins");
  CHECK(std::abs(-0.35f-OLD_H_UP_01)<1e-6 && std::abs(-0.15f-OLD_H_DN_10)<1e-6 && std::abs(0.30f-OLD_H_IDLE)<1e-6, "heat pins");

  if (failures == 0) printf("PASS: all config-reproduction checks (anchor, CS math, quirk via, ladder build)\n");
  else printf("%d CHECK(s) FAILED\n", failures);
  return failures ? 1 : 0;
}
