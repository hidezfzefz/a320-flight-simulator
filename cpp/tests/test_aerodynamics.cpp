/*
 * Native tests for compute_aerodynamics (cpp/aerodynamics).
 *
 * Proves: lift grows with angle of attack up to the stall peak and rolls off
 * beyond it, flaps increase CLmax and lift at a fixed alpha, and the drag
 * contributions from gear, flaps and spoilers. Coefficient values are
 * documented engineering estimates in the implementation, not certified data.
 */
#include "a320_internal.hpp"
#include "test_support.hpp"

#include <cmath>
#include <limits>

using namespace a320;

static constexpr double kPi = 3.14159265358979323846;

static A320Config config() {
    A320Config cfg{};
    a320_config_default(&cfg);
    return cfg;
}

static AeroInput input_at(double alpha_deg) {
    AeroInput in;
    in.alpha_rad = alpha_deg * kPi / 180.0;
    in.qbar_pa = 5000.0;   // fixed dynamic pressure so lift tracks CL
    in.mach = 0.2;
    in.eas_m_s = 70.0;
    in.ground_effect_height_m = 100.0; // out of ground effect
    return in;
}

int main() {
    const A320Config cfg = config();

    // ---- Lift rises with alpha, peaks near stall, then rolls off ---------
    const AeroForces a0 = compute_aerodynamics(input_at(0.0), cfg);
    const AeroForces a5 = compute_aerodynamics(input_at(5.0), cfg);
    const AeroForces a10 = compute_aerodynamics(input_at(10.0), cfg);
    const AeroForces a15 = compute_aerodynamics(input_at(15.0), cfg);
    const AeroForces a20 = compute_aerodynamics(input_at(20.0), cfg);
    const AeroForces a40 = compute_aerodynamics(input_at(40.0), cfg);

    CHECK(a0.cl > 0.0 && a0.cl < 0.5);  // positive camber / zero-lift at -2 deg
    CHECK(a5.cl > a0.cl);
    CHECK(a10.cl > a5.cl);
    CHECK(a15.cl > a10.cl);
    CHECK(a15.cl <= cfg.cl_max_clean * 1.01); // near CLmax at stall
    CHECK(a20.cl < a15.cl);                   // post-stall roll-off
    CHECK(a40.cl < a20.cl);                   // deep stall loses more lift

    // Body z-force is negative lift; -fz is the upward lift magnitude.
    CHECK(-a5.fz > -a0.fz);
    CHECK(-a10.fz > -a5.fz);
    CHECK_NEAR(-a10.fz, a10.cl * 5000.0 * cfg.wing_area_m2, 1e-6);

    // ---- Flaps raise CLmax and lift at the same alpha --------------------
    const double full_flap_rad = 40.0 * kPi / 180.0;
    AeroInput flapped = input_at(8.0);
    flapped.flap_rad = full_flap_rad;
    const AeroForces af = compute_aerodynamics(flapped, cfg);
    const AeroForces clean = compute_aerodynamics(input_at(8.0), cfg);

    CHECK(af.cl_max > clean.cl_max + 0.5);
    CHECK_NEAR(af.cl_max, cfg.cl_max_landing, 1e-3); // full flaps, no slats
    CHECK(af.cl > clean.cl);
    CHECK(-af.fz > -clean.fz);

    // Slats add a further CLmax increment.
    AeroInput slatted = flapped;
    slatted.slat_rad = 25.0 * kPi / 180.0;
    CHECK(compute_aerodynamics(slatted, cfg).cl_max > af.cl_max);

    // ---- Drag contributions ----------------------------------------------
    AeroInput dirty = input_at(5.0);
    dirty.gear_position = 1.0;
    dirty.spoiler = 1.0;
    dirty.flap_rad = full_flap_rad;
    const AeroForces dirty_f = compute_aerodynamics(dirty, cfg);
    CHECK(dirty_f.cd > a5.cd);
    CHECK(-dirty_f.fx > -a5.fx); // drag is the negative body-x force
    CHECK(dirty_f.cd > 0.0);
    CHECK_FINITE(dirty_f.mx);
    CHECK_FINITE(dirty_f.my);
    CHECK_FINITE(dirty_f.mz);

    AeroInput gear_only = input_at(5.0);
    gear_only.gear_position = 1.0;
    CHECK(compute_aerodynamics(gear_only, cfg).cd > a5.cd);
    AeroInput spoiler_only = input_at(5.0);
    spoiler_only.spoiler = 1.0;
    CHECK(compute_aerodynamics(spoiler_only, cfg).cd > a5.cd);

    // ---- Sideslip / rudder side force and control moments ----------------
    AeroInput side = input_at(2.0);
    side.beta_rad = 0.1;
    CHECK(compute_aerodynamics(side, cfg).cy < 0.0);
    AeroInput pitch_up = input_at(2.0);
    pitch_up.elevator_rad = 0.2;
    CHECK(compute_aerodynamics(pitch_up, cfg).my > compute_aerodynamics(input_at(2.0), cfg).my);

    // ---- Hostile inputs must never produce NaN ---------------------------
    AeroInput hostile = input_at(1.0);
    hostile.alpha_rad = std::numeric_limits<double>::quiet_NaN();
    hostile.qbar_pa = -100.0;
    hostile.mach = 99.0;
    hostile.eas_m_s = -5.0;
    const AeroForces hf = compute_aerodynamics(hostile, cfg);
    CHECK_FINITE(hf.cl);
    CHECK_FINITE(hf.cd);
    CHECK_FINITE(hf.fx);
    CHECK_FINITE(hf.fz);
    CHECK_FINITE(hf.mx);

    return a320test::finish("aerodynamics");
}
