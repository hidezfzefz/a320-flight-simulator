/*
 * Standalone self-test for the aerodynamic model.  Not part of the CMake
 * library (CMake only globs the module src directory); compile with:
 *
 *   g++ -std=c++17 -Wall -Wextra -Wpedantic \
 *       -I cpp/include -I cpp/aerodynamics/include \
 *       cpp/aerodynamics/src/aerodynamics.cpp \
 *       cpp/aerodynamics/tests/aero_selftest.cpp -o /tmp/aero_selftest \
 *   && /tmp/aero_selftest
 *
 * Owner: AGENT 05 (Aerodynamics).
 */
#include "aerodynamics.hpp"

#include <cmath>
#include <cstdio>
#include <limits>

namespace {

int g_failures = 0;

#define CHECK(cond, msg)                                                        \
    do {                                                                        \
        if (!(cond)) {                                                          \
            std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, (msg));         \
            ++g_failures;                                                       \
        }                                                                       \
    } while (0)

bool finite_all(const a320::AeroForces &f) {
    return std::isfinite(f.fx) && std::isfinite(f.fy) && std::isfinite(f.fz)
        && std::isfinite(f.mx) && std::isfinite(f.my) && std::isfinite(f.mz)
        && std::isfinite(f.cl) && std::isfinite(f.cd) && std::isfinite(f.cy)
        && std::isfinite(f.cl_max);
}

::A320Config default_cfg() {
    ::A320Config c{};
    c.mass_empty_kg = 42100.0;
    c.mass_max_takeoff_kg = 77000.0;
    c.wing_area_m2 = 122.6;
    c.wing_span_m = 34.1;
    c.mac_m = 4.19;
    c.cg_ref_x_m = 0.0;
    c.ixx = 1.4e6; c.iyy = 3.1e6; c.izz = 4.1e6; c.ixz = 0.0;
    c.thrust_max_per_engine_n = 120000.0;
    c.engine_spool_time_s = 1.2;
    c.cd0 = 0.022;
    c.oswald_efficiency = 0.80;
    c.cl_alpha = 4.9;
    c.cl_max_clean = 1.35;
    c.cl_max_landing = 2.10;
    c.stall_alpha_deg = 15.0;
    c.gear_height_m = 2.45;
    c.wheelbase_m = 12.6;
    c.track_m = 4.7;
    return c;
}

a320::AeroInput cruise() {
    a320::AeroInput in;
    in.alpha_rad = 3.0 * M_PI / 180.0;
    in.beta_rad = 0.0;
    in.qbar_pa = 12000.0;
    in.mach = 0.78;
    in.eas_m_s = 140.0;
    in.ground_effect_height_m = 100.0;
    return in;
}

void test_zero_and_finite() {
    const ::A320Config cfg = default_cfg();
    const a320::AeroForces z = a320::compute_aerodynamics(a320::AeroInput{}, cfg);
    CHECK(finite_all(z), "zero input produces non-finite output");
    CHECK(z.fx == 0.0 && z.fy == 0.0 && z.fz == 0.0, "zero qbar -> zero forces");
    CHECK(z.mx == 0.0 && z.my == 0.0 && z.mz == 0.0, "zero qbar -> zero moments");
    CHECK(z.cd > 0.0, "drag coefficient must be positive at rest");
}

void test_poisoned_inputs() {
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double inf = std::numeric_limits<double>::infinity();
    ::A320Config cfg = default_cfg();
    cfg.wing_area_m2 = nan; cfg.wing_span_m = inf; cfg.mac_m = 0.0;
    cfg.cd0 = nan; cfg.oswald_efficiency = inf; cfg.cl_alpha = nan;
    cfg.cl_max_clean = nan; cfg.cl_max_landing = -inf;
    a320::AeroInput in = cruise();
    in.alpha_rad = nan; in.beta_rad = inf; in.qbar_pa = nan; in.mach = inf;
    in.eas_m_s = nan; in.elevator_rad = nan; in.aileron_rad = inf;
    in.rudder_rad = nan; in.spoiler = inf; in.flap_rad = nan; in.slat_rad = inf;
    in.gear_position = nan; in.ground_effect_height_m = nan;
    in.pqr[0] = inf; in.pqr[1] = nan; in.pqr[2] = inf;
    const a320::AeroForces f = a320::compute_aerodynamics(in, cfg);
    CHECK(finite_all(f), "NaN/Inf inputs produced non-finite output");
    CHECK(f.cd > 0.0, "poisoned input still yields positive drag");
}

void test_lift_curve_and_stall() {
    const ::A320Config cfg = default_cfg();
    const double stall = cfg.stall_alpha_deg * M_PI / 180.0;
    a320::AeroInput in = cruise();
    in.mach = 0.2;   /* low speed: keep the CLmax peak near the nominal alpha */
    auto cl_at = [&](double a) {
        in.alpha_rad = a;
        return a320::compute_aerodynamics(in, cfg).cl;
    };
    const double cl0     = cl_at(0.0);
    const double cl5     = cl_at(5.0 * M_PI / 180.0);
    const double cl10    = cl_at(10.0 * M_PI / 180.0);
    const double cl_stall= cl_at(stall);
    const double cl20    = cl_at(20.0 * M_PI / 180.0);
    const double cl30    = cl_at(30.0 * M_PI / 180.0);
    CHECK(cl5 > cl0 && cl10 > cl5, "CL must rise monotonically before stall");
    CHECK(cl_stall > cl10, "CL still rising up to nominal stall angle");
    CHECK(cl20 < cl_stall, "CL rolls off beyond stall");
    CHECK(cl30 < cl20, "post-stall roll-off is monotone");
    CHECK(std::isfinite(cl30), "post-stall CL finite");

    /* Continuity: a 0.05 deg step must never produce a large CL jump. */
    double prev = cl_at(-5.0 * M_PI / 180.0);
    for (int i = 1; i <= 800; ++i) {
        const double a = (-5.0 + i * 0.05) * M_PI / 180.0;
        const double cur = cl_at(a);
        CHECK(std::abs(cur - prev) < 0.05, "CL discontinuity in alpha sweep");
        prev = cur;
    }
}

void test_high_lift_and_spoilers() {
    const ::A320Config cfg = default_cfg();
    a320::AeroInput in = cruise();
    in.alpha_rad = 6.0 * M_PI / 180.0;
    const a320::AeroForces clean = a320::compute_aerodynamics(in, cfg);

    in.flap_rad = 40.0 * M_PI / 180.0;
    in.slat_rad = 25.0 * M_PI / 180.0;
    const a320::AeroForces landing = a320::compute_aerodynamics(in, cfg);
    CHECK(landing.cl_max > clean.cl_max, "flaps/slats raise CLmax");
    CHECK(landing.cl > clean.cl, "flaps/slats raise CL at fixed alpha");
    CHECK(landing.cd > clean.cd, "high-lift devices raise drag");

    a320::AeroInput sp = cruise();
    sp.spoiler = 1.0;
    const a320::AeroForces with_sp = a320::compute_aerodynamics(sp, cfg);
    CHECK(with_sp.cd > clean.cd, "speedbrakes increase drag");
    CHECK(with_sp.cl < clean.cl, "speedbrakes reduce lift");

    a320::AeroInput gr = cruise();
    gr.gear_position = 1.0;
    CHECK(a320::compute_aerodynamics(gr, cfg).cd > clean.cd, "gear increases drag");
}

void test_drag_polar_and_mach() {
    const ::A320Config cfg = default_cfg();
    a320::AeroInput in = cruise();
    in.mach = 0.2;
    auto cd_at = [&](double a) {
        in.alpha_rad = a;
        return a320::compute_aerodynamics(in, cfg).cd;
    };
    const double cd0 = cd_at(0.0);
    const double cd4 = cd_at(4.0 * M_PI / 180.0);
    const double cd8 = cd_at(8.0 * M_PI / 180.0);
    CHECK(cd0 > 0.0 && cd4 > cd0 && cd8 > cd4, "drag polar is positive and rising");
    in.alpha_rad = 20.0 * M_PI / 180.0;
    CHECK(cd_at(20.0 * M_PI / 180.0) > cd8, "stall adds drag");

    in.alpha_rad = 3.0 * M_PI / 180.0;
    in.mach = 0.5;
    const double cd_low = a320::compute_aerodynamics(in, cfg).cd;
    in.mach = 0.90;
    const double cd_high = a320::compute_aerodynamics(in, cfg).cd;
    CHECK(cd_high > cd_low, "transonic drag rise");
}

void test_ground_effect() {
    const ::A320Config cfg = default_cfg();
    a320::AeroInput in = cruise();
    in.alpha_rad = 5.0 * M_PI / 180.0;
    in.ground_effect_height_m = 100.0;
    const a320::AeroForces hi = a320::compute_aerodynamics(in, cfg);
    in.ground_effect_height_m = 0.0;
    const a320::AeroForces lo = a320::compute_aerodynamics(in, cfg);
    CHECK(lo.cl > hi.cl, "ground effect raises CL");
    CHECK(lo.cd < hi.cd, "ground effect reduces induced drag");
    double prev_cl = lo.cl;
    for (int i = 1; i <= 50; ++i) {
        in.ground_effect_height_m = i;
        const double cur = a320::compute_aerodynamics(in, cfg).cl;
        CHECK(cur <= prev_cl + 1e-12, "ground effect fades monotonically");
        prev_cl = cur;
    }
}

void test_side_force_and_moments() {
    const ::A320Config cfg = default_cfg();
    a320::AeroInput in = cruise();
    in.alpha_rad = 0.0;
    in.mach = 0.2;
    const a320::AeroForces base = a320::compute_aerodynamics(in, cfg);

    in.rudder_rad = 10.0 * M_PI / 180.0;
    const a320::AeroForces rud = a320::compute_aerodynamics(in, cfg);
    CHECK(rud.cy < base.cy, "positive rudder -> negative side force (fin toward -y)");
    CHECK(rud.mz > base.mz, "positive rudder -> positive yaw moment (nose right)");

    in.rudder_rad = 0.0;
    /* Dihedral-effect sign convention (verified against the body-frame
     * geometry; see README "Dihedral effect / CL_BETA sign"):
     *   beta = atan2(v_body, u_body).  beta > 0 means the aircraft's velocity
     *   vector points RIGHT of the nose, i.e. the relative wind comes from the
     *   right/front.  The RIGHT (upwind) wing then sees MORE AoA and lifts
     *   more, so it rises: the aircraft rolls LEFT.  With +mx = right wing
     *   down, that is a NEGATIVE roll moment.  CL_BETA must therefore be
     *   negative.  This is the standard, stabilising C_l_beta < 0. */
    in.beta_rad = 5.0 * M_PI / 180.0;
    const a320::AeroForces beta = a320::compute_aerodynamics(in, cfg);
    CHECK(beta.cy < base.cy, "positive beta -> negative side force");
    CHECK(beta.mz > base.mz, "positive beta -> weathervane yaw (stable)");
    CHECK(beta.mx < base.mx, "positive beta -> negative roll (dihedral: upwind right wing rises)");

    in.beta_rad = -5.0 * M_PI / 180.0;
    const a320::AeroForces neg_beta = a320::compute_aerodynamics(in, cfg);
    CHECK(neg_beta.cy > base.cy, "negative beta -> positive side force (mirror)");
    CHECK(neg_beta.mz < base.mz, "negative beta -> negative yaw (mirror)");
    CHECK(neg_beta.mx > base.mx, "negative beta -> positive roll (mirror)");

    in.beta_rad = 0.0;
    in.elevator_rad = 10.0 * M_PI / 180.0;
    CHECK(a320::compute_aerodynamics(in, cfg).my > base.my,
          "positive elevator -> nose-up pitch moment");

    in.elevator_rad = 0.0;
    in.pqr[1] = 0.5;
    CHECK(a320::compute_aerodynamics(in, cfg).my < base.my,
          "positive pitch rate -> nose-down damping moment");
    in.pqr[1] = 0.0;
    in.pqr[0] = 0.5;
    CHECK(a320::compute_aerodynamics(in, cfg).mx < base.mx,
          "positive roll rate -> roll damping moment");
    in.pqr[0] = 0.0;
    in.pqr[2] = 0.5;
    CHECK(a320::compute_aerodynamics(in, cfg).mz < base.mz,
          "positive yaw rate -> yaw damping moment");
    in.pqr[2] = 0.0;
    in.aileron_rad = 10.0 * M_PI / 180.0;
    CHECK(a320::compute_aerodynamics(in, cfg).mx < base.mx,
          "positive aileron -> negative roll (seed sign convention)");
}

void test_scaling_and_axes() {
    const ::A320Config cfg = default_cfg();
    a320::AeroInput in = cruise();
    in.alpha_rad = 5.0 * M_PI / 180.0;
    const a320::AeroForces a = a320::compute_aerodynamics(in, cfg);
    in.qbar_pa *= 2.0;
    const a320::AeroForces c = a320::compute_aerodynamics(in, cfg);
    CHECK(std::abs(c.fx - 2.0 * a.fx) < 1e-6, "forces scale with qbar");
    CHECK(std::abs(c.my - 2.0 * a.my) < 1e-6, "moments scale with qbar");
    CHECK(std::abs(c.cl - a.cl) < 1e-12, "coefficients independent of qbar");
    const double expected_fz = -12000.0 * cfg.wing_area_m2 * a.cl;
    CHECK(std::abs(a.fz - expected_fz) < 1e-6 * std::max(1.0, std::abs(a.fz)),
          "lift is -fz = -qbar*S*CL");
}

} // namespace

int main() {
    test_zero_and_finite();
    test_poisoned_inputs();
    test_lift_curve_and_stall();
    test_high_lift_and_spoilers();
    test_drag_polar_and_mach();
    test_ground_effect();
    test_side_force_and_moments();
    test_scaling_and_axes();
    if (g_failures == 0) {
        std::printf("aero_selftest: ALL CHECKS PASSED\n");
        return 0;
    }
    std::printf("aero_selftest: %d CHECK(S) FAILED\n", g_failures);
    return 1;
}
