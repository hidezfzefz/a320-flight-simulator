/*
 * flight_model.cpp -- 6-DOF rigid-body integrator and C ABI entry points.
 *
 * OWNER: AGENT 04 (Flight Dynamics). Frozen contract: cpp/include/a320_ffi.h,
 *        cpp/include/a320_internal.hpp. Do not change either header.
 *
 * ---------------------------------------------------------------------------
 * NOTATION (Etkin / Stevens & Lewis conventions; all SI units)
 *
 *   R(q)      rotation matrix carrying BODY vectors into NED (quaternion q,
 *             stored (w,x,y,z)). R^T carries NED vectors into BODY.
 *   V_ned     inertial (ground-relative) velocity of the CG, expressed in NED.
 *   W_ned     air velocity in NED = steady wind + gust/turbulence disturbance.
 *   V_rel     air-relative velocity in NED = V_ned - W_ned.
 *   V_b       inertial velocity in BODY axes = R^T V_ned  -> (u, v, w).
 *   Va_b      air-relative velocity in BODY axes = R^T V_rel -> (ua, va, wa).
 *   pqr       body angular velocity (p, q, r) in rad/s.
 *   alpha     angle of attack  = atan2(wa, |ua|).
 *   beta      sideslip angle   = atan2(va, |ua|).
 *   qbar      dynamic pressure = 1/2 rho |Va|^2.
 *   X,Y,Z     body-axis aerodynamic + propulsive + gravitational forces.
 *   L,M,N     body-axis roll / pitch / yaw moments.
 *   Ixx,Iyy,Izz  principal moments of inertia about body axes.
 *
 * THE WIND CONVERSION (the seed's known bug, fixed here)
 * ------------------------------------------------------
 * Aerodynamics depends on the velocity RELATIVE TO THE AIR MASS, while the
 * 6-DOF state vector is the INERTIAL (ground-relative) velocity. The two must
 * not be mixed:
 *
 *   * Va_b = R^T (V_ned - W_ned) is used ONLY for air data (alpha, beta, TAS,
 *     EAS, Mach, qbar) and for AeroInput.uvw.
 *   * V_b  = R^T V_ned              is the integrated state. The translational
 *     EOM dV_b/dt = F/m - omega x V_b uses this inertial velocity in the
 *     Coriolis (transport) term, not Va_b.
 *   * After integration, V_ned_new = R(q_new) V_b_new. NO wind is added here:
 *     wind already entered through the aerodynamic forces. (The seed wrongly
 *     integrated the air-relative velocity and added wind back afterwards;
 *     that is only valid for a non-rotating, constant-wind approximation and
 *     is inconsistent with the Coriolis term. It also re-used the *inertial*
 *     velocity in the aero path after ground contact -- the bug fixed below.)
 *
 * A320PhysicsState::uvw is defined as the INERTIAL velocity in body axes
 * (V_b), consistent with the ground-contact module which writes the same
 * quantity. Air-relative body velocity is kept internal to this file.
 *
 * INTEGRATOR: semi-implicit (symplectic/Euler-Cromer) Euler. See README.md for
 * the stability analysis and the justification over RK4 (stateful submodules).
 * ---------------------------------------------------------------------------
 */

#include "a320_internal.hpp"

#include "aerodynamics.hpp"
#include "engine_model.hpp"
#include "ground.hpp"
#include "atmosphere.hpp"

#include <algorithm>
#include <cmath>
#include <new>

namespace a320 {

/* ============================================================ quaternions */
/* Shared implementations: other modules call these through a320_internal.hpp. */

Quat quat_normalize(const Quat &q) {
    const double n2 = q.w*q.w + q.x*q.x + q.y*q.y + q.z*q.z;
    if (!std::isfinite(n2) || n2 < 1.0e-12) return Quat{}; // -> identity
    const double n = std::sqrt(n2);
    return Quat{q.w/n, q.x/n, q.y/n, q.z/n};
}

Quat quat_multiply(const Quat &a, const Quat &b) {
    return Quat{
        a.w*b.w - a.x*b.x - a.y*b.y - a.z*b.z,
        a.w*b.x + a.x*b.w + a.y*b.z - a.z*b.y,
        a.w*b.y - a.x*b.z + a.y*b.w + a.z*b.x,
        a.w*b.z + a.x*b.y - a.y*b.x + a.z*b.w
    };
}

Vec3 quat_rotate(const Quat &q, const Vec3 &v) {
    const Quat p{0.0, v.x, v.y, v.z};
    const Quat qi{q.w, -q.x, -q.y, -q.z};
    const Quat r = quat_multiply(quat_multiply(q, p), qi);
    return Vec3{r.x, r.y, r.z};
}

Vec3 quat_conjugate_rotate(const Quat &q, const Vec3 &v) {
    const Quat p{0.0, v.x, v.y, v.z};
    const Quat qi{q.w, -q.x, -q.y, -q.z};
    const Quat r = quat_multiply(quat_multiply(qi, p), q);
    return Vec3{r.x, r.y, r.z};
}

void quat_to_euler(const Quat &qin, double &phi, double &theta, double &psi) {
    const Quat q = quat_normalize(qin);
    // 3-2-1 (ZYX) sequence, NED body-to-nav convention.
    const double r11 = 1.0 - 2.0*(q.y*q.y + q.z*q.z);
    const double r21 = 2.0*(q.x*q.y + q.w*q.z);
    const double r31 = 2.0*(q.x*q.z - q.w*q.y);
    const double r32 = 2.0*(q.y*q.z + q.w*q.x);
    const double r33 = 1.0 - 2.0*(q.x*q.x + q.y*q.y);
    phi   = std::atan2(r32, r33);
    theta = std::asin(std::clamp(-r31, -1.0, 1.0));
    psi   = std::atan2(r21, r11);
}

Quat euler_to_quat(double phi, double theta, double psi) {
    const double c1 = std::cos(phi*0.5),   s1 = std::sin(phi*0.5);
    const double c2 = std::cos(theta*0.5), s2 = std::sin(theta*0.5);
    const double c3 = std::cos(psi*0.5),   s3 = std::sin(psi*0.5);
    return quat_normalize(Quat{
        c1*c2*c3 + s1*s2*s3,
        s1*c2*c3 - c1*s2*s3,
        c1*s2*c3 + s1*c2*s3,
        c1*c2*s3 - s1*s2*c3
    });
}

Quat integrate_quaternion(const Quat &q, const Vec3 &pqr, double dt) {
    /* Exact exponential map for a CONSTANT body-frame angular rate:
     *   q(k+1) = q(k) (x) exp( 1/2 [0, omega*dt] ).
     * This is exact for piecewise-constant pqr (as produced by a 120 Hz step),
     * conserves the unit norm analytically, and improves on the first-order
     * q + 0.5*q*omega*dt truncation while remaining deterministic. */
    const double tx = pqr.x * dt, ty = pqr.y * dt, tz = pqr.z * dt;
    const double theta2 = tx*tx + ty*ty + tz*tz;
    Quat dq;
    if (!std::isfinite(theta2) || theta2 < 1.0e-24) {
        // Small-angle expansion: cos(dtheta/2) ~ 1, sin(dtheta/2)/dtheta ~ 1/2.
        dq = quat_normalize(Quat{1.0, 0.5*tx, 0.5*ty, 0.5*tz});
    } else {
        const double theta = std::sqrt(theta2);
        const double s = std::sin(0.5*theta) / theta;
        dq = Quat{std::cos(0.5*theta), s*tx, s*ty, s*tz};
    }
    return quat_normalize(quat_multiply(q, dq));
}

/* ============================================================ local helpers */
namespace {

/* Sanity limits, all far outside the documented A320 envelope. They exist to
 * guarantee determinism/finite output under corrupt inputs, NOT as a model. */
constexpr double kMaxPositionM  = 1.0e7;    // ~10,000 km from datum
constexpr double kMaxSpeedMps   = 400.0;    // ~778 kt (above A320 VMO)
constexpr double kMaxRateRps    = 5.0;      // ~286 deg/s in any axis
constexpr double kMaxAccelMps2  = 100.0;    // ~10 g
constexpr double kMinMassKg     = 1.0;
constexpr double kMaxMassKg     = 4.0e5;
constexpr double kMinInertia    = 1.0;      // kg m^2
constexpr double kMaxInertia    = 1.0e8;
constexpr double kMaxWindMps    = 150.0;
constexpr double kMaxQbarPa     = 1.0e7;
constexpr double kMaxForceN     = 1.0e7;
constexpr double kMaxMomentNm   = 1.0e8;
constexpr double kMaxWheelRadS  = 1.0e4;
constexpr double kRho0          = 1.225;    // ISA sea-level density, kg/m^3

inline double finite_or(double v, double fallback) noexcept {
    return std::isfinite(v) ? v : fallback;
}

inline double bounded(double v, double lo, double hi, double fallback) noexcept {
    return std::clamp(finite_or(v, fallback), lo, hi);
}

inline void bound_vec3(double *v, double limit, double fallback = 0.0) noexcept {
    for (int i = 0; i < 3; ++i) v[i] = bounded(v[i], -limit, limit, fallback);
}

inline double norm3(double x, double y, double z) noexcept {
    return std::sqrt(x*x + y*y + z*z);
}

Quat sanitized_quat(const double q[4]) noexcept {
    Quat out{finite_or(q[0], 1.0), finite_or(q[1], 0.0),
             finite_or(q[2], 0.0), finite_or(q[3], 0.0)};
    const double n2 = out.w*out.w + out.x*out.x + out.y*out.y + out.z*out.z;
    if (!std::isfinite(n2) || n2 < 1.0e-12) return Quat{}; // identity
    return quat_normalize(out);
}

/* Guard every value that the dynamics reads from the Rust-owned INPUT block.
 * Runs at the top of a320_step so no downstream calculation can see NaN/Inf. */
void sanitize_inputs(A320PhysicsState &s, const A320Config &cfg) noexcept {
    bound_vec3(s.position_ned, kMaxPositionM);
    bound_vec3(s.velocity_ned, kMaxSpeedMps);
    bound_vec3(s.uvw, kMaxSpeedMps);            // overwritten later, guard anyway

    const Quat q = sanitized_quat(s.quat);
    s.quat[0] = q.w; s.quat[1] = q.x; s.quat[2] = q.y; s.quat[3] = q.z;

    bound_vec3(s.pqr, kMaxRateRps);
    s.mass_kg = bounded(s.mass_kg, kMinMassKg, kMaxMassKg, cfg.mass_empty_kg);
    bound_vec3(s.cg_offset, 10.0);
    s.inertia[0] = bounded(s.inertia[0], kMinInertia, kMaxInertia, cfg.ixx);
    s.inertia[1] = bounded(s.inertia[1], kMinInertia, kMaxInertia, cfg.iyy);
    s.inertia[2] = bounded(s.inertia[2], kMinInertia, kMaxInertia, cfg.izz);

    s.elevator_rad = bounded(s.elevator_rad, -1.0, 1.0, 0.0);
    s.aileron_rad  = bounded(s.aileron_rad,  -1.0, 1.0, 0.0);
    s.rudder_rad   = bounded(s.rudder_rad,   -1.0, 1.0, 0.0);
    s.spoiler      = bounded(s.spoiler,      0.0,  1.0, 0.0);
    s.flap_rad     = bounded(s.flap_rad,     0.0,  1.2, 0.0); // ~69 deg max
    s.slat_rad     = bounded(s.slat_rad,     0.0,  1.0, 0.0);
    for (int i = 0; i < 2; ++i) {
        s.throttle[i] = bounded(s.throttle[i], 0.0, 1.0, 0.0);
        s.brake[i]    = bounded(s.brake[i],    0.0, 1.0, 0.0);
    }
    s.gear_position = bounded(s.gear_position, 0.0, 1.0, 0.0);
    s.steering_rad  = bounded(s.steering_rad, -1.0, 1.0, 0.0);
    s.parking_brake = s.parking_brake ? 1 : 0;
    s.on_ground     = s.on_ground ? 1 : 0;   // seed only; contact is authoritative

    s.rho_kg_m3      = bounded(s.rho_kg_m3,      0.01,    2.0,    kRho0);
    s.temperature_k  = bounded(s.temperature_k,  150.0,   400.0,  T0_DEFAULT);
    s.pressure_pa    = bounded(s.pressure_pa,    100.0,   2.0e5,  P0_DEFAULT);
    s.speed_of_sound = bounded(s.speed_of_sound, 100.0,   500.0,  340.0);
    bound_vec3(s.wind_ned,       kMaxWindMps);
    bound_vec3(s.turbulence_ned, kMaxWindMps);
    s.ground_elevation_m = bounded(s.ground_elevation_m,
                                   -kMaxPositionM, kMaxPositionM, 0.0);
}

/* Final guard: every double field in the transfer struct is finite and bounded
 * before it crosses back to Rust. Also catches any field we did not write. */
void sanitize_outputs(A320PhysicsState &s) noexcept {
    bound_vec3(s.position_ned, kMaxPositionM);
    bound_vec3(s.velocity_ned, kMaxSpeedMps);
    bound_vec3(s.uvw, kMaxSpeedMps);

    const Quat q = sanitized_quat(s.quat);
    s.quat[0] = q.w; s.quat[1] = q.x; s.quat[2] = q.y; s.quat[3] = q.z;
    bound_vec3(s.pqr, kMaxRateRps);

    s.qbar_pa  = bounded(s.qbar_pa,  0.0, kMaxQbarPa, 0.0);
    s.alpha_rad = bounded(s.alpha_rad, -3.15, 3.15, 0.0);
    s.beta_rad  = bounded(s.beta_rad,  -3.15, 3.15, 0.0);
    s.tas_m_s   = bounded(s.tas_m_s,   0.0, kMaxSpeedMps, 0.0);
    s.eas_m_s   = bounded(s.eas_m_s,   0.0, kMaxSpeedMps, 0.0);
    s.mach      = bounded(s.mach,      0.0, 3.0, 0.0);

    s.lift_n       = bounded(s.lift_n,       -kMaxForceN, kMaxForceN, 0.0);
    s.drag_n       = bounded(s.drag_n,       -kMaxForceN, kMaxForceN, 0.0);
    s.side_force_n = bounded(s.side_force_n, -kMaxForceN, kMaxForceN, 0.0);
    s.pitch_mom    = bounded(s.pitch_mom,    -kMaxMomentNm, kMaxMomentNm, 0.0);
    s.roll_mom     = bounded(s.roll_mom,     -kMaxMomentNm, kMaxMomentNm, 0.0);
    s.yaw_mom      = bounded(s.yaw_mom,      -kMaxMomentNm, kMaxMomentNm, 0.0);

    for (int i = 0; i < 2; ++i) {
        s.n1[i]               = bounded(s.n1[i],               0.0, 120.0, 0.0);
        s.n2[i]               = bounded(s.n2[i],               0.0, 120.0, 0.0);
        s.egt_c[i]            = bounded(s.egt_c[i],           -100.0, 2000.0, 15.0);
        s.fuel_flow_kg_s[i]   = bounded(s.fuel_flow_kg_s[i],    0.0, 10.0, 0.0);
        s.thrust_n[i]         = bounded(s.thrust_n[i],          0.0, 4.0e5, 0.0);
        s.oil_pressure_psi[i] = bounded(s.oil_pressure_psi[i],  0.0, 200.0, 0.0);
        s.vibration[i]        = bounded(s.vibration[i],         0.0, 10.0, 0.0);
        s.engine_running[i]   = s.engine_running[i] ? 1 : 0;
    }

    bound_vec3(s.accel_body, kMaxAccelMps2);
    for (int i = 0; i < 4; ++i)
        s.gear_compression[i] = bounded(s.gear_compression[i], 0.0, 1.0, 0.0);
    for (int i = 0; i < 3; ++i)
        s.wheel_speed[i] = bounded(s.wheel_speed[i], -kMaxWheelRadS,
                                   kMaxWheelRadS, 0.0);
    s.g_load = bounded(s.g_load, -10.0, 20.0, 1.0);

    /* Contact bitmask is authoritative for on_ground. The ground module sets
     * it from gear geometry; never report "on ground" with zero contact. */
    s.contact &= 0x7;
    s.on_ground = (s.contact != 0) ? 1 : 0;
}

} // namespace

/* ==================================================================== Impl */
/* All mutable state lives in this per-handle struct: no globals, no statics. */
struct Impl {
    A320Config cfg{};
    EngineModel engines[2];
    bool engine_fuel[2]   = {false, false};
    bool engine_starter[2] = {false, false};
    bool engine_igniter[2] = {false, false};
    bool initialized = false;
};

/* Documented A320-200 / CFM56-5B engineering estimates. Not verified data. */
void config_defaults(A320Config &c) {
    c.mass_empty_kg          = 42100.0;
    c.mass_max_takeoff_kg    = 77000.0;
    c.wing_area_m2           = 122.6;
    c.wing_span_m            = 34.1;
    c.mac_m                  = 4.19;
    c.cg_ref_x_m             = 0.0;
    c.ixx                    = 1.4e6;
    c.iyy                    = 3.1e6;
    c.izz                    = 4.1e6;
    c.ixz                    = 0.0;   // neglected: not exposed in transfer state
    c.thrust_max_per_engine_n = 120000.0;
    c.engine_spool_time_s    = 1.2;
    c.cd0                    = 0.022;
    c.oswald_efficiency      = 0.80;
    c.cl_alpha               = 4.9;
    c.cl_max_clean           = 1.35;
    c.cl_max_landing         = 2.10;
    c.stall_alpha_deg        = 15.0;
    c.gear_height_m          = 2.45;
    // Verified public A320 geometry (data/aircraft/a320/aircraft.json; see also
    // docs/data-sources/PERFORMANCE.md). The seed's 12.6 / 4.7 were a rounded
    // wheelbase and an incorrect track respectively.
    c.wheelbase_m            = 12.64;
    c.track_m                = 7.59;
}

namespace {

/* Validate a caller-supplied configuration so a NaN/negative value cannot
 * poison the dynamics. Invalid entries fall back to the documented estimate. */
void sanitize_config(A320Config &c) noexcept {
    A320Config d{};
    config_defaults(d);
    const auto fix = [](double &v, double def, double lo, double hi) noexcept {
        v = (std::isfinite(v) && v >= lo && v <= hi) ? v : def;
    };
    fix(c.mass_empty_kg,           d.mass_empty_kg,           1000.0, 4.0e5);
    fix(c.mass_max_takeoff_kg,     d.mass_max_takeoff_kg,      1000.0, 4.0e5);
    fix(c.wing_area_m2,            d.wing_area_m2,            10.0,   1000.0);
    fix(c.wing_span_m,             d.wing_span_m,             5.0,    100.0);
    fix(c.mac_m,                   d.mac_m,                   0.5,    20.0);
    fix(c.cg_ref_x_m,              d.cg_ref_x_m,             -100.0,  100.0);
    fix(c.ixx,                     d.ixx,                     1.0,    1.0e9);
    fix(c.iyy,                     d.iyy,                     1.0,    1.0e9);
    fix(c.izz,                     d.izz,                     1.0,    1.0e9);
    fix(c.ixz,                     d.ixz,                    -1.0e8,  1.0e8);
    fix(c.thrust_max_per_engine_n, d.thrust_max_per_engine_n,  0.0,   1.0e6);
    fix(c.engine_spool_time_s,     d.engine_spool_time_s,      0.1,   60.0);
    fix(c.cd0,                     d.cd0,                      0.001, 1.0);
    fix(c.oswald_efficiency,       d.oswald_efficiency,        0.1,   1.5);
    fix(c.cl_alpha,                d.cl_alpha,                 0.1,   20.0);
    fix(c.cl_max_clean,            d.cl_max_clean,             0.1,   10.0);
    fix(c.cl_max_landing,          d.cl_max_landing,           0.1,   20.0);
    fix(c.stall_alpha_deg,         d.stall_alpha_deg,          1.0,   60.0);
    fix(c.gear_height_m,           d.gear_height_m,            0.1,   20.0);
    fix(c.wheelbase_m,             d.wheelbase_m,              1.0,   100.0);
    fix(c.track_m,                 d.track_m,                  1.0,   50.0);
}

} // namespace

} // namespace a320

/* ================================================================ C ABI === */
extern "C" {

int32_t a320_api_version(void) { return A320_FFI_API_VERSION; }

const char *a320_version_string(void) {
    return "a320_physics 0.2.0 (semi-implicit Euler 6-DOF; documented estimates)";
}

A320Status a320_config_default(A320Config *cfg) {
    if (!cfg) return A320_ERR_NULL_POINTER;
    a320::config_defaults(*cfg);
    return A320_OK;
}

A320Handle *a320_create(const A320Config *cfg) {
    a320::Impl *impl = new (std::nothrow) a320::Impl();
    if (!impl) return nullptr;
    if (cfg) {
        impl->cfg = *cfg;
        a320::sanitize_config(impl->cfg);     // internal helper; see above
    } else {
        a320::config_defaults(impl->cfg);
    }
    return reinterpret_cast<A320Handle *>(impl);
}

void a320_destroy(A320Handle *handle) {
    delete reinterpret_cast<a320::Impl *>(handle); // delete(nullptr) is safe
}

A320Status a320_reset(A320Handle *handle, const A320PhysicsState *state) {
    if (!handle || !state) return A320_ERR_NULL_POINTER;
    a320::Impl *impl = reinterpret_cast<a320::Impl *>(handle);
    // Reset spool/filter state. Control flags set via a320_set_engine_control
    // are commands (not integrator state) and deliberately persist across reset.
    const double n1 = std::clamp(a320::finite_or(state->n1[0], 0.0), 0.0, 120.0);
    const double n2 = std::clamp(a320::finite_or(state->n2[0], 0.0), 0.0, 120.0);
    impl->engines[0].reset(n1, n2);
    impl->engines[1].reset(n1, n2);
    impl->initialized = true;
    return A320_OK;
}

A320Status a320_set_engine_control(A320Handle *handle, int32_t engine,
                                   int32_t fuel_on, int32_t starter,
                                   int32_t igniter) {
    if (!handle) return A320_ERR_NULL_POINTER;
    if (engine < 0 || engine > 1) return A320_ERR_INVALID_ARG;
    a320::Impl *impl = reinterpret_cast<a320::Impl *>(handle);
    impl->engine_fuel[engine]   = fuel_on != 0;
    impl->engine_starter[engine] = starter != 0;
    impl->engine_igniter[engine] = igniter != 0;
    return A320_OK;
}

A320Status a320_step(A320Handle *handle, A320PhysicsState *s, double dt) {
    using namespace a320;

    if (!handle || !s) return A320_ERR_NULL_POINTER;
    if (!std::isfinite(dt) || !(dt > 0.0) || dt > 0.1) return A320_ERR_INVALID_ARG;
    Impl *impl = reinterpret_cast<Impl *>(handle);
    if (!impl->initialized) return A320_ERR_NOT_INITIALIZED;

    const A320Config &cfg = impl->cfg;

    /* 0. Make every input finite before any arithmetic touches it. */
    sanitize_inputs(*s, cfg);

    /* 1. Gear/contact constraint FIRST: it writes on_ground and contact from
     *    geometry (and may adjust attitude via nosewheel steering). Those are
     *    authoritative for the rest of this step. The seed consulted the stale
     *    input seed instead; we reinforce the invariant after the call.
     *
     *    NED sign convention (confirmed): z is positive DOWN, so a CG at rest
     *    on the gear sits at z_ned = -(ground_elevation_m + gear_height_m),
     *    NOT +gear_height_m. The correct contact test is therefore
     *    z_ned >= -(ground_elevation_m + gear_height_m) - tolerance. AGENT 08
     *    owns cpp/ground_physics and is correcting that helper separately;
     *    this module never flips the sign of position_ned[2] itself. */
    apply_ground_contact(*s, cfg, dt);
    s->on_ground = (s->contact != 0) ? 1 : 0;

    /* 2. Kinematics and air data. */
    const Quat q = quat_normalize(Quat{s->quat[0], s->quat[1],
                                       s->quat[2], s->quat[3]});
    const Vec3 v_ned{s->velocity_ned[0], s->velocity_ned[1], s->velocity_ned[2]};
    const Vec3 wind_ned{s->wind_ned[0] + s->turbulence_ned[0],
                        s->wind_ned[1] + s->turbulence_ned[1],
                        s->wind_ned[2] + s->turbulence_ned[2]};
    const Vec3 v_rel_ned{v_ned.x - wind_ned.x,
                         v_ned.y - wind_ned.y,
                         v_ned.z - wind_ned.z};

    /* Two DIFFERENT body-frame velocities -- see file header. */
    const Vec3 va_b = quat_conjugate_rotate(q, v_rel_ned); // air-relative (aero)
    const Vec3 vb   = quat_conjugate_rotate(q, v_ned);     // inertial (state)

    const double tas  = norm3(va_b.x, va_b.y, va_b.z);
    const double rho  = s->rho_kg_m3;         // sanitized in [0.01, 2.0]
    const double a_s  = s->speed_of_sound;    // sanitized in [100, 500]
    const double eas  = tas * std::sqrt(rho / kRho0);
    const double mach = tas / a_s;
    // |u| denominators avoid alpha/beta flipping in reverse-flight transients.
    const double u_abs = std::max(1.0e-3, std::abs(va_b.x));
    const double alpha = tas > 1.0 ? std::atan2(va_b.z, u_abs) : 0.0;
    const double beta  = tas > 1.0 ? std::atan2(va_b.y, u_abs) : 0.0;
    const double qbar  = dynamic_pressure(rho, tas);

    /* 3. Engines. Control flags come only from a320_set_engine_control; the
     *    throttle lever comes from the input state (0..1). */
    for (int i = 0; i < 2; ++i) {
        EngineControl ec;
        ec.throttle = s->throttle[i];
        ec.fuel_on   = impl->engine_fuel[i];
        ec.starter   = impl->engine_starter[i];
        ec.igniter   = impl->engine_igniter[i];
        impl->engines[i].update(dt, ec, cfg, rho, mach, -s->position_ned[2]);
        const EngineSnapshot sn = impl->engines[i].snapshot();
        s->n1[i]             = sn.n1;
        s->n2[i]             = sn.n2;
        s->egt_c[i]          = sn.egt_c;
        s->fuel_flow_kg_s[i] = sn.fuel_flow_kg_s;
        s->thrust_n[i]       = sn.thrust_n;
        s->oil_pressure_psi[i] = sn.oil_pressure_psi;
        s->vibration[i]      = sn.vibration;
        s->engine_running[i] = sn.running ? 1 : 0;
    }

    /* 4. Aerodynamic force and moment (body axes) from the air-relative state. */
    AeroInput ai;
    ai.alpha_rad = alpha; ai.beta_rad = beta; ai.qbar_pa = qbar;
    ai.mach = mach; ai.eas_m_s = eas;
    ai.elevator_rad = s->elevator_rad;
    ai.aileron_rad  = s->aileron_rad;
    ai.rudder_rad   = s->rudder_rad;
    ai.spoiler      = s->spoiler;
    ai.flap_rad     = s->flap_rad;
    ai.slat_rad     = s->slat_rad;
    ai.gear_position = s->gear_position;
    ai.pqr[0] = s->pqr[0]; ai.pqr[1] = s->pqr[1]; ai.pqr[2] = s->pqr[2];
    ai.uvw[0] = va_b.x; ai.uvw[1] = va_b.y; ai.uvw[2] = va_b.z;
    ai.on_ground = s->on_ground != 0;
    // Height above terrain. NED z is positive down and ground_elevation_m is
    // height above datum (positive up), so AGL = -z_ned - elevation. A parked
    // CG is at z_ned = -(elevation + gear_height) => AGL = gear_height.
    ai.ground_effect_height_m = std::clamp(
        -s->position_ned[2] - s->ground_elevation_m, 0.0, 100.0);
    const AeroForces af = compute_aerodynamics(ai, cfg);

    /* 5. Force balance (body axes).
     *    F = F_aero + F_thrust + m * g_body,  g_body = R^T (0,0,g0).
     *    Thrust acts along body +x (two engines, summed). */
    const Vec3 g_body = quat_conjugate_rotate(q, Vec3{0.0, 0.0, G0});
    const double mass = s->mass_kg;
    const Vec3 f_aero{af.fx, af.fy, af.fz};
    const Vec3 f_thrust{s->thrust_n[0] + s->thrust_n[1], 0.0, 0.0};
    const Vec3 f_total{f_aero.x + f_thrust.x + g_body.x * mass,
                       f_aero.y + f_thrust.y + g_body.y * mass,
                       f_aero.z + f_thrust.z + g_body.z * mass};

    /* 6. Rotational dynamics: Euler's rigid-body equations about principal
     *    axes: I*omega_dot = M - omega x (I*omega), expanded below.
     *    (Product of inertia ixz is not representable in the transfer state;
     *     treated as zero -- valid for the near-symmetric A320.) */
    const double Ixx = s->inertia[0], Iyy = s->inertia[1], Izz = s->inertia[2];
    const double p = s->pqr[0], qq = s->pqr[1], r = s->pqr[2];
    const double p_dot = (af.mx + (Iyy - Izz) * qq * r) / Ixx;
    const double q_dot = (af.my + (Izz - Ixx) * r * p) / Iyy;
    const double r_dot = (af.mz + (Ixx - Iyy) * p * qq) / Izz;

    /* 7. Semi-implicit Euler: advance omega first, then use the NEW omega in
     *    the Coriolis term and the quaternion update (symplectic coupling). */
    const double p_new = bounded(p + p_dot * dt, -kMaxRateRps, kMaxRateRps, p);
    const double q_new = bounded(qq + q_dot * dt, -kMaxRateRps, kMaxRateRps, qq);
    const double r_new = bounded(r + r_dot * dt, -kMaxRateRps, kMaxRateRps, r);
    const Vec3 omega{p_new, q_new, r_new};

    /* 8. Translational EOM: dV_b/dt = F/m - omega x V_b.
     *    The seed ADDED the transport term; the correct sign is MINUS. */
    const Vec3 coriolis{omega.y * vb.z - omega.z * vb.y,
                        omega.z * vb.x - omega.x * vb.z,
                        omega.x * vb.y - omega.y * vb.x};
    const Vec3 a_body{f_total.x / mass - coriolis.x,
                      f_total.y / mass - coriolis.y,
                      f_total.z / mass - coriolis.z};

    Vec3 vb_new{vb.x + a_body.x * dt, vb.y + a_body.y * dt, vb.z + a_body.z * dt};
    const double speed = norm3(vb_new.x, vb_new.y, vb_new.z);
    if (speed > kMaxSpeedMps) {
        const double k = kMaxSpeedMps / speed;
        vb_new.x *= k; vb_new.y *= k; vb_new.z *= k;
    }

    /* 9. Attitude, then inertial velocity: V_ned_new = R(q_new) V_b_new.
     *    Wind is NOT re-added here -- it only entered via aerodynamics. */
    const Quat q_new_q = integrate_quaternion(q, omega, dt);
    const Vec3 v_ned_new = quat_rotate(q_new_q, vb_new);

    s->quat[0] = q_new_q.w; s->quat[1] = q_new_q.x;
    s->quat[2] = q_new_q.y; s->quat[3] = q_new_q.z;
    s->pqr[0] = p_new; s->pqr[1] = q_new; s->pqr[2] = r_new;
    s->uvw[0] = vb_new.x; s->uvw[1] = vb_new.y; s->uvw[2] = vb_new.z;
    s->velocity_ned[0] = v_ned_new.x;
    s->velocity_ned[1] = v_ned_new.y;
    s->velocity_ned[2] = v_ned_new.z;
    s->position_ned[0] += v_ned_new.x * dt;
    s->position_ned[1] += v_ned_new.y * dt;
    s->position_ned[2] += v_ned_new.z * dt;

    /* 10. Derived output telemetry. On ground, the ground module's estimates
     *     of accel_body / g_load are preserved (it owns the contact model). */
    if (s->on_ground == 0) {
        s->accel_body[0] = a_body.x;
        s->accel_body[1] = a_body.y;
        s->accel_body[2] = a_body.z;
        // Load factor = |non-gravitational specific force| / g0.
        const Vec3 f_nongrav{f_aero.x + f_thrust.x,
                             f_aero.y + f_thrust.y,
                             f_aero.z + f_thrust.z};
        s->g_load = norm3(f_nongrav.x, f_nongrav.y, f_nongrav.z) / (mass * G0);
    }

    s->qbar_pa = qbar; s->alpha_rad = alpha; s->beta_rad = beta;
    s->tas_m_s = tas; s->eas_m_s = eas; s->mach = mach;
    s->lift_n = -af.fz; s->drag_n = -af.fx; s->side_force_n = af.fy;
    s->pitch_mom = af.my; s->roll_mom = af.mx; s->yaw_mom = af.mz;

    /* 11. Final finite/magnitude guard over the whole transfer struct. */
    sanitize_outputs(*s);
    return A320_OK;
}

} // extern "C"
