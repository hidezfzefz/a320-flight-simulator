// Landing-gear contact, strut compression, tyre friction, braking and
// nosewheel steering. Owner: TEAM D / ROLE 1 (ground_physics refinement).
//
// All constants below are ENGINEERING ESTIMATES chosen for numerical
// stability at 1/120 s; they are not verified A320 type-design data.
// Antiskid modulation itself is performed by the Rust hydraulics module
// (wheel brakes arrive here already modulated); this module only reflects
// the resulting slip in the wheel-speed outputs.
//
// ---------------------------------------------------------------------------
// Contact geometry (refinement for the physical landing sequence)
// ---------------------------------------------------------------------------
// The original implementation tested contact using the CG height relative to
// the LEVEL rest height only. That is correct for a parked or takeoff-roll
// aircraft, but it is wrong for a flare: with the nose 5-10 deg up the main
// wheels touch the runway while the CG is still ~1 m above the level rest
// point. The old gate therefore reported "airborne" during a flare and the
// aircraft penetrated the runway before contact registered.
//
// Contact is now decided from the LOWEST GEAR ATTACHMENT POINT, rotated by the
// current attitude. The CG-based penetration is retained only as the spring
// reference. This keeps the documented static-rest behaviour and the native
// C++ contact tests unchanged (level attitude => identical numbers) while
// allowing main-gear-first touchdown at a realistic flare attitude.
#include "a320_internal.hpp"

#include <algorithm>
#include <cmath>

namespace a320 {
namespace {

constexpr double NOSE_RADIUS_M = 0.35;          /* estimate */
constexpr double MAIN_RADIUS_M = 0.55;          /* estimate */
constexpr double MAX_STROKE_M = 0.35;           /* estimate */
constexpr double CONTACT_TOL_M = 0.10;          /* gear contact tolerance */
/* Extra tolerance while already on ground: prevents contact chatter when the
 * lowest gear lifts a few centimetres during a pitch change after touchdown.
 * It is deliberately small enough that a genuine takeoff rotation still
 * releases contact once aerodynamic lift carries the aircraft away. */
constexpr double CONTACT_LATCH_TOL_M = 0.20;
constexpr double ROLL_MU = 0.02;                /* rolling resistance */
constexpr double BRAKE_MU = 0.40;               /* dry-runway braking mu (est) */
constexpr double SPOILER_DECEL_M_S2 = 0.04 * G0;/* spoiler drag, estimate */
constexpr double OMEGA2 = 110.0;                /* strut stiffness / mass, 1/s^2 */
/* Static sag chosen so the spring reaction equals gravity (k/m * sag = g). */
constexpr double STATIC_COMPRESSION_M = G0 / OMEGA2;
constexpr double DAMPING_RATIO = 0.70;
/* Excess sink rate above which the damper absorbs impact energy. */
constexpr double LANDING_IMPACT_SPEED_M_S = 0.50;
/* On-ground roll restraint (wing/main-gear geometric stiffness). Units 1/s.
 * The integrator adds aerodynamic moments AFTER this call, so these gains are
 * chosen large enough to overwhelm a steady dihedral/crosswind rolling moment
 * yet small enough that k*dt << 1 at 1/120 s. */
constexpr double ROLL_STIFFNESS = 4.0;          /* rad/s per rad bank */
constexpr double ROLL_DAMPING = 0.8;            /* rad/s per rad/s roll rate */
constexpr double ROLL_RATE_MAX = 1.0;           /* rad/s */
constexpr double MAX_UP_ACCEL = 8.0 * G0;       /* cap ground reaction */
constexpr double MAX_REBOUND_M_S = 1.5;
constexpr double STEER_TAU_S = 0.30;
constexpr double STEER_MAX_RAD = 0.70;
constexpr double MAX_YAW_RATE = 1.0;            /* rad/s */
constexpr double DIFF_BRAKE_YAW_GAIN = 0.15;    /* rad/s per brake differential */
constexpr double BRAKE_SLIP_FACTOR = 0.35;      /* wheel slip at full brake */
constexpr double MIN_SPEED_M_S = 1.0e-4;
constexpr double WHEEL_SPINDOWN_TAU_S = 4.0;
constexpr double DEFAULT_DT_S = 1.0 / 120.0;

/* Body-frame gear attachment points: nose ahead of CG, mains behind and
 * outboard. The body +z axis points DOWN, so the unloaded strut length is a
 * positive body-z offset from the CG. */
struct GearPoint { double x, y; int bit; double load_fraction; };

double finite_or(double v, double fallback) {
    return std::isfinite(v) ? v : fallback;
}

bool state_finite(const A320PhysicsState &s) {
    for (int i = 0; i < 3; ++i) {
        if (!std::isfinite(s.position_ned[i]) || !std::isfinite(s.velocity_ned[i])
            || !std::isfinite(s.wheel_speed[i]) || !std::isfinite(s.pqr[i]))
            return false;
    }
    for (int i = 0; i < 2; ++i) {
        if (!std::isfinite(s.brake[i])) return false;
    }
    for (int i = 0; i < 4; ++i) {
        if (!std::isfinite(s.quat[i])) return false;
    }
    return std::isfinite(s.gear_position) && std::isfinite(s.mass_kg)
        && std::isfinite(s.ground_elevation_m) && std::isfinite(s.steering_rad)
        && std::isfinite(s.spoiler);
}

Quat attitude(const A320PhysicsState &s) {
    return quat_normalize(Quat{s.quat[0], s.quat[1], s.quat[2], s.quat[3]});
}

/* No gear contact: spin wheels down and clear contact outputs. */
void no_contact(A320PhysicsState &s, double h) {
    s.on_ground = 0;
    s.contact = 0;
    for (int i = 0; i < 4; ++i) s.gear_compression[i] = 0.0;
    const double decay = std::exp(-h / WHEEL_SPINDOWN_TAU_S);
    for (int i = 0; i < 3; ++i) {
        s.wheel_speed[i] = std::max(0.0, finite_or(s.wheel_speed[i], 0.0) * decay);
    }
    s.accel_body[0] = 0.0;
    s.accel_body[1] = 0.0;
    s.accel_body[2] = 0.0;
    s.g_load = 1.0;
}

} // namespace

void apply_ground_contact(A320PhysicsState &s, const A320Config &cfg, double dt) {
    const double h = (std::isfinite(dt) && dt > 0.0 && dt < 1.0)
                   ? dt : DEFAULT_DT_S;

    /* Never publish non-finite output, even for a corrupt seed state. */
    if (!state_finite(s)) {
        for (int i = 0; i < 3; ++i) {
            s.velocity_ned[i] = 0.0;
            s.pqr[i] = 0.0;
        }
        no_contact(s, h);
        return;
    }

    const double gear_pos = std::clamp(s.gear_position, 0.0, 1.0);
    if (gear_pos < 0.5) {           /* gear up: no ground contact possible */
        no_contact(s, h);
        return;
    }

    const double mass = std::max(1000.0, finite_or(s.mass_kg, cfg.mass_empty_kg));
    const double gear_len = std::max(0.1, finite_or(cfg.gear_height_m, 2.45)) * gear_pos;
    /* `ground_elevation_m` is terrain/runway height ABOVE the datum (positive
     * up), matching flight_model's AGL (-z - elevation), instruments and the
     * world assertion. NED z is POSITIVE DOWN, so the runway plane in NED z is
     * -ground_elevation_m. Reading the elevation as a down-positive z put the
     * contact plane twice the field elevation too low (239 m at LFPG, 264 m at
     * KSEA), so a correctly flared landing fell through to a 26 m/s impact. */
    const double ground_z = -finite_or(s.ground_elevation_m, 0.0);
    /* A resting CG sits one gear length ABOVE the runway (smaller z), plus the
     * static strut sag. */
    const double strut_unloaded = gear_len - STATIC_COMPRESSION_M; // body-z offset
    const double half_track = 0.5 * std::max(0.5, finite_or(cfg.track_m, 4.7));
    const double wheelbase = std::max(1.0, finite_or(cfg.wheelbase_m, 12.6));

    const GearPoint points[3] = {
        { 0.55 * wheelbase,  0.0,        1, 0.10 },
        {-0.45 * wheelbase, -half_track, 2, 0.45 },
        {-0.45 * wheelbase,  half_track, 4, 0.45 },
    };
    const Quat q = attitude(s);

    /* ---- gear-point penetration -----------------------------------------
     * gp[i] > 0 means attachment point i is below the unloaded runway contact
     * plane (strut compressed); gp[i] < 0 means it is above the runway. */
    double gp[3];
    double offz[3];
    const auto compute_gp = [&]() {
        for (int i = 0; i < 3; ++i) {
            const Vec3 off = quat_rotate(q,
                Vec3{points[i].x, points[i].y, strut_unloaded});
            offz[i] = off.z;
            gp[i] = s.position_ned[2] + off.z - ground_z;
        }
    };
    compute_gp();

    int low = 0;
    for (int i = 1; i < 3; ++i) if (gp[i] > gp[low]) low = i;
    double gp_low = gp[low];

    /* Snap a seeded on-ground aircraft that is marginally above contact and
     * nearly stationary (the parked() seed and saved-state restores). */
    if (s.on_ground != 0 && gp_low < -CONTACT_TOL_M
        && std::abs(finite_or(s.velocity_ned[2], 0.0)) < 0.5) {
        s.position_ned[2] += (-0.5 * CONTACT_TOL_M - gp_low);
        compute_gp();
        low = 0;
        for (int i = 1; i < 3; ++i) if (gp[i] > gp[low]) low = i;
        gp_low = gp[low];
    }

    /* Hysteresis: once on ground, tolerate a slightly larger gear gap so a
     * pitch change after touchdown does not drop contact for one step. */
    const double tol = CONTACT_TOL_M
        + (s.on_ground != 0 ? CONTACT_LATCH_TOL_M : 0.0);
    if (gp_low <= -tol) {
        no_contact(s, h);
        return;
    }

    /* ---- vertical dynamics / strut response -----------------------------
     * The integrator adds gravity AFTER this call. Pre-cancel that increment
     * so a resting aircraft neither sinks nor drifts upward. A genuine landing
     * impact (sink above threshold) gets extra damper absorption. No downward
     * "gap closing" is applied here: once within the contact tolerance the
     * strut constraint holds the gear, and a takeoff rotation must be free to
     * lift away under aerodynamic lift. */
    const double k_total = mass * OMEGA2;
    const double c_total = 2.0 * DAMPING_RATIO * mass * std::sqrt(OMEGA2);
    const double vz = finite_or(s.velocity_ned[2], 0.0);
    /* Resting / sinking: pre-cancel the gravity increment the integrator adds
     * later. Genuine upward velocity (lift exceeding weight during a takeoff
     * rotation, or strut rebound after landing) must be preserved -- resetting
     * it to the gravity-cancel value each step would pin the aircraft to the
     * runway and prevent any physical liftoff. */
    double vz_new = (vz < -0.02) ? (0.98 * vz) : -G0 * h;
    double a_impact = 0.0;
    if (vz > LANDING_IMPACT_SPEED_M_S) {
        a_impact = std::clamp(c_total * vz / mass, 0.0, MAX_UP_ACCEL);
        vz_new -= std::min(vz - LANDING_IMPACT_SPEED_M_S, a_impact * h);
    }
    vz_new = std::clamp(vz_new, -MAX_REBOUND_M_S, 0.0);
    s.velocity_ned[2] = vz_new;

    /* Strut travel limit: the lowest gear point may not descend more than the
     * usable stroke beyond static sag (matches the native contact test). */
    const double max_gp = MAX_STROKE_M - STATIC_COMPRESSION_M;
    if (gp_low > max_gp) s.position_ned[2] -= (gp_low - max_gp);

    /* ---- per-gear contact and strut loads ------------------------------- */
    int mask = 0;
    double fractions[3] = {0.0, 0.0, 0.0};
    double active_fraction = 0.0;
    for (int i = 0; i < 3; ++i) {
        if (gp[i] >= -tol) {
            mask |= points[i].bit;
            fractions[i] = points[i].load_fraction;
            active_fraction += fractions[i];
        }
    }
    s.contact = mask;
    s.on_ground = (mask != 0) ? 1 : 0;

    if (active_fraction > 1.0e-6) {
        const double k_strut = k_total / 3.0;
        const double load_total = mass * (G0 + a_impact)
                                + k_total * std::max(gp_low, 0.0);
        for (int i = 0; i < 3; ++i) {
            if (fractions[i] > 0.0) {
                const double load = load_total * fractions[i] / active_fraction;
                s.gear_compression[i] = std::clamp(load / k_strut, 0.0, MAX_STROKE_M);
            } else {
                s.gear_compression[i] = 0.0;
            }
        }
    } else {
        for (int i = 0; i < 4; ++i) s.gear_compression[i] = 0.0;
    }
    s.gear_compression[3] = 0.0; // spare channel

    if (mask == 0) {
        /* Vertical constraint applied, but no wheel is on the runway. */
        no_contact(s, h);
        s.velocity_ned[2] = vz_new;
        return;
    }

    /* ---- on-ground roll restraint ---------------------------------------
     * While either main gear carries load, the landing gear and wing geometry
     * supply a restoring roll moment. Modelled as a kinematic spring-damper on
     * the body roll rate p; the integrator still adds aerodynamic moments. */
    if ((mask & 6) != 0) {
        double phi = 0.0, theta = 0.0, psi = 0.0;
        quat_to_euler(q, phi, theta, psi);
        if (phi > M_PI) phi -= 2.0 * M_PI;
        if (phi < -M_PI) phi += 2.0 * M_PI;
        const double p = finite_or(s.pqr[0], 0.0);
        const double p_target = std::clamp(
            -ROLL_STIFFNESS * phi - ROLL_DAMPING * p,
            -ROLL_RATE_MAX, ROLL_RATE_MAX);
        s.pqr[0] = std::isfinite(p_target) ? p_target : 0.0;
    }

    /* ---- tyre friction / braking ---------------------------------------
     * Friction acts on the horizontal NED velocity. Scaling body-axis forward
     * speed instead would inject a false vertical component whenever the nose
     * is pitched up (body +x has an upward NED component), making a rolling
     * aircraft appear to climb off the runway during the landing rollout. */
    double vn = finite_or(s.velocity_ned[0], 0.0);
    double ve = finite_or(s.velocity_ned[1], 0.0);
    const double speed_h = std::hypot(vn, ve);

    double brake_l = std::clamp(finite_or(s.brake[0], 0.0), 0.0, 1.0);
    double brake_r = std::clamp(finite_or(s.brake[1], 0.0), 0.0, 1.0);
    if (s.parking_brake != 0) { brake_l = 1.0; brake_r = 1.0; }
    const double brake_avg = 0.5 * (brake_l + brake_r);

    double decel = (ROLL_MU + BRAKE_MU * brake_avg) * G0;
    if (finite_or(s.spoiler, 0.0) > 0.5) decel += SPOILER_DECEL_M_S2;
    if (speed_h > MIN_SPEED_M_S) {
        const double ratio = std::max(0.0, speed_h - decel * h) / speed_h;
        vn *= ratio;
        ve *= ratio;
    } else {
        vn = 0.0;
        ve = 0.0;
    }
    /* Body-axis velocity is derived AFTER friction, for steering authority
     * and wheel-speed telemetry only; it is not used to rebuild NED velocity. */
    const Vec3 vb = quat_conjugate_rotate(q, Vec3{vn, ve, vz_new});
    const double vx = std::max(0.0, finite_or(vb.x, 0.0));

    /* ---- nosewheel steering --------------------------------------------
     * The integrator owns attitude, so steering is applied as a yaw-rate
     * command on pqr[2] rather than by rewriting the quaternion here. */
    const double steer = std::clamp(finite_or(s.steering_rad, 0.0),
                                    -STEER_MAX_RAD, STEER_MAX_RAD);
    double r_target = (vx / wheelbase) * std::tan(steer);
    r_target += (brake_r - brake_l) * DIFF_BRAKE_YAW_GAIN
              * std::min(1.0, speed_h / 30.0);
    r_target = std::clamp(r_target, -MAX_YAW_RATE, MAX_YAW_RATE);
    double r = finite_or(s.pqr[2], 0.0);
    r += (r_target - r) * (1.0 - std::exp(-h / STEER_TAU_S));
    s.pqr[2] = std::clamp(r, -MAX_YAW_RATE, MAX_YAW_RATE);

    /* ---- write back kinematics and telemetry ---------------------------- */
    s.velocity_ned[0] = vn;
    s.velocity_ned[1] = ve;
    s.velocity_ned[2] = vz_new;
    s.uvw[0] = vb.x; s.uvw[1] = vb.y; s.uvw[2] = vb.z;

    const double forward = std::max(0.0, vx);
    s.wheel_speed[0] = forward / NOSE_RADIUS_M;
    s.wheel_speed[1] = (forward / MAIN_RADIUS_M)
                     * std::max(0.0, 1.0 - BRAKE_SLIP_FACTOR * brake_l);
    s.wheel_speed[2] = (forward / MAIN_RADIUS_M)
                     * std::max(0.0, 1.0 - BRAKE_SLIP_FACTOR * brake_r);

    s.accel_body[0] = -decel;
    s.accel_body[1] = 0.0;
    s.accel_body[2] = -a_impact;     /* overwritten by the integrator later */
    s.g_load = 1.0 + a_impact / G0;  /* overwritten by the integrator later */

    /* Final finiteness guard on every output this function owns. */
    if (!std::isfinite(s.velocity_ned[0]) || !std::isfinite(s.velocity_ned[1])
        || !std::isfinite(s.velocity_ned[2]) || !std::isfinite(s.pqr[2])
        || !std::isfinite(s.wheel_speed[0]) || !std::isfinite(s.wheel_speed[1])
        || !std::isfinite(s.wheel_speed[2]) || !std::isfinite(s.gear_compression[0])
        || !std::isfinite(s.accel_body[0])) {
        for (int i = 0; i < 4; ++i) s.gear_compression[i] = 0.0;
        for (int i = 0; i < 3; ++i) s.wheel_speed[i] = 0.0;
        s.velocity_ned[0] = s.velocity_ned[1] = s.velocity_ned[2] = 0.0;
        s.pqr[2] = 0.0;
        s.accel_body[0] = s.accel_body[1] = s.accel_body[2] = 0.0;
        s.g_load = 1.0;
        s.contact = 0;
        s.on_ground = 0;
    }
}

} // namespace a320
