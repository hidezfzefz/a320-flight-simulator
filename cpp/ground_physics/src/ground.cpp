// Landing-gear contact, strut compression, tyre friction, braking and
// nosewheel steering. Owner: AGENT 08 (Hydraulic/Gear/Braking).
//
// All constants below are ENGINEERING ESTIMATES chosen for numerical
// stability at 1/120 s; they are not verified A320 type-design data.
// Antiskid modulation itself is performed by the Rust hydraulics module
// (wheel brakes arrive here already modulated); this module only reflects
// the resulting slip in the wheel-speed outputs.
#include "a320_internal.hpp"

#include <algorithm>
#include <cmath>

namespace a320 {
namespace {

constexpr double NOSE_RADIUS_M = 0.35;          /* estimate */
constexpr double MAIN_RADIUS_M = 0.55;          /* estimate */
constexpr double MAX_STROKE_M = 0.35;           /* estimate */
constexpr double CONTACT_TOL_M = 0.10;          /* gear contact tolerance */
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
    const double ground_z = finite_or(s.ground_elevation_m, 0.0);
    /* NED z is POSITIVE DOWN: the runway is at z = ground_z and a resting CG
     * sits one gear length ABOVE it (smaller z), plus the static strut sag.
     * The seed used "+" here, which put the rest height below the runway and
     * let a parked aircraft sink through it. */
    const double contact_z = ground_z - gear_len + STATIC_COMPRESSION_M;

    double vz = s.velocity_ned[2];  /* +down */
    double pen = s.position_ned[2] - contact_z; /* >0 => strut compressed */

    /* The physics input may carry an "on ground" seed whose position does not
     * exactly match the derived rest height (e.g. the parked() seed). Snap it
     * once when the seed says grounded and the vertical speed is negligible. */
    if (s.on_ground != 0 && pen < -CONTACT_TOL_M && std::abs(vz) < 0.5) {
        s.position_ned[2] = contact_z;
        pen = 0.0;
    }

    if (pen <= -CONTACT_TOL_M) {
        no_contact(s, h);
        return;
    }

    /* ---- spring / damper strut response -------------------------------- */
    const double k_total = mass * OMEGA2;
    const double c_total = 2.0 * DAMPING_RATIO * mass * std::sqrt(OMEGA2);
    /* Static spring sag plus extra damper compression while sinking. */
    const double damper_sag = c_total * std::max(vz, 0.0) / k_total;
    const double compression = std::clamp(pen + STATIC_COMPRESSION_M + damper_sag,
                                          0.0, MAX_STROKE_M);

    /* The integrator adds gravity AFTER this call. Pre-cancel that increment
     * so a resting aircraft neither sinks nor drifts upward; only genuine
     * landing impacts (sink above threshold) get extra damper absorption. */
    double vz_new = -G0 * h;
    double a_impact = 0.0;
    if (vz > LANDING_IMPACT_SPEED_M_S) {
        a_impact = std::clamp(c_total * vz / mass, 0.0, MAX_UP_ACCEL);
        vz_new -= std::min(vz - LANDING_IMPACT_SPEED_M_S, a_impact * h);
    }
    vz_new = std::clamp(vz_new, -MAX_REBOUND_M_S, 0.0);
    const double dvz = vz_new - vz;
    s.velocity_ned[2] = vz_new;

    const double max_pen = MAX_STROKE_M - STATIC_COMPRESSION_M;
    if (pen > max_pen) s.position_ned[2] = contact_z + max_pen;

    /* ---- per-gear contact and strut loads ------------------------------- */
    const Quat q = attitude(s);
    const double strut_len = std::max(0.2 * gear_len, gear_len - compression);
    const double half_track = 0.5 * std::max(0.5, finite_or(cfg.track_m, 4.7));
    const double wheelbase = std::max(1.0, finite_or(cfg.wheelbase_m, 12.6));

    /* Body +z is down (toward the ground). Nose ahead of CG, mains behind. */
    struct GearPoint { double x, y; int bit; double load_fraction; };
    const GearPoint points[3] = {
        { 0.55 * wheelbase,  0.0,        1, 0.10 },
        {-0.45 * wheelbase, -half_track, 2, 0.45 },
        {-0.45 * wheelbase,  half_track, 4, 0.45 },
    };
    int mask = 0;
    double fractions[3] = {0.0, 0.0, 0.0};
    double active_fraction = 0.0;
    for (int i = 0; i < 3; ++i) {
        const Vec3 off = quat_rotate(q, Vec3{points[i].x, points[i].y, strut_len});
        const double point_z = s.position_ned[2] + off.z;
        if (point_z >= ground_z - CONTACT_TOL_M) {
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
                                + k_total * std::max(pen, 0.0);
        for (int i = 0; i < 3; ++i) {
            if (fractions[i] > 0.0) {
                const double load = load_total * fractions[i] / active_fraction;
                /* Strut load is represented as compression (metres), the unit
                 * of gear_compression in the frozen ABI. */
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
     * Roll damping alone limits roll RATE, not bank angle: an unopposed
     * steady dihedral moment from a crosswind therefore integrates bank
     * without bound during the takeoff roll. While either main gear carries
     * load, the landing gear and wing geometry supply a restoring roll
     * moment. Model it as a kinematic spring-damper on the body roll rate p;
     * the integrator will still add aerodynamic moments afterwards. Pitch
     * (pqr[1]) and steering (pqr[2]) are deliberately untouched so rotation
     * and nosewheel steering remain available. Runway cross-slope is assumed
     * zero (documented approximation). */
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

    /* ---- tyre friction / braking --------------------------------------- */
    Vec3 vb = quat_conjugate_rotate(q,
        Vec3{s.velocity_ned[0], s.velocity_ned[1], s.velocity_ned[2]});
    /* Apply the vertical velocity change in body axes too. */
    const Vec3 dv = quat_conjugate_rotate(q, Vec3{0.0, 0.0, dvz});
    vb.x += dv.x; vb.y += dv.y; vb.z += dv.z;

    double vx = finite_or(vb.x, 0.0);
    double vy = finite_or(vb.y, 0.0);
    const double speed_h = std::hypot(vx, vy);

    double brake_l = std::clamp(finite_or(s.brake[0], 0.0), 0.0, 1.0);
    double brake_r = std::clamp(finite_or(s.brake[1], 0.0), 0.0, 1.0);
    if (s.parking_brake != 0) { brake_l = 1.0; brake_r = 1.0; }
    const double brake_avg = 0.5 * (brake_l + brake_r);

    double decel = (ROLL_MU + BRAKE_MU * brake_avg) * G0;
    if (finite_or(s.spoiler, 0.0) > 0.5) decel += SPOILER_DECEL_M_S2;
    if (speed_h > MIN_SPEED_M_S) {
        const double ratio = std::max(0.0, speed_h - decel * h) / speed_h;
        vx *= ratio;
        vy *= ratio;
    } else {
        vx = 0.0;
        vy = 0.0;
    }

    /* ---- nosewheel steering ---------------------------------------------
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
    const Vec3 vel_new = quat_rotate(q, Vec3{vx, vy, vz_new});
    s.velocity_ned[0] = vel_new.x;
    s.velocity_ned[1] = vel_new.y;
    s.velocity_ned[2] = vel_new.z;
    s.uvw[0] = vx; s.uvw[1] = vy; s.uvw[2] = vz_new;

    const double forward = std::max(0.0, vx);
    s.wheel_speed[0] = forward / NOSE_RADIUS_M;
    s.wheel_speed[1] = (forward / MAIN_RADIUS_M)
                     * std::max(0.0, 1.0 - BRAKE_SLIP_FACTOR * brake_l);
    s.wheel_speed[2] = (forward / MAIN_RADIUS_M)
                     * std::max(0.0, 1.0 - BRAKE_SLIP_FACTOR * brake_r);

    s.accel_body[0] = -decel;
    s.accel_body[1] = 0.0;
    s.accel_body[2] = -a_impact;     /* overwritten by the integrator later */
    s.g_load = 1.0 + a_impact / G0; /* overwritten by the integrator later */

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
