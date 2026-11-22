/*
 * aerodynamics.cpp -- continuous aerodynamic force and moment model.
 *
 * Owner: AGENT 05 (Aerodynamics).  See cpp/aerodynamics/README.md for the
 * equations, the provenance of every coefficient and the known limitations.
 *
 * IMPORTANT: every numeric constant in this file is an ENGINEERING ESTIMATE
 * chosen to give plausible transport-category behaviour.  No wind-tunnel,
 * CFD or flight-test data for the A320 has been used.  The only "real" numbers
 * are the geometry entries of A320Config, which the frozen header itself
 * labels as estimates.  Do not present any of this as verified A320 data.
 *
 * Conventions (frozen contract, docs/architecture/INTERFACES.md):
 *   body axes x forward, y right, z down; qbar = 1/2 rho V^2;
 *   lift = -fz, drag = -fx, side force = +fy;
 *   moments are body-axis: mx roll (+ = right wing down), my pitch
 *   (+ = nose up), mz yaw (+ = nose right).
 */
#include "aerodynamics.hpp"

#include <algorithm>
#include <cmath>

namespace a320 {
namespace {

constexpr double kPi  = 3.14159265358979323846;
constexpr double kDeg = kPi / 180.0;

/* ------------------------------------------------------------------------ *
 * Engineering-estimate constants.  Every one of these is a tunable guess;
 * see README.md section "Coefficient provenance" before changing any value.
 * ------------------------------------------------------------------------ */

/* Reference deflection ranges used to turn AeroInput radians into 0..1
 * high-lift fractions.  Publicly known A320 landing flap is ~40 deg, but the
 * exact value here is still an estimate, not a certified datum. */
constexpr double FLAP_MAX_RAD = 40.0 * kDeg;
constexpr double SLAT_MAX_RAD = 25.0 * kDeg;

/* Control-surface input guards (radians).  Real FBW limits are not modelled;
 * these only bound the response to nonsensical inputs. */
constexpr double ELEV_MAX_RAD = 30.0 * kDeg;
constexpr double AIL_MAX_RAD  = 30.0 * kDeg;
constexpr double RUD_MAX_RAD  = 30.0 * kDeg;

constexpr double ALPHA_L0_RAD       = -2.0 * kDeg;  /* zero-lift AoA estimate     */
constexpr double SLAT_CLMAX_INC     = 0.15;          /* slat CLmax increment       */
constexpr double FLAP_DCL0          = 0.85;          /* CL at FULL flap, alpha=0   */
constexpr double SLAT_DCL0          = 0.20;          /* slat CL increment          */
constexpr double CL_DE              = 0.35;          /* elevator CL increment      */
constexpr double CL_SPOILER_LOSS    = 0.30;          /* speedbrake CL loss         */

/* Ground effect: exponential fade over GE_LENGTH_FRAC_B * b. */
constexpr double GE_LENGTH_FRAC_B   = 0.25;
constexpr double GE_CL_GAIN         = 0.12;          /* CL multiplier at h=0       */
constexpr double GE_CLMAX_GAIN      = 0.05;          /* CLmax multiplier at h=0    */
constexpr double GE_IND_REDUCTION   = 0.35;          /* induced-drag reduction     */
constexpr double GE_CM_TAIL         = -0.04;         /* tail/downwash pitch shift  */

/* Drag-polar increments (dimensionless). */
constexpr double CD_GEAR            = 0.055;
constexpr double CD_FLAP            = 0.040;
constexpr double CD_SLAT            = 0.006;
constexpr double CD_SPOILER         = 0.060;
constexpr double CD_STALL_K         = 0.30;          /* on (|CL_lin|-CLmax)^2      */

/* Simple transonic drag rise. */
constexpr double M_CRIT_CLEAN       = 0.72;
constexpr double M_CRIT_FLAP_SHIFT  = 0.05;
constexpr double M_CRIT_SLAT_SHIFT  = 0.02;
constexpr double CD_WAVE_K          = 0.15;          /* on (M-Mcrit)^2             */

/* Force derivatives.  CY_BETA is inherited from the seed placeholder.
 * CY_RUDDER is NEGATIVE by principal-architect arbitration: in the body frame
 * (x fwd, y right, z down) a positive rudder deflection gives a nose-right yaw
 * moment (+mz) while the fin force acts toward -y (negative side force).
 * FBW (AGENT 07) must match this convention. */
constexpr double CY_BETA            = -1.0;
constexpr double CY_RUDDER          = -0.35;

/* Moment derivatives (per radian, or per nondimensional rate, respectively).
 * Damping derivatives are NEGATIVE (stabilising); the seed's positive pitch-
 * damping sign was a bug and has been corrected. */
constexpr double CM_ALPHA           = -0.15;
constexpr double CM_DE              =  0.90;
constexpr double CM_FLAP            = -0.08;
constexpr double CM_Q               = -12.0;
constexpr double CL_BETA            = -0.10;         /* dihedral effect           */
constexpr double CL_AILERON         = -0.08;         /* seed convention: +aileron
                                                     * -> -roll moment            */
constexpr double CL_P               = -0.40;         /* roll damping              */
constexpr double CN_BETA            =  0.12;         /* weathervane stability     */
constexpr double CN_RUDDER          =  0.45;
constexpr double CN_R               = -0.80;         /* yaw damping               */

/* ------------------------------------------------------------------------ *
 * Small helpers.  The "finite_or" / "limit" pair makes every downstream
 * expression safe even when the caller passes NaN or infinity.
 * ------------------------------------------------------------------------ */

inline double finite_or(double v, double fallback) noexcept {
    return std::isfinite(v) ? v : fallback;
}

inline double limit(double v, double lo, double hi) noexcept {
    return std::clamp(finite_or(v, lo), lo, hi);
}

inline double sanitize(double v) noexcept {
    return std::isfinite(v) ? v : 0.0;
}

/*
 * C1-continuous stall envelope applied to the *linear* lift coefficient.
 *
 * For |x| <= limit the function is the identity (slope +1).  Above the
 * positive limit cl = x * exp(-0.5*((x/cl_max)^2 - 1)); at x = cl_max the
 * value is cl_max and the slope is exactly zero, so the lift curve has a
 * smooth peak (no kink) and then rolls off monotonically towards zero.  The
 * negative branch is analogous with cl_min = -0.8*cl_max.
 *
 * This is a mathematical shaping function, not a fitted aerodynamic model.
 */
double stall_envelope(double x, double cl_max, double cl_min) noexcept {
    if (x > cl_max) {
        const double r = x / cl_max;
        return x * std::exp(-0.5 * (r * r - 1.0));
    }
    if (x < cl_min) {
        const double r = x / cl_min;   /* cl_min < 0, so r > 1 here */
        return x * std::exp(-0.5 * (r * r - 1.0));
    }
    return x;
}

} // namespace

AeroForces compute_aerodynamics(const AeroInput &in, const A320Config &cfg) {
    AeroForces out;

    /* ---------------- geometry and dynamic pressure (guarded) -------------- */
    const double S     = limit(cfg.wing_area_m2, 1.0, 1.0e5);
    const double b     = limit(cfg.wing_span_m,  1.0, 1.0e4);
    const double cbar  = limit(cfg.mac_m,       0.1, 1.0e3);
    const double ar    = limit(b * b / S,       1.0, 20.0);
    const double qbar  = std::max(0.0, finite_or(in.qbar_pa, 0.0));
    const double qS    = qbar * S;

    /* ---------------- state and controls (guarded) ------------------------- */
    const double alpha   = limit(in.alpha_rad,  -kPi, kPi);
    const double beta    = limit(in.beta_rad,   -kPi, kPi);
    const double mach    = limit(in.mach,        0.0, 3.0);
    const double de      = limit(in.elevator_rad, -ELEV_MAX_RAD, ELEV_MAX_RAD);
    const double da      = limit(in.aileron_rad,  -AIL_MAX_RAD,  AIL_MAX_RAD);
    const double dr      = limit(in.rudder_rad,   -RUD_MAX_RAD,  RUD_MAX_RAD);
    const double spoiler = limit(in.spoiler,     0.0, 1.0);
    const double gear    = limit(in.gear_position, 0.0, 1.0);
    const double fl      = limit(finite_or(in.flap_rad, 0.0) / FLAP_MAX_RAD, 0.0, 1.0);
    const double sl      = limit(finite_or(in.slat_rad, 0.0) / SLAT_MAX_RAD, 0.0, 1.0);

    /* Reference speed for rate non-dimensionalisation.  Prefer EAS from the
     * integrator, fall back to a sea-level-density estimate from qbar, and
     * finally to a hard floor so a zero-speed call can never divide by 0. */
    const double v_ref = std::max({finite_or(in.eas_m_s, 0.0),
                                   std::sqrt(2.0 * qbar / 1.225),
                                   1.0});
    const double p    = limit(in.pqr[0], -50.0, 50.0);
    const double q    = limit(in.pqr[1], -50.0, 50.0);
    const double r    = limit(in.pqr[2], -50.0, 50.0);
    const double phat = limit(p * b    / (2.0 * v_ref), -5.0, 5.0);
    const double qhat = limit(q * cbar / (2.0 * v_ref), -5.0, 5.0);
    const double rhat = limit(r * b    / (2.0 * v_ref), -5.0, 5.0);

    /* ---------------- ground effect ---------------------------------------- */
    const double h  = std::max(0.0, finite_or(in.ground_effect_height_m, 100.0));
    const double ge = std::exp(-h / (GE_LENGTH_FRAC_B * b));

    /* ---------------- configuration CLmax ---------------------------------- */
    const double cl_max_clean   = limit(cfg.cl_max_clean,   0.05, 5.0);
    const double cl_max_landing = std::max(cl_max_clean,
                                           limit(cfg.cl_max_landing, 0.05, 6.0));
    const double cl_max_cfg = cl_max_clean
                            + fl * (cl_max_landing - cl_max_clean)
                            + SLAT_CLMAX_INC * sl;
    const double cl_max = limit(cl_max_cfg * (1.0 + GE_CLMAX_GAIN * ge), 0.05, 8.0);
    const double cl_min = -0.8 * cl_max;
    out.cl_max = cl_max;

    /* ---------------- lift -------------------------------------------------- */
    /* Prandtl-Glauert compressibility correction with a floor near Mach 1 so
     * the slope cannot blow up; textbook relation, constant is an estimate. */
    const double beta_pg = std::sqrt(std::max(1.0 - mach * mach, 0.04));
    const double cl_alpha_eff =
        limit(limit(cfg.cl_alpha, 0.5, 10.0) * (1.0 - 0.10 * fl) / beta_pg,
              0.5, 12.0);

    double cl_lin = cl_alpha_eff * (alpha - ALPHA_L0_RAD)
                  + FLAP_DCL0 * fl + SLAT_DCL0 * sl + CL_DE * de
                  - CL_SPOILER_LOSS * spoiler;
    cl_lin *= (1.0 + GE_CL_GAIN * ge);
    const double cl = stall_envelope(cl_lin, cl_max, cl_min);

    /* ---------------- drag -------------------------------------------------- */
    const double e_oswald = limit(cfg.oswald_efficiency, 0.2, 1.0);
    const double k_induced = 1.0 / (kPi * e_oswald * ar);
    const double cd0      = limit(cfg.cd0, 0.005, 0.2);
    const double cd_ind   = k_induced * cl * cl * (1.0 - GE_IND_REDUCTION * ge);

    const double m_crit = M_CRIT_CLEAN - M_CRIT_FLAP_SHIFT * fl
                                      - M_CRIT_SLAT_SHIFT * sl;
    const double dm     = std::max(0.0, mach - m_crit);
    const double cd_wave = CD_WAVE_K * dm * dm;

    const double stall_excess = std::max(0.0, std::abs(cl_lin) - cl_max);
    const double cd_stall = CD_STALL_K * stall_excess * stall_excess;

    double cd = cd0 + cd_ind
              + CD_GEAR * gear + CD_FLAP * fl + CD_SLAT * sl
              + CD_SPOILER * spoiler + cd_wave + cd_stall;
    cd = std::max(cd, 0.001);   /* drag is always strictly positive */

    /* ---------------- side force -------------------------------------------- */
    const double cy = limit(CY_BETA * std::sin(beta) + CY_RUDDER * dr, -3.0, 3.0);

    /* ---------------- moments ----------------------------------------------- */
    const double cm = CM_ALPHA * (alpha - ALPHA_L0_RAD)
                    + CM_DE * de + CM_FLAP * fl
                    + GE_CM_TAIL * ge + CM_Q * qhat;
    const double cl_m = CL_BETA * std::sin(beta) + CL_AILERON * da + CL_P * phat;
    const double cn   = CN_BETA * std::sin(beta) + CN_RUDDER * dr + CN_R * rhat;

    /* ---------------- dimensional forces and moments ------------------------ */
    out.cl = cl;
    out.cd = cd;
    out.cy = cy;
    out.fx = -qS * cd;
    out.fy =  qS * cy;
    out.fz = -qS * cl;
    out.my = qS * cbar * cm;
    out.mx = qS * b    * cl_m;
    out.mz = qS * cbar * cn;

    /* Final belt-and-braces guard: no non-finite value may cross the ABI. */
    out.cl     = sanitize(out.cl);
    out.cd     = sanitize(out.cd);
    out.cy     = sanitize(out.cy);
    out.cl_max = sanitize(out.cl_max);
    out.fx = sanitize(out.fx); out.fy = sanitize(out.fy); out.fz = sanitize(out.fz);
    out.mx = sanitize(out.mx); out.my = sanitize(out.my); out.mz = sanitize(out.mz);

    return out;
}

} // namespace a320
