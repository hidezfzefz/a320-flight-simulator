//! Roll/yaw instability diagnosis toolkit for the FBW command path.
//!
//! **DIAGNOSTIC TOOLKIT ONLY.** Nothing in this module is part of the simulated
//! aircraft: no control law is changed, wrapped, or overridden. See `README.md`
//! for fidelity, ownership and the wiring note.
//!
//! Every constant below is an **engineering estimate copied from the shipped
//! model** (`cpp/aerodynamics/src/aerodynamics.cpp`, `rust/fbw/src/limits.rs`,
//! `rust/fbw/src/fbw.rs`) so that this audit describes *this* simulator. These
//! are not verified A320 data. No value is tuned here; the module reports signs,
//! finite-difference derivatives and linearised stability margins only.

#![forbid(unsafe_code)]

// Diagnostic-only audit of the APPR/LOC/G-S FMA path, its FBW hand-off and
// the FCU mode-latch contract (held HDG/ALT latches must not override captured
// LOC/G-S). Its `#[cfg(test)]` checks are discovered through the bridge in
// `rust/fbw/tests/diagnostics_tests.rs`.
mod approach_audit;

use std::f64::consts::PI;

/// Degrees to radians.
pub const D2R: f64 = PI / 180.0;
/// Radians to degrees.
pub const R2D: f64 = 180.0 / PI;

// ---------------------------------------------------------------------------
// Lateral aerodynamic derivatives (mirror of the C++ estimates).
// ---------------------------------------------------------------------------

pub const CL_BETA: f64 = -0.10;    // dihedral effect: beta -> roll moment
pub const CL_AILERON: f64 = -0.08; // +aileron -> -roll moment
pub const CL_P: f64 = -0.40;       // roll damping (negative = stabilising)
pub const CN_BETA: f64 = 0.12;     // weathervane (positive = stabilising)
pub const CN_RUDDER: f64 = 0.45;   // +rudder -> +yaw moment (nose right)
pub const CN_R: f64 = -0.80;       // yaw damping (negative = stabilising)
pub const CY_BETA: f64 = -1.0;     // side force vs sideslip
pub const CY_RUDDER: f64 = -0.35;  // +rudder -> -side force (fin behind CG)

// FBW allocation gains (mirror of rust/fbw/src/limits.rs and fbw.rs).
pub const K_ROLL_RATE: f64 = 0.50;
pub const K_YAW_RATE: f64 = 0.50;
pub const K_BETA: f64 = 0.80;
pub const NORMAL_GAIN: f64 = 1.0;

/// Lateral-directional input to the derivative model.
#[derive(Copy, Clone, Debug, Default, PartialEq)]
pub struct LateralState {
    pub qbar_pa: f64,
    pub wing_area_m2: f64,
    pub wing_span_m: f64,
    pub mac_m: f64,
    /// Air-relative speed used to non-dimensionalise p and r (m/s).
    pub v_ref_m_s: f64,
    pub beta_rad: f64,
    pub aileron_rad: f64,
    pub rudder_rad: f64,
    pub p_rad_s: f64,
    pub r_rad_s: f64,
}

/// Dimensional lateral forces and moments (body axes, SI), computed exactly as
/// in `compute_aerodynamics` for the non-stalling regime.
#[derive(Copy, Clone, Debug, Default, PartialEq)]
pub struct LateralForces {
    pub roll_mom_nm: f64,
    pub yaw_mom_nm: f64,
    pub side_force_n: f64,
}

/// Calculate the lateral moments/side force from [`LateralState`].
///
/// This is the C++ formula (`cl_m`, `cn`, `cy`) transcribed into Rust for
/// finite-difference derivative checks. Non-finite inputs are mapped to zero,
/// matching the C++ guards, so a probe can never poison the audit.
pub fn lateral_forces(s: &LateralState) -> LateralForces {
    let finite = |v: f64| if v.is_finite() { v } else { 0.0 };
    let qbar = finite(s.qbar_pa).max(0.0);
    let area = finite(s.wing_area_m2).max(1.0);
    let span = finite(s.wing_span_m).max(1.0);
    let mac = finite(s.mac_m).max(0.1);
    let v_ref = finite(s.v_ref_m_s).max(1.0);
    let q_s = qbar * area;
    let phat = finite(s.p_rad_s) * span / (2.0 * v_ref);
    let rhat = finite(s.r_rad_s) * span / (2.0 * v_ref);
    let beta = finite(s.beta_rad).max(-PI).min(PI);
    let da = finite(s.aileron_rad);
    let dr = finite(s.rudder_rad);

    let cl_m = CL_BETA * beta.sin() + CL_AILERON * da + CL_P * phat;
    let cn = CN_BETA * beta.sin() + CN_RUDDER * dr + CN_R * rhat;
    let cy = CY_BETA * beta.sin() + CY_RUDDER * dr;

    LateralForces {
        roll_mom_nm: q_s * span * cl_m,
        yaw_mom_nm: q_s * mac * cn,
        side_force_n: q_s * cy,
    }
}

/// Central finite difference of a chosen moment component with respect to one
/// input. `field` is 0=beta, 1=aileron, 2=rudder, 3=p, 4=r.
pub fn finite_difference(s: &LateralState, field: usize, eps: f64) -> LateralForces {
    let mut plus = *s;
    let mut minus = *s;
    match field {
        0 => { plus.beta_rad += eps; minus.beta_rad -= eps; }
        1 => { plus.aileron_rad += eps; minus.aileron_rad -= eps; }
        2 => { plus.rudder_rad += eps; minus.rudder_rad -= eps; }
        3 => { plus.p_rad_s += eps; minus.p_rad_s -= eps; }
        4 => { plus.r_rad_s += eps; minus.r_rad_s -= eps; }
        _ => return LateralForces::default(),
    }
    let fp = lateral_forces(&plus);
    let fm = lateral_forces(&minus);
    let scale = 1.0 / (2.0 * eps);
    LateralForces {
        roll_mom_nm: (fp.roll_mom_nm - fm.roll_mom_nm) * scale,
        yaw_mom_nm: (fp.yaw_mom_nm - fm.yaw_mom_nm) * scale,
        side_force_n: (fp.side_force_n - fm.side_force_n) * scale,
    }
}

// ---------------------------------------------------------------------------
// FBW allocation (mirror of rust/fbw/src/fbw.rs::surface_targets).
// ---------------------------------------------------------------------------

/// Aileron command for a roll-rate error `p_demand - p` (positive error means
/// "more right-wing-down rate is required"). The aero sign is negative, so the
/// FBW inverts it.
pub fn fbw_aileron_command(p_demand: f64, p: f64, gain: f64) -> f64 {
    -gain * K_ROLL_RATE * (p_demand - p)
}

/// Rudder command. `beta_sign = -1` is the **shipped** code (`- K_BETA*beta`);
/// `beta_sign = +1` is the sign that agrees with the C++ weathervane convention.
pub fn fbw_rudder_command(r_demand: f64, r: f64, beta: f64, gain: f64, beta_sign: i32) -> f64 {
    gain * (K_YAW_RATE * (r_demand - r) + beta_sign as f64 * K_BETA * beta)
}

/// Effective dimensionless yaw stiffness in beta:
/// `CN_BETA + beta_sign * K_BETA * CN_RUDDER * gain`.
///
/// With the shipped sign this is `0.12 − 0.36 = −0.24` (weathervane reversed);
/// with the convention-consistent sign it is `0.12 + 0.36 = +0.48`.
pub fn yaw_beta_stiffness(gain: f64, beta_sign: i32) -> f64 {
    CN_BETA + beta_sign as f64 * K_BETA * CN_RUDDER * gain
}

/// Linearised coupled `(r, beta)` mode used for the stability audit.
#[derive(Copy, Clone, Debug, PartialEq)]
pub struct LateralMode {
    pub a_rr: f64,
    pub a_rb: f64,
    pub a_br: f64,
    pub a_bb: f64,
    pub trace: f64,
    pub determinant: f64,
}

impl LateralMode {
    /// A 2x2 real matrix is stable iff trace < 0 and determinant > 0.
    pub fn is_stable(&self) -> bool {
        self.trace < 0.0 && self.determinant > 0.0
    }
}

/// Linearise `r_dot = Mz/Izz`, `beta_dot ≈ Fy/(m V) − r` around wings-level
/// flight with zero pedal/roll demand. `beta_sign` selects the shipped (−1) or
/// convention-consistent (+1) sideslip feedback sign.
///
/// This is an *audit* of the sign of the coupled mode only; full-range growth
/// is measured by the integration tests in `rust/app/tests/manual_flight_diag.rs`.
pub fn lateral_mode(qbar_pa: f64, area_m2: f64, span_m: f64, mac_m: f64,
                   v_m_s: f64, mass_kg: f64, izz_kg_m2: f64,
                   gain: f64, beta_sign: i32) -> LateralMode {
    let v = v_m_s.max(1.0);
    let q_s = qbar_pa.max(0.0) * area_m2.max(1.0);
    let q_smac = q_s * mac_m.max(0.1);
    // r_dot coefficients.
    let a_rr = q_smac * (-CN_RUDDER * gain * K_YAW_RATE
                       + CN_R * span_m / (2.0 * v)) / izz_kg_m2.max(1.0);
    let a_rb = q_smac * yaw_beta_stiffness(gain, beta_sign) / izz_kg_m2.max(1.0);
    // beta_dot coefficients (side-force contribution plus the kinematic -r).
    let denom = mass_kg.max(1.0) * v;
    let a_br = q_s * CY_RUDDER * (-gain * K_YAW_RATE) / denom - 1.0;
    let a_bb = q_s * (CY_BETA + CY_RUDDER * (beta_sign as f64 * -K_BETA * gain)) / denom;
    let trace = a_rr + a_bb;
    let determinant = a_rr * a_bb - a_rb * a_br;
    LateralMode { a_rr, a_rb, a_br, a_bb, trace, determinant }
}

// ---------------------------------------------------------------------------
// Actuator response (mirror of rust/fbw/src/limits.rs).
// ---------------------------------------------------------------------------

/// dt-aware first-order filter, transcribed from `fbw::limits::first_order`.
pub fn first_order(current: f64, target: f64, tau_s: f64, dt_s: f64) -> f64 {
    if !(tau_s > 0.0) || !(dt_s > 0.0) { return target; }
    let alpha = dt_s / (tau_s + dt_s);
    current + alpha * (target - current)
}

/// Rate limiter, transcribed from `fbw::limits::slew_limit`.
pub fn slew_limit(current: f64, target: f64, max_rate: f64, dt_s: f64) -> f64 {
    let max_step = max_rate.abs() * dt_s.max(0.0);
    let delta = target - current;
    let d = if delta < -max_step { -max_step }
            else if delta > max_step { max_step }
            else { delta };
    current + d
}

/// One actuator step as the FBW applies it: first-order lag then slew limit.
pub fn surface_step(current: f64, target: f64, tau_s: f64, rate_rad_s: f64, dt_s: f64) -> f64 {
    slew_limit(current, first_order(current, target, tau_s, dt_s), rate_rad_s, dt_s)
}

// ---------------------------------------------------------------------------
// Unit / sign / body-vs-world conventions.
// ---------------------------------------------------------------------------

/// Heading wrap **as shipped** in `rust/navigation/src/subsystem.rs`: the
/// `rem_euclid(360.0)` is applied to the *radian* angle before conversion to
/// degrees. Negative radian headings become ~20 000 deg.
pub fn wrap_heading_deg_shipped(angle_rad: f64) -> f64 {
    angle_rad.rem_euclid(360.0) * R2D
}

/// Correct ordering: convert radians to degrees, then wrap to [0, 360).
pub fn wrap_heading_deg_correct(angle_rad: f64) -> f64 {
    (angle_rad * R2D).rem_euclid(360.0)
}

/// Bank angle (phi, rad) from a quaternion `[w, x, y, z]`, positive = right
/// wing down. Mirrors `fbw::limits::bank_angle_rad` and the C++ `quat_to_euler`.
pub fn bank_angle_rad(q: [f64; 4]) -> f64 {
    let (w, x, y, z) = (q[0], q[1], q[2], q[3]);
    let norm = (w * w + x * x + y * y + z * z).sqrt();
    if !norm.is_finite() || norm < 1e-12 { return 0.0; }
    let (w, x, y, z) = (w / norm, x / norm, y / norm, z / norm);
    let r32 = 2.0 * (y * z + w * x);
    let r33 = 1.0 - 2.0 * (x * x + y * y);
    r32.atan2(r33)
}

/// Rotate a NED/world vector into body axes with the quaternion conjugate
/// (`R^T v`), matching `quat_conjugate_rotate` in the C++ flight model.
pub fn body_from_ned(q: [f64; 4], v: [f64; 3]) -> [f64; 3] {
    let (w, x, y, z) = (q[0], q[1], q[2], q[3]);
    let (vx, vy, vz) = (v[0], v[1], v[2]);
    // q^* * (0,v) * q
    let (pw, px, py, pz) = (w, -x, -y, -z);
    let (aw, ax, ay, az) = (
        -px * vx - py * vy - pz * vz,
        pw * vx + py * vz - pz * vy,
        pw * vy - px * vz + pz * vx,
        pw * vz + px * vy - py * vx,
    );
    let (bw, bx, by, bz) = (aw, ax, ay, az);
    // r = a * q; only the vector part (x, y, z) is needed.
    let (w, x, y, z) = (q[0], q[1], q[2], q[3]);
    [
        bw * x + bx * w + by * z - bz * y,
        bw * y - bx * z + by * w + bz * x,
        bw * z + bx * y - by * x + bz * w,
    ]
}

/// Sideslip angle from the air-relative body velocity `[ua, va, wa]`.
pub fn beta_from_body_velocity(v_body: [f64; 3]) -> f64 {
    let u_abs = v_body[0].abs().max(1e-3);
    v_body[1].atan2(u_abs)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn cruise() -> LateralState {
        LateralState {
            qbar_pa: 12_700.0,
            wing_area_m2: 122.6,
            wing_span_m: 34.1,
            mac_m: 4.19,
            v_ref_m_s: 144.0,
            ..Default::default()
        }
    }

    #[test]
    fn aero_derivatives_have_the_documented_signs() {
        let s = cruise();
        let beta = finite_difference(&s, 0, 1e-4);
        let ail = finite_difference(&s, 1, 1e-4);
        let rud = finite_difference(&s, 2, 1e-4);
        let p = finite_difference(&s, 3, 1e-4);
        let r = finite_difference(&s, 4, 1e-4);

        // Positive beta -> left roll (dihedral), nose-right yaw (weathervane),
        // and negative side force (all three match the C++ estimates).
        assert!(beta.roll_mom_nm < 0.0, "CL_BETA must be negative");
        assert!(beta.yaw_mom_nm > 0.0, "CN_BETA must be positive");
        assert!(beta.side_force_n < 0.0, "CY_BETA must be negative");
        assert!(ail.roll_mom_nm < 0.0, "+aileron -> -roll moment");
        assert!(rud.yaw_mom_nm > 0.0, "+rudder -> +yaw moment");
        assert!(rud.side_force_n < 0.0, "+rudder -> -side force");
        assert!(p.roll_mom_nm < 0.0, "roll damping must be stabilising");
        assert!(r.yaw_mom_nm < 0.0, "yaw damping must be stabilising");
    }

    #[test]
    fn shipped_sideslip_feedback_reverses_weathervane_stiffness() {
        let shipped = yaw_beta_stiffness(NORMAL_GAIN, -1);
        let corrected = yaw_beta_stiffness(NORMAL_GAIN, 1);
        assert!((shipped - (-0.24)).abs() < 1e-12, "shipped = {shipped}");
        assert!((corrected - 0.48).abs() < 1e-12, "corrected = {corrected}");
        assert!(shipped < 0.0, "shipped sign cancels and reverses CN_BETA");
        assert!(corrected > 0.0, "flipped sign reinforces CN_BETA");
    }

    #[test]
    fn linearised_lateral_mode_is_unstable_only_with_the_shipped_sign() {
        // 280 kt EAS at 3000 m, 64 t A320 estimate (same probe as the doc).
        let shipped = lateral_mode(12_700.0, 122.6, 34.1, 4.19,
                                   144.0, 64_000.0, 4.1e6, NORMAL_GAIN, -1);
        let corrected = lateral_mode(12_700.0, 122.6, 34.1, 4.19,
                                     144.0, 64_000.0, 4.1e6, NORMAL_GAIN, 1);
        assert!(shipped.trace < 0.0);
        assert!(shipped.determinant < 0.0, "one positive eigenvalue: {shipped:?}");
        assert!(!shipped.is_stable());
        assert!(corrected.trace < 0.0);
        assert!(corrected.determinant > 0.0, "stable mode: {corrected:?}");
        assert!(corrected.is_stable());
    }

    #[test]
    fn allocation_signs_are_consistent_with_the_aero_moments() {
        // A positive roll-rate demand needs negative aileron, which produces a
        // positive roll moment (right wing down).
        let ail = fbw_aileron_command(0.1, 0.0, NORMAL_GAIN);
        assert!(ail < 0.0);
        let mut s = cruise();
        s.aileron_rad = ail;
        assert!(lateral_forces(&s).roll_mom_nm > 0.0);

        // Positive yaw-rate demand needs positive rudder -> positive yaw moment.
        let rud = fbw_rudder_command(0.05, 0.0, 0.0, NORMAL_GAIN, -1);
        assert!(rud > 0.0);
        s = cruise();
        s.rudder_rad = rud;
        assert!(lateral_forces(&s).yaw_mom_nm > 0.0);

        // Positive yaw RATE must be damped: negative rudder.
        let damp = fbw_rudder_command(0.0, 0.05, 0.0, NORMAL_GAIN, -1);
        assert!(damp < 0.0);

        // Positive beta: shipped sign commands negative rudder (the defect).
        let shipped_beta = fbw_rudder_command(0.0, 0.0, 0.05, NORMAL_GAIN, -1);
        let corrected_beta = fbw_rudder_command(0.0, 0.0, 0.05, NORMAL_GAIN, 1);
        assert!(shipped_beta < 0.0);
        assert!(corrected_beta > 0.0);
    }

    #[test]
    fn actuator_response_is_lagged_and_slew_limited() {
        let dt = 1.0 / 120.0;
        let tau = 0.05;
        let rate = 80.0 * D2R;
        // One small step: lag dominates, slew is not binding.
        let s1 = surface_step(0.0, 0.02, tau, rate, dt);
        assert!(s1 > 0.0 && s1 < 0.02, "lagged response {s1}");
        assert!(s1 <= rate * dt + 1e-12);
        // A huge step is clipped to the slew limit on the first step.
        let big = surface_step(0.0, 1.0, tau, rate, dt);
        assert!((big - rate * dt).abs() < 1e-12, "slew limit {big}");
        // Converges monotonically after 1 s.
        let mut v = 0.0;
        for _ in 0..120 { v = surface_step(v, 0.02, tau, rate, dt); }
        assert!((v - 0.02).abs() < 1e-6, "converged to {v}");
    }

    #[test]
    fn heading_wrap_unit_bug_is_reproduced() {
        // A west-of-north heading has a negative atan2 result in radians.
        let angle = -2.0_f64;
        let shipped = wrap_heading_deg_shipped(angle);
        let correct = wrap_heading_deg_correct(angle);
        assert!((shipped - 20_511.9).abs() < 1.0, "shipped = {shipped}");
        assert!((correct - 245.4).abs() < 1.0, "correct = {correct}");
        assert!(shipped > 360.0, "shipped heading is out of range");
        assert!(correct >= 0.0 && correct < 360.0);
    }

    #[test]
    fn bank_angle_sign_matches_the_body_x_convention() {
        let q = [(45.0_f64 * D2R).cos(), (45.0_f64 * D2R).sin(), 0.0, 0.0];
        assert!((bank_angle_rad(q) - 90.0 * D2R).abs() < 1e-12);
        assert_eq!(bank_angle_rad([1.0, 0.0, 0.0, 0.0]), 0.0);
    }

    #[test]
    fn body_world_transform_round_trips_and_sideslip_sign_is_consistent() {
        // Yaw 90 deg: (cos45,0,0,sin45). NED north velocity becomes body -y.
        let c = (45.0_f64 * D2R).cos();
        let q = [c, 0.0, 0.0, c];
        let body = body_from_ned(q, [100.0, 0.0, 0.0]);
        assert!(body[0].abs() < 1e-9);
        assert!((body[1] + 100.0).abs() < 1e-9, "body y = {body:?}");
        assert!(beta_from_body_velocity(body).abs() > 1.5, "large sideslip");

        // Identity quaternion: NED east is body +y -> positive beta.
        let v = body_from_ned([1.0, 0.0, 0.0, 0.0], [100.0, 10.0, 0.0]);
        assert!((v[1] - 10.0).abs() < 1e-9);
        assert!(beta_from_body_velocity(v) > 0.0);

        // Aligned flight: zero beta.
        assert!(beta_from_body_velocity([100.0, 0.0, 0.0]).abs() < 1e-12);
    }
}
