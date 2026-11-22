//! Numerical helpers and the (approximate) reflection limits used by the FBW
//! command path.
//!
//! All constants in this file are **engineering estimates**, not transcribed
//! Airbus data. They are chosen to give smooth, stable behaviour with the
//! aerodynamic model in `cpp/aerodynamics` and are documented as such in
//! `README.md`.

use std::f64::consts::PI;

const D2R: f64 = PI / 180.0;

// ---------------------------------------------------------------------------
// Surface travel and slew limits (approximate A320-class values).
// ---------------------------------------------------------------------------

/// Elevator travel limit, radians (~25 deg).
pub const ELEVATOR_LIMIT_RAD: f64 = 25.0 * D2R;
/// Aileron travel limit, radians (~20 deg).
pub const AILERON_LIMIT_RAD: f64 = 20.0 * D2R;
/// Rudder travel limit, radians (~30 deg).
pub const RUDDER_LIMIT_RAD: f64 = 30.0 * D2R;

/// Maximum elevator slew rate, radians/second (~60 deg/s).
pub const ELEVATOR_RATE_RAD_S: f64 = 60.0 * D2R;
/// Maximum aileron slew rate, radians/second (~80 deg/s).
pub const AILERON_RATE_RAD_S: f64 = 80.0 * D2R;
/// Maximum rudder slew rate, radians/second (~40 deg/s).
pub const RUDDER_RATE_RAD_S: f64 = 40.0 * D2R;

/// Elevator trim travel at full trim input, radians (~5 deg).
pub const TRIM_ELEVATOR_RAD: f64 = 5.0 * D2R;

// ---------------------------------------------------------------------------
// Rate-demand maxima (approximate).
// ---------------------------------------------------------------------------

pub const NORMAL_PITCH_RATE_RAD_S: f64 = 15.0 * D2R;
pub const NORMAL_ROLL_RATE_RAD_S: f64 = 30.0 * D2R;
pub const ALTERNATE_PITCH_RATE_RAD_S: f64 = 10.0 * D2R;
pub const ALTERNATE_ROLL_RATE_RAD_S: f64 = 15.0 * D2R;
pub const YAW_RATE_RAD_S: f64 = 12.0 * D2R;

// ---------------------------------------------------------------------------
// Envelope protection thresholds (approximate).
// ---------------------------------------------------------------------------

/// Bank angle where bank protection starts to fade in, radians (~45 deg).
pub const BANK_PROT_ON_RAD: f64 = 45.0 * D2R;
/// Hard bank-angle limit in normal law, radians (~67 deg, A320 value).
pub const BANK_LIMIT_RAD: f64 = 67.0 * D2R;
/// Alpha where high-AoA protection starts to fade in, radians (~15 deg).
pub const ALPHA_PROT_ON_RAD: f64 = 15.0 * D2R;
/// Maximum alpha in normal law, radians (~17 deg).
pub const ALPHA_MAX_RAD: f64 = 17.0 * D2R;
/// Positive load factor where protection starts to fade in.
pub const N_POS_SOFT: f64 = 2.3;
/// Positive load factor hard limit.
pub const N_POS_MAX: f64 = 2.5;
/// Negative load factor where protection starts to fade in.
pub const N_NEG_SOFT: f64 = -0.8;
/// Negative load factor hard limit.
pub const N_NEG_MAX: f64 = -1.0;

// ---------------------------------------------------------------------------
// Control gains and filter time constants (tuned approximations).
// ---------------------------------------------------------------------------

pub const K_PITCH_RATE: f64 = 0.60;
pub const K_ROLL_RATE: f64 = 0.50;
pub const K_YAW_RATE: f64 = 0.50;
pub const K_BETA: f64 = 0.80;
pub const ALTERNATE_GAIN_SCALE: f64 = 0.70;

pub const INPUT_TAU_S: f64 = 0.10;
pub const TRIM_TAU_S: f64 = 0.20;
pub const RATE_TAU_S: f64 = 0.12;
pub const SURFACE_TAU_S: f64 = 0.05;

// ---------------------------------------------------------------------------
// Law-availability thresholds.
// ---------------------------------------------------------------------------

/// Minimum AC bus voltage considered powered.
pub const MIN_AC_BUS_V: f64 = 100.0;
/// Minimum DC bus voltage considered powered.
pub const MIN_DC_BUS_V: f64 = 20.0;
/// Minimum hydraulic pressure considered available (~100 bar).
pub const MIN_HYD_PA: f64 = 10.0e6;

/// Clamp to `[lo, hi]`, mapping NaN to `lo` so the result is always finite.
#[inline]
pub fn robust_clamp(value: f64, lo: f64, hi: f64) -> f64 {
    if value.is_nan() {
        lo
    } else if value < lo {
        lo
    } else if value > hi {
        hi
    } else {
        value
    }
}

/// Map a non-finite value to zero. Used defensively on state-derived signals.
#[inline]
pub fn finite_or_zero(value: f64) -> f64 {
    if value.is_finite() { value } else { 0.0 }
}

/// Unit input sanitisation: finite values clamped to [-1, 1], NaN -> 0.
#[inline]
pub fn unit_input(value: f64) -> f64 {
    if value.is_nan() { 0.0 } else { robust_clamp(value, -1.0, 1.0) }
}

/// Smooth, monotonically decreasing weight: 1 below `start`, 0 above `end`.
///
/// Uses a cubic smoothstep so both value and slope are continuous at the
/// endpoints. This is what keeps protection entry/exit from injecting a step
/// into the rate-demand loop.
#[inline]
pub fn smooth_decay(x: f64, start: f64, end: f64) -> f64 {
    if !(end > start) {
        return if x <= start { 1.0 } else { 0.0 };
    }
    let t = robust_clamp((x - start) / (end - start), 0.0, 1.0);
    1.0 - t * t * (3.0 - 2.0 * t)
}

/// First-order, dt-aware low-pass filter with an exponential response.
#[inline]
pub fn first_order(current: f64, target: f64, tau_s: f64, dt_s: f64) -> f64 {
    if !(tau_s > 0.0) || !(dt_s > 0.0) {
        return target;
    }
    let alpha = dt_s / (tau_s + dt_s);
    current + alpha * (target - current)
}

/// Rate limiter: move from `current` toward `target` by at most
/// `max_rate * dt`.
#[inline]
pub fn slew_limit(current: f64, target: f64, max_rate: f64, dt_s: f64) -> f64 {
    let max_step = max_rate.abs() * dt_s.max(0.0);
    let delta = target - current;
    current + robust_clamp(delta, -max_step, max_step)
}

/// Bank angle (phi, radians) from a quaternion stored as `[w, x, y, z]`.
///
/// Uses the same NED/body convention as `quat_to_euler` in
/// `cpp/flight_dynamics/src/flight_model.cpp`: positive phi is right wing
/// down. A degenerate quaternion is treated as wings level.
#[inline]
pub fn bank_angle_rad(q: [f64; 4]) -> f64 {
    let (w, x, y, z) = (q[0], q[1], q[2], q[3]);
    let norm = (w * w + x * x + y * y + z * z).sqrt();
    if !norm.is_finite() || norm < 1e-12 {
        return 0.0;
    }
    let (w, x, y, z) = (w / norm, x / norm, y / norm, z / norm);
    let r32 = 2.0 * (y * z + w * x);
    let r33 = 1.0 - 2.0 * (x * x + y * y);
    r32.atan2(r33)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn smooth_decay_is_monotone_and_bounded() {
        assert_eq!(smooth_decay(0.0, 1.0, 2.0), 1.0);
        assert_eq!(smooth_decay(3.0, 1.0, 2.0), 0.0);
        let a = smooth_decay(1.25, 1.0, 2.0);
        let b = smooth_decay(1.50, 1.0, 2.0);
        let c = smooth_decay(1.75, 1.0, 2.0);
        assert!(a > b && b > c);
        assert!((b - 0.5).abs() < 1e-12);
    }

    #[test]
    fn slew_limit_bounds_each_step() {
        let next = slew_limit(0.0, 1.0, 2.0, 0.1);
        assert!((next - 0.2).abs() < 1e-12);
    }

    #[test]
    fn bank_angle_matches_expected_sign() {
        let s = (45.0_f64 * D2R).sin();
        let c = (45.0_f64 * D2R).cos();
        let q = [c, s, 0.0, 0.0]; // +90 deg about body x = right wing down
        assert!((bank_angle_rad(q) - 90.0 * D2R).abs() < 1e-12);
        assert_eq!(bank_angle_rad([1.0, 0.0, 0.0, 0.0]), 0.0);
    }
}
