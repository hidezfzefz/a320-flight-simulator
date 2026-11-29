//! Pure guidance helpers and documented, bounded control gains.
//!
//! Everything here is deterministic: no clock, no RNG, no hidden state. The
//! gains below are *tuned for stable, overshoot-free behaviour in this
//! simulator* — they are approximations, not Airbus guidance laws.

#![forbid(unsafe_code)]

use sim_types::units::{DEG_TO_RAD, M_TO_FT, RAD_TO_DEG};

/// Maximum bank angle commanded in normal lateral modes (rad, ~25 deg).
pub const MAX_BANK_RAD: f64 = 25.0 * DEG_TO_RAD;
/// Slightly tighter bank limit for localizer tracking (rad, ~20 deg).
pub const MAX_BANK_LOC_RAD: f64 = 20.0 * DEG_TO_RAD;
/// Bank per unit heading/track error in HDG mode (rad bank / rad error).
pub const K_BANK_HDG: f64 = 1.5;
/// Bank per unit bearing error in NAV mode (rad bank / rad error).
pub const K_BANK_NAV: f64 = 1.8;
/// Bank per unit course error in LOC/APPR mode (rad bank / rad error).
pub const K_BANK_LOC: f64 = 2.0;
/// Roll-rate damping: rad of bank removed per rad/s of body roll rate.
pub const K_ROLL_DAMP: f64 = 0.12;

/// Maximum pitch attitude command in normal vertical modes (rad, ~10 deg).
pub const MAX_PITCH_RAD: f64 = 10.0 * DEG_TO_RAD;
/// Pitch limit used during flare (rad, ~5 deg).
pub const MAX_PITCH_FLARE_RAD: f64 = 5.0 * DEG_TO_RAD;
/// Pitch correction per foot-per-minute vertical-speed error (rad / fpm).
pub const K_PITCH_VS: f64 = 0.00006;
/// Pitch-rate damping: rad removed per rad/s of body pitch rate.
pub const K_PITCH_DAMP: f64 = 0.10;
/// Extra nose-up attitude bias during flare (rad, ~1.5 deg).
pub const FLARE_PITCH_BIAS_RAD: f64 = 1.5 * DEG_TO_RAD;

/// Maximum vertical speed requested by ALT hold / V/S (ft/min).
pub const MAX_VS_FPM: f64 = 2000.0;
/// Vertical speed per foot of altitude error in ALT hold (fpm / ft).
pub const K_ALT_VS: f64 = 6.0;
/// Maximum vertical speed during ALT* capture (ft/min).
pub const MAX_VS_CAPTURE_FPM: f64 = 800.0;
/// Vertical speed per foot of remaining error during ALT* (fpm / ft).
pub const K_ALT_CAPTURE_VS: f64 = 6.0;
/// Altitude error at which ALT* hands over to ALT hold (ft).
pub const ALT_HOLD_BAND_FT: f64 = 20.0;
/// Vertical speed below which ALT* hands over to ALT hold (ft/min).
pub const ALT_HOLD_VS_FPM: f64 = 150.0;
/// Look-ahead used to trigger ALT* capture (s).
pub const ALT_CAPTURE_LEAD_S: f64 = 6.0;
/// Minimum altitude error that can trigger ALT* capture (ft).
pub const ALT_CAPTURE_MIN_FT: f64 = 30.0;
/// Nominal approach glide path angle (deg). Simulator approximation.
pub const GLIDE_PATH_DEG: f64 = 3.0;
/// Sink rate commanded in flare (ft/min, ~ -0.4 m/s).
pub const FLARE_VS_FPM: f64 = -80.0;

/// Throttle fraction at zero speed error (A/THR trim surrogate).
pub const THRUST_TRIM: f64 = 0.55;
/// Throttle fraction added per knot of speed deficit.
pub const K_THRUST_PER_KT: f64 = 0.008;
/// Minimum (idle) throttle fraction commanded by A/THR.
pub const THRUST_IDLE: f64 = 0.05;

/// Feet per minute corresponding to one metre per second.
pub const M_S_TO_FPM: f64 = M_TO_FT * 60.0;

/// Clamp `v` into `[lo, hi]`, mapping non-finite input to `lo`.
pub fn clamp(v: f64, lo: f64, hi: f64) -> f64 {
    if !v.is_finite() {
        return lo;
    }
    v.max(lo).min(hi)
}

/// Wrap an angle in degrees into (-180, 180]. Non-finite input maps to 0.
pub fn wrap_deg(mut deg: f64) -> f64 {
    if !deg.is_finite() {
        return 0.0;
    }
    deg %= 360.0;
    if deg > 180.0 {
        deg -= 360.0;
    } else if deg <= -180.0 {
        deg += 360.0;
    }
    deg
}

/// Wrap an angle in radians into (-pi, pi].
pub fn wrap_rad(rad: f64) -> f64 {
    deg_to_rad_internal(wrap_deg(rad * RAD_TO_DEG))
}

fn deg_to_rad_internal(deg: f64) -> f64 {
    deg * DEG_TO_RAD
}

/// Extract (roll, pitch, heading) in radians from a body->NED quaternion
/// stored as `[w, x, y, z]`. Uses the same convention as
/// `quat_to_euler` in `cpp/flight_dynamics/src/flight_model.cpp`.
///
/// Returns `None` for non-finite or degenerate (near-zero norm) quaternions.
pub fn attitude_from_quat(q: &[f64; 4]) -> Option<(f64, f64, f64)> {
    let (w, x, y, z) = (q[0], q[1], q[2], q[3]);
    if ![w, x, y, z].iter().all(|v| v.is_finite()) {
        return None;
    }
    let n2 = w * w + x * x + y * y + z * z;
    if !n2.is_finite() || n2 < 0.25 {
        return None;
    }
    let n = n2.sqrt();
    let (w, x, y, z) = (w / n, x / n, y / n, z / n);
    let r11 = 1.0 - 2.0 * (y * y + z * z);
    let r21 = 2.0 * (x * y + w * z);
    let r31 = 2.0 * (x * z - w * y);
    let r32 = 2.0 * (y * z + w * x);
    let r33 = 1.0 - 2.0 * (x * x + y * y);
    let phi = r32.atan2(r33);
    let theta = (-r31).max(-1.0).min(1.0).asin();
    let psi = r21.atan2(r11);
    if phi.is_finite() && theta.is_finite() && psi.is_finite() {
        Some((phi, theta, psi))
    } else {
        None
    }
}

/// Heading in degrees [0, 360) derived from the physics quaternion.
pub fn heading_deg(q: &[f64; 4]) -> Option<f64> {
    attitude_from_quat(q).map(|(_, _, psi)| {
        let mut h = psi * RAD_TO_DEG;
        h %= 360.0;
        if h < 0.0 {
            h += 360.0;
        }
        h
    })
}

/// Altitude above the NED datum in feet.
pub fn altitude_ft(state: &sim_types::AircraftState) -> f64 {
    state.physics.altitude_m() * (1.0 / (sim_types::units::FT_TO_M))
}

/// Height above ground in feet, clamped to be non-negative.
pub fn agl_ft(state: &sim_types::AircraftState) -> f64 {
    let agl = state.physics.altitude_m() - state.physics.ground_elevation_m;
    (agl * (1.0 / sim_types::units::FT_TO_M)).max(0.0)
}

/// Vertical speed in ft/min, positive for climb (NED z is down-positive).
pub fn vertical_speed_fpm(state: &sim_types::AircraftState) -> f64 {
    let vz = state.physics.velocity_ned[2];
    if !vz.is_finite() {
        0.0
    } else {
        -vz * M_S_TO_FPM
    }
}

/// Best available indicated/equivalent airspeed in knots.
pub fn speed_kt(state: &sim_types::AircraftState) -> f64 {
    let eas = state.physics.eas_m_s;
    if eas.is_finite() && eas > 1.0 {
        return sim_types::units::m_s_to_kt(eas);
    }
    let tas = state.physics.tas_m_s;
    if tas.is_finite() && tas > 1.0 {
        return sim_types::units::m_s_to_kt(tas);
    }
    let gs = state.nav.ground_speed_kt;
    if gs.is_finite() && gs > 1.0 {
        return gs;
    }
    0.0
}

// --- AP -> FBW attitude adapter (disclosed, not Airbus flight-director law) --
//
// These constants mirror the conversion in `rust/app/src/simulation.rs::step`,
// where the AP's target *attitudes* are turned into FBW *rate-demand* stick
// inputs. The conversion is an integration adapter, not a control law: the
// FBW normal law expects a stick demand, not an attitude. Exposing it here
// lets owned tests exercise exactly the same closed loop as the app.
/// Proportional gain on pitch-attitude error (stick per rad).
pub const AP_PITCH_STICK_GAIN: f64 = 1.2;
/// Proportional gain on roll-attitude error (stick per rad).
pub const AP_ROLL_STICK_GAIN: f64 = 1.0;
/// Maximum attitude error fed to the pitch adapter (rad, ~11.5 deg).
pub const AP_PITCH_ERR_CLAMP_RAD: f64 = 0.2;
/// Maximum attitude error fed to the roll adapter (rad, ~17.2 deg).
pub const AP_ROLL_ERR_CLAMP_RAD: f64 = 0.3;
/// Body-rate damping applied by the adapter (stick per rad/s).
pub const AP_PITCH_RATE_DAMP: f64 = 0.9;
pub const AP_ROLL_RATE_DAMP: f64 = 0.9;
/// Final stick limit; deliberately below full deflection.
pub const AP_STICK_LIMIT: f64 = 0.7;

/// Convert AP target roll/pitch attitudes into normalised FBW stick inputs.
///
/// Returns `(pitch_stick, roll_stick)` with the same sign convention as
/// `FlyByWire::set_sidestick` (+pitch = nose up, +roll = right wing down).
/// Non-finite inputs map to a centred stick; the output is bounded.
pub fn attitude_to_fbw_stick(
    state: &sim_types::AircraftState,
    target_roll_rad: f64,
    target_pitch_rad: f64,
) -> (f64, f64) {
    let Some((phi, theta, _)) = attitude_from_quat(&state.physics.quat) else {
        return (0.0, 0.0);
    };
    if !target_roll_rad.is_finite() || !target_pitch_rad.is_finite() {
        return (0.0, 0.0);
    }
    let q = finite_or_zero(state.physics.pqr[1]);
    let p = finite_or_zero(state.physics.pqr[0]);
    let pitch = ((target_pitch_rad - theta).clamp(
        -AP_PITCH_ERR_CLAMP_RAD,
        AP_PITCH_ERR_CLAMP_RAD,
    ) * AP_PITCH_STICK_GAIN - AP_PITCH_RATE_DAMP * q)
        .clamp(-AP_STICK_LIMIT, AP_STICK_LIMIT);
    let roll = ((target_roll_rad - phi).clamp(
        -AP_ROLL_ERR_CLAMP_RAD,
        AP_ROLL_ERR_CLAMP_RAD,
    ) * AP_ROLL_STICK_GAIN - AP_ROLL_RATE_DAMP * p)
        .clamp(-AP_STICK_LIMIT, AP_STICK_LIMIT);
    (pitch, roll)
}

fn finite_or_zero(v: f64) -> f64 {
    if v.is_finite() { v } else { 0.0 }
}

/// Horizontal ground speed in m/s (for glide-path feed-forward).
pub fn horizontal_speed_m_s(state: &sim_types::AircraftState) -> f64 {
    let vx = state.physics.velocity_ned[0];
    let vy = state.physics.velocity_ned[1];
    if !vx.is_finite() || !vy.is_finite() {
        return 0.0;
    }
    (vx * vx + vy * vy).sqrt()
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Test-only copy of `euler_to_quat` from
    /// `cpp/flight_dynamics/src/flight_model.cpp` (body->NED, wxyz).
    fn euler_to_quat(phi: f64, theta: f64, psi: f64) -> [f64; 4] {
        let (c1, s1) = ((phi * 0.5).cos(), (phi * 0.5).sin());
        let (c2, s2) = ((theta * 0.5).cos(), (theta * 0.5).sin());
        let (c3, s3) = ((psi * 0.5).cos(), (psi * 0.5).sin());
        [
            c1 * c2 * c3 + s1 * s2 * s3,
            s1 * c2 * c3 - c1 * s2 * s3,
            c1 * s2 * c3 + s1 * c2 * s3,
            c1 * c2 * s3 - s1 * s2 * c3,
        ]
    }

    #[test]
    fn wrap_and_clamp() {
        assert!((wrap_deg(190.0) - (-170.0)).abs() < 1e-12);
        assert!((wrap_deg(-190.0) - 170.0).abs() < 1e-12);
        assert_eq!(wrap_deg(f64::NAN), 0.0);
        assert_eq!(clamp(f64::NAN, 0.0, 1.0), 0.0);
        assert_eq!(clamp(2.0, 0.0, 1.0), 1.0);
    }

    #[test]
    fn attitude_matches_euler_convention() {
        let q = euler_to_quat(0.1, 0.05, 0.7);
        let (phi, theta, psi) = attitude_from_quat(&q).unwrap();
        assert!((phi - 0.1).abs() < 1e-9);
        assert!((theta - 0.05).abs() < 1e-9);
        assert!((psi - 0.7).abs() < 1e-9);
        assert!(attitude_from_quat(&[0.0, 0.0, 0.0, 0.0]).is_none());
    }

    fn adapter_state() -> sim_types::AircraftState {
        let mut s = sim_types::AircraftState::default();
        s.physics.quat = euler_to_quat(0.1, 0.05, 0.0);
        s.physics.pqr = [0.2, -0.1, 0.0];
        s
    }

    #[test]
    fn attitude_to_fbw_stick_matches_the_app_formula_and_is_bounded() {
        let s = adapter_state();
        let target_roll = 0.2;
        let target_pitch = -0.05;
        let (pitch, roll) = attitude_to_fbw_stick(&s, target_roll, target_pitch);
        // Same expression as `rust/app/src/simulation.rs::step` (the frozen
        // integration file). Keeping this test here lets owned tests detect a
        // divergence between the exposed adapter and the app's copy.
        let expected_pitch = ((target_pitch - 0.05).clamp(-0.2, 0.2) * 1.2
            - s.physics.pqr[1] * 0.9)
            .clamp(-0.7, 0.7);
        let expected_roll =
            ((target_roll - 0.1).clamp(-0.3, 0.3) * 1.0 - s.physics.pqr[0] * 0.9).clamp(-0.7, 0.7);
        assert!(
            (pitch - expected_pitch).abs() < 1e-12,
            "{pitch} vs {expected_pitch}"
        );
        assert!(
            (roll - expected_roll).abs() < 1e-12,
            "{roll} vs {expected_roll}"
        );
        assert!(pitch.abs() <= AP_STICK_LIMIT && roll.abs() <= AP_STICK_LIMIT);
    }

    #[test]
    fn adapter_signs_damping_and_non_finite_inputs() {
        let s = adapter_state();
        // Nose-up demand from a level attitude with no rate is positive.
        let level = sim_types::AircraftState {
            physics: sim_types::state::A320PhysicsState {
                quat: [1.0, 0.0, 0.0, 0.0],
                pqr: [0.0; 3],
                ..Default::default()
            },
            ..Default::default()
        };
        let (pitch, roll) = attitude_to_fbw_stick(&level, 0.1, 0.1);
        assert!(
            pitch > 0.0 && roll > 0.0,
            "positive demand -> positive stick"
        );
        let mut still = s.clone();
        still.physics.pqr = [0.0; 3];
        let mut pitching = s.clone();
        pitching.physics.pqr = [0.0, 0.1, 0.0];
        let (pitch_still, _) = attitude_to_fbw_stick(&still, 0.1, 0.1);
        let (pitch_damped, _) = attitude_to_fbw_stick(&pitching, 0.1, 0.1);
        assert!(
            pitch_damped < pitch_still,
            "positive pitch rate must be damped"
        );
        assert_eq!(attitude_to_fbw_stick(&s, f64::NAN, 0.0), (0.0, 0.0));
        assert_eq!(attitude_to_fbw_stick(&s, 0.0, f64::INFINITY), (0.0, 0.0));
        let mut degenerate = s.clone();
        degenerate.physics.quat = [0.0, 0.0, 0.0, 0.0];
        assert_eq!(attitude_to_fbw_stick(&degenerate, 0.1, 0.1), (0.0, 0.0));
    }
}
