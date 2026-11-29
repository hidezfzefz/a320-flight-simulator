//! DIAGNOSTIC AUDIT of the APPR / LOC / G-S mode path and its FBW hand-off.
//!
//! **Not a control law.** Nothing here changes or wraps FBW or autoflight.
//! This module (a) validates recorded FMA snapshot sequences against the
//! documented armed -> active approach path and (b) re-derives, with the
//! shipped FBW allocation signs, that an AP course correction reaches the
//! surfaces with the expected sign. It is included by `diagnostics/mod.rs`,
//! which is itself reached from `rust/fbw/tests/diagnostics_tests.rs`.
//!
//! The mode codes below mirror the stable `u8` codes exported by
//! `autoflight::modes` (simulator-defined, not Airbus data). They are copied
//! rather than imported because this crate must not gain a dependency on
//! autoflight. See `rust/autoflight/src/approach.rs` for the NavState-based
//! capture surrogate this audit describes.

#![forbid(unsafe_code)]

use std::f64::consts::PI;

/// FMA code: no lateral mode.
pub const LAT_NONE: u8 = 0;
/// FMA code: HDG.
pub const LAT_HDG: u8 = 1;
/// FMA code: NAV.
pub const LAT_NAV: u8 = 2;
/// FMA code: LOC (captured).
pub const LAT_LOC: u8 = 3;
/// FMA code: APPR (armed LOC).
pub const LAT_APPR: u8 = 4;
/// FMA code: no vertical mode.
pub const VERT_NONE: u8 = 0;
/// FMA code: ALT hold (may be a held FCU latch).
pub const VERT_ALT: u8 = 1;
/// FMA code: ALT* capture.
pub const VERT_ALT_STAR: u8 = 3;
/// FMA code: G/S (captured).
pub const VERT_GLIDE: u8 = 4;
/// FMA code: FLARE.
pub const VERT_FLARE: u8 = 5;

/// Mirrored autoflight LOC guidance gain (rad bank / rad error).
const K_BANK_LOC: f64 = 2.0;
/// Mirrored autoflight bank limit in LOC (rad, ~20 deg).
const MAX_BANK_LOC_RAD: f64 = 20.0 * PI / 180.0;
/// Mirrored AP -> FBW roll stick gain (stick per rad of attitude error).
const AP_ROLL_STICK_GAIN: f64 = 1.0;
/// Mirrored AP stick limit.
const AP_STICK_LIMIT: f64 = 0.7;

/// One observation of `sim_types::ApState` mode fields (telemetry only).
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct FmaSnapshot {
    pub active_lateral: u8,
    pub active_vertical: u8,
    pub armed_lateral: u8,
    pub armed_vertical: u8,
}

impl FmaSnapshot {
    pub const fn new(
        active_lateral: u8,
        active_vertical: u8,
        armed_lateral: u8,
        armed_vertical: u8,
    ) -> Self {
        Self {
            active_lateral,
            active_vertical,
            armed_lateral,
            armed_vertical,
        }
    }

    fn is_approach_armed(self) -> bool {
        self.armed_lateral == LAT_APPR && self.armed_vertical == VERT_GLIDE
    }

    fn loc_captured(self) -> bool {
        self.active_lateral == LAT_LOC
    }

    fn glide_captured(self) -> bool {
        matches!(self.active_vertical, VERT_GLIDE | VERT_FLARE)
    }
}

/// Why an audited FMA sequence did not follow the documented path.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum ApproachAuditError {
    /// No snapshot showed APPR arming LOC and G/S together.
    NeverArmed,
    /// LOC was never captured after arming.
    NeverCapturedLoc,
    /// G/S was never captured after arming.
    NeverCapturedGlide,
    /// A mode became active before APPR was armed in the log.
    CaptureBeforeArming,
}

/// Check a telemetry sequence for the explicit `APPR armed -> LOC active ->
/// G/S active` path. `Ok(())` means the sequence contains that path; later
/// FLARE activity is allowed. This is an audit of recorded codes, not a
/// controller.
pub fn audit_approach_sequence(snapshots: &[FmaSnapshot]) -> Result<(), ApproachAuditError> {
    let mut armed_at = None;
    let mut loc_at = None;
    let mut glide_at = None;

    for (i, s) in snapshots.iter().enumerate() {
        if loc_at.is_none() && s.loc_captured() {
            if armed_at.is_none() {
                return Err(ApproachAuditError::CaptureBeforeArming);
            }
            loc_at = Some(i);
        }
        if glide_at.is_none() && s.glide_captured() {
            if armed_at.is_none() {
                return Err(ApproachAuditError::CaptureBeforeArming);
            }
            glide_at = Some(i);
        }
        if armed_at.is_none() && s.is_approach_armed() {
            armed_at = Some(i);
        }
    }

    if armed_at.is_none() {
        return Err(ApproachAuditError::NeverArmed);
    }
    if loc_at.is_none() {
        return Err(ApproachAuditError::NeverCapturedLoc);
    }
    if glide_at.is_none() {
        return Err(ApproachAuditError::NeverCapturedGlide);
    }
    Ok(())
}

// ---------------------------------------------------------------------------
// Mode-latch contract audit (level FCU latches vs captured approach modes).
// ---------------------------------------------------------------------------

/// One telemetry sample of the FCU latch levels and the announced modes.
///
/// This mirrors `autoflight::FcuModeLatches` and `sim_types::ApState` mode
/// codes; this crate deliberately does not depend on `autoflight`.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct FcuLatchSnapshot {
    /// `cockpit::FcuControls::heading_mode` level (true while held).
    pub hdg_latch: bool,
    /// `cockpit::FcuControls::altitude_hold` level (true while held).
    pub alt_latch: bool,
    /// `ApState::active_lateral_mode` code.
    pub active_lateral: u8,
    /// `ApState::active_vertical_mode` code.
    pub active_vertical: u8,
}

impl FcuLatchSnapshot {
    pub const fn new(
        hdg_latch: bool,
        alt_latch: bool,
        active_lateral: u8,
        active_vertical: u8,
    ) -> Self {
        Self {
            hdg_latch,
            alt_latch,
            active_lateral,
            active_vertical,
        }
    }
}

/// Why a recorded FCU latch trace violated the autoflight mode-latch contract.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum LatchAuditError {
    /// A held/raised HDG latch replaced a previously captured LOC mode.
    HdgLatchOverrodeLoc,
    /// A held/raised ALT latch replaced a previously captured G/S or FLARE mode.
    AltLatchOverrodeApproachVertical,
}

/// Audit that level FCU latches never overrode captured approach modes.
///
/// The contract (`rust/autoflight/src/latch.rs`) says: once `LOC` is captured,
/// HDG must not become the active lateral mode; once `G/S`/`FLARE` is captured,
/// ALT/ALT* must not become the active vertical mode. A deliberate
/// `release_approach()` is not visible in telemetry, so this audit is strict:
/// any later override is reported. It reads telemetry only and never drives
/// any mode.
pub fn audit_fcu_mode_latches(samples: &[FcuLatchSnapshot]) -> Result<(), LatchAuditError> {
    let mut loc_captured = false;
    let mut approach_vertical_captured = false;
    for s in samples {
        if s.active_lateral == LAT_LOC {
            loc_captured = true;
        }
        if matches!(s.active_vertical, VERT_GLIDE | VERT_FLARE) {
            approach_vertical_captured = true;
        }
        if s.hdg_latch && loc_captured && s.active_lateral == LAT_HDG {
            return Err(LatchAuditError::HdgLatchOverrodeLoc);
        }
        if s.alt_latch
            && approach_vertical_captured
            && matches!(s.active_vertical, VERT_ALT | VERT_ALT_STAR)
        {
            return Err(LatchAuditError::AltLatchOverrodeApproachVertical);
        }
    }
    Ok(())
}

/// Mirrored AP course-correction stick for a signed heading/course error in
/// degrees, using the shipped LOC gain and stick adapter. Positive error
/// (course to the right) must produce a positive roll stick.
pub fn ap_course_correction_stick(course_error_deg: f64) -> f64 {
    if !course_error_deg.is_finite() {
        return 0.0;
    }
    (AP_ROLL_STICK_GAIN * K_BANK_LOC * course_error_deg * PI / 180.0)
        .clamp(-MAX_BANK_LOC_RAD, MAX_BANK_LOC_RAD)
        .clamp(-AP_STICK_LIMIT, AP_STICK_LIMIT)
}

#[cfg(test)]
mod tests {
    use super::super::{fbw_aileron_command, lateral_forces, LateralState};
    use super::*;
    use fbw::FlyByWire;
    use sim_types::state::A320PhysicsState;
    use sim_types::{AircraftState, ElectricalState, Environment, Subsystem};

    fn flight_state() -> AircraftState {
        let mut s = AircraftState::default();
        s.physics = A320PhysicsState::parked();
        s.physics.on_ground = 0;
        s.physics.quat[0] = 1.0;
        s.physics.velocity_ned = [140.0, 0.0, -2.0];
        s.physics.eas_m_s = 140.0;
        s.electrical = ElectricalState {
            battery_v: 28.0,
            ac_bus_1_v: 115.0,
            ac_bus_2_v: 115.0,
            dc_bus_1_v: 28.0,
            dc_bus_2_v: 28.0,
            ..Default::default()
        };
        s.hydraulic.pressure_pa = [3.0e7; 3];
        s
    }

    #[test]
    fn fma_audit_accepts_the_documented_armed_then_capture_path() {
        let snapshots = [
            FmaSnapshot::new(LAT_NAV, VERT_NONE, LAT_NONE, VERT_NONE),
            FmaSnapshot::new(LAT_HDG, VERT_NONE, LAT_APPR, VERT_GLIDE),
            FmaSnapshot::new(LAT_LOC, VERT_NONE, LAT_NONE, VERT_GLIDE),
            FmaSnapshot::new(LAT_LOC, VERT_GLIDE, LAT_NONE, VERT_NONE),
            FmaSnapshot::new(LAT_LOC, VERT_FLARE, LAT_NONE, VERT_NONE),
        ];
        assert_eq!(audit_approach_sequence(&snapshots), Ok(()));
        assert_eq!(
            audit_approach_sequence(&snapshots[2..]),
            Err(ApproachAuditError::CaptureBeforeArming)
        );
        assert_eq!(
            audit_approach_sequence(&[FmaSnapshot::new(LAT_LOC, VERT_NONE, 0, 0)]),
            Err(ApproachAuditError::CaptureBeforeArming)
        );
        assert_eq!(
            audit_approach_sequence(&[
                FmaSnapshot::new(LAT_HDG, VERT_NONE, LAT_APPR, VERT_GLIDE)
            ]),
            Err(ApproachAuditError::NeverCapturedLoc)
        );
    }

    #[test]
    fn latch_audit_accepts_held_latches_and_rejects_capture_overrides() {
        let held = [
            FcuLatchSnapshot::new(true, true, LAT_HDG, VERT_ALT),
            FcuLatchSnapshot::new(true, true, LAT_APPR, VERT_GLIDE),
            FcuLatchSnapshot::new(true, true, LAT_LOC, VERT_GLIDE),
            FcuLatchSnapshot::new(true, true, LAT_LOC, VERT_FLARE),
        ];
        assert_eq!(audit_fcu_mode_latches(&held), Ok(()));

        let hdg_override = [
            FcuLatchSnapshot::new(true, true, LAT_LOC, VERT_GLIDE),
            FcuLatchSnapshot::new(true, true, LAT_HDG, VERT_GLIDE),
        ];
        assert_eq!(
            audit_fcu_mode_latches(&hdg_override),
            Err(LatchAuditError::HdgLatchOverrodeLoc)
        );
        let alt_override = [
            FcuLatchSnapshot::new(false, true, LAT_LOC, VERT_GLIDE),
            FcuLatchSnapshot::new(false, true, LAT_LOC, VERT_ALT),
        ];
        assert_eq!(
            audit_fcu_mode_latches(&alt_override),
            Err(LatchAuditError::AltLatchOverrodeApproachVertical)
        );
        // HDG before any capture is a normal selection, not a violation.
        assert_eq!(
            audit_fcu_mode_latches(&[
                FcuLatchSnapshot::new(true, true, LAT_HDG, VERT_ALT),
                FcuLatchSnapshot::new(true, true, LAT_APPR, VERT_GLIDE),
            ]),
            Ok(())
        );
    }

    #[test]
    fn course_correction_stick_is_signed_bounded_and_finite() {
        assert!(ap_course_correction_stick(3.0) > 0.0);
        assert!(ap_course_correction_stick(-3.0) < 0.0);
        assert_eq!(ap_course_correction_stick(3.0), -ap_course_correction_stick(-3.0));
        assert_eq!(ap_course_correction_stick(90.0), MAX_BANK_LOC_RAD);
        assert_eq!(ap_course_correction_stick(f64::NAN), 0.0);
    }

    #[test]
    fn ap_course_stick_reaches_the_surfaces_with_the_documented_sign() {
        // No direct physics writes: FBW updates the three surfaces it owns.
        let env = Environment {
            dt: 1.0 / 120.0,
            time_of_day_s: 0.0,
            sea_level_pressure_pa: sim_types::units::P0_PA,
            sea_level_temperature_k: sim_types::units::T0_K,
        };
        let mut state = flight_state();
        let mut fbw = FlyByWire::new();
        let stick = ap_course_correction_stick(5.0);
        assert!(stick > 0.0);
        fbw.set_sidestick(0.0, stick);
        for _ in 0..120 {
            fbw.update(&mut state, &env).unwrap();
        }
        let cmd = fbw.surface_commands();
        assert!(cmd.aileron_rad < 0.0, "right-turn demand needs -aileron: {cmd:?}");
        assert!(cmd.aileron_rad.abs() <= fbw_aileron_command(1.0, 0.0, 1.0).abs() + 1e-12);

        // The resulting aileron makes a positive (right-wing-down) roll moment
        // in the shipped C++ derivative model.
        let mut aero = LateralState {
            qbar_pa: 12_700.0,
            wing_area_m2: 122.6,
            wing_span_m: 34.1,
            mac_m: 4.19,
            v_ref_m_s: 140.0,
            ..Default::default()
        };
        aero.aileron_rad = cmd.aileron_rad;
        assert!(lateral_forces(&aero).roll_mom_nm > 0.0);
    }
}
