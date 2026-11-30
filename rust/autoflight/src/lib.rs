//! # autoflight — flight director, autopilot, autothrust and a tiny FMS
//!
//! Agent 13 subsystem. See `docs/architecture/INTERFACES.md` for the contract.
//!
//! This is a *simulator-grade approximation*: the mode logic follows the
//! spirit of Airbus active/armed FMA handling, but none of the proprietary
//! guidance laws, protection logic or autoland logic are reproduced. All
//! gains are documented in `guidance.rs` and are strictly bounded. The module
//! is deterministic, stateless with respect to the wall clock, and suitable
//! for a fixed 1/120 s step.
//!
//! Usage by the control path (`fbw`):
//! 1. forward the FCU mode-button **levels** through
//!    [`Autoflight::apply_fcu_latches`] once per step (it applies rising edges
//!    only), or call the owning setters on a deliberate pilot action,
//! 2. call `Subsystem::update` once per step (after electrical, before nav),
//! 3. read `state.autoflight` for engagement and FMA mode codes,
//! 4. call `Autoflight::guidance(state)` for roll/pitch/throttle targets and
//!    convert them to FBW stick demands with [`attitude_to_fbw_stick`].
//!
//! **Mode-latch contract (C2):** FCU HDG/ALT are level latches in
//! `CockpitControls`; a held latch must never re-select a mode or override a
//! captured `LOC` / `G/S`. `apply_fcu_latches` enforces rising-edge semantics,
//! and the raw `select_heading` / `select_alt_hold` selectors also refuse to
//! override a captured approach axis. Deliberately leaving approach requires
//! [`Autoflight::release_approach`]. See `src/latch.rs` and `README.md`.

#![forbid(unsafe_code)]

mod approach;
mod fms;
mod guidance;
mod latch;
mod modes;

pub use approach::{
    ApproachSummary, ApproachSurrogate, GlideSurrogate, APPR_DEMO_LABEL, GLIDE_CAPTURE_FT,
    GS_CAPTURE_ANGLE_DEG, GS_MAX_BEARING_ERROR_DEG, GS_MAX_RANGE_NM, GS_MIN_RANGE_NM,
    LOC_CAPTURE_DEG,
};
pub use fms::{active_waypoint, bearing_to_active, distance_nm, initial_bearing_deg, Waypoint};
pub use guidance::{
    agl_ft, altitude_ft, attitude_from_quat, attitude_to_fbw_stick, clamp, heading_deg,
    horizontal_speed_m_s, speed_kt, vertical_speed_fpm, wrap_deg, wrap_rad, AP_PITCH_ERR_CLAMP_RAD,
    AP_PITCH_RATE_DAMP, AP_PITCH_STICK_GAIN, AP_ROLL_ERR_CLAMP_RAD, AP_ROLL_RATE_DAMP,
    AP_ROLL_STICK_GAIN, AP_STICK_LIMIT, GLIDE_PATH_DEG, K_ALT_CAPTURE_VS, K_ALT_VS, K_BANK_HDG,
    K_BANK_LOC, K_BANK_NAV, K_PITCH_VS, K_ROLL_DAMP, K_THRUST_PER_KT, MAX_BANK_LOC_RAD,
    MAX_BANK_RAD, MAX_PITCH_FLARE_RAD, MAX_PITCH_RAD, MAX_VS_CAPTURE_FPM, MAX_VS_FPM, THRUST_IDLE,
    THRUST_TRIM,
};
pub use latch::{FcuModeLatches, LatchOutcome};
pub use modes::{
    lateral_mode_name, vertical_mode_name, LateralMode, VerticalMode, LAT_APPR, LAT_HDG, LAT_LOC,
    LAT_NAV, LAT_NONE, VERT_ALT, VERT_ALT_STAR, VERT_FLARE, VERT_GLIDE, VERT_NONE, VERT_VS,
};

use sim_types::state::AircraftState;
use sim_types::traits::{SimError, Subsystem};
use sim_types::units::DEG_TO_RAD;
use sim_types::Environment;

// --- mode-arming thresholds (documented, simulator-specific) ----------------
// LOC_CAPTURE_DEG and GLIDE_CAPTURE_FT live in `approach.rs` together with the
// documented NavState-based capture surrogate, and are re-exported above.
/// Radio altitude at which FLARE arms (ft AGL).
const FLARE_ARM_FT: f64 = 50.0;
/// Radio altitude at which FLARE becomes active (ft AGL).
const FLARE_ACTIVATE_FT: f64 = 20.0;
/// Minimum bus voltage considered "powered" (V AC / V DC / V battery).
const MIN_AC_V: f64 = 100.0;
const MIN_DC_V: f64 = 20.0;
const MIN_BATTERY_V: f64 = 20.0;
/// Attitude angles beyond this (rad, ~80 deg) are rejected as invalid.
const MAX_VALID_ATTITUDE_RAD: f64 = 1.4;

/// Stable subsystem name.
pub fn module_name() -> &'static str {
    "autoflight"
}

/// True when at least one electrical bus can power the autoflight computers.
pub fn electrical_available(e: &sim_types::ElectricalState) -> bool {
    e.ac_bus_1_v > MIN_AC_V
        || e.ac_bus_2_v > MIN_AC_V
        || e.dc_bus_1_v > MIN_DC_V
        || e.dc_bus_2_v > MIN_DC_V
        || e.battery_v > MIN_BATTERY_V
}

/// Whether the quaternion represents a usable attitude for AP engagement.
fn attitude_valid(q: &[f64; 4]) -> bool {
    match attitude_from_quat(q) {
        Some((phi, theta, _)) => {
            phi.abs() <= MAX_VALID_ATTITUDE_RAD && theta.abs() <= MAX_VALID_ATTITUDE_RAD
        }
        None => false,
    }
}

/// Flight director + autopilot + autothrust subsystem.
#[derive(Clone, Debug)]
pub struct Autoflight {
    // --- pilot/FCC requests (not the effective engaged state) ---
    ap_requested: bool,
    fd_requested: bool,
    auto_thrust_requested: bool,

    // --- effective engagement (recomputed every `update`) ---
    ap_engaged: bool,
    fd_on: bool,
    auto_thrust_on: bool,

    // --- FCU selections (all finite, guarded by setters) ---
    sel_hdg_deg: f64,
    sel_alt_ft: f64,
    sel_speed_kt: f64,
    sel_vs_fpm: f64,
    thrust_limit: f64,

    // --- FMA state ---
    active_lateral: LateralMode,
    active_vertical: VerticalMode,
    armed_lateral: LateralMode,
    armed_vertical: VerticalMode,

    // --- last FCU latch word (mode-latch contract, see latch.rs) ---
    fcu_latches: FcuModeLatches,

    // --- FMS route (see fms.rs for approximation) ---
    route: Vec<Waypoint>,

    // --- last guidance outputs, cached for telemetry only ---
    last_roll_rad: f64,
    last_pitch_rad: f64,
    last_throttle: f64,
}

impl Default for Autoflight {
    fn default() -> Self {
        Self::new()
    }
}

impl Autoflight {
    /// Create an autoflight system with neutral, safe selections.
    pub fn new() -> Self {
        Self {
            ap_requested: false,
            fd_requested: false,
            auto_thrust_requested: false,
            ap_engaged: false,
            fd_on: false,
            auto_thrust_on: false,
            sel_hdg_deg: 0.0,
            sel_alt_ft: 0.0,
            sel_speed_kt: 250.0,
            sel_vs_fpm: 0.0,
            thrust_limit: 1.0,
            active_lateral: LateralMode::None,
            active_vertical: VerticalMode::None,
            armed_lateral: LateralMode::None,
            armed_vertical: VerticalMode::None,
            fcu_latches: FcuModeLatches::default(),
            route: Vec::new(),
            last_roll_rad: 0.0,
            last_pitch_rad: 0.0,
            last_throttle: 0.0,
        }
    }

    /// Kept for API symmetry with other subsystems. This module uses no
    /// randomness at all, so the seed is intentionally ignored.
    pub fn new_with_seed(_seed: u64) -> Self {
        Self::new()
    }

    // ---------------------------------------------------------------- setters
    /// Set the FCU selected heading in degrees `[0, 360)`.
    pub fn set_selected_heading_deg(&mut self, deg: f64) -> Result<(), SimError> {
        if !deg.is_finite() || !(0.0..360.0).contains(&deg) {
            return Err(SimError::InvalidConfiguration(
                "selected heading must be in [0, 360) deg".into(),
            ));
        }
        self.sel_hdg_deg = deg;
        Ok(())
    }

    /// Set the FCU selected altitude in feet `[0, 60000]`.
    pub fn set_selected_altitude_ft(&mut self, ft: f64) -> Result<(), SimError> {
        if !ft.is_finite() || !(0.0..=60_000.0).contains(&ft) {
            return Err(SimError::InvalidConfiguration(
                "selected altitude must be in [0, 60000] ft".into(),
            ));
        }
        self.sel_alt_ft = ft;
        Ok(())
    }

    /// Set the FCU selected IAS in knots `[30, 400]`.
    pub fn set_selected_speed_kt(&mut self, kt: f64) -> Result<(), SimError> {
        if !kt.is_finite() || !(30.0..=400.0).contains(&kt) {
            return Err(SimError::InvalidConfiguration(
                "selected speed must be in [30, 400] kt".into(),
            ));
        }
        self.sel_speed_kt = kt;
        Ok(())
    }

    /// Set the selected vertical speed in ft/min `[-6000, 6000]`.
    pub fn set_selected_vs_fpm(&mut self, fpm: f64) -> Result<(), SimError> {
        if !fpm.is_finite() || fpm.abs() > 6000.0 {
            return Err(SimError::InvalidConfiguration(
                "selected vertical speed must be in [-6000, 6000] ft/min".into(),
            ));
        }
        self.sel_vs_fpm = fpm;
        Ok(())
    }

    /// Set the A/THR thrust limit as a fraction `[0, 1]` of available thrust.
    pub fn set_thrust_limit(&mut self, fraction: f64) -> Result<(), SimError> {
        if !fraction.is_finite() || !(0.0..=1.0).contains(&fraction) {
            return Err(SimError::InvalidConfiguration(
                "thrust limit must be in [0, 1]".into(),
            ));
        }
        self.thrust_limit = fraction;
        Ok(())
    }

    /// Replace the simplified FMS route. All waypoints must have finite,
    /// in-range coordinates.
    pub fn set_route(&mut self, route: &[Waypoint]) -> Result<(), SimError> {
        if route.len() > 128 {
            return Err(SimError::InvalidConfiguration(
                "route is limited to 128 waypoints".into(),
            ));
        }
        for w in route {
            if !w.latitude_deg.is_finite()
                || !w.longitude_deg.is_finite()
                || w.latitude_deg.abs() > 90.0
                || w.longitude_deg.abs() > 180.0
            {
                return Err(SimError::InvalidConfiguration(
                    "waypoint coordinates out of range".into(),
                ));
            }
        }
        self.route = route.to_vec();
        Ok(())
    }

    // --------------------------------------------------------- engagement API
    /// Request AP engagement. Effective engagement is re-evaluated each step
    /// and requires electrical power, valid attitude and being airborne.
    pub fn request_ap(&mut self, on: bool) {
        self.ap_requested = on;
    }

    /// Request flight director on. Requires electrical power only; the FD is
    /// allowed on the ground (unlike the AP).
    pub fn request_fd(&mut self, on: bool) {
        self.fd_requested = on;
    }

    /// Convenience: request both FD and AP.
    pub fn engage(&mut self) {
        self.request_fd(true);
        self.request_ap(true);
    }

    /// Disengage the autopilot (the FD request is left untouched).
    pub fn disengage(&mut self) {
        self.request_ap(false);
    }

    /// Request autothrust. Effective operation also requires electrical power.
    pub fn set_auto_thrust(&mut self, on: bool) {
        self.auto_thrust_requested = on;
    }

    // ------------------------------------------------------------ mode select
    /// Select HDG: lateral mode becomes active immediately.
    ///
    /// Returns `false` and leaves the mode untouched when `LOC` is captured:
    /// a level FCU latch must not undo an approach capture. Use
    /// [`Autoflight::release_approach`] first for a deliberate mode change.
    pub fn select_heading(&mut self) -> bool {
        if self.approach_lateral_captured() {
            return false;
        }
        self.active_lateral = LateralMode::Hdg;
        self.armed_lateral = LateralMode::None;
        true
    }

    /// Arm NAV. It becomes active on a later step once a valid active waypoint
    /// exists (see `update_modes`).
    pub fn select_nav(&mut self) {
        if self.active_lateral == LateralMode::Nav {
            return;
        }
        self.armed_lateral = LateralMode::Nav;
    }

    /// Arm APPR: arms LOC laterally and G/S vertically. Each captures
    /// separately on a later step when its documented surrogate criteria are
    /// met (see `approach.rs`). This is the owning setter for the cockpit
    /// `FcuButton::Approach` action.
    pub fn select_approach(&mut self) {
        // FCU buttons are latches in `CockpitControls`, so this setter is
        // called every step while the button is on. Do not re-arm a mode that
        // has already captured: a level latch must not undo capture.
        if self.active_lateral != LateralMode::Loc {
            self.armed_lateral = LateralMode::Apr;
        }
        if self.active_vertical != VerticalMode::Glide
            && self.active_vertical != VerticalMode::Flare
        {
            self.armed_vertical = VerticalMode::Glide;
        }
    }

    /// Arm LOC only (cockpit `FcuButton::Loc`). The lateral APPR arm is set;
    /// G/S is **not** armed by this action. If a previous APPR selection had
    /// armed G/S it is left untouched, so the approach path remains available
    /// and no mode is silently changed.
    pub fn select_loc(&mut self) {
        if self.active_lateral != LateralMode::Loc {
            self.armed_lateral = LateralMode::Apr;
        }
    }

    /// Cancel an approach arm (cockpit pushbutton toggled off). Active modes
    /// are deliberately kept: on the real aircraft deselecting APPR/LOC does
    /// not disconnect an already captured mode; a different FCU mode must be
    /// selected to leave it. The orchestrator must call this on the button's
    /// falling edge (it cannot be inferred from a level latch).
    pub fn cancel_approach(&mut self) {
        if self.armed_lateral == LateralMode::Apr {
            self.armed_lateral = LateralMode::None;
        }
        if self.armed_vertical == VerticalMode::Glide {
            self.armed_vertical = VerticalMode::None;
        }
    }

    /// Select ALT hold (active vertical mode).
    ///
    /// Returns `false` and leaves the mode untouched when `G/S` or `FLARE` is
    /// captured: a level FCU latch must not undo an approach capture. Use
    /// [`Autoflight::release_approach`] first for a deliberate mode change.
    pub fn select_alt_hold(&mut self) -> bool {
        if self.approach_vertical_captured() {
            return false;
        }
        self.active_vertical = VerticalMode::Alt;
        self.armed_vertical = VerticalMode::None;
        true
    }

    /// Release captured approach modes so FCU modes can be selected again.
    ///
    /// This is an explicit, pilot-initiated escape from the sticky approach
    /// contract, not something a held latch can trigger. It clears both
    /// captured and armed approach modes; the caller then selects HDG / ALT
    /// (or arms APPR again) through the normal setters. Returns `true` when a
    /// captured mode was actually released.
    pub fn release_approach(&mut self) -> bool {
        let had_lateral = self.approach_lateral_captured();
        let had_vertical = self.approach_vertical_captured();
        if had_lateral {
            self.active_lateral = LateralMode::None;
        }
        if had_vertical {
            self.active_vertical = VerticalMode::None;
        }
        self.armed_lateral = LateralMode::None;
        self.armed_vertical = VerticalMode::None;
        had_lateral || had_vertical
    }

    /// True while `LOC` (or `APPR` after capture) owns the lateral axis.
    pub fn approach_lateral_captured(&self) -> bool {
        self.active_lateral == LateralMode::Loc
    }

    /// True while `G/S` or `FLARE` owns the vertical axis.
    pub fn approach_vertical_captured(&self) -> bool {
        matches!(
            self.active_vertical,
            VerticalMode::Glide | VerticalMode::Flare
        )
    }

    /// True while both approach axes are captured.
    pub fn approach_captured(&self) -> bool {
        self.approach_lateral_captured() && self.approach_vertical_captured()
    }

    /// Select V/S (active vertical mode). ALT* capture arms itself from V/S.
    pub fn select_vertical_speed(&mut self) {
        self.active_vertical = VerticalMode::Vs;
        self.armed_vertical = VerticalMode::None;
    }

    // --------------------------------------------------------------- accessors
    pub fn is_ap_engaged(&self) -> bool {
        self.ap_engaged
    }
    pub fn is_fd_on(&self) -> bool {
        self.fd_on
    }
    pub fn auto_thrust_active(&self) -> bool {
        self.auto_thrust_on
    }
    pub fn active_lateral_mode(&self) -> LateralMode {
        self.active_lateral
    }
    pub fn active_vertical_mode(&self) -> VerticalMode {
        self.active_vertical
    }
    pub fn armed_lateral_mode(&self) -> LateralMode {
        self.armed_lateral
    }
    pub fn armed_vertical_mode(&self) -> VerticalMode {
        self.armed_vertical
    }
    /// Read-only snapshot of the APPR/LOC/G-S surrogate for this step.
    /// Useful for telemetry and for closed-loop capture tests; it never
    /// mutates the subsystem or the aircraft state.
    pub fn approach_surrogate(&self, state: &AircraftState) -> ApproachSurrogate {
        ApproachSurrogate::evaluate(state, &self.route, self.sel_hdg_deg, self.sel_alt_ft)
    }

    /// Read-only, self-describing telemetry for the experimental APPR demo.
    ///
    /// This is the demo entry point for displays/CLI and long-duration capture
    /// tests: it reports the FMA, captured/armed flags, the exact capture
    /// surrogate inputs, basic flight quantities and the last AP targets in a
    /// single [`ApproachSummary`]. It evaluates the surrogate and guidance
    /// purely from `state` plus this subsystem's own selections; it writes
    /// nothing and can be called at frame rate. The summary's `label` must be
    /// displayed with the data — it is not an ILS approach.
    pub fn approach_summary(&self, state: &AircraftState) -> ApproachSummary {
        let surrogate = self.approach_surrogate(state);
        let vs_fpm = vertical_speed_fpm(state);
        let (target_roll_rad, target_pitch_rad, target_throttle) = self.guidance(state);
        ApproachSummary {
            label: APPR_DEMO_LABEL,
            ap_engaged: self.ap_engaged,
            active_lateral: self.active_lateral,
            active_vertical: self.active_vertical,
            armed_lateral: self.armed_lateral,
            armed_vertical: self.armed_vertical,
            loc_captured: self.approach_lateral_captured(),
            gs_captured: self.approach_vertical_captured(),
            loc_capturable: surrogate.loc_capturable(),
            glide_capturable: surrogate.glide_capturable(vs_fpm),
            surrogate,
            altitude_ft: altitude_ft(state),
            agl_ft: agl_ft(state),
            vertical_speed_fpm: vs_fpm,
            ground_speed_kt: speed_kt(state),
            target_roll_rad,
            target_pitch_rad,
            target_throttle,
            route_legs: self.route.len(),
        }
    }
    pub fn selected_heading_deg(&self) -> f64 {
        self.sel_hdg_deg
    }
    pub fn selected_altitude_ft(&self) -> f64 {
        self.sel_alt_ft
    }
    pub fn selected_speed_kt(&self) -> f64 {
        self.sel_speed_kt
    }
    pub fn selected_vs_fpm(&self) -> f64 {
        self.sel_vs_fpm
    }
    pub fn thrust_limit(&self) -> f64 {
        self.thrust_limit
    }
    pub fn route(&self) -> &[Waypoint] {
        &self.route
    }
    /// Cached outputs from the most recent `update` (telemetry only).
    pub fn last_guidance(&self) -> (f64, f64, f64) {
        (self.last_roll_rad, self.last_pitch_rad, self.last_throttle)
    }

    /// Full FMA string, e.g. `"NAV ALT*"` or `"LOC G/S"`.
    pub fn fma(&self) -> String {
        let lat = self.active_lateral.fma();
        let vert = self.active_vertical.fma();
        match (lat.is_empty(), vert.is_empty()) {
            (true, true) => String::new(),
            (false, true) => lat.to_string(),
            (true, false) => vert.to_string(),
            (false, false) => format!("{} {}", lat, vert),
        }
    }

    /// FMA as the two human-readable components `(lateral, vertical)`.
    pub fn fma_parts(&self) -> (&'static str, &'static str) {
        (self.active_lateral.fma(), self.active_vertical.fma())
    }

    // ---------------------------------------------------------------- guidance
    /// Pure guidance: desired roll and pitch attitudes (rad) and throttle
    /// fraction `[0, 1]`. Roll/pitch are zero unless the AP is effectively
    /// engaged; throttle follows A/THR even with the AP off (as on the real
    /// aircraft). All outputs are finite and bounded.
    pub fn guidance(&self, state: &AircraftState) -> (f64, f64, f64) {
        let roll = if self.ap_engaged {
            self.lateral_command(state, self.active_lateral)
        } else {
            0.0
        };
        let pitch = if self.ap_engaged {
            self.vertical_command(state, self.active_vertical)
        } else {
            0.0
        };
        let throttle = self.throttle_command(state);
        (
            if roll.is_finite() { roll } else { 0.0 },
            if pitch.is_finite() { pitch } else { 0.0 },
            clamp(throttle, 0.0, 1.0),
        )
    }

    fn lateral_command(&self, state: &AircraftState, mode: LateralMode) -> f64 {
        let course_deg = match mode {
            LateralMode::Hdg => self.sel_hdg_deg,
            LateralMode::Nav => match bearing_to_active(&self.route, &state.nav) {
                Some((bearing, _)) => bearing,
                // NAV with no valid route falls back to wings level; the mode
                // logic will disarm it via `update_modes` on the next step.
                None => return 0.0,
            },
            // LOC/APPR approximation: no ILS deviation exists in `AircraftState`,
            // so the FCU heading acts as the approach course surrogate.
            LateralMode::Loc | LateralMode::Apr => self.sel_hdg_deg,
            LateralMode::None => return 0.0,
        };
        // LOC guidance observes the NavState track/heading surrogate; HDG and
        // NAV deliberately keep using the raw physics attitude.
        let loc_mode = matches!(mode, LateralMode::Loc | LateralMode::Apr);
        let heading = if loc_mode
            && state.nav.ground_speed_kt.is_finite()
            && state.nav.ground_speed_kt > approach::MIN_TRACK_KT
            && state.nav.track_deg.is_finite()
        {
            state.nav.track_deg
        } else if loc_mode && state.nav.heading_true_deg.is_finite() {
            state.nav.heading_true_deg
        } else {
            match heading_deg(&state.physics.quat) {
                Some(h) => h,
                None => return 0.0,
            }
        };
        let err_rad = wrap_deg(course_deg - heading) * DEG_TO_RAD;
        let (gain, max_bank) = match mode {
            LateralMode::Nav => (K_BANK_NAV, MAX_BANK_RAD),
            LateralMode::Loc | LateralMode::Apr => (K_BANK_LOC, MAX_BANK_LOC_RAD),
            _ => (K_BANK_HDG, MAX_BANK_RAD),
        };
        let roll_rate = state.physics.pqr[0];
        let roll_rate = if roll_rate.is_finite() {
            roll_rate
        } else {
            0.0
        };
        clamp(
            gain * err_rad - K_ROLL_DAMP * roll_rate,
            -max_bank,
            max_bank,
        )
    }

    fn vertical_command(&self, state: &AircraftState, mode: VerticalMode) -> f64 {
        let alt_err_ft = self.sel_alt_ft - altitude_ft(state);
        let vs_fpm = vertical_speed_fpm(state);
        let (target_vs_fpm, pitch_limit, bias) = match mode {
            VerticalMode::Alt => (
                clamp(K_ALT_VS * alt_err_ft, -MAX_VS_FPM, MAX_VS_FPM),
                MAX_PITCH_RAD,
                0.0,
            ),
            VerticalMode::Vs => (self.sel_vs_fpm, MAX_PITCH_RAD, 0.0),
            VerticalMode::AltStar => (
                clamp(
                    K_ALT_CAPTURE_VS * alt_err_ft,
                    -MAX_VS_CAPTURE_FPM,
                    MAX_VS_CAPTURE_FPM,
                ),
                MAX_PITCH_RAD,
                0.0,
            ),
            VerticalMode::Glide => (
                -(guidance::GLIDE_PATH_DEG * DEG_TO_RAD).tan()
                    * horizontal_speed_m_s(state)
                    * guidance::M_S_TO_FPM,
                MAX_PITCH_RAD,
                0.0,
            ),
            VerticalMode::Flare => (
                guidance::FLARE_VS_FPM,
                MAX_PITCH_FLARE_RAD,
                guidance::FLARE_PITCH_BIAS_RAD,
            ),
            VerticalMode::None => return 0.0,
        };
        if !target_vs_fpm.is_finite() {
            return 0.0;
        }
        // Feed-forward: pitch attitude that approximately sustains the target
        // vertical speed at current TAS, plus a bounded proportional
        // correction on the vertical-speed error.
        let speed = state.physics.tas_m_s;
        let speed = if speed.is_finite() && speed > 30.0 {
            speed
        } else {
            80.0
        };
        let target_vs_m_s = target_vs_fpm / guidance::M_S_TO_FPM;
        let feedforward = (target_vs_m_s / speed).atan();
        let pitch_rate = state.physics.pqr[1];
        let pitch_rate = if pitch_rate.is_finite() {
            pitch_rate
        } else {
            0.0
        };
        let cmd = feedforward + guidance::K_PITCH_VS * (target_vs_fpm - vs_fpm) + bias
            - guidance::K_PITCH_DAMP * pitch_rate;
        clamp(cmd, -pitch_limit, pitch_limit)
    }

    fn throttle_command(&self, state: &AircraftState) -> f64 {
        if !self.auto_thrust_on || !electrical_available(&state.electrical) {
            let cur = state.physics.throttle[0];
            return if cur.is_finite() {
                cur.clamp(0.0, 1.0)
            } else {
                0.0
            };
        }
        let err_kt = self.sel_speed_kt - speed_kt(state);
        let cmd = THRUST_TRIM + K_THRUST_PER_KT * err_kt;
        let hi = clamp(self.thrust_limit, THRUST_IDLE, 1.0);
        clamp(cmd, THRUST_IDLE, hi)
    }

    // ----------------------------------------------------------- state machine
    /// Explicit armed -> active transitions. Called once from `update`.
    fn update_modes(&mut self, state: &AircraftState) {
        let alt_err_ft = self.sel_alt_ft - altitude_ft(state);
        let vs_fpm = vertical_speed_fpm(state);
        let agl = agl_ft(state);
        // Explicit APPR/LOC/G-S surrogate evaluation. Arming is set only by
        // FCU setters; capture is decided here from NavState-derived geometry.
        let approach = self.approach_surrogate(state);

        // --- lateral armed -> active ---
        if self.armed_lateral == LateralMode::Nav {
            if bearing_to_active(&self.route, &state.nav).is_some() {
                self.active_lateral = LateralMode::Nav;
                self.armed_lateral = LateralMode::None;
            }
        } else if matches!(self.armed_lateral, LateralMode::Apr | LateralMode::Loc)
            && approach.loc_capturable()
        {
            // LOC capture uses the documented course surrogate, not an ILS
            // deviation (none exists in the frozen state contract).
            self.active_lateral = LateralMode::Loc;
            self.armed_lateral = LateralMode::None;
        }

        // --- vertical armed -> active ---
        if self.armed_vertical == VerticalMode::Glide && approach.glide_capturable(vs_fpm) {
            self.active_vertical = VerticalMode::Glide;
            self.armed_vertical = VerticalMode::None;
        }

        // FLARE arms at 50 ft AGL on G/S and activates at 20 ft AGL.
        if self.active_vertical == VerticalMode::Glide
            && self.armed_vertical == VerticalMode::None
            && agl <= FLARE_ARM_FT
        {
            self.armed_vertical = VerticalMode::Flare;
        }
        if self.armed_vertical == VerticalMode::Flare && agl <= FLARE_ACTIVATE_FT {
            self.active_vertical = VerticalMode::Flare;
            self.armed_vertical = VerticalMode::None;
        }

        // --- FCU altitude capture: V/S -> ALT* -> ALT hold ---
        if self.active_vertical == VerticalMode::Vs {
            let lead_ft = vs_fpm / 60.0 * guidance::ALT_CAPTURE_LEAD_S;
            let approaching = (vs_fpm > 0.0
                && alt_err_ft > 0.0
                && alt_err_ft <= lead_ft.max(guidance::ALT_CAPTURE_MIN_FT))
                || (vs_fpm < 0.0
                    && alt_err_ft < 0.0
                    && -alt_err_ft <= (-lead_ft).max(guidance::ALT_CAPTURE_MIN_FT));
            if approaching {
                self.active_vertical = VerticalMode::AltStar;
            }
        }
        if self.active_vertical == VerticalMode::AltStar
            && alt_err_ft.abs() <= guidance::ALT_HOLD_BAND_FT
            && vs_fpm.abs() <= guidance::ALT_HOLD_VS_FPM
        {
            self.active_vertical = VerticalMode::Alt;
        }

        // NAV was armed but the route vanished: disarm instead of silently
        // tracking a stale bearing.
        if self.active_lateral == LateralMode::Nav
            && bearing_to_active(&self.route, &state.nav).is_none()
        {
            self.active_lateral = LateralMode::None;
        }
    }
}

impl Subsystem for Autoflight {
    fn name(&self) -> &'static str {
        module_name()
    }

    fn update(&mut self, state: &mut AircraftState, env: &Environment) -> Result<(), SimError> {
        if !env.dt.is_finite() || env.dt <= 0.0 || env.dt > 0.1 {
            return Err(SimError::NumericalFailure(format!(
                "invalid autoflight step dt: {}",
                env.dt
            )));
        }

        let powered = electrical_available(&state.electrical);
        let attitude_ok = attitude_valid(&state.physics.quat);
        let on_ground = state.physics.on_ground != 0;

        // The AP needs power + valid attitude + airborne flight. On the A320
        // the AP cannot be engaged on the ground; this is an explicit,
        // documented restriction (the FD, by contrast, may be on the ground).
        self.fd_on = self.fd_requested && powered;
        self.ap_engaged = self.ap_requested && powered && attitude_ok && !on_ground;
        self.auto_thrust_on = self.auto_thrust_requested && powered;

        if self.ap_engaged {
            self.update_modes(state);
        } else {
            // Losing power, attitude or ground/air validity drops all modes.
            self.active_lateral = LateralMode::None;
            self.active_vertical = VerticalMode::None;
            self.armed_lateral = LateralMode::None;
            self.armed_vertical = VerticalMode::None;
        }

        let (roll, pitch, throttle) = self.guidance(state);
        self.last_roll_rad = roll;
        self.last_pitch_rad = pitch;
        self.last_throttle = throttle;

        // Write only the fields owned by autoflight (INTERFACES.md s5).
        state.autoflight = sim_types::ApState {
            engaged: self.ap_engaged,
            flight_director_on: self.fd_on,
            auto_thrust: self.auto_thrust_on,
            selected_heading_deg: self.sel_hdg_deg,
            selected_altitude_ft: self.sel_alt_ft,
            selected_speed_kt: self.sel_speed_kt,
            active_lateral_mode: self.active_lateral.code(),
            active_vertical_mode: self.active_vertical.code(),
            armed_lateral_mode: self.armed_lateral.code(),
            armed_vertical_mode: self.armed_vertical.code(),
        };
        Ok(())
    }
}
