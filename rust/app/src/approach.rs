//! Physical landing-sequence approach controller (TEAM D / ROLE 1).
//!
//! Recommended public entry point (Phase 4 contract, PHASE4_INTERFACES.md):
//! `app::approach::ApproachController` with
//! `command(&AircraftState) -> CockpitAction`.
//!
//! This module is a thin ADAPTER over `hydraulics::landing::LandingGuidance`,
//! which holds the physical control law. It emits cockpit actions only -- it
//! never writes physics state directly. Gear contact, friction, braking and
//! steering remain physical results of the C++ ground model and the Rust
//! hydraulics subsystem.
//!
//! The guidance and its tests live in `rust/hydraulics` (owned by the same
//! role). The principal architect owns wiring this module into `main.rs`.
//!
//! ## Airport/runway reuse (D1)
//!
//! `new()` deliberately keeps the historical, self-calibrating behaviour used
//! by the shipped `land` CLI: the physical guidance captures its runway frame
//! from the velocity vector at the approach fix. For reuse at another airport
//! construct with [`ApproachController::for_icao`],
//! [`ApproachController::for_runway`] or [`ApproachController::with_runway_frame`].
//! Those constructors read the shipped schema_version 1 datasets through the
//! `world` crate, build an [`ApproachRunwayFrame`] and prime the guidance once
//! with a *synthetic* approach-fix state lying on that frame. The synthetic
//! state is an adapter detail: no caller-owned physics field is ever written,
//! and every in-flight output remains a `CockpitAction` (plus the documented
//! nosewheel-steering setter on hydraulics).
//!
//! ## CLI wiring (principal-owned `main.rs`, `land` branch)
//!
//! Replace the labelled Gate C demonstrator with one controller instance:
//!
//! ```ignore
//! let mut ctl = approach::ApproachController::new();
//! // after the approach-fix reset, inside the 140 s step loop:
//! sim.hydraulics.set_steering(ctl.steering_command_rad(&sim.state));
//! for action in ctl.commands(&sim.state) { sim.apply_action(action)?; }
//! sim.step()?;
//! ctl.observe(&sim.state, sim.env.dt); // AFTER a320_step
//! ```
//!
//! `commands()` emits the full bounded set (gear, flaps, sidestick, rudder,
//! brakes, both throttles, spoilers). Nosewheel steering has no `CockpitAction`
//! variant, so it goes straight to its owning hydraulics subsystem setter;
//! `observe()` must be called exactly once per step after the C++ step or the
//! flare/touchdown telemetry and brake ramp will lag by one cycle.

use cockpit::{CockpitAction, EngineId, FlapDetent, GearLeverPosition};
use hydraulics::landing::{
    LandingCommand, LandingGuidance, LandingPhase, LandingReport, LandingTelemetry, GEAR_HEIGHT_M,
};
use sim_types::state::{A320PhysicsState, AircraftState};
use sim_types::SimError;
use world::model::{Airport, Runway, RunwayEnd};

/// Read-only copy of the guidance's 3 deg glide tangent (`hydraulics::landing`).
/// That crate is owned by another role, so it cannot be imported or changed
/// here; duplicating the constant does not create a second control law.
const GLIDE_TAN_D1: f64 = 0.0524077793;
/// Guidance only captures a frame below 200 m radio altitude; prime safely
/// inside that window.
const FRAME_PRIME_RA_MAX_M: f64 = 199.0;
/// Guidance requires more than 30 m/s horizontal speed to capture a frame.
const FRAME_PRIME_SPEED_M_S: f64 = 80.0;
const FRAME_THRESHOLD_MIN_M: f64 = 200.0;
/// Keeps the priming radio altitude <= 199 m for the 3 deg glide path.
const FRAME_THRESHOLD_MAX_M: f64 = 3800.0;

/// Approach-fix distance along the runway axis used by the shipped `land`
/// scenario (metres). Data-driven constructors use this as the default anchor
/// so an ICAO-built controller behaves like the production KSFO fixture.
pub const SCENARIO_FIX_DISTANCE_M: f64 = 2000.0;
/// Radio altitude at that shipped approach fix (metres).
pub const SCENARIO_FIX_RA_M: f64 = 120.0;

/// Explicit runway-aligned frame for the production approach controller.
///
/// `heading_true_deg` is the published landing-end heading. The shipped
/// scenario uses that value directly as the NED `atan2(east, north)`-style
/// approach-axis angle (see the `land` fixture in `main.rs` and the CLI
/// regression in `approach.rs`); the adapter preserves that convention so an
/// ICAO-built frame and the existing fixture describe the same axis. Geodetic
/// east/north conversion remains owned by `world`/`navigation`.
///
/// `fix_ned_m` is the synthetic approach-fix position in NED `[north, east]`
/// that anchors the glide-path guidance, and `threshold_along_m` is the
/// fix-to-threshold distance along `direction()` used by the 3 deg path. The
/// remaining fields are dataset metadata carried for callers/telemetry; the
/// physical guidance keeps its own conservative runway length/width estimates
/// (a documented limitation of the frozen `hydraulics` crate).
#[derive(Clone, Debug, PartialEq)]
pub struct ApproachRunwayFrame {
    pub icao: String,
    pub runway_id: String,
    pub end_id: String,
    pub heading_true_deg: f64,
    pub fix_ned_m: [f64; 2],
    pub threshold_along_m: f64,
    pub threshold_elevation_m: f64,
    pub runway_length_m: f64,
    pub runway_width_m: f64,
}

impl ApproachRunwayFrame {
    /// Build an explicit frame. Non-finite inputs and non-positive runway
    /// dimensions are rejected; the fix-to-threshold distance is clamped to
    /// the guidance's capture range so priming is always deterministic.
    #[allow(clippy::too_many_arguments)]
    pub fn new(
        icao: impl Into<String>,
        runway_id: impl Into<String>,
        end_id: impl Into<String>,
        heading_true_deg: f64,
        fix_ned_m: [f64; 2],
        threshold_along_m: f64,
        threshold_elevation_m: f64,
        runway_length_m: f64,
        runway_width_m: f64,
    ) -> Result<Self, SimError> {
        let values = [
            heading_true_deg,
            fix_ned_m[0],
            fix_ned_m[1],
            threshold_along_m,
            threshold_elevation_m,
            runway_length_m,
            runway_width_m,
        ];
        if !values.iter().all(|v| v.is_finite()) {
            return Err(SimError::InvalidConfiguration(
                "approach frame: every value must be finite".into(),
            ));
        }
        if runway_length_m <= 0.0 || runway_width_m <= 0.0 {
            return Err(SimError::InvalidConfiguration(
                "approach frame: runway length/width must be positive".into(),
            ));
        }
        Ok(Self {
            icao: icao.into(),
            runway_id: runway_id.into(),
            end_id: end_id.into(),
            heading_true_deg: heading_true_deg.rem_euclid(360.0),
            fix_ned_m,
            threshold_along_m: threshold_along_m
                .clamp(FRAME_THRESHOLD_MIN_M, FRAME_THRESHOLD_MAX_M),
            threshold_elevation_m,
            runway_length_m,
            runway_width_m,
        })
    }

    /// Frame for an airport's first non-closed runway, first end. This mirrors
    /// the default selection in `Simulator::configure`.
    pub fn from_icao(icao: &str) -> Result<Self, SimError> {
        let airport = world::World::load_airport(icao)?;
        let runway = airport
            .runways
            .iter()
            .find(|r| !r.closed)
            .or_else(|| airport.runways.first())
            .ok_or_else(|| {
                SimError::InvalidConfiguration(format!("airport {} has no runways", airport.icao))
            })?;
        Self::from_end(&airport, runway, &runway.end_a)
    }

    /// Frame for a named runway end (e.g. "27R"); a pair id ("09L/27R")
    /// selects that runway's first end, as `World::select_runway` does.
    pub fn for_runway_end(icao: &str, end_id: &str) -> Result<Self, SimError> {
        let airport = world::World::load_airport(icao)?;
        if let Some((runway, end)) = airport.runway_end(end_id) {
            return Self::from_end(&airport, runway, end);
        }
        if let Some(runway) = airport.runway(end_id) {
            return Self::from_end(&airport, runway, &runway.end_a);
        }
        Err(SimError::InvalidConfiguration(format!(
            "airport {} has no runway/end '{}'",
            airport.icao, end_id
        )))
    }

    /// Unit approach-axis direction in the scenario NED `[north, east]` frame.
    pub fn direction(&self) -> [f64; 2] {
        let a = self.heading_true_deg.to_radians();
        [a.cos(), a.sin()]
    }

    /// Cross-track error of a NED position against the frame's runway line
    /// through the approach fix (metres, +right of the approach axis).
    pub fn cross_track_m(&self, position_ned: [f64; 3]) -> f64 {
        let d = self.direction();
        let x = position_ned[0] - self.fix_ned_m[0];
        let y = position_ned[1] - self.fix_ned_m[1];
        y * d[0] - x * d[1]
    }

    fn from_end(airport: &Airport, runway: &Runway, end: &RunwayEnd) -> Result<Self, SimError> {
        let angle = end.heading_true_deg.to_radians();
        let fix_ned_m = [
            SCENARIO_FIX_DISTANCE_M * angle.cos(),
            SCENARIO_FIX_DISTANCE_M * angle.sin(),
        ];
        Self::new(
            airport.icao.clone(),
            runway.id.clone(),
            end.id.clone(),
            end.heading_true_deg,
            fix_ned_m,
            SCENARIO_FIX_RA_M / GLIDE_TAN_D1,
            end.elevation_m,
            runway.length_m,
            runway.width_m,
        )
    }
}

/// Which single action the recommended `command()` API returns. The full set
/// is always available from `commands()`.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum PrimaryAction {
    /// Sidestick pitch (the flare command) -- the default.
    Pitch,
    /// Brake pedals.
    Brake,
    /// Both throttle levers.
    Throttle,
}

/// Adapter turning physical landing guidance into cockpit interactions.
#[derive(Clone, Debug)]
pub struct ApproachController {
    guidance: LandingGuidance,
    primary: PrimaryAction,
    /// Sink rate captured before the physics step, for touchdown telemetry.
    pre_step_sink_m_s: f64,
    /// Explicit airport/runway frame, when the caller supplied one. `None`
    /// keeps the historical lazy calibration from the approach-fix velocity.
    frame: Option<ApproachRunwayFrame>,
}

impl Default for ApproachController {
    fn default() -> Self {
        Self::new()
    }
}

impl ApproachController {
    pub fn new() -> Self {
        Self {
            guidance: LandingGuidance::new(),
            primary: PrimaryAction::Pitch,
            pre_step_sink_m_s: 0.0,
            frame: None,
        }
    }

    pub fn with_primary_action(primary: PrimaryAction) -> Self {
        Self {
            primary,
            ..Self::new()
        }
    }

    /// Controller using the first runway of an ICAO airport from the shipped
    /// datasets (`data/airports/*.json`, loaded through `world`).
    pub fn for_icao(icao: &str) -> Result<Self, SimError> {
        Ok(Self::with_runway_frame(ApproachRunwayFrame::from_icao(
            icao,
        )?))
    }

    /// Controller using a specific runway end, e.g. `("EGLL", "27R")`.
    pub fn for_runway(icao: &str, end_id: &str) -> Result<Self, SimError> {
        Ok(Self::with_runway_frame(
            ApproachRunwayFrame::for_runway_end(icao, end_id)?,
        ))
    }

    /// Controller using a caller-supplied explicit runway frame. The physical
    /// guidance is primed once with a synthetic on-axis approach-fix state so
    /// it latches this frame instead of inferring one from velocity.
    pub fn with_runway_frame(frame: ApproachRunwayFrame) -> Self {
        let mut controller = Self::new();
        controller.frame = Some(frame.clone());
        controller.prime_explicit_frame(&frame);
        controller
    }

    /// The explicit frame, if this controller was built with one.
    pub fn frame(&self) -> Option<&ApproachRunwayFrame> {
        self.frame.as_ref()
    }

    /// Latch the guidance's runway frame without touching a caller's state.
    ///
    /// `LandingGuidance::frame()` captures heading/threshold from the first
    /// low-altitude, airborne state. This adapter has no setter on that frozen
    /// crate, so it hands the guidance a synthetic state on the requested
    /// heading. Its altitude encodes the requested fix-to-threshold distance
    /// on a 3 deg path; the returned command is discarded. No telemetry,
    /// integrator or caller state is changed by this call.
    fn prime_explicit_frame(&mut self, frame: &ApproachRunwayFrame) {
        let dir = frame.direction();
        let ra = (frame.threshold_along_m * GLIDE_TAN_D1)
            .min(FRAME_PRIME_RA_MAX_M)
            .max(1.0);
        let mut seed = A320PhysicsState::default();
        seed.ground_elevation_m = frame.threshold_elevation_m;
        seed.position_ned = [
            frame.fix_ned_m[0],
            frame.fix_ned_m[1],
            -(ra + frame.threshold_elevation_m - GEAR_HEIGHT_M),
        ];
        seed.velocity_ned = [
            dir[0] * FRAME_PRIME_SPEED_M_S,
            dir[1] * FRAME_PRIME_SPEED_M_S,
            ra * GLIDE_TAN_D1,
        ];
        seed.eas_m_s = FRAME_PRIME_SPEED_M_S;
        let _ = self.guidance.command(&seed);
    }

    pub fn phase(&self) -> LandingPhase {
        self.guidance.phase()
    }
    pub fn telemetry(&self) -> &[LandingTelemetry] {
        self.guidance.telemetry()
    }
    pub fn report(&self) -> LandingReport {
        self.guidance.report()
    }

    /// Recommended single-action API. Returns the primary flight command;
    /// call `commands()` to obtain the complete control set for one cycle.
    pub fn command(&mut self, state: &AircraftState) -> CockpitAction {
        let cmd = self.guidance.command(&state.physics);
        self.pre_step_sink_m_s = state.physics.velocity_ned[2];
        match self.primary {
            PrimaryAction::Pitch => CockpitAction::Sidestick {
                roll: roll_stick(&cmd, state),
                pitch: pitch_stick(&cmd, state),
            },
            PrimaryAction::Brake => CockpitAction::BrakePedals {
                left: cmd.brake,
                right: cmd.brake,
            },
            PrimaryAction::Throttle => CockpitAction::ThrottleLever(EngineId::One, cmd.throttle),
        }
    }

    /// Complete bounded cockpit command set for one control cycle.
    ///
    /// Sidestick roll carries the guidance's wings-level aileron demand and
    /// pitch carries the flare. Nosewheel steering has no `CockpitAction`
    /// variant in the frozen control vocabulary: the orchestrator must forward
    /// `steering_command_rad()` to `Hydraulics::set_steering`.
    pub fn commands(&mut self, state: &AircraftState) -> Vec<CockpitAction> {
        let cmd = self.guidance.command(&state.physics);
        self.pre_step_sink_m_s = state.physics.velocity_ned[2];
        vec![
            CockpitAction::GearLever(if cmd.gear_down {
                GearLeverPosition::Down
            } else {
                GearLeverPosition::Up
            }),
            CockpitAction::FlapHandle(FlapDetent::Full),
            CockpitAction::Sidestick {
                roll: roll_stick(&cmd, state),
                pitch: pitch_stick(&cmd, state),
            },
            CockpitAction::RudderPedal(rudder_pedal(&cmd, state)),
            CockpitAction::BrakePedals {
                left: cmd.brake,
                right: cmd.brake,
            },
            CockpitAction::ThrottleLever(EngineId::One, cmd.throttle),
            CockpitAction::ThrottleLever(EngineId::Two, cmd.throttle),
            CockpitAction::SpeedbrakeExtension(cmd.spoiler),
        ]
    }

    /// Nosewheel steering command in radians, to be routed to hydraulics.
    pub fn steering_command_rad(&self, state: &AircraftState) -> f64 {
        self.guidance.command(&state.physics).steering_rad
    }

    /// Record the post-step state. Call once per physics step AFTER `a320_step`.
    pub fn observe(&mut self, state: &AircraftState, dt: f64) {
        let cmd = self.guidance.command(&state.physics);
        self.guidance
            .observe(&state.physics, &cmd, self.pre_step_sink_m_s, dt);
    }
}

/* FBW normal-law adapter constants (read-only copies of the documented
 * gains in `fbw::limits`; these crates cannot depend on each other without a
 * workspace change, which the principal owns). The adapter reproduces the
 * guidance's surface demand through a stick input; it is not a new control
 * law and it never writes a physics field. */
const FBW_PITCH_RATE_MAX_RAD_S: f64 = 15.0 * std::f64::consts::PI / 180.0;
const FBW_ROLL_RATE_MAX_RAD_S: f64 = 30.0 * std::f64::consts::PI / 180.0;
const FBW_YAW_RATE_MAX_RAD_S: f64 = 12.0 * std::f64::consts::PI / 180.0;
const FBW_PITCH_RATE_GAIN: f64 = 0.60;
const FBW_ROLL_RATE_GAIN: f64 = 0.50;
const FBW_YAW_RATE_GAIN: f64 = 0.50;
/// Guidance elevator gain `ELEVATOR_KQ` in `hydraulics::landing`.
const GUIDANCE_PITCH_RATE_GAIN: f64 = 1.2;
/// Guidance rudder gain `AIR_K_R` in `hydraulics::landing`.
const GUIDANCE_YAW_RATE_GAIN: f64 = 1.2;

/// Convert the guidance roll demand (C++ aileron sign convention) into a
/// normalised sidestick axis. FBW inverts the stick to aileron
/// (`aileron = -K * (stick * p_max - p)`), so the sign MUST be inverted here;
/// feeding the aileron value straight in made bank diverge instead of
/// levelling the wings.
fn roll_stick(cmd: &LandingCommand, state: &AircraftState) -> f64 {
    let stick =
        (state.physics.pqr[0] - cmd.aileron_rad / FBW_ROLL_RATE_GAIN) / FBW_ROLL_RATE_MAX_RAD_S;
    stick.clamp(-1.0, 1.0)
}

/// Convert the bounded pitch-rate demand into a normalised sidestick input
/// for the FBW normal-law rate path. FBW trim supplies the flap trim term, so
/// only the rate term is mapped (otherwise the trim would be applied twice).
/// The gain ratio matches the guidance elevator loop to the FBW rate loop.
fn pitch_stick(cmd: &LandingCommand, state: &AircraftState) -> f64 {
    let gain = GUIDANCE_PITCH_RATE_GAIN / FBW_PITCH_RATE_GAIN;
    let stick = (gain * cmd.pitch_rate_cmd_rad_s - (gain - 1.0) * state.physics.pqr[1])
        / FBW_PITCH_RATE_MAX_RAD_S;
    stick.clamp(-1.0, 1.0)
}

/// Map the guidance rudder demand to a rudder pedal. FBW already adds a
/// sideslip term, so only the rate part is converted here.
fn rudder_pedal(cmd: &LandingCommand, state: &AircraftState) -> f64 {
    let gain = GUIDANCE_YAW_RATE_GAIN / FBW_YAW_RATE_GAIN;
    let stick = (gain * cmd.rudder_rad + state.physics.pqr[2]) / FBW_YAW_RATE_MAX_RAD_S;
    stick.clamp(-1.0, 1.0)
}

#[cfg(test)]
mod tests {
    use super::*;

    const DT_S: f64 = 1.0 / 120.0;

    #[test]
    fn command_is_a_cockpit_action_and_never_writes_physics() {
        let mut c = ApproachController::new();
        let mut state = AircraftState::default();
        state.physics = A320PhysicsState::parked();
        let before = state.physics;
        let action = c.command(&state);
        assert!(matches!(action, CockpitAction::Sidestick { .. }));
        assert_eq!(
            state.physics, before,
            "adapter must not write physics state"
        );
        assert!(c.commands(&state).len() >= 8);
    }

    #[test]
    fn observe_records_flare_telemetry_with_command_fields() {
        let mut c = ApproachController::new();
        let mut state = AircraftState::default();
        state.physics = A320PhysicsState::default();
        state.physics.quat[0] = 1.0;
        state.physics.position_ned = [-160.0, 0.0, -(9.0 + GEAR_HEIGHT_M)];
        state.physics.velocity_ned = [78.0, 0.0, 3.0];
        state.physics.eas_m_s = 78.0;
        state.physics.gear_position = 1.0;
        let _ = c.command(&state); // captures pre-step sink, emits cockpit action
        c.observe(&state, DT_S);
        let t = c.telemetry().last().expect("one telemetry sample");
        assert!(t.radio_altitude_m > 0.0);
        assert!(t.elevator_rad.is_finite() && t.rudder_rad.is_finite());
        assert!(t.throttle.is_finite() && t.alpha_rad.is_finite());
        assert_eq!(t.phase, LandingPhase::Flare);
    }

    #[test]
    fn flare_command_is_nose_up() {
        let mut c = ApproachController::new();
        let mut state = AircraftState::default();
        state.physics = A320PhysicsState::default();
        state.physics.quat[0] = 1.0;
        state.physics.position_ned = [-350.0, 0.0, -17.45];
        state.physics.velocity_ned = [78.0, 0.0, 3.5];
        state.physics.eas_m_s = 78.0;
        state.physics.gear_position = 1.0;
        match c.command(&state) {
            CockpitAction::Sidestick { pitch, .. } => assert!(pitch > 0.0, "{}", pitch),
            other => panic!("expected sidestick, got {:?}", other),
        }
    }

    #[test]
    fn icao_frame_uses_the_shipped_airport_dataset() {
        let frame = ApproachRunwayFrame::from_icao("KSFO").expect("KSFO frame");
        assert_eq!(frame.icao, "KSFO");
        assert!(!frame.runway_id.is_empty() && !frame.end_id.is_empty());
        assert!((0.0..360.0).contains(&frame.heading_true_deg));
        assert!(frame.runway_length_m > 0.0 && frame.runway_width_m > 0.0);
        assert!(frame.threshold_elevation_m.is_finite());
        let dir = frame.direction();
        assert!((dir[0].hypot(dir[1]) - 1.0).abs() < 1e-9);
        // The synthetic fix lies on the approach axis at the documented range.
        let fix_range = frame.fix_ned_m[0].hypot(frame.fix_ned_m[1]);
        assert!((fix_range - SCENARIO_FIX_DISTANCE_M).abs() < 1e-9);
        let along = frame.fix_ned_m[0] * dir[0] + frame.fix_ned_m[1] * dir[1];
        assert!((along - SCENARIO_FIX_DISTANCE_M).abs() < 1e-9);
    }

    #[test]
    fn runway_end_selection_preserves_published_metadata() {
        let airport = world::World::load_airport("EGLL").expect("EGLL dataset");
        let controller = ApproachController::for_runway("EGLL", "27R").expect("27R frame");
        let frame = controller.frame().expect("explicit frame");
        let (_, end) = airport.runway_end("27R").expect("dataset end 27R");
        assert_eq!(frame.end_id, "27R");
        assert!((frame.heading_true_deg - end.heading_true_deg).abs() < 1e-9);
        assert!((frame.threshold_elevation_m - end.elevation_m).abs() < 1e-9);
    }

    #[test]
    fn unknown_airport_or_runway_is_rejected() {
        assert!(ApproachController::for_icao("ZZZZ").is_err());
        assert!(ApproachController::for_runway("KSFO", "99Z").is_err());
        assert!(
            ApproachRunwayFrame::new("TEST", "18", "18", 0.0, [0.0, 0.0], 1000.0, 0.0, 0.0, 45.0)
                .is_err(),
            "zero runway length must be rejected"
        );
    }

    #[test]
    fn cross_track_is_positive_to_the_right_of_the_axis() {
        // Heading north: NED direction [north, east] = [1, 0]; right is east.
        let frame = ApproachRunwayFrame::new(
            "TEST",
            "18",
            "18",
            0.0,
            [0.0, 0.0],
            1000.0,
            0.0,
            2000.0,
            45.0,
        )
        .expect("frame");
        assert!((frame.direction()[0] - 1.0).abs() < 1e-12);
        assert!((frame.direction()[1]).abs() < 1e-12);
        assert!((frame.cross_track_m([100.0, 10.0, 0.0]) - 10.0).abs() < 1e-9);
        assert!((frame.cross_track_m([100.0, -10.0, 0.0]) + 10.0).abs() < 1e-9);
    }

    #[test]
    fn explicit_frame_primes_guidance_without_writing_caller_state() {
        let mut c = ApproachController::for_icao("EGLL").expect("EGLL controller");
        let frame = c.frame().cloned().expect("explicit frame");
        let dir = frame.direction();
        let ra = frame.threshold_along_m * GLIDE_TAN_D1;
        let mut state = AircraftState::default();
        state.physics = A320PhysicsState::default();
        state.physics.quat = [
            (frame.heading_true_deg.to_radians() * 0.5).cos(),
            0.0,
            0.0,
            (frame.heading_true_deg.to_radians() * 0.5).sin(),
        ];
        state.physics.position_ned = [
            frame.fix_ned_m[0],
            frame.fix_ned_m[1],
            -(ra + frame.threshold_elevation_m - GEAR_HEIGHT_M),
        ];
        state.physics.velocity_ned = [dir[0] * 78.0, dir[1] * 78.0, ra * GLIDE_TAN_D1];
        state.physics.eas_m_s = 78.0;
        state.physics.gear_position = 1.0;
        state.physics.on_ground = 0;
        let before = state.physics;
        let _ = c.command(&state);
        c.observe(&state, DT_S);
        assert_eq!(
            state.physics, before,
            "adapter must not write physics state"
        );
        let t = c.telemetry().last().expect("telemetry sample");
        assert!(
            t.cross_track_m.abs() < 1e-6,
            "on-axis cross-track {}",
            t.cross_track_m
        );
        assert!(t.heading_deg.is_finite());
        assert!(t.radio_altitude_m > 0.0);
    }
}

/// End-to-end verification that the PRODUCTION controller flies the exact CLI
/// `land --seconds 140` scenario (KSFO, Powered start, 155 kt / 2 m/s sink at
/// 120 m, real integrated Simulator with FBW/hydraulics/C++ physics). The CLI
/// binary is owned by the principal and still carries an inline demonstrator;
/// this test is the contract evidence the principal can wire to. Every input
/// below is a `CockpitAction` (or the documented steering setter on the owning
/// hydraulics subsystem) -- no physics field is written by the controller.
#[cfg(test)]
#[path = "simulation.rs"]
mod sim_integration;

#[cfg(test)]
mod cli_scenario_tests {
    use super::sim_integration::Simulator;
    use super::*;
    use cockpit::{EngineId, FlapDetent, GearLeverPosition};
    use sim_types::units::kt_to_m_s;
    use ui::{FlightSetup, StartMode};

    const STEPS_140_S: usize = 140 * 120;
    const MAX_CROSS_TRACK_M: f64 = 25.0;
    const STOP_SPEED_M_S: f64 = 1.0;

    /// Reproduce main.rs `land`'s initial condition exactly (the approach fix
    /// is scenario setup, not an in-flight control intervention).
    fn setup_land_sim() -> Simulator {
        let mut sim = Simulator::new().expect("simulator");
        let mut setup = FlightSetup::new();
        setup.set_airport_icao("KSFO").expect("KSFO");
        setup.set_start_mode(StartMode::Powered).expect("powered");
        sim.configure(setup).expect("configure");
        sim.apply_action(CockpitAction::ExternalPower(true)).ok();
        for e in EngineId::ALL {
            for _ in 0..3 {
                sim.apply_action(CockpitAction::EngineStartSelector(e, 1))
                    .ok();
            }
        }
        for _ in 0..14 * 120 {
            sim.step().expect("engine start step");
        }
        for e in EngineId::ALL {
            sim.apply_action(CockpitAction::ThrottleLever(e, 0.45)).ok();
        }
        sim.apply_action(CockpitAction::PitchTrim(1.0)).ok();
        sim.apply_action(CockpitAction::FlapHandle(FlapDetent::Full))
            .ok();
        sim.apply_action(CockpitAction::GearLever(GearLeverPosition::Down))
            .ok();
        let psi = sim.state.nav.heading_true_deg.to_radians();
        {
            let p = &mut sim.state.physics;
            p.position_ned = [psi.cos() * 2000.0, psi.sin() * 2000.0, -120.0];
            p.velocity_ned = [
                psi.cos() * kt_to_m_s(155.0),
                psi.sin() * kt_to_m_s(155.0),
                2.0,
            ];
            p.on_ground = 0;
            p.gear_position = 1.0;
            p.pqr = [0.0; 3];
            p.quat = [(psi * 0.5).cos(), 0.0, 0.0, (psi * 0.5).sin()];
        }
        // No a320_reset here: main.rs deliberately continues from the live C++
        // model so the engine spools are not zeroed (an 8 s relight outage).
        // This fixture must match that production initial condition.
        sim
    }

    struct CliOutcome {
        touchdown_step: usize,
        touchdown_sink_m_s: f64,
        touchdown_contact: i32,
        /// Horizontal distance from first gear contact to full stop (metres).
        stopping_distance_m: f64,
        /// Peak runway-relative cross-track deviation (metres).
        max_cross_track_m: f64,
        final_ground_speed_m_s: f64,
        on_ground: bool,
        report: LandingReport,
        all_finite: bool,
    }

    /// Drive the full Simulator with the production controller for 140 s.
    fn run_cli_landing() -> CliOutcome {
        let mut sim = setup_land_sim();
        let mut ctl = ApproachController::new();
        let mut td: Option<(usize, f64, i32, [f64; 2])> = None;
        let mut all_finite = true;
        for i in 0..STEPS_140_S {
            let pre_step_sink = sim.state.physics.velocity_ned[2];
            // Nosewheel steering has no CockpitAction variant: it is routed to
            // its owning subsystem, exactly as the Phase 4 contract states.
            sim.hydraulics
                .set_steering(ctl.steering_command_rad(&sim.state));
            for action in ctl.commands(&sim.state) {
                sim.apply_action(action).expect("apply approach command");
            }
            sim.step().expect("step");
            ctl.observe(&sim.state, sim.env.dt);
            all_finite &= sim.state.physics.position_ned.iter().all(|v| v.is_finite())
                && sim.state.physics.velocity_ned.iter().all(|v| v.is_finite())
                && ctl
                    .telemetry()
                    .last()
                    .map(|t| {
                        t.elevator_rad.is_finite()
                            && t.rudder_rad.is_finite()
                            && t.throttle.is_finite()
                    })
                    .unwrap_or(true);
            if sim.state.physics.on_ground != 0 && td.is_none() {
                td = Some((
                    i,
                    pre_step_sink,
                    sim.state.physics.contact,
                    [
                        sim.state.physics.position_ned[0],
                        sim.state.physics.position_ned[1],
                    ],
                ));
            }
            // Break on the guidance's own stop criterion so the report's stop
            // position / distance fields are filled rather than left at zero.
            if td.is_some() && ctl.phase() == LandingPhase::Stopped {
                break;
            }
        }
        let (touchdown_step, touchdown_sink_m_s, touchdown_contact, td_pos) =
            td.expect("production controller must touch down");
        let p = &sim.state.physics;
        let stopping_distance_m =
            (p.position_ned[0] - td_pos[0]).hypot(p.position_ned[1] - td_pos[1]);
        CliOutcome {
            touchdown_step,
            touchdown_sink_m_s,
            touchdown_contact,
            stopping_distance_m,
            max_cross_track_m: ctl.report().max_cross_track_m,
            final_ground_speed_m_s: p.velocity_ned[0].hypot(p.velocity_ned[1]),
            on_ground: p.on_ground != 0,
            report: ctl.report(),
            all_finite,
        }
    }

    #[test]
    fn cli_land_scenario_touches_down_and_stops() {
        let o = run_cli_landing();
        println!(
            "CLI land: touchdown step={} (t={:.1}s) sink={:.3} m/s contact={} \
                  cross-track={:.3} m stopping-distance={:.1} m \
                  final gs={:.3} m/s phase-samples={}",
            o.touchdown_step,
            o.touchdown_step as f64 / 120.0,
            o.touchdown_sink_m_s,
            o.touchdown_contact,
            o.max_cross_track_m,
            o.stopping_distance_m,
            o.final_ground_speed_m_s,
            o.report.samples
        );
        println!("CLI land report: {:?}", o.report);

        // Physical contact from the C++ gear model, never a scripted event.
        assert_ne!(
            o.touchdown_contact & 6,
            0,
            "a main gear must contact first: {}",
            o.touchdown_contact
        );
        assert!(
            o.touchdown_sink_m_s < 5.0,
            "unstable touchdown sink: {:.3} m/s",
            o.touchdown_sink_m_s
        );
        // The frozen CLI setup leaves the aircraft on the 118 deg KSFO runway
        // heading; the production guidance must calibrate its runway frame
        // (NED x/y alone would put it ~1.8 km off centreline).
        assert!(
            o.report.max_cross_track_m <= MAX_CROSS_TRACK_M,
            "left the runway centreline: {:.1} m",
            o.report.max_cross_track_m
        );
        // The flare must still reduce the observed sink rate.
        assert!(
            o.report.min_flare_sink_m_s < o.report.max_approach_sink_m_s,
            "flare did not reduce sink: {:.3} >= {:.3}",
            o.report.min_flare_sink_m_s,
            o.report.max_approach_sink_m_s
        );
        // Brakes / spoilers / throttle idle bring it to rest on the gear.
        assert!(o.on_ground, "aircraft left the ground after touchdown");
        assert!(
            o.final_ground_speed_m_s < STOP_SPEED_M_S,
            "aircraft did not stop: {:.3} m/s",
            o.final_ground_speed_m_s
        );
        assert!(
            o.stopping_distance_m > 0.0
                && o.stopping_distance_m < hydraulics::landing::RUNWAY_LENGTH_M,
            "stopping distance out of range: {:.1} m",
            o.stopping_distance_m
        );
        assert!(
            o.report.stopped_on_runway,
            "report did not record a runway stop: {:?}",
            o.report
        );
        assert!(
            o.report.stopping_distance_m > 0.0,
            "report stopping distance was not filled: {:?}",
            o.report
        );
        assert!(
            o.all_finite,
            "non-finite state or command during the landing"
        );
    }
}
