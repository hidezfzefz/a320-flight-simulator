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
    /// Airport field elevation (the flat platform height used by the world terrain).
    /// This differs from the threshold elevation at many airports and is required
    /// for correct radio-altitude calculation during guidance priming.
    pub airport_elevation_m: f64,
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
        airport_elevation_m: f64,
        runway_length_m: f64,
        runway_width_m: f64,
    ) -> Result<Self, SimError> {
        let values = [
            heading_true_deg,
            fix_ned_m[0],
            fix_ned_m[1],
            threshold_along_m,
            threshold_elevation_m,
            airport_elevation_m,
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
            airport_elevation_m,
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
        // The approach fix is UPWIND of the threshold: the aircraft flies FROM the fix
        // TO the threshold along the landing heading. In the threshold-centered NED frame
        // (threshold at [0,0]), the fix is at -distance * heading_direction.
        let fix_ned_m = [
            -SCENARIO_FIX_DISTANCE_M * angle.cos(),
            -SCENARIO_FIX_DISTANCE_M * angle.sin(),
        ];
        Self::new(
            airport.icao.clone(),
            runway.id.clone(),
            end.id.clone(),
            end.heading_true_deg,
            fix_ned_m,
            // Geometric fix-to-threshold distance. The guidance derives its
            // threshold from the priming RA via `threshold_along_m`; using the
            // true distance keeps its runway frame aligned with the dataset
            // instead of placing the threshold 289 m beyond it.
            SCENARIO_FIX_DISTANCE_M,
            end.elevation_m,
            airport.elevation_m,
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
        // Use the airport field elevation: the world terrain is a flat platform
        // at that height, and the guidance's RA = -z - elevation - gear. Using the
        // threshold elevation here made LFPG's seed RA ~309 m (above the 200 m
        // capture gate) because the field sits ~23 m above the 26R threshold.
        seed.ground_elevation_m = frame.airport_elevation_m;
        seed.position_ned = [
            frame.fix_ned_m[0],
            frame.fix_ned_m[1],
            -(frame.airport_elevation_m + ra + GEAR_HEIGHT_M),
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
        // The synthetic fix lies on the approach axis at the documented range,
        // UPWIND of the threshold. In the threshold-centered frame the fix is at
        // -distance * heading_direction, so its projection along the approach axis
        // is -distance.
        let fix_range = frame.fix_ned_m[0].hypot(frame.fix_ned_m[1]);
        assert!((fix_range - SCENARIO_FIX_DISTANCE_M).abs() < 1e-9);
        let along = frame.fix_ned_m[0] * dir[0] + frame.fix_ned_m[1] * dir[1];
        assert!((along + SCENARIO_FIX_DISTANCE_M).abs() < 1e-9);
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
            ApproachRunwayFrame::new(
                "TEST", "18", "18", 0.0, [0.0, 0.0], 1000.0, 0.0, 0.0, 0.0, 45.0
            )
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

    /// Select `end_id` on `sim.world` and re-anchor navigation/terrain at that
    /// threshold. `Simulator::configure` only accepts a runway pair id and
    /// takes its first end, so an end id such as "27R"/"26R"/"34R" has to be
    /// selected explicitly afterwards. Rebuilding the navigation origin is
    /// part of the approach-fix setup: NED positions and the terrain sample
    /// must refer to the requested threshold, not to `configure`'s first end.
    /// Returns the published landing-end heading in degrees.
    fn select_runway_end(sim: &mut Simulator, end_id: &str) -> f64 {
        sim.world
            .select_runway(end_id)
            .unwrap_or_else(|e| panic!("dataset runway end '{}': {}", end_id, e));
        let alignment = sim
            .world
            .runway_alignment()
            .expect("selected runway alignment");
        sim.setup.runway_id = alignment.runway_id.clone();
        sim.navigation = navigation::Navigation::with_origin(
            alignment.origin_lat_deg,
            alignment.origin_lon_deg,
            alignment.origin_elevation_m,
        )
        .expect("navigation origin at selected threshold");
        alignment.heading_true_deg
    }

    /// Reproduce main.rs `land`'s initial condition for a specific airport
    /// runway end (the approach fix is scenario setup, not an in-flight control
    /// intervention). The 120 m fix height is measured above the local
    /// platform elevation because NED z is absolute (down-positive), not
    /// relative to the threshold: using -120.0 at an elevated airport would
    /// start the aircraft underground.
    fn setup_land_sim_for(icao: &str, end_id: &str) -> (Simulator, f64) {
        let mut sim = Simulator::new().expect("simulator");
        let mut setup = FlightSetup::new();
        setup.set_airport_icao(icao).unwrap_or_else(|e| {
            panic!("airport {}: {}", icao, e)
        });
        setup.set_start_mode(StartMode::Powered).expect("powered");
        sim.configure(setup).expect("configure");
        let heading_true_deg = select_runway_end(&mut sim, end_id);
        let psi = heading_true_deg.to_radians();
        sim.state.physics.quat = [(psi * 0.5).cos(), 0.0, 0.0, (psi * 0.5).sin()];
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
        // World terrain is a flat platform at the published airport field
        // elevation, so this is the ground the approach fix must clear.
        let platform_elevation_m = sim.world.airport().elevation_m;
        {
            let p = &mut sim.state.physics;
            // The fix is UPWIND of the threshold: -distance * heading_direction.
            // Velocity is TOWARDS the threshold: +heading_direction * speed.
            // These are the production `land` initial conditions (155 kt with a
            // 2 m/s sink at the 120 m fix); the guidance captures/seeds its
            // runway frame from this same geometry.
            p.position_ned = [
                -psi.cos() * SCENARIO_FIX_DISTANCE_M,
                -psi.sin() * SCENARIO_FIX_DISTANCE_M,
                -(platform_elevation_m + SCENARIO_FIX_RA_M),
            ];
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
        (sim, heading_true_deg)
    }

    /// The historical KSFO `land` fixture. Kept as the production CLI scenario;
    /// the new-airport tests below use `setup_land_sim_for` with an explicit
    /// `ApproachController::for_runway` frame.
    fn setup_land_sim() -> Simulator {
        setup_land_sim_for("KSFO", "10L").0
    }

    struct CliOutcome {
        touchdown_step: usize,
        touchdown_sink_m_s: f64,
        touchdown_contact: i32,
        /// Horizontal distance from first gear contact to full stop (metres).
        stopping_distance_m: f64,
        /// Peak runway-relative cross-track deviation (metres).
        max_cross_track_m: f64,
        /// Peak cross-track measured against the controller's explicit frame.
        /// `None` for the historical (self-calibrating) KSFO controller.
        explicit_max_cross_track_m: Option<f64>,
        /// Explicit frame heading, when the controller was built with one.
        frame_heading_true_deg: Option<f64>,
        final_ground_speed_m_s: f64,
        on_ground: bool,
        report: LandingReport,
        all_finite: bool,
    }

    /// Drive the full Simulator with the production controller for 140 s.
    fn run_cli_landing() -> CliOutcome {
        run_cli_landing_with(setup_land_sim(), ApproachController::new())
    }

    /// Build the airport-parametric controller, run the full landing, and
    /// return the outcome plus the runway-end heading the dataset publishes.
    fn run_cli_landing_for(icao: &str, end_id: &str) -> (CliOutcome, f64) {
        let (sim, dataset_heading_deg) = setup_land_sim_for(icao, end_id);
        let ctl = ApproachController::for_runway(icao, end_id)
            .unwrap_or_else(|e| panic!("{}/{} controller: {}", icao, end_id, e));
        (run_cli_landing_with(sim, ctl), dataset_heading_deg)
    }

    fn run_cli_landing_with(mut sim: Simulator, mut ctl: ApproachController) -> CliOutcome {
        let explicit_frame = ctl.frame().cloned();
        let frame_heading_true_deg = explicit_frame
            .as_ref()
            .map(|f| f.heading_true_deg);
        let mut explicit_max_cross_track_m = explicit_frame.as_ref().map(|_| 0.0_f64);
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
            if let (Some(frame), Some(peak)) = (&explicit_frame, explicit_max_cross_track_m.as_mut())
            {
                *peak = peak.max(
                    frame
                        .cross_track_m(sim.state.physics.position_ned)
                        .abs(),
                );
            }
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
            explicit_max_cross_track_m,
            frame_heading_true_deg,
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

    /// True when every numeric field the report exposes is finite (including
    /// `min_flare_sink_m_s`, which stays `INFINITY` when no flare was ever
    /// entered).
    fn report_fields_finite(r: &LandingReport) -> bool {
        [
            r.touchdown_sink_rate_m_s,
            r.touchdown_speed_m_s,
            r.touchdown_x_m,
            r.touchdown_y_m,
            r.touchdown_distance_m,
            r.stop_x_m,
            r.stop_y_m,
            r.stopping_distance_m,
            r.elapsed_s,
            r.max_approach_sink_m_s,
            r.min_flare_sink_m_s,
            r.max_cross_track_m,
        ]
        .iter()
        .all(|v| v.is_finite())
            && r.samples > 0
    }

    /// Shared assertions for an airport-parametric landing. `dataset_heading`
    /// is the published landing-end heading read from `data/airports`.
    fn assert_airport_landing(
        label: &str,
        icao: &str,
        end_id: &str,
        dataset_heading: f64,
        o: &CliOutcome,
    ) {
        let airport = world::World::load_airport(icao).expect("airport dataset");
        let (runway, end) = airport
            .runway_end(end_id)
            .unwrap_or_else(|| panic!("{} runway end {} must exist", icao, end_id));
        assert!(
            runway.length_m >= 2000.0,
            "{} {} is not a usable long runway: {:.0} m",
            icao,
            end_id,
            runway.length_m
        );
        assert!(
            (dataset_heading - end.heading_true_deg).abs() < 1e-9,
            "selected runway heading {:.6} != dataset end {} heading {:.6}",
            dataset_heading,
            end_id,
            end.heading_true_deg
        );
        let frame_heading = o
            .frame_heading_true_deg
            .expect("airport-parametric controller must have an explicit frame");
        assert!(
            (frame_heading - end.heading_true_deg).abs() < 1e-9,
            "controller frame heading {:.6} != dataset end {} heading {:.6}",
            frame_heading,
            end_id,
            end.heading_true_deg
        );

        println!(
            "{label}: {icao}/{end_id} ({:.0} m, {:.1} deg) touchdown step={} \
             (t={:.1}s) sink={:.3} m/s contact={} frame-cross-track={:.3} m \
             report-cross-track={:.3} m stop-dist={:.1} m final-gs={:.3} m/s \
             phase-samples={}",
            runway.length_m,
            end.heading_true_deg,
            o.touchdown_step,
            o.touchdown_step as f64 / 120.0,
            o.touchdown_sink_m_s,
            o.touchdown_contact,
            o.explicit_max_cross_track_m.unwrap_or(f64::NAN),
            o.max_cross_track_m,
            o.stopping_distance_m,
            o.final_ground_speed_m_s,
            o.report.samples,
        );
        println!("{label} report: {:?}", o.report);

        // A real C++ gear-model contact (main gear bits 2/4), not a scripted
        // event or an initial-condition coincidence.
        assert_ne!(
            o.touchdown_contact & 6,
            0,
            "{label}: a main gear must contact: {}",
            o.touchdown_contact
        );
        assert!(
            o.touchdown_sink_m_s.is_finite() && (0.0..5.0).contains(&o.touchdown_sink_m_s),
            "{label}: unstable touchdown sink {:.3} m/s",
            o.touchdown_sink_m_s
        );
        // Runway-relative cross-track, both against the controller's explicit
        // frame (the true centreline) and against the report's internal frame.
        let peak = o
            .explicit_max_cross_track_m
            .expect("explicit frame cross-track must be tracked");
        assert!(
            peak <= MAX_CROSS_TRACK_M,
            "{label}: left the explicit runway centreline by {:.1} m",
            peak
        );
        assert!(
            o.max_cross_track_m.is_finite() && o.max_cross_track_m <= MAX_CROSS_TRACK_M,
            "{label}: report cross-track {:.1} m exceeds {:.1} m",
            o.max_cross_track_m,
            MAX_CROSS_TRACK_M
        );
        assert!(o.on_ground, "{label}: aircraft left the ground");
        assert!(
            o.final_ground_speed_m_s.is_finite() && o.final_ground_speed_m_s <= STOP_SPEED_M_S,
            "{label}: aircraft did not stop: {:.3} m/s",
            o.final_ground_speed_m_s
        );
        assert!(
            o.stopping_distance_m.is_finite() && o.stopping_distance_m > 0.0,
            "{label}: stopping distance not positive/finite: {:.3} m",
            o.stopping_distance_m
        );
        assert!(
            o.report.stopped_on_runway,
            "{label}: report did not record a runway stop: {:?}",
            o.report
        );
        assert!(
            o.report.stopping_distance_m.is_finite() && o.report.stopping_distance_m > 0.0,
            "{label}: report stopping distance not filled: {:?}",
            o.report
        );
        assert!(
            report_fields_finite(&o.report),
            "{label}: non-finite report field: {:?}",
            o.report
        );
        assert!(
            o.all_finite,
            "{label}: non-finite state or command during the landing"
        );
    }

    #[test]
    fn cli_land_scenario_lands_at_egll_27r() {
        let (o, heading) = run_cli_landing_for("EGLL", "27R");
        assert_airport_landing("EGLL 27R", "EGLL", "27R", heading, &o);
    }

    #[test]
    fn cli_land_scenario_lands_at_lfpg_26r() {
        let (o, heading) = run_cli_landing_for("LFPG", "26R");
        assert_airport_landing("LFPG 26R", "LFPG", "26R", heading, &o);
    }

    #[test]
    fn cli_land_scenario_lands_at_ksea_34r() {
        let (o, heading) = run_cli_landing_for("KSEA", "34R");
        assert_airport_landing("KSEA 34R", "KSEA", "34R", heading, &o);
    }
}
