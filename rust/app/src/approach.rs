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

use cockpit::{CockpitAction, EngineId, FlapDetent, GearLeverPosition};
use hydraulics::landing::{
    LandingCommand, LandingGuidance, LandingPhase, LandingReport, LandingTelemetry,
};
use sim_types::state::AircraftState;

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
}

impl Default for ApproachController {
    fn default() -> Self { Self::new() }
}

impl ApproachController {
    pub fn new() -> Self {
        Self {
            guidance: LandingGuidance::new(),
            primary: PrimaryAction::Pitch,
            pre_step_sink_m_s: 0.0,
        }
    }

    pub fn with_primary_action(primary: PrimaryAction) -> Self {
        Self { primary, ..Self::new() }
    }

    pub fn phase(&self) -> LandingPhase { self.guidance.phase() }
    pub fn telemetry(&self) -> &[LandingTelemetry] { self.guidance.telemetry() }
    pub fn report(&self) -> LandingReport { self.guidance.report() }

    /// Recommended single-action API. Returns the primary flight command;
    /// call `commands()` to obtain the complete control set for one cycle.
    pub fn command(&mut self, state: &AircraftState) -> CockpitAction {
        let cmd = self.guidance.command(&state.physics);
        self.pre_step_sink_m_s = state.physics.velocity_ned[2];
        match self.primary {
            PrimaryAction::Pitch => CockpitAction::Sidestick {
                roll: roll_stick(&cmd),
                pitch: pitch_stick(&cmd, state),
            },
            PrimaryAction::Brake => CockpitAction::BrakePedals {
                left: cmd.brake,
                right: cmd.brake,
            },
            PrimaryAction::Throttle => CockpitAction::ThrottleLever(
                EngineId::One, cmd.throttle),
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
                roll: roll_stick(&cmd),
                pitch: pitch_stick(&cmd, state),
            },
            CockpitAction::RudderPedal((cmd.rudder_rad / 0.30).clamp(-1.0, 1.0)),
            CockpitAction::BrakePedals { left: cmd.brake, right: cmd.brake },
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
        self.guidance.observe(&state.physics, &cmd, self.pre_step_sink_m_s, dt);
    }
}

/// Convert the guidance roll demand into a normalised sidestick axis.
/// Adapter gain only: the control law stays in `LandingGuidance`.
fn roll_stick(cmd: &LandingCommand) -> f64 {
    (cmd.aileron_rad / AIR_AILERON_ADAPTER_LIMIT_RAD).clamp(-1.0, 1.0)
}

/// Adapter scale matching the guidance aileron limit (~17 deg).
const AIR_AILERON_ADAPTER_LIMIT_RAD: f64 = 0.30;

/// Convert the guidance pitch-attitude demand into a normalised sidestick
/// input for the FBW rate path. This is an adapter gain, not a new control law.
fn pitch_stick(cmd: &LandingCommand, state: &AircraftState) -> f64 {
    let (_, theta_deg, _) = hydraulics::landing::euler_deg(&state.physics.quat);
    let err = cmd.target_pitch_rad - theta_deg.to_radians();
    (1.5 * err - 0.5 * state.physics.pqr[1]).clamp(-1.0, 1.0)
}

#[cfg(test)]
mod tests {
    use super::*;
    use hydraulics::landing::GEAR_HEIGHT_M;
    use sim_types::state::A320PhysicsState;

    const DT_S: f64 = 1.0 / 120.0;

    #[test]
    fn command_is_a_cockpit_action_and_never_writes_physics() {
        let mut c = ApproachController::new();
        let mut state = AircraftState::default();
        state.physics = A320PhysicsState::parked();
        let before = state.physics;
        let action = c.command(&state);
        assert!(matches!(action, CockpitAction::Sidestick { .. }));
        assert_eq!(state.physics, before, "adapter must not write physics state");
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
}
