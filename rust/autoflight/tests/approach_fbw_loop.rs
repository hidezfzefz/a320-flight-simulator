//! Closed-loop APPR/LOC/G-S capture tests through the real FBW command path
//! and the C++ flight model.
//!
//! **No direct physics writes in the loop.** The only writes to
//! `AircraftState::physics` are:
//! - the one-off initial-condition seed in `ClosedLoop::new` (altitude, speed,
//!   attitude, throttle and atmosphere — the same thing the app's flight
//!   setup does), and
//! - `FlyByWire::update` (elevator/aileron/rudder) and `PhysicsDriver::step`
//!   (the authoritative integrator), exactly as in `INTERFACES.md` §6/§9.
//!
//! Every mode change enters through a `CockpitAction` -> `CockpitControls` ->
//! owning `Autoflight` setter -> FBW path. The test harness mirrors the app's
//! FCU forwarding and disclosed attitude-to-stick adapter because
//! `rust/app/src/main.rs` and `simulation.rs` are owned by the principal and
//! cannot be edited here. The adapter itself is a public autoflight helper
//! (`attitude_to_fbw_stick`) with the same constants as the app.

use autoflight::{
    attitude_to_fbw_stick, Autoflight, FcuModeLatches, GlideSurrogate, LatchOutcome, LateralMode,
    VerticalMode, GS_CAPTURE_ANGLE_DEG,
};
use cockpit::{Cockpit, CockpitAction, CockpitControls, FcuButton, FcuKnob};
use fbw::FlyByWire;
use navigation::{Navigation, Waypoint as NavWaypoint};
use sim_core::{physics_outputs_finite, PhysicsDriver};
use sim_types::state::A320PhysicsState;
use sim_types::units::{ft_to_m, kt_to_m_s, P0_PA, T0_K};
use sim_types::{AircraftState, ElectricalState, Environment, SimError, Subsystem};

const DT: f64 = 1.0 / 120.0;
const THRESHOLD_ID: &str = "THR00001";

/// Snapshot of one mode/surrogate change, for asserting the armed -> active
/// sequence without inspecting private autoflight fields.
#[derive(Copy, Clone, Debug, PartialEq)]
struct ModeEvent {
    step: usize,
    active_lateral: LateralMode,
    active_vertical: VerticalMode,
    armed_lateral: LateralMode,
    armed_vertical: VerticalMode,
    glide: GlideSurrogate,
}

struct ClosedLoop {
    state: AircraftState,
    env: Environment,
    cockpit: Cockpit,
    controls: CockpitControls,
    af: Autoflight,
    fbw: FlyByWire,
    nav: Navigation,
    physics: PhysicsDriver,
    events: Vec<ModeEvent>,
    last_modes: (LateralMode, VerticalMode, LateralMode, VerticalMode),
}

impl ClosedLoop {
    /// Seed a northbound 3 deg approach 5 NM from the surrogate threshold.
    /// This is *only* initial-condition seeding; nothing here runs in the loop.
    fn new(route_loaded: bool) -> Self {
        let mut state = AircraftState::default();
        state.physics = A320PhysicsState::parked();
        state.physics.on_ground = 0;
        state.physics.gear_position = 0.0;
        state.physics.quat = [1.0, 0.0, 0.0, 0.0]; // heading 000, level
        state.physics.position_ned = [0.0, 0.0, -ft_to_m(1592.0)];
        state.physics.velocity_ned = [kt_to_m_s(250.0), 0.0, ft_to_m(600.0) / 60.0];
        state.physics.eas_m_s = kt_to_m_s(250.0);
        state.physics.tas_m_s = kt_to_m_s(250.0);
        state.physics.throttle = [0.6, 0.6];
        state.physics.rho_kg_m3 = sim_types::units::RHO0_KG_M3;
        state.physics.temperature_k = T0_K;
        state.physics.pressure_pa = P0_PA;
        state.physics.speed_of_sound = 340.29;
        state.electrical = ElectricalState {
            battery_v: 28.0,
            ac_bus_1_v: 115.0,
            ac_bus_2_v: 115.0,
            dc_bus_1_v: 28.0,
            dc_bus_2_v: 28.0,
            gen_1_on: true,
            gen_2_on: true,
            ..Default::default()
        };
        // Normal law needs a powered aircraft and at least two hydraulic
        // systems; these are subsystem summaries, not physics control fields.
        state.hydraulic.pressure_pa = [3.0e7; 3];
        state.gear.position = 0.0;

        let mut nav = Navigation::new();
        let mut af = Autoflight::new();
        if route_loaded {
            let wp = NavWaypoint::new(THRESHOLD_ID, 5.0 / 60.0, 0.0);
            nav.set_route(&[wp]).unwrap();
            af.set_route(&[autoflight::Waypoint::new(
                *b"THR00001",
                5.0 / 60.0,
                0.0,
            )
            .unwrap()])
            .unwrap();
        }
        // Let the C++ engine model light off normally; no physics field is
        // written from this point on.
        let mut physics = PhysicsDriver::new().unwrap();
        for engine in 0..2 {
            physics
                .set_engine_control(engine, true, true, true)
                .unwrap();
        }
        physics.reset(&state).unwrap();

        let env = Environment {
            dt: DT,
            time_of_day_s: 0.0,
            sea_level_pressure_pa: P0_PA,
            sea_level_temperature_k: T0_K,
        };
        // Initialise nav/autoflight summaries from the seeded state, as the
        // first app step would, without writing physics state.
        af.update(&mut state, &env).unwrap();
        nav.update(&mut state, &env).unwrap();

        Self {
            state,
            env,
            cockpit: Cockpit::new(),
            controls: CockpitControls::new(),
            af,
            fbw: FlyByWire::new(),
            nav,
            physics,
            events: Vec::new(),
            last_modes: (
                LateralMode::None,
                VerticalMode::None,
                LateralMode::None,
                VerticalMode::None,
            ),
        }
    }

    /// Apply a pilot action. The cockpit is given a scratch state so the test
    /// proves the action never writes `AircraftState` (including physics).
    fn press(&mut self, action: CockpitAction) {
        let before = self.state;
        let mut scratch = self.state;
        self.cockpit
            .apply_action(action, &mut scratch, &mut self.controls)
            .unwrap();
        assert_eq!(scratch, before, "cockpit action wrote AircraftState");
    }

    /// Mirror `Simulator::forward_controls` for the FCU subset. Mode buttons
    /// are forwarded as **level latches** through the documented contract API
    /// (rising edges only), exactly as this harness would in the app. This
    /// includes the LOC pushbutton that the app does not yet forward
    /// (integration need).
    fn forward_fcu(&mut self) -> LatchOutcome {
        let fcu = self.controls.fcu;
        self.af.request_ap(fcu.ap1_engaged || fcu.ap2_engaged);
        self.af.request_fd(fcu.flight_director_on);
        let _ = self.af.set_selected_heading_deg(fcu.selected_heading_deg);
        let _ = self.af.set_selected_altitude_ft(fcu.selected_altitude_ft);
        let _ = self.af.set_selected_speed_kt(fcu.selected_speed_kt);
        self.af.apply_fcu_latches(FcuModeLatches {
            heading_mode: fcu.heading_mode,
            altitude_hold: fcu.altitude_hold,
            nav_mode: fcu.nav_mode,
            approach_armed: fcu.approach_armed,
            loc_armed: fcu.loc_armed,
        })
    }

    /// One fixed step in the mandated subsystem order, with the AP -> FBW
    /// adapter applied exactly as in `rust/app/src/simulation.rs::step`.
    fn step(&mut self, step: usize) -> Result<(), SimError> {
        self.forward_fcu();
        self.fbw.set_sidestick(
            self.controls.sidestick_pitch,
            self.controls.sidestick_roll,
        );
        self.fbw.update(&mut self.state, &self.env)?;
        self.af.update(&mut self.state, &self.env)?;

        if self.state.autoflight.engaged {
            let (target_roll, target_pitch, _throttle) = self.af.guidance(&self.state);
            let (pitch_stick, roll_stick) =
                attitude_to_fbw_stick(&self.state, target_roll, target_pitch);
            self.fbw.set_sidestick(pitch_stick, roll_stick);
            // Second FBW update with the AP command, as in the app.
            self.fbw.update(&mut self.state, &self.env)?;
        }

        self.nav.update(&mut self.state, &self.env)?;
        self.physics.step(&mut self.state, DT)?;

        let modes = (
            self.af.active_lateral_mode(),
            self.af.active_vertical_mode(),
            self.af.armed_lateral_mode(),
            self.af.armed_vertical_mode(),
        );
        if modes != self.last_modes {
            self.events.push(ModeEvent {
                step,
                active_lateral: modes.0,
                active_vertical: modes.1,
                armed_lateral: modes.2,
                armed_vertical: modes.3,
                glide: self.af.approach_surrogate(&self.state).glide,
            });
            self.last_modes = modes;
        }
        Ok(())
    }
}

#[test]
fn approach_button_arms_then_captures_loc_and_gs_through_fbw() {
    let mut loop_ = ClosedLoop::new(true);
    loop_.press(CockpitAction::FcuButton(FcuButton::Ap1));
    loop_.press(CockpitAction::FcuButton(FcuButton::FlightDirector));
    // 1500 ft FCU altitude, close to the seeded 1592 ft geometric path.
    for _ in 0..15 {
        loop_.press(CockpitAction::FcuKnob(FcuKnob::Altitude, 1));
    }
    loop_.press(CockpitAction::FcuButton(FcuButton::Approach));

    // Observe the armed state immediately after FCU forwarding, before the
    // first `update`: on this scenario the aircraft starts exactly on the
    // surrogate path, so both modes capture on the first physics step.
    loop_.forward_fcu();
    assert_eq!(loop_.af.armed_lateral_mode(), LateralMode::Apr);
    assert_eq!(loop_.af.armed_vertical_mode(), VerticalMode::Glide);
    assert_eq!(loop_.af.active_lateral_mode(), LateralMode::None);
    assert_eq!(loop_.af.active_vertical_mode(), VerticalMode::None);

    let mut max_bank_deg = 0.0_f64;
    let mut max_gs_error_deg = 0.0_f64;
    for step in 0..4800 {
        loop_.step(step).unwrap();
        let p = &loop_.state.physics;
        assert!(physics_outputs_finite(p), "non-finite physics at step {step}");
        let bank = (2.0 * (p.quat[0] * p.quat[1] + p.quat[2] * p.quat[3])).atan2(
            1.0 - 2.0 * (p.quat[1] * p.quat[1] + p.quat[2] * p.quat[2]),
        );
        max_bank_deg = max_bank_deg.max(bank.abs().to_degrees());
        if loop_.af.active_vertical_mode() == VerticalMode::Glide {
            let GlideSurrogate::Geometric { error_deg, .. } =
                loop_.af.approach_surrogate(&loop_.state).glide
            else {
                panic!("expected geometric surrogate while G/S active");
            };
            max_gs_error_deg = max_gs_error_deg.max(error_deg.abs());
        }
    }

    assert!(loop_.state.autoflight.engaged, "AP disengaged in approach");
    assert_eq!(loop_.af.active_lateral_mode(), LateralMode::Loc);
    assert!(matches!(
        loop_.af.active_vertical_mode(),
        VerticalMode::Glide | VerticalMode::Flare
    ));
    assert_eq!(loop_.af.armed_lateral_mode(), LateralMode::None);
    assert_ne!(loop_.af.armed_vertical_mode(), VerticalMode::Glide);
    assert!(max_bank_deg < 10.0, "bank diverged: {max_bank_deg:.2} deg");

    // The recorded sequence must be arm -> LOC capture -> G/S capture. Some
    // steps later FLARE may arm/activate; that is allowed.
    let captured_loc = loop_
        .events
        .iter()
        .position(|e| e.active_lateral == LateralMode::Loc)
        .expect("LOC capture event missing");
    let captured_gs = loop_
        .events
        .iter()
        .position(|e| e.active_vertical == VerticalMode::Glide)
        .expect("G/S capture event missing");
    assert!(captured_loc <= captured_gs + 1);
    let first = &loop_.events[0];
    assert_eq!(first.active_lateral, LateralMode::Loc);
    assert_eq!(first.active_vertical, VerticalMode::Glide);
    assert_eq!(first.armed_lateral, LateralMode::None);
    assert_eq!(first.armed_vertical, VerticalMode::None);
    assert!(first.glide.is_geometric(), "route surrogate was not used");

    // Geometric tracking stays within a documented bound of the surrogate
    // path while G/S is active (the flare bias deliberately departs from it).
    assert!(
        max_gs_error_deg <= 2.0 * GS_CAPTURE_ANGLE_DEG,
        "G/S tracking error {max_gs_error_deg:.2} deg exceeded bound"
    );
    assert!(loop_.state.physics.altitude_m() < 485.0, "no descent occurred");
}

#[test]
fn loc_button_arms_lateral_only_and_never_captures_gs_through_fbw() {
    let mut loop_ = ClosedLoop::new(true);
    loop_.press(CockpitAction::FcuButton(FcuButton::Ap1));
    loop_.press(CockpitAction::FcuButton(FcuButton::FlightDirector));
    loop_.press(CockpitAction::FcuButton(FcuButton::Loc));

    let mut max_bank_deg = 0.0_f64;
    for step in 0..2400 {
        loop_.step(step).unwrap();
        let p = &loop_.state.physics;
        assert!(physics_outputs_finite(p), "non-finite physics at step {step}");
        let bank = (2.0 * (p.quat[0] * p.quat[1] + p.quat[2] * p.quat[3])).atan2(
            1.0 - 2.0 * (p.quat[1] * p.quat[1] + p.quat[2] * p.quat[2]),
        );
        max_bank_deg = max_bank_deg.max(bank.abs().to_degrees());
        assert_ne!(
            loop_.af.active_vertical_mode(),
            VerticalMode::Glide,
            "LOC-only arm must never capture G/S"
        );
        assert_ne!(loop_.af.armed_vertical_mode(), VerticalMode::Glide);
    }

    assert_eq!(loop_.af.active_lateral_mode(), LateralMode::Loc);
    assert_eq!(loop_.af.armed_lateral_mode(), LateralMode::None);
    assert!(max_bank_deg < 10.0, "bank diverged: {max_bank_deg:.2} deg");
    assert!(loop_
        .events
        .iter()
        .any(|e| e.active_lateral == LateralMode::Loc));
}

#[test]
fn held_hdg_alt_latches_cannot_override_captured_loc_gs_through_fbw() {
    let mut loop_ = ClosedLoop::new(true);
    loop_.press(CockpitAction::FcuButton(FcuButton::Ap1));
    loop_.press(CockpitAction::FcuButton(FcuButton::FlightDirector));
    // These are the cruise latches from the app's InFlight preset. They stay
    // ON for the entire approach, including after capture.
    loop_.press(CockpitAction::FcuButton(FcuButton::Heading));
    loop_.press(CockpitAction::FcuButton(FcuButton::AltitudeHold));
    for _ in 0..15 {
        loop_.press(CockpitAction::FcuKnob(FcuKnob::Altitude, 1));
    }
    loop_.press(CockpitAction::FcuButton(FcuButton::Approach));

    assert_eq!(loop_.forward_fcu(), LatchOutcome::HeadingSelected);
    assert_eq!(loop_.af.armed_lateral_mode(), LateralMode::Apr);
    assert_eq!(loop_.af.armed_vertical_mode(), VerticalMode::Glide);

    for step in 0..2400 {
        // Re-forwarding held latches must be a no-op every step, even with
        // LOC/G-S active; no raw selector is called from this loop.
        assert_eq!(
            loop_.forward_fcu(),
            LatchOutcome::NoEdge,
            "held latch was re-applied at step {step}"
        );
        loop_.step(step).unwrap();
        let p = &loop_.state.physics;
        assert!(
            physics_outputs_finite(p),
            "non-finite physics at step {step}"
        );
        assert_eq!(
            loop_.af.active_lateral_mode(),
            LateralMode::Loc,
            "HDG latch won at {step}"
        );
        assert!(
            matches!(
                loop_.af.active_vertical_mode(),
                VerticalMode::Glide | VerticalMode::Flare
            ),
            "ALT latch won at {step}"
        );
    }
    assert!(loop_.state.autoflight.engaged, "AP disengaged in approach");
    assert!(loop_
        .events
        .iter()
        .any(|e| e.active_lateral == LateralMode::Loc && e.active_vertical == VerticalMode::Glide));
}

#[test]
fn approach_without_a_route_uses_the_documented_fcu_altitude_fallback() {
    let mut loop_ = ClosedLoop::new(false);
    loop_.press(CockpitAction::FcuButton(FcuButton::Ap1));
    loop_.press(CockpitAction::FcuButton(FcuButton::FlightDirector));
    for _ in 0..15 {
        loop_.press(CockpitAction::FcuKnob(FcuKnob::Altitude, 1));
    }
    loop_.press(CockpitAction::FcuButton(FcuButton::Approach));
    loop_.step(0).unwrap();
    let surrogate = loop_.af.approach_surrogate(&loop_.state);
    let GlideSurrogate::FcuAltitude { alt_error_ft } = surrogate.glide else {
        panic!("expected FCU-altitude fallback, got {:?}", surrogate.glide);
    };
    assert!((alt_error_ft - (1500.0 - 1592.0)).abs() < 1.0, "{alt_error_ft}");
    // Course surrogate still comes from NavState heading/track.
    assert_eq!(surrogate.course_source, "nav.track_deg");
    assert!(surrogate.loc_capturable());
}
