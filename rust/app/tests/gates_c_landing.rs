//! Gate C — approach / flare / touchdown / rollout.
//!
//! TEAM E / ROLE 1. The guidance used here is a **test-side** implementation
//! of the role-7 (D1) contract documented in `PHASE4_INTERFACES.md`:
//! `command(&AircraftState) -> CockpitAction`, with no direct physics writes.
//! When the production `app::approach::ApproachController` is wired by the
//! principal, this test is the acceptance gate it must pass. Until then the
//! gate validates the required *behaviour* against the real integrated
//! simulator, not a claim about an unwired module.
//!
//! The approach fix (position, speed, sink) is a scenario INITIAL CONDITION,
//! set once before the run; all in-flight control is through CockpitAction.

mod gates_common;

use cockpit::{CockpitAction, EngineId, FlapDetent, GearLeverPosition};
use gates_common::{
    act, altitude_m, heading_deg, ias_kt, new_sim, pitch_deg, step_n, write_artifact, Telemetry,
};
use gates_common::simulation::Simulator;
use sim_types::units::kt_to_m_s;
use ui::StartMode;

const FLARE_ALT_M: f64 = 25.0;
const FLARE_END_ALT_M: f64 = 8.0;

/// Test-side role-7 controller. Reads only the shared snapshot and returns a
/// pilot action; never touches physics state. Flare command is derived from
/// radio altitude and observed sink rate (no predetermined surface position).
struct TestApproachGuidance {
    flare_engaged: bool,
}

impl TestApproachGuidance {
    fn new() -> Self {
        Self { flare_engaged: false }
    }

    fn command(&mut self, sim: &Simulator) -> CockpitAction {
        let p = &sim.state.physics;
        let radio_alt_m = altitude_m(&sim.state) - p.ground_elevation_m;
        let sink_down_m_s = p.velocity_ned[2]; // NED z is down: +ve = sinking
        if radio_alt_m < FLARE_ALT_M {
            self.flare_engaged = true;
        }
        let target_pitch_deg = if self.flare_engaged {
            8.0 + 0.5 * sink_down_m_s.clamp(0.0, 1.0)
        } else {
            2.0
        };
        let cmd = ((target_pitch_deg - pitch_deg(&sim.state)) * 0.15
            - p.pqr[1] * 0.5).clamp(-1.0, 1.0);
        CockpitAction::Sidestick { roll: 0.0, pitch: if cmd.is_finite() { cmd } else { 0.0 } }
    }
}

fn cross_track_m(north: f64, east: f64, heading_rad: f64) -> f64 {
    (east * heading_rad.cos() - north * heading_rad.sin()).abs()
}

#[test]
fn gate_c_approach_flare_touchdown_rollout() {
    let mut sim = new_sim(StartMode::Powered);
    let mut tel = Telemetry::new("approach-landing");

    // Startup + landing configuration, all through cockpit actions.
    act(&mut sim, CockpitAction::ExternalPower(true));
    act(&mut sim, CockpitAction::FuelPump(cockpit::FuelPump::MainLeft, true));
    act(&mut sim, CockpitAction::FuelPump(cockpit::FuelPump::MainRight, true));
    for e in EngineId::ALL {
        for _ in 0..3 {
            act(&mut sim, CockpitAction::EngineStartSelector(e, 1));
        }
    }
    step_n(&mut sim, 14 * 120, false);
    for e in EngineId::ALL {
        act(&mut sim, CockpitAction::ThrottleLever(e, 0.45));
    }
    act(&mut sim, CockpitAction::FlapHandle(FlapDetent::Full));
    act(&mut sim, CockpitAction::GearLever(GearLeverPosition::Down));
    step_n(&mut sim, 600, false);

    // Scenario initial condition: 120 m on final, 155 kt, 2 m/s sink, aligned
    // with the selected KSFO runway and gear down. This is setup, not an
    // in-flight control intervention.
    let psi = heading_deg(&sim.state).to_radians();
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
    sim.physics.reset(&sim.state).expect("reset at approach fix");

    let alt0 = altitude_m(&sim.state);
    let mut guidance = TestApproachGuidance::new();
    let mut sink_at_flare: Option<f64> = None;
    let mut sink_after_flare: Option<f64> = None;
    let mut touchdown_step: Option<usize> = None;
    let mut touchdown_sink = 0.0_f64;
    let mut touchdown_cross_track = 0.0_f64;
    let mut min_alt = f64::INFINITY;

    for _ in 0..140 {
        let alt = altitude_m(&sim.state);
        let sink = sim.state.physics.velocity_ned[2];
        min_alt = min_alt.min(alt);
        if guidance.flare_engaged && sink_at_flare.is_none() {
            sink_at_flare = Some(sink);
            act(&mut sim, CockpitAction::Sidestick { roll: 0.0, pitch: 0.4 });
        }
        let action = guidance.command(&sim);
        act(&mut sim, action);
        step_n(&mut sim, 120, false);
        tel.sample(&sim, if guidance.flare_engaged { "flare" } else { "approach" });

        let sink_now = sim.state.physics.velocity_ned[2];
        if guidance.flare_engaged
            && altitude_m(&sim.state) < FLARE_END_ALT_M
            && sink_after_flare.is_none()
        {
            sink_after_flare = Some(sink_now);
        }
        if sim.state.physics.on_ground == 1 && touchdown_step.is_none() {
            touchdown_step = Some(sim.step_count() as usize);
            touchdown_sink = sink_now;
            let n = sim.state.physics.position_ned[0];
            let e = sim.state.physics.position_ned[1];
            touchdown_cross_track = cross_track_m(n, e, psi);
            // Brakes (then parking brake) are pilot actions after touchdown.
            act(&mut sim, CockpitAction::BrakePedals { left: 1.0, right: 1.0 });
            act(&mut sim, CockpitAction::ParkingBrake(true));
            break;
        }
    }

    // --- Phase assertions -------------------------------------------------
    assert!(min_alt < alt0 - 50.0, "approach must descend: {alt0} -> {min_alt}");

    let sink_before = sink_at_flare.expect("flare must engage below the radio-altitude threshold");
    let sink_after = sink_after_flare.expect("post-flare telemetry must be recorded");
    assert!(
        sink_after < sink_before,
        "flare must reduce sink rate: {sink_before:.3} -> {sink_after:.3} m/s"
    );

    let td_step = touchdown_step.expect("touchdown must occur through the physical contact model");
    assert_ne!(sim.state.physics.contact, 0, "gear contact must be reported at touchdown");
    assert!(
        touchdown_cross_track < 25.0,
        "touchdown must be on the runway centreline: {touchdown_cross_track:.1} m"
    );
    assert!(ias_kt(&sim.state) > 20.0, "touchdown IAS implausibly low");

    // Rollout: brakes decelerate the aircraft to a stop.
    let gs_touchdown = sim.state.physics.velocity_ned[0]
        .hypot(sim.state.physics.velocity_ned[1]);
    let pos_td = sim.state.physics.position_ned;
    for _ in 0..60 {
        step_n(&mut sim, 120, false);
        tel.sample(&sim, "rollout");
    }
    let gs_final = sim.state.physics.velocity_ned[0]
        .hypot(sim.state.physics.velocity_ned[1]);
    let stop_distance = (sim.state.physics.position_ned[0] - pos_td[0])
        .hypot(sim.state.physics.position_ned[1] - pos_td[1]);
    assert!(gs_final < gs_touchdown - 10.0, "brakes must decelerate: {gs_touchdown} -> {gs_final}");
    assert!(gs_final < 1.0, "aircraft must stop on the runway: {gs_final}");
    assert_eq!(sim.state.physics.on_ground, 1, "rollout must stay on the ground");

    let summary = format!(
        "# Gate C landing telemetry (simulation output, not flight-test data)\n\
         # Role-7 controller contract: command(&AircraftState) -> CockpitAction; no direct physics writes.\n\
         approach_start_alt_m,{alt0:.4}\n\
         min_altitude_before_flare_m,{min_alt:.4}\n\
         sink_at_flare_m_s,{sink_before:.4}\n\
         sink_after_flare_m_s,{sink_after:.4}\n\
         flare_sink_reduction_m_s,{:.4}\n\
         touchdown_step,{td_step}\n\
         touchdown_sink_m_s,{touchdown_sink:.4}\n\
         touchdown_ias_kt,{:.4}\n\
         touchdown_cross_track_m,{touchdown_cross_track:.4}\n\
         touchdown_contact_bits,{}\n\
         rollout_gs_start_m_s,{gs_touchdown:.4}\n\
         rollout_gs_end_m_s,{gs_final:.4}\n\
         rollout_distance_m,{stop_distance:.4}\n\
         note,No scripted touchdown: contact comes from the ground model; flare from radio altitude/sink rate.\n",
        sink_before - sink_after,
        ias_kt(&sim.state),
        sim.state.physics.contact,
    );
    tel.save("gate_c_landing.csv");
    write_artifact("gate_c_landing_phases.txt", &summary);
}

#[test]
fn gate_c_flare_guidance_emits_only_cockpit_actions() {
    // Compile-time/runtime proof of the role-7 interface: the controller's
    // output is a CockpitAction derived from state, never a physics write.
    let mut sim = new_sim(StartMode::InFlight);
    sim.set_ap(false);
    let mut guidance = TestApproachGuidance::new();
    let mut saw_flare = false;
    for _ in 0..10 {
        let action = guidance.command(&sim);
        match action {
            CockpitAction::Sidestick { roll, pitch } => {
                assert!(roll.abs() <= 1.0 && pitch.is_finite() && pitch.abs() <= 1.0);
            }
            other => panic!("unexpected action from approach guidance: {other:?}"),
        }
        act(&mut sim, action);
        step_n(&mut sim, 60, false);
        if guidance.flare_engaged { saw_flare = true; }
    }
    // At 3000 m the flare must stay disarmed (no premature flare at altitude).
    assert!(!saw_flare, "flare must not engage at cruise altitude");
}
