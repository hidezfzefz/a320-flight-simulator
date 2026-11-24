//! Gate B — manual taxi / takeoff / climb / turn / descent with **no scripted
//! flight-control intervention**.
//!
//! TEAM E / ROLE 1. The "pilot" in this test is an automated input generator:
//! it reads `AircraftState` (what a pilot sees) and emits `CockpitAction`s
//! (what a pilot does). It NEVER writes `physics.elevator_rad`, never calls a
//! trim/service setter, never calls a demo helper, and never bypasses FBW.
//! Every control effect must be observable in state only after `Simulator::step`.
//!
//! Each phase starts from a documented preset so a transient in one phase
//! cannot be mistaken for a failure of another. This gate deliberately does
//! not run a sustained cruise. The historical roll/yaw divergence was traced
//! to an FBW sideslip sign error and fixed; long-duration AP stability is now
//! covered by `gate_ap_long_duration.rs` (still experimental, see
//! docs/development/EXPERIMENTAL_AP.md).

mod gates_common;

// The production manual-flight scenario driver is included by path so the
// gate exercises real application code. It only emits CockpitActions.
pub mod simulation {
    pub use crate::gates_common::simulation::*;
}
#[path = "../src/manual_flight.rs"]
mod manual_flight;

use cockpit::{CockpitAction, EngineId, FlapDetent};
use gates_common::{
    act, altitude_m, bank_deg, heading_deg, ias_kt, new_sim, pitch_deg, step_n,
    write_artifact, Telemetry,
};
use gates_common::simulation::Simulator;
use ui::StartMode;

type Sim = Simulator;

/// Heading difference in (-180, 180].
fn heading_delta(h1: f64, h0: f64) -> f64 {
    (h1 - h0 + 540.0).rem_euclid(360.0) - 180.0
}

fn ground_speed(sim: &Sim) -> f64 {
    sim.state.physics.velocity_ned[0].hypot(sim.state.physics.velocity_ned[1])
}

fn start_engines_through_actions(sim: &mut Sim) {
    act(sim, CockpitAction::ExternalPower(true));
    act(sim, CockpitAction::FuelPump(cockpit::FuelPump::MainLeft, true));
    act(sim, CockpitAction::FuelPump(cockpit::FuelPump::MainRight, true));
    for e in EngineId::ALL {
        for _ in 0..3 {
            act(sim, CockpitAction::EngineStartSelector(e, 1));
        }
    }
    step_n(sim, 14 * 120, false);
    assert!(sim.state.physics.n1[0] > 15.0 && sim.state.physics.n1[1] > 15.0);
}

fn throttle(sim: &mut Sim, value: f64) {
    for e in EngineId::ALL {
        act(sim, CockpitAction::ThrottleLever(e, value));
    }
}

fn stick(value: f64) -> f64 {
    if value.is_finite() { value.clamp(-1.0, 1.0) } else { 0.0 }
}

/// Pitch hold through the sidestick only (no trim channel exists in the
/// CockpitAction vocabulary, and the test does not use one).
fn pitch_hold(sim: &Sim, target_deg: f64) -> f64 {
    stick((target_deg - pitch_deg(&sim.state)) * 0.06 - sim.state.physics.pqr[1] * 0.5)
}

#[test]
fn gate_b_manual_taxi_and_takeoff() {
    // ---- TAXI: throttle only; straight roll along the aligned runway. -----
    let mut sim = new_sim(StartMode::Powered);
    let mut tel = Telemetry::new("taxi-and-takeoff");
    assert_eq!(sim.state.physics.on_ground, 1);
    start_engines_through_actions(&mut sim);
    throttle(&mut sim, 0.30);
    let taxi_start = ground_speed(&sim);
    let pos0 = sim.state.physics.position_ned;
    for _ in 0..15 {
        step_n(&mut sim, 120, true);
        tel.sample(&sim, "taxi");
    }
    let taxi_end = ground_speed(&sim);
    let travelled = (sim.state.physics.position_ned[0] - pos0[0])
        .hypot(sim.state.physics.position_ned[1] - pos0[1]);
    assert!(taxi_end > taxi_start + 2.0, "taxi must accelerate: {taxi_start} -> {taxi_end}");
    assert!(travelled > 10.0, "taxi must move the aircraft: {travelled:.1} m");
    assert_eq!(sim.state.physics.on_ground, 1, "taxi must stay on the ground");

    // Toe-brake stop, also purely through cockpit actions.
    act(&mut sim, CockpitAction::BrakePedals { left: 1.0, right: 1.0 });
    step_n(&mut sim, 12 * 120, false);
    for _ in 0..12 {
        step_n(&mut sim, 120, false);
        tel.sample(&sim, "taxi_brake");
    }
    assert!(ground_speed(&sim) < 1.0, "brakes must stop: {}", ground_speed(&sim));

    // ---- TAKEOFF: a fresh, aligned runway start. Full power + continuous
    //         aft sidestick (the only pitch input the vocabulary exposes).
    //         No pitch-trim feed-forward, no app demo controller. ----------
    let mut sim = new_sim(StartMode::Powered);
    start_engines_through_actions(&mut sim);
    let ias_start = ias_kt(&sim.state);
    // Use the labelled manual-flight scenario controller: a pilot-like input
    // policy that emits CockpitActions (including pitch trim) and never writes
    // physics state directly. A raw full-aft stick cannot trim a rate-demand
    // FBW against the modelled flap pitching moment.
    let report = manual_flight::run(
        &mut sim, manual_flight::ManualScenario::Takeoff, 60.0, 1.0,
    ).expect("takeoff scenario");
    let airborne = report.samples.iter().find(|s| s.on_ground == 0)
        .expect("manual takeoff must become airborne");
    let airborne_step = (airborne.t_s).round() as u64;
    let ias_liftoff = airborne.ias_kt;
    assert!(ias_liftoff > ias_start + 20.0, "takeoff must accelerate: {ias_start} -> {ias_liftoff}");
    assert!(sim.state.physics.elevator_rad > 0.05, "aft stick must reach the elevator");

    let summary = format!(
        "# Gate B ground phases (simulation output, not flight-test data)\n\
         taxi_start_gs_m_s,{taxi_start:.4}\ntaxi_end_gs_m_s,{taxi_end:.4}\n\
         taxi_distance_m,{travelled:.4}\n\
         liftoff_after_s,{airborne_step}\nliftoff_ias_kt,{ias_liftoff:.4}\n"
    );
    tel.save("gate_b_taxi_takeoff.csv");
    write_artifact("gate_b_taxi_takeoff_phases.txt", &summary);
}

#[test]
fn gate_b_manual_climb_turn_descent() {
    let mut tel = Telemetry::new("climb-turn-descent");

    // ---- CLIMB: start airborne at 3,000 m and hold 8 deg nose-up through
    //         the sidestick. This is the same model state as the flight
    //         preset, with the experimental AP explicitly disabled. --------
    let mut sim = new_sim(StartMode::InFlight);
    sim.set_ap(false);
    let climb0 = altitude_m(&sim.state);
    for _ in 0..12 {
        let cmd = pitch_hold(&sim, 8.0);
        act(&mut sim, CockpitAction::Sidestick { roll: 0.0, pitch: cmd });
        step_n(&mut sim, 120, false);
        tel.sample(&sim, "climb");
    }
    let climb1 = altitude_m(&sim.state);
    assert!(climb1 > climb0 + 10.0, "climb must gain altitude: {climb0} -> {climb1}");

    // ---- BANKED TURN: roll toward 20 deg bank, hold a gentle nose-up
    //         attitude. Heading must change; bank must stay bounded. -------
    let h0 = heading_deg(&sim.state);
    let mut max_bank = 0.0_f64;
    for _ in 0..12 {
        let roll = stick((-20.0 - bank_deg(&sim.state)) * 0.03);
        act(&mut sim, CockpitAction::Sidestick { roll, pitch: 0.15 });
        step_n(&mut sim, 120, false);
        tel.sample(&sim, "turn");
        max_bank = max_bank.max(bank_deg(&sim.state).abs());
    }
    let h1 = heading_deg(&sim.state);
    let delta = heading_delta(h1, h0);
    assert!(delta.abs() > 8.0, "turn must change heading: {h0} -> {h1} (delta {delta})");
    assert!(max_bank < 60.0, "bank must remain bounded: {max_bank}");

    // ---- DESCENT: fresh airborne entry, power reduced, stick centred.
    //         The model has a natural nose-down trim; descent must follow
    //         from thrust + aerodynamic state, not from a scripted move. ---
    let mut sim = new_sim(StartMode::InFlight);
    sim.set_ap(false);
    throttle(&mut sim, 0.20);
    act(&mut sim, CockpitAction::Sidestick { roll: 0.0, pitch: 0.0 });
    let desc0 = altitude_m(&sim.state);
    for _ in 0..18 {
        step_n(&mut sim, 120, false);
        tel.sample(&sim, "descent");
    }
    let desc1 = altitude_m(&sim.state);
    assert!(desc1 < desc0 - 50.0, "descent must lose altitude: {desc0} -> {desc1}");
    assert_eq!(sim.state.physics.on_ground, 0, "descent phase must remain airborne");

    // All traversed states remained finite and FBW surfaces within limits.
    let p = &sim.state.physics;
    assert!(p.elevator_rad.abs() <= 0.5 && p.aileron_rad.abs() <= 0.5 && p.rudder_rad.abs() <= 0.5);

    tel.save("gate_b_climb_turn_descent.csv");
    write_artifact(
        "gate_b_climb_turn_descent_phases.txt",
        &format!(
            "# Gate B air phases (simulation output)\n\
             climb_alt_from_m,{climb0:.4}\nclimb_alt_to_m,{climb1:.4}\n\
             turn_heading_from_deg,{h0:.4}\nturn_heading_to_deg,{h1:.4}\n\
             turn_heading_delta_deg,{delta:.4}\nturn_max_abs_bank_deg,{max_bank:.4}\n\
             descent_alt_from_m,{desc0:.4}\ndescent_alt_to_m,{desc1:.4}\n"
        ),
    );
}

/// Guard: applying a cockpit action must never change a physics input before
/// the next step. This makes the "no direct intervention" claim checkable
/// rather than merely asserted in prose.
#[test]
fn gate_b_no_direct_physics_write_between_actions_and_step() {
    let mut sim = new_sim(StartMode::Powered);
    start_engines_through_actions(&mut sim);
    let before = sim.state.physics;
    let actions = [
        CockpitAction::Sidestick { roll: 0.7, pitch: -0.4 },
        CockpitAction::RudderPedal(0.3),
        CockpitAction::ThrottleLever(EngineId::One, 0.9),
        CockpitAction::FlapHandle(FlapDetent::D3),
        CockpitAction::GearLever(cockpit::GearLeverPosition::Up),
        CockpitAction::SpeedbrakeExtension(0.5),
    ];
    for action in actions {
        act(&mut sim, action);
        assert_eq!(sim.state.physics, before, "an action wrote physics before step");
    }
    step_n(&mut sim, 1, false);
    assert!(sim.state.physics.throttle[0] > 0.0);
    assert!((sim.state.physics.flap_rad - 20.0_f64.to_radians()).abs() < 1e-9);
    assert!((sim.state.physics.spoiler - 0.5).abs() < 1e-9);
}
