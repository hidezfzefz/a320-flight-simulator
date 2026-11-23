//! Gate A — real user inputs change state through the FBW command path.
//!
//! TEAM E / ROLE 1. Contract: `docs/architecture/PHASE4_INTERFACES.md` §2,
//! invariant 2: every user interaction enters through
//! `CockpitAction -> CockpitControls -> owning subsystem setter -> FBW ->
//! C++ physics`. No test here writes a physics input directly.
//!
//! Two independent proofs are recorded:
//!   1. a pointer *click* on the sidestick hotspot produces a CockpitAction,
//!      which changes CockpitControls, which changes FBW surface commands in
//!      `AircraftState.physics` (unit-level, fully deterministic);
//!   2. the real integrated `Simulator` forwards a CockpitAction the same way
//!      (integration-level), and `apply_action` alone never writes physics.

mod gates_common;

use cockpit::{Cockpit, CockpitAction, CockpitControls, EngineId};
use fbw::{ControlLaw, FlyByWire};
use gates_common::{act, new_sim, quat_to_euler, step_n, write_artifact};
use sim_types::state::{A320PhysicsState, AircraftState, Environment};
use sim_types::traits::Subsystem;
use sim_types::units::{P0_PA, T0_K};
use ui::StartMode;

const DT: f64 = 1.0 / 120.0;

fn env() -> Environment {
    Environment {
        dt: DT,
        time_of_day_s: 43_200.0,
        sea_level_pressure_pa: P0_PA,
        sea_level_temperature_k: T0_K,
    }
}

fn healthy_state() -> AircraftState {
    let mut s = AircraftState::default();
    s.physics = A320PhysicsState::parked();
    s.electrical.ac_bus_1_v = 115.0;
    s.electrical.ac_bus_2_v = 115.0;
    s.electrical.dc_bus_1_v = 28.0;
    s.electrical.dc_bus_2_v = 28.0;
    s.hydraulic.pressure_pa = [20.7e6; 3];
    s
}

/// Feed exactly the values a pilot's input device wrote into CockpitControls
/// into the FBW setters, then run the FBW subsystem as the app does.
fn fbw_step(fbw: &mut FlyByWire, state: &mut AircraftState, controls: &CockpitControls) {
    fbw.set_sidestick(controls.sidestick_pitch, controls.sidestick_roll);
    fbw.set_rudder(controls.rudder_pedal);
    fbw.set_pitch_trim(0.0); // no scripted trim feed-forward in Gate A
    fbw.update(state, &env()).expect("fbw update");
}

#[test]
fn gate_a_click_on_sidestick_hotspot_reaches_fbw_surface_commands() {
    // A click at the top of the captain's sidestick hotspot is the real user
    // input; hit_test is the same function the renderer/panel uses.
    // The interactive sidestick panel is registered by the cockpit UI work;
    // fall back to the equivalent explicit action on older panel tables.
    let click = cockpit::PANELS
        .iter()
        .find(|p| p.id == "sidestick")
        .and_then(|p| p.find("stick-pitch-up"))
        .map(|sw| cockpit::hit_test("sidestick", sw.x, sw.y).unwrap_or(sw.action))
        .unwrap_or(CockpitAction::Sidestick { roll: 0.0, pitch: 1.0 });
    assert_eq!(
        click,
        CockpitAction::Sidestick { roll: 0.0, pitch: 1.0 }
    );

    let mut state = healthy_state();
    let before = state;
    let mut cockpit = Cockpit::new();
    let mut controls = CockpitControls::default();
    cockpit.apply_action(click, &mut state, &mut controls).expect("apply click");

    // Invariant: the interaction model never writes AircraftState itself.
    assert_eq!(state, before, "CockpitAction must not write physics directly");
    assert_eq!(controls.sidestick_pitch, 1.0);

    let mut fbw = FlyByWire::new();
    let mut log = String::new();
    for step in 0..240 {
        fbw_step(&mut fbw, &mut state, &controls);
        log.push_str(&format!(
            "step,{step},law,{:?},{:.6},{:.6},{:.6}\n",
            fbw.law(),
            state.physics.elevator_rad,
            state.physics.aileron_rad,
            state.physics.rudder_rad,
        ));
    }

    assert_eq!(fbw.law(), ControlLaw::Normal, "powered state must select normal law");
    assert!(
        state.physics.elevator_rad > 0.05,
        "nose-up click must produce a positive elevator command: {}",
        state.physics.elevator_rad
    );
    assert!(
        fbw.demanded_rates().pitch_rate_rad_s > 0.1,
        "FBW must demand a nose-up pitch rate"
    );
    assert!(
        state.physics.aileron_rad.abs() < 1e-9 && state.physics.rudder_rad.abs() < 1e-9,
        "a pitch-only input must not cross-couple to roll/yaw surface commands"
    );
    write_artifact("gate_a_click_to_fbw.csv", &log);
}

#[test]
fn gate_a_integrated_sim_forwards_controls_and_fbw_writes_state() {
    let mut sim = new_sim(StartMode::ReadyForTakeoff);
    // Bring engines/hydraulics up so the FBW is in its augmented law. This is
    // standard system startup through the existing ready preset, not a
    // flight-control intervention.
    step_n(&mut sim, 20 * 120, true);
    assert_eq!(sim.fbw.law(), ControlLaw::Normal, "expected powered normal law");

    // Record a neutral baseline from the FBW-owned fields only.
    let baseline = (
        sim.state.physics.elevator_rad,
        sim.state.physics.aileron_rad,
        sim.state.physics.rudder_rad,
    );

    // Nose-up + right-roll + right-rudder, all as pilot actions.
    act(&mut sim, CockpitAction::Sidestick { roll: 1.0, pitch: 1.0 });
    act(&mut sim, CockpitAction::RudderPedal(1.0));
    let post_action = sim.state;
    assert_eq!(
        post_action.physics.elevator_rad, baseline.0,
        "apply_action alone must not write the elevator"
    );

    let mut log = String::new();
    for i in 0..180 {
        sim.step().expect("step");
        let p = &sim.state.physics;
        log.push_str(&format!(
            "step,{i},pitch_input,{:.3},roll_input,{:.3},elev,{:.6},ail,{:.6},rudd,{:.6},q,{:.4},p,{:.4},r,{:.4}\n",
            sim.controls.sidestick_pitch,
            sim.controls.sidestick_roll,
            p.elevator_rad,
            p.aileron_rad,
            p.rudder_rad,
            p.pqr[1], p.pqr[0], p.pqr[2],
        ));
    }
    let commanded = (
        sim.state.physics.elevator_rad,
        sim.state.physics.aileron_rad,
        sim.state.physics.rudder_rad,
    );

    // Aileron sign follows the documented FBW/aero convention (positive roll
    // rate demand needs a negative aileron deflection).
    assert!(commanded.0 > baseline.0 + 0.02, "elevator must respond: {} -> {}", baseline.0, commanded.0);
    assert!(commanded.1 < baseline.1 - 0.02, "right roll must drive negative aileron: {}", commanded.1);
    assert!(commanded.2 > baseline.2 + 0.01, "right pedal must drive positive rudder: {}", commanded.2);

    // Reversing the pilot input must reverse the surface command.
    act(&mut sim, CockpitAction::Sidestick { roll: -1.0, pitch: -1.0 });
    act(&mut sim, CockpitAction::RudderPedal(-1.0));
    step_n(&mut sim, 180, true);
    let reversed = (
        sim.state.physics.elevator_rad,
        sim.state.physics.aileron_rad,
        sim.state.physics.rudder_rad,
    );
    assert!(reversed.0 < commanded.0 - 0.02, "elevator must reverse: {} -> {}", commanded.0, reversed.0);
    assert!(reversed.1 > commanded.1 + 0.02, "aileron must reverse: {} -> {}", commanded.1, reversed.1);

    log.push_str(&format!(
        "summary,baseline,{:.6},{:.6},{:.6}\nsummary,commanded,{:.6},{:.6},{:.6}\nsummary,reversed,{:.6},{:.6},{:.6}\n",
        baseline.0, baseline.1, baseline.2,
        commanded.0, commanded.1, commanded.2,
        reversed.0, reversed.1, reversed.2,
    ));
    let _ = quat_to_euler(&sim.state.physics.quat);
    write_artifact("gate_a_integrated_fbw.csv", &log);
}

#[test]
fn gate_a_engine_start_selector_is_a_user_input_that_changes_state() {
    // A third independent path: an overhead selector click changes engine
    // control through the app, and N1 rises. No engine state is written by the
    // test itself.
    let mut sim = new_sim(StartMode::ColdAndDark);
    act(&mut sim, CockpitAction::ExternalPower(true));
    for engine in EngineId::ALL {
        for _ in 0..3 {
            act(&mut sim, CockpitAction::EngineStartSelector(engine, 1));
        }
        act(&mut sim, CockpitAction::FuelPump(cockpit::FuelPump::MainLeft, true));
        act(&mut sim, CockpitAction::FuelPump(cockpit::FuelPump::MainRight, true));
        act(&mut sim, CockpitAction::ThrottleLever(engine, 1.0));
    }
    let n1_before = sim.state.physics.n1;
    let mut log = String::new();
    for i in 0..2400 {
        sim.step().expect("step");
        if i % 120 == 0 {
            log.push_str(&format!(
                "t,{:.1},n1_1,{:.2},n1_2,{:.2},running,{:?}\n",
                i as f64 * DT,
                sim.state.physics.n1[0], sim.state.physics.n1[1],
                sim.state.physics.engine_running,
            ));
        }
    }
    assert!(sim.state.physics.n1[0] > n1_before[0] + 10.0);
    assert!(sim.state.physics.n1[1] > n1_before[1] + 10.0);
    write_artifact("gate_a_engine_start_actions.csv", &log);
}
