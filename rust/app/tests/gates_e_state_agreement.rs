//! Gate E — cockpit, aircraft systems and renderer agree on shared state.
//!
//! TEAM E / ROLE 1. All three consumers must derive their values from the one
//! `AircraftState` snapshot (INTERFACES.md §5-6, PHASE4_INTERFACES.md §2):
//!   * cockpit actions must land in the subsystem fields they own;
//!   * `instruments::compute_instruments` must report those same fields;
//!   * `FrameData`/`SoftwareRenderer` must display the same snapshot without
//!     mutating it.

mod gates_common;

use cockpit::{CockpitAction, FlapDetent, GearLeverPosition};
use gates_common::{act, new_sim, step_n, write_artifact};
use instruments::{compute_instruments, render_pfd_ascii};
use rendering::{CameraMode, FrameData, Renderer, SoftwareRenderer};
use sim_types::units::{DEG_TO_RAD, M_S_TO_KT};
use ui::StartMode;

#[test]
fn gate_e_cockpit_actions_land_in_the_fields_their_systems_own() {
    let mut sim = new_sim(StartMode::Powered);
    let mut log = String::new();

    // FCU / overhead switch -> electrical state.
    act(&mut sim, CockpitAction::ExternalPower(true));
    step_n(&mut sim, 240, true);
    assert!(sim.state.electrical.external_power, "external power switch");

    // Flap handle -> physics flap deflection (15 deg at D2, see simulation.rs).
    act(&mut sim, CockpitAction::FlapHandle(FlapDetent::D2));
    step_n(&mut sim, 2, true);
    assert!(
        (sim.state.physics.flap_rad - 15.0 * DEG_TO_RAD).abs() < 1e-9,
        "flap handle D2 vs physics.flap_rad: {}",
        sim.state.physics.flap_rad
    );

    // Speedbrake handle -> physics spoiler command.
    act(&mut sim, CockpitAction::SpeedbrakeExtension(0.6));
    step_n(&mut sim, 2, true);
    assert!((sim.state.physics.spoiler - 0.6).abs() < 1e-9);

    // Toe brakes -> hydraulics-owned brake state -> physics input.
    act(&mut sim, CockpitAction::BrakePedals { left: 0.8, right: 0.4 });
    step_n(&mut sim, 2, true);
    assert!(sim.state.gear.brakes[0] > 0.0, "hydraulic brake state must follow pedal");
    assert!(sim.state.physics.brake[0] > 0.0, "brake input must reach the physics buffer");

    // Gear lever Up then Down -> gear position follows in the commanded
    // direction (retraction/extension is a physical ~8 s transit).
    act(&mut sim, CockpitAction::GearLever(GearLeverPosition::Up));
    let gear_before = sim.state.gear.position;
    step_n(&mut sim, 12 * 120, true);
    let gear_up = sim.state.gear.position;
    assert!(gear_up < gear_before - 0.5, "gear must retract: {gear_before} -> {gear_up}");
    act(&mut sim, CockpitAction::GearLever(GearLeverPosition::Down));
    step_n(&mut sim, 12 * 120, true);
    let gear_down = sim.state.gear.position;
    assert!(gear_down > gear_up + 0.5, "gear must extend: {gear_up} -> {gear_down}");

    log.push_str(&format!(
        "field,expected,actual\n\
         electrical.external_power,true,{}\n\
         physics.flap_rad,{:.6},{:.6}\n\
         physics.spoiler,0.600000,{:.6}\n\
         gear.brakes[0],>0,{:.6}\n\
         physics.brake[0],>0,{:.6}\n\
         gear.position_up,<{}, {:.6}\n\
         gear.position_down,>{}, {:.6}\n",
        sim.state.electrical.external_power,
        15.0 * DEG_TO_RAD, sim.state.physics.flap_rad,
        sim.state.physics.spoiler,
        sim.state.gear.brakes[0],
        sim.state.physics.brake[0],
        gear_before, gear_up,
        gear_up, gear_down,
    ));
    write_artifact("gate_e_cockpit_systems.csv", &log);
}

#[test]
fn gate_e_instruments_and_renderer_report_the_same_shared_snapshot() {
    let mut sim = new_sim(StartMode::InFlight);
    sim.set_ap(false); // avoid the experimental AP; no input intervention here
    step_n(&mut sim, 600, true);

    let state = sim.state;
    let data = compute_instruments(&state);
    let hud_text = render_pfd_ascii(&data);

    // Instrument values must trace to the single state snapshot.
    assert!((data.airspeed.eas_kt - state.physics.eas_m_s * M_S_TO_KT).abs() < 1e-6);
    assert!((data.altitude.geometric_altitude_m - state.physics.altitude_m()).abs() < 1e-9);
    assert!((data.attitude.heading_true_deg - state.nav.heading_true_deg).abs() < 1e-9);
    assert!((data.engines[0].n1_percent - state.engines[0].n1).abs() < 1e-9);
    assert!((data.engines[0].n1_percent - state.physics.n1[0]).abs() < 1e-9);
    assert!((data.fuel.total_kg - state.fuel.total_kg).abs() < 1e-9);
    assert!((data.hydraulic.green_pa - state.hydraulic.pressure_pa[0]).abs() < 1e-9);
    assert_eq!(data.gear.position, state.gear.position);
    assert_eq!(data.fma.autopilot_engaged, state.autoflight.engaged);
    assert_eq!(data.electrical.external_power, state.electrical.external_power);

    // Renderer consumes the same snapshot and the same instrument string.
    let frame = FrameData {
        camera_mode: CameraMode::Cockpit,
        state,
        hud: &hud_text,
        debug_overlay: true,
    };
    let mut renderer = SoftwareRenderer::new();
    renderer.resize(200, 32);
    let rendered = renderer.render_to_string(&frame);
    assert_eq!(Renderer::present(&mut renderer, &frame), Ok(()));
    assert_eq!(renderer.buffer(), rendered);
    assert!(!rendered.is_empty());
    assert!(rendered.contains("A320 SOFTWARE HUD"), "renderer produced no scene");

    // The numbers present in instruments must be the numbers on screen.
    let alt_m = state.physics.altitude_m();
    assert!(rendered.contains(&format!("{alt_m:.0}")), "altitude missing from frame");
    let ias = state.physics.eas_m_s * M_S_TO_KT;
    assert!(rendered.contains(&format!("{ias:.0}")), "IAS missing from frame");
    assert!(rendered.contains(&format!("{:.0}", state.nav.heading_true_deg.rem_euclid(360.0))));
    for line in hud_text.lines() {
        assert!(rendered.contains(line), "instrument line not rendered verbatim: {line}");
    }

    // Rendering is read-only: the shared state must be byte-identical after
    // present, and two frames from the same snapshot must be identical.
    assert_eq!(state, sim.state, "renderer mutated shared state");
    let again = renderer.render_to_string(&frame);
    assert_eq!(again, rendered, "renderer is not deterministic for a fixed snapshot");

    let mut artifact = String::new();
    artifact.push_str(&format!(
        "# Gate E snapshot agreement (simulation output, not flight-test data)\n\
         t_s,{:.6}\nias_kt,{:.6}\nalt_m,{:.6}\nheading_deg,{:.6}\n\
         n1_1,{:.6}\nfuel_total_kg,{:.6}\nhyd_green_pa,{:.6}\n\
         gear_position,{:.6}\nap_engaged,{}\nexternal_power,{}\n\
         renderer_bytes,{}\ninstrument_lines,{}\n",
        state.t, data.airspeed.ias_kt, data.altitude.geometric_altitude_m,
        data.attitude.heading_true_deg, data.engines[0].n1_percent,
        data.fuel.total_kg, data.hydraulic.green_pa, data.gear.position,
        data.fma.autopilot_engaged, data.electrical.external_power,
        rendered.len(), hud_text.lines().count(),
    ));
    artifact.push_str("--- rendered frame ---\n");
    artifact.push_str(&rendered);
    write_artifact("gate_e_state_agreement.txt", &artifact);
}

#[test]
fn gate_e_changing_state_changes_every_consumer_consistently() {
    // Two snapshots from the same run must produce different, but mutually
    // consistent, instrument + renderer output. This catches stale caches in
    // any one consumer.
    let mut sim = new_sim(StartMode::ReadyForTakeoff);
    step_n(&mut sim, 16 * 120, true); // start engines, stay on the ground
    let before = sim.state;
    let before_data = compute_instruments(&before);
    let before_text = render_pfd_ascii(&before_data);
    let frame_before = FrameData {
        camera_mode: CameraMode::External,
        state: before,
        hud: &before_text,
        debug_overlay: false,
    };
    let before_frame = SoftwareRenderer::new().render_to_string(&frame_before);

    for engine in cockpit::EngineId::ALL {
        act(&mut sim, CockpitAction::ThrottleLever(engine, 1.0));
    }
    act(&mut sim, CockpitAction::ParkingBrake(false));
    step_n(&mut sim, 20 * 120, true);
    let after = sim.state;
    let after_data = compute_instruments(&after);
    let after_text = render_pfd_ascii(&after_data);
    let frame_after = FrameData {
        camera_mode: CameraMode::External,
        state: after,
        hud: &after_text,
        debug_overlay: false,
    };
    let after_frame = SoftwareRenderer::new().render_to_string(&frame_after);

    assert!(after_data.engines[0].n1_percent > before_data.engines[0].n1_percent + 5.0);
    assert!(
        after_data.engines[0].n1_percent > before_data.engines[0].n1_percent + 2.0,
        "N1 must rise with throttle: {} -> {}",
        before_data.engines[0].n1_percent, after_data.engines[0].n1_percent
    );
    assert!((after_data.airspeed.ground_speed_kt - after.nav.ground_speed_kt).abs() < 1e-9);
    assert_ne!(before_frame, after_frame, "renderer must reflect changed state");
    assert!((after_data.engines[0].n1_percent - after.physics.n1[0]).abs() < 1e-9);
    assert!((before_data.engines[0].n1_percent - before.physics.n1[0]).abs() < 1e-9);

    write_artifact(
        "gate_e_state_change_consistency.csv",
        &format!(
            "snapshot,n1_1,ground_speed_kt,ias_kt,renderer_bytes\n\
             before,{:.6},{:.6},{:.6},{}\n\
             after,{:.6},{:.6},{:.6},{}\n",
            before_data.engines[0].n1_percent, before_data.airspeed.ground_speed_kt,
            before_data.airspeed.ias_kt, before_frame.len(),
            after_data.engines[0].n1_percent, after_data.airspeed.ground_speed_kt,
            after_data.airspeed.ias_kt, after_frame.len(),
        ),
    );
}
