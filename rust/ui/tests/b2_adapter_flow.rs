//! Full-lifecycle tests for the GUI-facing B2 adapter (`ui::AppFlow`).
//!
//! The principal drives these exact public methods from the GUI: build a setup,
//! take the owned result from `validated_setup()`, hand it to
//! `Simulator::configure`, then report pause/debrief through the same object.
//! These tests cover what the per-step tests do not: **two complete flight
//! cycles on one adapter**, that `validated_setup()` is a pure read at every
//! stage, and that every pause/debrief guard leaves state untouched when it
//! rejects a call made out of context.
//!
//! Run with `cargo test -p ui`.

use sim_types::SimError;
use ui::{AppFlow, FlightSetup, Screen, StartMode, TimeOfDay, WeatherPreset};

/// Same call shape as the principal's `Simulator::configure(ui::FlightSetup)`.
/// `ui` cannot depend on `a320-sim` without a dependency cycle, so the value
/// type and validation are mirrored here.
fn configure_like_simulator(setup: FlightSetup) -> Result<FlightSetup, SimError> {
    setup.validate()?;
    Ok(setup)
}

/// Configure a non-default setup through the guided public steps.
fn configure_flow(flow: &mut AppFlow) -> FlightSetup {
    flow.navigate(Screen::AircraftSelection).unwrap();
    flow.select_a320().unwrap();
    flow.navigate(Screen::FlightSetup).unwrap();
    flow.select_airport("EGLL").unwrap();
    flow.select_runway("27R").unwrap();
    flow.configure_weather(WeatherPreset::Rain).unwrap();
    flow.configure_time(TimeOfDay::Dawn).unwrap();
    flow.configure_start_mode(StartMode::ReadyForTakeoff).unwrap();
    flow.configure_speed(1.25).unwrap();
    flow.validated_setup().unwrap()
}

#[test]
fn gui_adapter_drives_two_complete_flight_cycles() {
    let mut flow = AppFlow::new();

    // --- Cycle 1: fully configured flight ---------------------------------
    let setup = configure_flow(&mut flow);
    assert_eq!(configure_like_simulator(setup.clone()).unwrap(), setup);
    flow.enter_cockpit().unwrap();
    assert_eq!(flow.screen(), Screen::Simulation);
    assert!(flow.is_launched());

    // The result the principal applies is stable across every in-flight state.
    assert_eq!(flow.validated_setup().unwrap(), setup);
    flow.pause().unwrap();
    assert_eq!(flow.screen(), Screen::PauseMenu);
    assert_eq!(flow.validated_setup().unwrap(), setup);
    flow.resume().unwrap();
    assert_eq!(flow.screen(), Screen::Simulation);
    assert_eq!(flow.validated_setup().unwrap(), setup);
    flow.debrief().unwrap();
    assert_eq!(flow.screen(), Screen::Debriefing);
    assert_eq!(flow.validated_setup().unwrap(), setup);

    // Restart from debriefing returns to a flying state with the same setup.
    flow.restart_flight().unwrap();
    assert_eq!(flow.screen(), Screen::Simulation);
    assert_eq!(flow.validated_setup().unwrap(), setup);
    flow.pause().unwrap();
    flow.exit_to_menu().unwrap();
    assert_eq!(flow.screen(), Screen::MainMenu);
    assert!(!flow.is_launched());

    // --- Cycle 2: a fresh default launch on the same adapter ---------------
    flow.launch_default().unwrap();
    assert_eq!(flow.screen(), Screen::Simulation);
    let default_setup = flow.validated_setup().unwrap();
    assert_eq!(default_setup.airport_icao, "KSFO");
    assert_eq!(default_setup.runway_id, "28R");
    assert_eq!(default_setup.start_mode, StartMode::ColdAndDark);
    assert_ne!(default_setup, setup, "cycle 2 must not leak cycle 1 settings");
    assert_eq!(configure_like_simulator(default_setup.clone()).unwrap(), default_setup);

    flow.pause().unwrap();
    assert_eq!(flow.screen(), Screen::PauseMenu);
    flow.exit_to_menu().unwrap();
    assert_eq!(flow.screen(), Screen::MainMenu);
}

#[test]
fn validated_setup_is_a_pure_read_in_valid_and_invalid_states() {
    let mut flow = AppFlow::new();
    // Incomplete form: repeated reads all fail and change nothing.
    let before = flow.clone();
    for _ in 0..3 {
        assert!(matches!(
            flow.validated_setup(),
            Err(SimError::InvalidConfiguration(_))
        ));
    }
    assert_eq!(flow, before);

    let setup = configure_flow(&mut flow);
    let state = flow.state().clone();
    for _ in 0..3 {
        assert_eq!(flow.validated_setup().unwrap(), setup);
        assert_eq!(flow.state(), &state, "validated_setup mutated the flow");
    }

    // Corrupting a public field is caught on every read, still without
    // mutating the flow, and the cockpit gate agrees.
    flow.state_mut().flight_setup_mut().airport_icao = "BAD!".to_string();
    let corrupted = flow.state().clone();
    assert!(flow.validated_setup().is_err());
    assert!(flow.enter_cockpit().is_err());
    assert_eq!(flow.state(), &corrupted);
    assert_eq!(flow.screen(), Screen::FlightSetup);
}

#[test]
fn pause_debrief_guards_reject_calls_made_out_of_context() {
    let mut flow = AppFlow::new();
    let before = flow.clone();

    // Nothing may be paused/resumed/debriefed/restarted before launch.
    assert!(flow.pause().is_err());
    assert!(flow.resume().is_err());
    assert!(flow.debrief().is_err());
    assert!(flow.restart_flight().is_err());
    assert!(flow.exit_to_menu().is_err());
    assert_eq!(flow, before);

    configure_flow(&mut flow);
    flow.enter_cockpit().unwrap();
    let flying = flow.clone();
    assert!(flow.resume().is_err(), "resume only from PauseMenu");
    assert!(flow.restart_flight().is_err(), "restart only from Debriefing");
    assert!(flow.exit_to_menu().is_err(), "exit only from PauseMenu");
    assert_eq!(flow, flying);

    flow.pause().unwrap();
    let paused = flow.clone();
    assert!(flow.pause().is_err(), "cannot pause twice");
    assert!(flow.debrief().is_err(), "debrief is from Simulation, not PauseMenu");
    assert!(flow.restart_flight().is_err());
    assert_eq!(flow, paused);

    flow.resume().unwrap();
    flow.debrief().unwrap();
    let debriefed = flow.clone();
    assert!(flow.pause().is_err());
    assert!(flow.debrief().is_err(), "cannot debrief twice");
    assert!(flow.exit_to_menu().is_err(), "exit is from PauseMenu, not Debriefing");
    assert_eq!(flow, debriefed);

    flow.restart_flight().unwrap();
    assert_eq!(flow.screen(), Screen::Simulation);
}
