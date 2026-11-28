//! Public-API tests for the stable B2 entry point `ui::AppFlow`.
//!
//! These tests exercise the exact path the principal will use from the GUI:
//! menu → aircraft → airport/runway → conditions → cockpit, then hand the
//! resulting `FlightSetup` to a function with the same signature as
//! `Simulator::configure`. Run with `cargo test -p ui`.

use sim_types::SimError;
use ui::{
    render_menu, AppFlow, FlightSetup, Screen, StartMode, TimeOfDay, UiState, WeatherPreset,
};

/// Stand-in for the principal's `Simulator::configure(ui::FlightSetup)`: the
/// `ui` crate cannot depend on `a320-sim` (that would be a dependency cycle),
/// but the value type and call shape are identical.
fn configure_like_simulator(setup: FlightSetup) -> Result<FlightSetup, SimError> {
    setup.validate()?;
    Ok(setup)
}

#[test]
fn full_menu_to_flight_transition_yields_a_configure_ready_setup() {
    let mut flow = AppFlow::new();
    assert_eq!(flow.screen(), Screen::MainMenu);
    assert!(!flow.is_launched());
    assert!(render_menu(flow.state()).contains("Main Menu"));

    // 1. Aircraft selection: only the clearly labelled A320 is accepted.
    flow.navigate(Screen::AircraftSelection).unwrap();
    assert!(flow.select_a320().is_ok());
    assert_eq!(flow.selected_aircraft_id().map(|id| id.as_str()), Some("A320"));

    // 2. Airport / runway: the runway must belong to the airport.
    flow.navigate(Screen::FlightSetup).unwrap();
    flow.select_airport("KJFK").unwrap();
    assert_eq!(flow.setup().airport_icao, "KJFK");
    assert_eq!(flow.setup().runway_id, "04L"); // first entry of KJFK
    assert!(flow.select_runway("28R").is_err());
    flow.select_runway("31L").unwrap();

    // 3. Weather / time / start mode / speed.
    flow.configure_weather(WeatherPreset::Thunderstorm).unwrap();
    flow.configure_time(TimeOfDay::Night).unwrap();
    flow.configure_start_mode(StartMode::Powered).unwrap();
    flow.configure_speed(2.5).unwrap();

    // 4. The result is fully validated before it leaves the flow.
    let setup = flow.validated_setup().unwrap();
    assert_eq!(setup.airport_icao, "KJFK");
    assert_eq!(setup.runway_id, "31L");
    assert_eq!(setup.weather, WeatherPreset::Thunderstorm);
    assert_eq!(setup.time_of_day, TimeOfDay::Night);
    assert_eq!(setup.start_mode, StartMode::Powered);
    assert_eq!(setup.sim_speed_factor, 2.5);
    assert_eq!(configure_like_simulator(setup.clone()).unwrap(), setup);

    // 5. Enter the cockpit: the same setup is still what the flow reports.
    flow.enter_cockpit().unwrap();
    assert_eq!(flow.screen(), Screen::Simulation);
    assert!(flow.is_launched());
    assert_eq!(flow.setup(), &setup);
    assert_eq!(flow.into_setup().unwrap(), setup);
}

#[test]
fn pause_and_debrief_are_real_flow_states() {
    let mut flow = AppFlow::new();
    flow.launch_default().unwrap();
    assert_eq!(flow.screen(), Screen::Simulation);

    // The simulation screen cannot jump straight back to the menu; it must
    // pass through the pause menu.
    assert!(flow.navigate(Screen::MainMenu).is_err());
    flow.pause().unwrap();
    assert_eq!(flow.screen(), Screen::PauseMenu);
    assert!(render_menu(flow.state()).contains("Pause Menu"));
    flow.resume().unwrap();
    assert_eq!(flow.screen(), Screen::Simulation);

    flow.debrief().unwrap();
    assert_eq!(flow.screen(), Screen::Debriefing);
    assert!(render_menu(flow.state()).contains("Debriefing"));
    flow.restart_flight().unwrap();
    assert_eq!(flow.screen(), Screen::Simulation);
    assert_eq!(flow.validated_setup().unwrap().start_mode, StartMode::ColdAndDark);

    flow.pause().unwrap();
    flow.exit_to_menu().unwrap();
    assert_eq!(flow.screen(), Screen::MainMenu);
    assert!(!flow.is_launched());
}

#[test]
fn invalid_transitions_and_setups_are_rejected_without_side_effects() {
    let mut flow = AppFlow::new();
    let before = flow.clone();
    assert!(matches!(
        flow.navigate(Screen::Simulation),
        Err(SimError::InvalidConfiguration(_))
    ));
    assert_eq!(flow, before);
    assert!(flow.validated_setup().is_err());

    flow.navigate(Screen::AircraftSelection).unwrap();
    flow.select_a320().unwrap();
    flow.navigate(Screen::FlightSetup).unwrap();
    // Corrupting public fields must not let a bad result escape.
    flow.state_mut().flight_setup_mut().airport_icao = "BAD".to_string();
    assert!(flow.validated_setup().is_err());
    assert!(flow.enter_cockpit().is_err());
    assert_eq!(flow.screen(), Screen::FlightSetup);

    flow.state_mut().flight_setup_mut().airport_icao = "LFPG".to_string();
    flow.state_mut().flight_setup_mut().runway_id = "28R".to_string(); // at KSFO
    assert!(flow.validated_setup().is_err());
    flow.select_runway("08L").unwrap();
    assert!(flow.validated_setup().is_ok());
    flow.enter_cockpit().unwrap();
}

#[test]
fn app_flow_and_raw_uistate_reach_the_same_setup() {
    let mut flow = AppFlow::new();
    flow.launch_default().unwrap();

    let mut raw = UiState::new();
    raw.launch_default().unwrap();

    assert_eq!(flow.state(), &raw);
    assert_eq!(flow.setup(), raw.flight_setup());
    assert_eq!(flow.validated_setup().unwrap(), raw.flight_setup().clone());
}
