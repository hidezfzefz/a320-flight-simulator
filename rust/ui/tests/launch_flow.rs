//! Public-API tests for the guided launch flow. Run with `cargo test -p ui`.

use sim_types::SimError;
use ui::{
    aircraft_by_id, is_supported, render_menu, runway_by_id, AircraftId, FlightSetup, Screen,
    StartMode, TimeOfDay, UiState, WeatherPreset, AIRCRAFT_CATALOG, AIRPORTS,
};

#[test]
fn aircraft_selection_is_a320_only_and_clearly_labelled() {
    assert_eq!(AIRCRAFT_CATALOG.len(), 1);
    assert_eq!(AIRCRAFT_CATALOG[0].id, AircraftId::A320);
    assert!(AIRCRAFT_CATALOG[0].label.contains("Airbus A320"));
    assert!(aircraft_by_id("a320").is_some());
    assert!(!is_supported("B738"));

    let mut state = UiState::new();
    state.navigate(Screen::AircraftSelection).unwrap();
    assert!(matches!(
        state.select_aircraft("B738"),
        Err(SimError::InvalidConfiguration(_))
    ));
    assert_eq!(state.selected_aircraft(), None);
    state.select_a320().unwrap();
    assert_eq!(state.selected_aircraft(), Some("A320"));
    assert_eq!(state.selected_aircraft_id(), Some(AircraftId::A320));
}

#[test]
fn full_launch_flow_reaches_the_cockpit_and_pause_debrief() {
    let mut state = UiState::new();
    assert_eq!(state.screen(), Screen::MainMenu);
    state.launch_default().unwrap();
    assert_eq!(state.screen(), Screen::Simulation);
    assert_eq!(state.flight_setup().airport_icao, "KSFO");
    assert_eq!(state.flight_setup().runway_id, "28R");
    assert_eq!(state.flight_setup().start_mode, StartMode::ColdAndDark);

    state.pause().unwrap();
    assert_eq!(state.screen(), Screen::PauseMenu);
    state.resume().unwrap();
    assert_eq!(state.screen(), Screen::Simulation);
    state.debrief().unwrap();
    assert_eq!(state.screen(), Screen::Debriefing);
    state.restart_flight().unwrap();
    assert_eq!(state.screen(), Screen::Simulation);
}

#[test]
fn every_flow_step_validates_before_mutating() {
    let mut state = UiState::new();
    assert!(state.select_a320().is_err());
    assert!(state.enter_cockpit().is_err());

    state.navigate(Screen::AircraftSelection).unwrap();
    // Cannot skip airport/runway setup by jumping to the cockpit.
    state.navigate(Screen::FlightSetup).unwrap();
    assert!(state.enter_cockpit().is_err(), "A320 not selected yet");
    state.back().unwrap();
    state.select_a320().unwrap();
    state.navigate(Screen::FlightSetup).unwrap();

    let before = state.clone();
    assert!(state.select_airport("ZZZZ").is_err());
    assert_eq!(state, before);
    assert!(state.select_airport("LFPG").is_ok());
    // A runway from another airport must be rejected.
    assert!(state.select_runway("28R").is_err());
    assert_eq!(state.flight_setup().runway_id, "08L");
    assert!(state.select_runway("26R").is_ok());
    assert!(state.enter_cockpit().is_ok());
    assert_eq!(state.screen(), Screen::Simulation);
}

#[test]
fn conditions_are_recorded_in_the_validated_setup() {
    let mut state = UiState::new();
    state.navigate(Screen::AircraftSelection).unwrap();
    state.select_a320().unwrap();
    state.navigate(Screen::FlightSetup).unwrap();
    state.select_airport("KJFK").unwrap();
    state.select_runway("31L").unwrap();
    state.configure_weather(WeatherPreset::Rain).unwrap();
    state.configure_time(TimeOfDay::Night).unwrap();
    state.configure_start_mode(StartMode::ReadyForTakeoff).unwrap();
    state.configure_speed(2.0).unwrap();

    let setup = state.flight_setup();
    assert_eq!(setup.weather, WeatherPreset::Rain);
    assert_eq!(setup.time_of_day, TimeOfDay::Night);
    assert_eq!(setup.start_mode, StartMode::ReadyForTakeoff);
    assert_eq!(setup.sim_speed_factor, 2.0);
    assert!(setup.validate().is_ok());
    state.enter_cockpit().unwrap();
}

#[test]
fn catalogue_and_menu_expose_the_choices() {
    assert_eq!(AIRPORTS.len(), 5);
    let ksfo = AIRPORTS.iter().find(|a| a.icao == "KSFO").unwrap();
    assert_eq!(runway_by_id(ksfo, "28r").unwrap().id, "28R");
    assert!(!runway_by_id(ksfo, "08L").is_some());

    let mut selection = UiState::new();
    selection.navigate(Screen::AircraftSelection).unwrap();
    let text = render_menu(&selection);
    assert!(text.contains("Supported aircraft (only one):"));
    assert!(text.contains("Airbus A320 (CFM56-5B)"));

    let mut setup = UiState::new();
    setup.navigate(Screen::AircraftSelection).unwrap();
    setup.select_a320().unwrap();
    setup.navigate(Screen::FlightSetup).unwrap();
    let text = render_menu(&setup);
    assert!(text.contains("Airports available (demonstration catalogue):"));
    assert!(text.contains("KSFO"));
    assert!(text.contains("28R"));
    assert!(text.contains("Airbus A320 (CFM56-5B)"));
    assert_ne!(setup, UiState::new());
}

#[test]
fn a320_selection_does_not_mutate_aircraft_state() {
    use sim_types::{AircraftState, Environment, Subsystem};
    let mut ui = ui::Ui::new();
    let before = AircraftState::default();
    let mut state = before;
    let env = Environment {
        dt: 1.0 / 120.0,
        time_of_day_s: 0.0,
        sea_level_pressure_pa: 101_325.0,
        sea_level_temperature_k: 288.15,
    };
    ui.state_mut().launch_default().unwrap();
    assert!(ui.update(&mut state, &env).is_ok());
    assert_eq!(state, before);
    let _ = FlightSetup::new();
}
