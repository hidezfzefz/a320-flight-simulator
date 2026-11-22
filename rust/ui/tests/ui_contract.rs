//! Public-API contract tests for the `ui` crate. Run with `cargo test -p ui`.

use sim_types::{AircraftState, Environment, SimError, Subsystem};
use ui::{
    allowed_transitions, can_transition, module_name, render_menu, ControlSettings, FlightSetup,
    GraphicsSettings, RenderQuality, Screen, Settings, StartMode, TimeOfDay, Ui, UiState,
    WeatherPreset, MAX_HISTORY, SETTINGS_SCHEMA_VERSION,
};

fn expected_transition(from: Screen, to: Screen) -> bool {
    if from == to {
        return true;
    }
    match (from, to) {
        (Screen::MainMenu, Screen::AircraftSelection)
        | (Screen::MainMenu, Screen::ControlConfiguration)
        | (Screen::MainMenu, Screen::GraphicsSettings)
        | (Screen::AircraftSelection, Screen::MainMenu)
        | (Screen::AircraftSelection, Screen::FlightSetup)
        | (Screen::FlightSetup, Screen::AircraftSelection)
        | (Screen::FlightSetup, Screen::Simulation)
        | (Screen::ControlConfiguration, Screen::MainMenu)
        | (Screen::GraphicsSettings, Screen::MainMenu)
        | (Screen::Simulation, Screen::PauseMenu)
        | (Screen::Simulation, Screen::Debriefing)
        | (Screen::PauseMenu, Screen::Simulation)
        | (Screen::PauseMenu, Screen::MainMenu)
        | (Screen::Debriefing, Screen::MainMenu)
        | (Screen::Debriefing, Screen::FlightSetup) => true,
        _ => false,
    }
}

/// Reach every screen through a legal path so `navigate` can be tested from it.
fn state_at(screen: Screen) -> UiState {
    let mut state = UiState::new();
    match screen {
        Screen::MainMenu => {}
        Screen::AircraftSelection => {
            state.navigate(Screen::AircraftSelection).unwrap();
        }
        Screen::FlightSetup => {
            state.navigate(Screen::AircraftSelection).unwrap();
            state.navigate(Screen::FlightSetup).unwrap();
        }
        Screen::ControlConfiguration => {
            state.navigate(Screen::ControlConfiguration).unwrap();
        }
        Screen::GraphicsSettings => {
            state.navigate(Screen::GraphicsSettings).unwrap();
        }
        Screen::Simulation => {
            state.navigate(Screen::AircraftSelection).unwrap();
            state.navigate(Screen::FlightSetup).unwrap();
            state.navigate(Screen::Simulation).unwrap();
        }
        Screen::PauseMenu => {
            state.navigate(Screen::AircraftSelection).unwrap();
            state.navigate(Screen::FlightSetup).unwrap();
            state.navigate(Screen::Simulation).unwrap();
            state.navigate(Screen::PauseMenu).unwrap();
        }
        Screen::Debriefing => {
            state.navigate(Screen::AircraftSelection).unwrap();
            state.navigate(Screen::FlightSetup).unwrap();
            state.navigate(Screen::Simulation).unwrap();
            state.navigate(Screen::Debriefing).unwrap();
        }
    }
    assert_eq!(state.screen(), screen);
    state
}

#[test]
fn transition_table_matches_documented_matrix_exhaustively() {
    for from in Screen::ALL {
        assert_eq!(state_at(from).screen(), from);
        let allowed = allowed_transitions(from);
        for to in Screen::ALL {
            let expected = expected_transition(from, to);
            assert_eq!(can_transition(from, to), expected, "{:?} -> {:?}", from, to);
            assert_eq!(
                allowed.contains(&to) || from == to,
                expected,
                "allowed_transitions({:?}) disagrees for {:?}",
                from,
                to
            );

            let mut state = state_at(from);
            let history_before = state.history().to_vec();
            let result = state.navigate(to);
            if expected {
                assert!(result.is_ok(), "{:?} -> {:?} should be valid", from, to);
                assert_eq!(state.screen(), to);
                if from == to {
                    assert_eq!(state.history(), history_before.as_slice(), "self-transition changed history");
                }
            } else {
                assert!(result.is_err(), "{:?} -> {:?} should be invalid", from, to);
                assert!(matches!(result, Err(SimError::InvalidConfiguration(_))));
                assert_eq!(state.screen(), from, "failed navigation changed the screen");
                assert_eq!(state.history(), history_before.as_slice(), "failed navigation changed history");
            }
        }
    }
}

#[test]
fn history_back_and_bounds_are_deterministic() {
    let mut state = UiState::new();
    assert!(matches!(state.back(), Err(SimError::InvalidConfiguration(_))));
    for _ in 0..MAX_HISTORY + 3 {
        state.navigate(Screen::AircraftSelection).unwrap();
        state.navigate(Screen::MainMenu).unwrap();
    }
    assert_eq!(state.history().len(), MAX_HISTORY);
    for expected in (0..MAX_HISTORY).rev() {
        state.back().unwrap();
        assert_eq!(state.history().len(), expected);
    }
    assert_eq!(state.screen(), Screen::MainMenu);
}

#[test]
fn invalid_flight_setup_blocks_simulation_transition() {
    let mut state = state_at(Screen::FlightSetup);
    state.flight_setup_mut().airport_icao = "LFP".to_string();
    assert!(state.navigate(Screen::Simulation).is_err());
    assert_eq!(state.screen(), Screen::FlightSetup);
    state.flight_setup_mut().airport_icao = "LFPG".to_string();
    state.navigate(Screen::Simulation).unwrap();
}

#[test]
fn flight_setup_validates_airport_runway_and_speed() {
    let mut setup = FlightSetup::new();
    assert!(setup.validate().is_ok());
    for bad in ["", "LF", "LFPG1", "L1FG", "LF G"] {
        assert!(setup.set_airport_icao(bad).is_err(), "ICAO {:?} accepted", bad);
    }
    setup.set_airport_icao("egll").unwrap();
    assert_eq!(setup.airport_icao, "EGLL");

    for bad in ["0", "00", "37", "99", "08X", "8L", ""] {
        assert!(setup.set_runway_id(bad).is_err(), "runway {:?} accepted", bad);
    }
    setup.set_runway_id("09c").unwrap();
    assert_eq!(setup.runway_id, "09C");

    for bad in [0.0, -1.0, 0.05, 10.5, f64::NAN, f64::INFINITY] {
        assert!(setup.set_sim_speed_factor(bad).is_err(), "speed {} accepted", bad);
    }
    setup.set_sim_speed_factor(4.0).unwrap();
    assert_eq!(setup.sim_speed_factor, 4.0);
    assert!(setup.validate().is_ok());

    assert!(setup.set_weather(WeatherPreset::Fog).is_ok());
    assert!(setup.set_time_of_day(TimeOfDay::Night).is_ok());
    assert!(setup.set_start_mode(StartMode::InFlight).is_ok());
    assert_eq!(setup.weather, WeatherPreset::Fog);
    assert_eq!(setup.time_of_day, TimeOfDay::Night);
    assert_eq!(setup.start_mode, StartMode::InFlight);

    assert!(FlightSetup::from_json("not json").is_err());
    assert!(FlightSetup::from_json("{}").is_err());
}

#[test]
fn settings_defaults_and_json_round_trips() {
    let settings = Settings::new();
    assert_eq!(module_name(), "ui");
    assert_eq!(settings.schema_version, SETTINGS_SCHEMA_VERSION);
    assert_eq!(settings.controls.bindings["pitch_up"], "W");
    assert_eq!(settings.controls.bindings["toggle_pause"], "Escape");
    assert_eq!(settings.graphics.quality, RenderQuality::Medium);
    assert_eq!(settings.graphics.max_fps, 60);
    assert_eq!(settings.graphics.resolution_width, 1280);
    assert_eq!(settings.graphics.resolution_height, 720);
    assert!(settings.graphics.vsync);
    assert!(!settings.graphics.fullscreen);
    assert!(!settings.graphics.show_debug_hud);
    assert!(settings.graphics.validate().is_ok());

    let json = settings.to_json();
    assert_eq!(settings, Settings::from_json(&json).unwrap());
    assert_eq!(settings, Settings::from_json(&json).unwrap());
    assert_eq!(json, Settings::from_json(&json).unwrap().to_json());

    let controls = ControlSettings::new();
    assert_eq!(controls, ControlSettings::from_json(&controls.to_json()).unwrap());
    let graphics = GraphicsSettings::new();
    assert_eq!(graphics, GraphicsSettings::from_json(&graphics.to_json()).unwrap());
    assert!(Settings::from_json("{broken").is_err());
}

#[test]
fn menu_renderer_contains_expected_labels_and_is_deterministic() {
    let main = render_menu(&UiState::new());
    assert!(main.contains("A320 Flight Simulator"));
    assert!(main.contains("Main Menu"));
    assert!(main.contains("Aircraft Selection"));
    assert!(main.contains("Control Configuration"));
    assert!(main.contains("Graphics Settings"));
    assert!(main.contains("Flight setup:"));
    assert!(main.contains("LFPG"));
    assert!(main.contains("08L"));
    assert!(main.contains("Clear"));
    assert!(main.contains("Day"));
    assert!(main.contains("Cold and dark"));
    assert!(main.contains("1.00x"));
    assert!(main.contains("'q' to quit"));
    assert_eq!(main, render_menu(&UiState::new()));

    let sim = render_menu(&state_at(Screen::Simulation));
    assert!(sim.contains("Simulation"));
    assert!(sim.contains("Pause Menu"));
    assert!(sim.contains("Debriefing"));
    assert!(sim.contains("'b' to go back"));
    assert_ne!(main, sim);
}

#[test]
fn ui_subsystem_does_not_mutate_aircraft_state() {
    let mut ui = Ui::new();
    let before = AircraftState::default();
    let mut state = before;
    let env = Environment {
        dt: 1.0 / 120.0,
        time_of_day_s: 12.0 * 3600.0,
        sea_level_pressure_pa: 101_325.0,
        sea_level_temperature_k: 288.15,
    };
    assert_eq!(ui.name(), "ui");
    for _ in 0..10 {
        assert!(ui.update(&mut state, &env).is_ok());
    }
    assert_eq!(state, before);
    assert_eq!(ui.state(), &UiState::default());
}
