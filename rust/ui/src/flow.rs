//! The validated launch flow: menu → aircraft → airport/runway → conditions →
//! cockpit → pause/debrief.
//!
//! This module adds *guided* operations on [`UiState`] on top of the closed
//! screen transition table in `screen.rs`. Every step checks that it is being
//! called on the right screen and rejects unknown aircraft/airport/runway
//! choices before any state changes. `enter_cockpit` re-validates the whole
//! setup, so an invalid form can never reach the `Simulation` screen through
//! this flow.
//!
//! The plain `UiState::navigate` path remains unchanged for existing callers;
//! it still performs format-only validation. This is a stricter, opt-in flow.

#![forbid(unsafe_code)]

use crate::aircraft::{AircraftId, A320};
use crate::airport::{airport_by_icao, is_known_runway, runway_by_id};
use crate::flight_setup::{StartMode, TimeOfDay, WeatherPreset};
use crate::screen::{Screen, UiState};
use sim_types::SimError;

fn flow_error(message: impl Into<String>) -> SimError {
    SimError::InvalidConfiguration(format!("ui launch flow: {}", message.into()))
}

impl UiState {
    /// Require that the flow is on `expected` before performing an operation.
    fn require_screen(&self, expected: Screen, operation: &str) -> Result<(), SimError> {
        if self.screen() != expected {
            return Err(flow_error(format!(
                "{} requires the {} screen (currently {})",
                operation,
                expected.title(),
                self.screen().title()
            )));
        }
        Ok(())
    }

    /// Step 1: choose the only supported airframe.
    pub fn select_a320(&mut self) -> Result<(), SimError> {
        self.require_screen(Screen::AircraftSelection, "aircraft selection")?;
        self.select_aircraft(A320.id.as_str())
    }

    /// Step 2a: choose a catalogue airport. Resets the runway to that airport's
    /// first entry so the setup can never keep a runway from another airport.
    pub fn select_airport(&mut self, icao: &str) -> Result<(), SimError> {
        self.require_screen(Screen::FlightSetup, "airport selection")?;
        let airport = airport_by_icao(icao)
            .ok_or_else(|| flow_error(format!("unknown airport '{}'", icao)))?;
        let setup = self.flight_setup_mut();
        setup.set_airport_icao(airport.icao)?;
        setup.set_runway_id(airport.runways[0].id)?;
        Ok(())
    }

    /// Step 2b: choose a runway that actually belongs to the selected airport.
    pub fn select_runway(&mut self, id: &str) -> Result<(), SimError> {
        self.require_screen(Screen::FlightSetup, "runway selection")?;
        let icao = self.flight_setup().airport_icao.clone();
        let airport = airport_by_icao(&icao)
            .ok_or_else(|| flow_error(format!("unknown airport '{}'", icao)))?;
        runway_by_id(airport, id)
            .ok_or_else(|| flow_error(format!("runway '{}' is not at {}", id, icao)))?;
        self.flight_setup_mut().set_runway_id(id)
    }

    /// Step 3a: weather preset.
    pub fn configure_weather(&mut self, weather: WeatherPreset) -> Result<(), SimError> {
        self.require_screen(Screen::FlightSetup, "weather selection")?;
        self.flight_setup_mut().set_weather(weather)
    }

    /// Step 3b: time-of-day preset.
    pub fn configure_time(&mut self, time_of_day: TimeOfDay) -> Result<(), SimError> {
        self.require_screen(Screen::FlightSetup, "time selection")?;
        self.flight_setup_mut().set_time_of_day(time_of_day)
    }

    /// Step 3c: initial aircraft condition.
    pub fn configure_start_mode(&mut self, mode: StartMode) -> Result<(), SimError> {
        self.require_screen(Screen::FlightSetup, "start-mode selection")?;
        self.flight_setup_mut().set_start_mode(mode)
    }

    /// Optional: simulation speed factor.
    pub fn configure_speed(&mut self, factor: f64) -> Result<(), SimError> {
        self.require_screen(Screen::FlightSetup, "speed selection")?;
        self.flight_setup_mut().set_sim_speed_factor(factor)
    }

    /// Final gate: only a validated A320 setup with a catalogue airport/runway
    /// may enter the cockpit.
    pub fn enter_cockpit(&mut self) -> Result<(), SimError> {
        self.require_screen(Screen::FlightSetup, "cockpit entry")?;
        match self.selected_aircraft() {
            Some(id) if id == A320.id.as_str() => {}
            _ => return Err(flow_error("an A320 must be selected before entering the cockpit")),
        }
        self.flight_setup().validate()?;
        let icao = self.flight_setup().airport_icao.clone();
        let runway = self.flight_setup().runway_id.clone();
        if !is_known_runway(&icao, &runway) {
            return Err(flow_error(format!(
                "airport/runway pair {}/{} is not in the demonstration catalogue",
                icao, runway
            )));
        }
        self.navigate(Screen::Simulation)
    }

    /// Pause an active flight.
    pub fn pause(&mut self) -> Result<(), SimError> {
        self.require_screen(Screen::Simulation, "pause")?;
        self.navigate(Screen::PauseMenu)
    }

    /// Resume from the pause menu.
    pub fn resume(&mut self) -> Result<(), SimError> {
        self.require_screen(Screen::PauseMenu, "resume")?;
        self.navigate(Screen::Simulation)
    }

    /// End the flight and open the debriefing screen.
    pub fn debrief(&mut self) -> Result<(), SimError> {
        self.require_screen(Screen::Simulation, "debrief")?;
        self.navigate(Screen::Debriefing)
    }

    /// Leave the flow for the main menu.
    pub fn exit_to_menu(&mut self) -> Result<(), SimError> {
        self.require_screen(Screen::PauseMenu, "exit to menu")?;
        self.navigate(Screen::MainMenu)
    }

    /// Start another flight with the same validated setup.
    pub fn restart_flight(&mut self) -> Result<(), SimError> {
        self.require_screen(Screen::Debriefing, "restart")?;
        self.navigate(Screen::FlightSetup)?;
        self.enter_cockpit()
    }

    /// Run the whole flow with conservative defaults (KSFO/28R, clear, day,
    /// cold and dark). Useful for a one-command launch and for tests.
    pub fn launch_default(&mut self) -> Result<(), SimError> {
        self.require_screen(Screen::MainMenu, "default launch")?;
        self.navigate(Screen::AircraftSelection)?;
        self.select_a320()?;
        self.navigate(Screen::FlightSetup)?;
        self.select_airport("KSFO")?;
        self.select_runway("28R")?;
        self.configure_weather(WeatherPreset::Clear)?;
        self.configure_time(TimeOfDay::Day)?;
        self.configure_start_mode(StartMode::ColdAndDark)?;
        self.enter_cockpit()
    }

    /// Selected airframe as a typed id, if the flow has chosen one.
    pub fn selected_aircraft_id(&self) -> Option<AircraftId> {
        self.selected_aircraft().and_then(|id| id.parse().ok())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn steps_must_be_called_on_the_right_screen() {
        let mut state = UiState::new();
        assert!(state.select_a320().is_err());
        assert!(state.select_airport("KSFO").is_err());
        assert!(state.enter_cockpit().is_err());
        assert!(state.pause().is_err());
        state.navigate(Screen::AircraftSelection).unwrap();
        assert!(state.select_a320().is_ok());
        assert_eq!(state.selected_aircraft(), Some("A320"));
        assert_eq!(state.selected_aircraft_id(), Some(AircraftId::A320));
    }

    #[test]
    fn rejected_choices_leave_the_flow_unchanged() {
        let mut state = UiState::new();
        state.navigate(Screen::AircraftSelection).unwrap();
        state.select_a320().unwrap();
        state.navigate(Screen::FlightSetup).unwrap();
        let before = state.clone();
        assert!(state.select_airport("ZZZZ").is_err());
        assert!(state.select_runway("99L").is_err());
        assert_eq!(state, before);
        assert!(state.select_airport("KSFO").is_ok());
        assert!(state.select_runway("28R").is_ok());
        assert_eq!(state.flight_setup().airport_icao, "KSFO");
        assert_eq!(state.flight_setup().runway_id, "28R");
    }

    #[test]
    fn full_flow_reaches_simulation_and_pause_debrief() {
        let mut state = UiState::new();
        state.launch_default().unwrap();
        assert_eq!(state.screen(), Screen::Simulation);
        assert_eq!(state.flight_setup().start_mode, StartMode::ColdAndDark);
        state.pause().unwrap();
        assert_eq!(state.screen(), Screen::PauseMenu);
        state.resume().unwrap();
        assert_eq!(state.screen(), Screen::Simulation);
        state.debrief().unwrap();
        assert_eq!(state.screen(), Screen::Debriefing);
        assert!(state.exit_to_menu().is_err()); // only from PauseMenu
        state.restart_flight().unwrap();
        assert_eq!(state.screen(), Screen::Simulation);
    }
}
