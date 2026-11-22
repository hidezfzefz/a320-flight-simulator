//! Toolkit-agnostic screen state machine for the desktop application.
//!
//! This module models *which screen is active and where the user can go next*.
//! It does not draw anything, open a window or read input devices; a future
//! wgpu/egui backend (or the current text renderer) consumes the same state.

use crate::flight_setup::FlightSetup;
use crate::settings::Settings;
use sim_types::SimError;

/// Maximum number of remembered screens for `back()`. Older entries are
/// dropped so the history cannot grow without bound.
pub const MAX_HISTORY: usize = 32;

/// Every screen of the desktop application.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum Screen {
    MainMenu,
    AircraftSelection,
    FlightSetup,
    ControlConfiguration,
    GraphicsSettings,
    Simulation,
    PauseMenu,
    Debriefing,
}

impl Screen {
    /// Stable order used by menus and tests. Not a navigation order.
    pub const ALL: [Screen; 8] = [
        Self::MainMenu,
        Self::AircraftSelection,
        Self::FlightSetup,
        Self::ControlConfiguration,
        Self::GraphicsSettings,
        Self::Simulation,
        Self::PauseMenu,
        Self::Debriefing,
    ];

    pub fn title(self) -> &'static str {
        match self {
            Self::MainMenu => "Main Menu",
            Self::AircraftSelection => "Aircraft Selection",
            Self::FlightSetup => "Flight Setup",
            Self::ControlConfiguration => "Control Configuration",
            Self::GraphicsSettings => "Graphics Settings",
            Self::Simulation => "Simulation",
            Self::PauseMenu => "Pause Menu",
            Self::Debriefing => "Debriefing",
        }
    }

    pub fn as_str(self) -> &'static str {
        match self {
            Self::MainMenu => "main_menu",
            Self::AircraftSelection => "aircraft_selection",
            Self::FlightSetup => "flight_setup",
            Self::ControlConfiguration => "control_configuration",
            Self::GraphicsSettings => "graphics_settings",
            Self::Simulation => "simulation",
            Self::PauseMenu => "pause_menu",
            Self::Debriefing => "debriefing",
        }
    }
}

/// The complete, closed transition table. `from -> to` is allowed only if `to`
/// appears in the slice returned for `from`:
///
/// | From | Allowed targets |
/// |---|---|
/// | `MainMenu` | `AircraftSelection`, `ControlConfiguration`, `GraphicsSettings` |
/// | `AircraftSelection` | `MainMenu`, `FlightSetup` |
/// | `FlightSetup` | `AircraftSelection`, `Simulation` |
/// | `ControlConfiguration` | `MainMenu` |
/// | `GraphicsSettings` | `MainMenu` |
/// | `Simulation` | `PauseMenu`, `Debriefing` |
/// | `PauseMenu` | `Simulation`, `MainMenu` |
/// | `Debriefing` | `MainMenu`, `FlightSetup` |
///
/// Two additional rules apply in [`UiState::navigate`]:
/// 1. Navigating to the current screen is an idempotent no-op (no history
///    entry is added).
/// 2. `FlightSetup -> Simulation` additionally requires a valid
///    [`FlightSetup`]; otherwise navigation is rejected.
///
/// Every other transition is invalid and returns
/// `SimError::InvalidConfiguration`.
pub fn allowed_transitions(from: Screen) -> &'static [Screen] {
    match from {
        Screen::MainMenu => &[
            Screen::AircraftSelection,
            Screen::ControlConfiguration,
            Screen::GraphicsSettings,
        ],
        Screen::AircraftSelection => &[Screen::MainMenu, Screen::FlightSetup],
        Screen::FlightSetup => &[Screen::AircraftSelection, Screen::Simulation],
        Screen::ControlConfiguration => &[Screen::MainMenu],
        Screen::GraphicsSettings => &[Screen::MainMenu],
        Screen::Simulation => &[Screen::PauseMenu, Screen::Debriefing],
        Screen::PauseMenu => &[Screen::Simulation, Screen::MainMenu],
        Screen::Debriefing => &[Screen::MainMenu, Screen::FlightSetup],
    }
}

/// Returns whether the table permits this transition. Does not apply the
/// flight-setup validation guard; use [`UiState::navigate`] for that.
pub fn can_transition(from: Screen, to: Screen) -> bool {
    from == to || allowed_transitions(from).contains(&to)
}

/// All UI state owned by the application shell. Constructing it never reads
/// the clock or the filesystem; defaults are fixed constants.
#[derive(Clone, Debug, PartialEq)]
pub struct UiState {
    screen: Screen,
    history: Vec<Screen>,
    selected_aircraft: Option<String>,
    flight_setup: FlightSetup,
    settings: Settings,
}

impl Default for UiState {
    fn default() -> Self {
        Self {
            screen: Screen::MainMenu,
            history: Vec::new(),
            selected_aircraft: None,
            flight_setup: FlightSetup::default(),
            settings: Settings::default(),
        }
    }
}

impl UiState {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn screen(&self) -> Screen {
        self.screen
    }

    pub fn history(&self) -> &[Screen] {
        &self.history
    }

    pub fn selected_aircraft(&self) -> Option<&str> {
        self.selected_aircraft.as_deref()
    }

    pub fn flight_setup(&self) -> &FlightSetup {
        &self.flight_setup
    }

    pub fn flight_setup_mut(&mut self) -> &mut FlightSetup {
        &mut self.flight_setup
    }

    pub fn settings(&self) -> &Settings {
        &self.settings
    }

    pub fn settings_mut(&mut self) -> &mut Settings {
        &mut self.settings
    }

    /// Store an aircraft choice. Empty names are rejected.
    pub fn select_aircraft(&mut self, name: &str) -> Result<(), SimError> {
        let name = name.trim();
        if name.is_empty() {
            return Err(SimError::InvalidConfiguration(
                "ui: aircraft name must not be empty".to_string(),
            ));
        }
        self.selected_aircraft = Some(name.to_string());
        Ok(())
    }

    pub fn clear_aircraft(&mut self) {
        self.selected_aircraft = None;
    }

    /// Navigate according to the table documented on [`allowed_transitions`].
    /// On success the previous screen is pushed onto the bounded history.
    pub fn navigate(&mut self, target: Screen) -> Result<(), SimError> {
        if target == self.screen {
            return Ok(());
        }
        if !can_transition(self.screen, target) {
            return Err(SimError::InvalidConfiguration(format!(
                "ui: invalid screen transition {} -> {}",
                self.screen.title(),
                target.title()
            )));
        }
        if self.screen == Screen::FlightSetup && target == Screen::Simulation {
            self.flight_setup.validate()?;
        }
        if self.history.len() == MAX_HISTORY {
            self.history.remove(0);
        }
        self.history.push(self.screen);
        self.screen = target;
        Ok(())
    }

    /// Go back to the previous screen. Fails when there is no history.
    /// History entries are only created by successful transitions, so no
    /// additional table check is required here.
    pub fn back(&mut self) -> Result<(), SimError> {
        match self.history.pop() {
            Some(previous) => {
                self.screen = previous;
                Ok(())
            }
            None => Err(SimError::InvalidConfiguration(
                "ui: no screen to go back to".to_string(),
            )),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn table_is_symmetric_with_itself_where_documented() {
        assert_eq!(Screen::ALL.len(), 8);
        assert!(!can_transition(Screen::MainMenu, Screen::Simulation));
        assert!(can_transition(Screen::Simulation, Screen::PauseMenu));
        assert!(can_transition(Screen::MainMenu, Screen::MainMenu));
    }

    #[test]
    fn navigate_records_history_and_back_restores() {
        let mut state = UiState::default();
        assert_eq!(state.screen(), Screen::MainMenu);
        assert!(state.back().is_err());
        state.navigate(Screen::AircraftSelection).unwrap();
        state.navigate(Screen::FlightSetup).unwrap();
        assert_eq!(state.history(), &[Screen::MainMenu, Screen::AircraftSelection]);
        state.back().unwrap();
        assert_eq!(state.screen(), Screen::AircraftSelection);
        state.back().unwrap();
        assert_eq!(state.screen(), Screen::MainMenu);
    }

    #[test]
    fn self_transition_is_a_noop() {
        let mut state = UiState::default();
        state.navigate(Screen::MainMenu).unwrap();
        assert!(state.history().is_empty());
        assert_eq!(state.screen(), Screen::MainMenu);
    }

    #[test]
    fn invalid_transitions_do_not_change_state() {
        let mut state = UiState::default();
        let before = state.clone();
        assert!(state.navigate(Screen::Simulation).is_err());
        assert!(state.navigate(Screen::Debriefing).is_err());
        assert_eq!(state, before);
    }

    #[test]
    fn simulation_requires_valid_flight_setup() {
        let mut state = UiState::default();
        state.navigate(Screen::AircraftSelection).unwrap();
        state.navigate(Screen::FlightSetup).unwrap();
        state.flight_setup_mut().airport_icao = "BAD".to_string();
        assert!(state.navigate(Screen::Simulation).is_err());
        assert_eq!(state.screen(), Screen::FlightSetup);
        state.flight_setup_mut().airport_icao = "LFPG".to_string();
        state.navigate(Screen::Simulation).unwrap();
        assert_eq!(state.screen(), Screen::Simulation);
    }

    #[test]
    fn history_is_bounded() {
        let mut state = UiState::default();
        for _ in 0..(MAX_HISTORY + 5) {
            state.navigate(Screen::AircraftSelection).unwrap();
            state.navigate(Screen::MainMenu).unwrap();
        }
        assert!(state.history().len() <= MAX_HISTORY);
    }
}
