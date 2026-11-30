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
use crate::flight_setup::{FlightSetup, StartMode, TimeOfDay, WeatherPreset};
use crate::hit_test::{menu_regions, MenuAction, MenuRegion};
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

/// Principal-facing application flow object (the stable B2 entry point named in
/// `docs/architecture/PHASE4_INTERFACES.md`).
///
/// `AppFlow` is a thin, owning wrapper over [`UiState`]. It exposes the contract
/// surface — `navigate(Screen)` and `setup() -> &FlightSetup` — plus the guided
/// steps and one explicit *result* accessor,
/// [`validated_setup`](Self::validated_setup), which returns an owned,
/// fully validated [`FlightSetup`] that the principal can pass straight to
/// `Simulator::configure` from the GUI. It adds no second control path: every
/// method delegates to the same validated state machine, and it writes no
/// `AircraftState` field.
///
/// ```text
/// MainMenu -> AircraftSelection -> FlightSetup -> Simulation -> PauseMenu -> ...
///                                                  |-> Debriefing -> FlightSetup
/// ```
#[derive(Clone, Debug, PartialEq)]
pub struct AppFlow {
    state: UiState,
}

impl Default for AppFlow {
    fn default() -> Self {
        Self {
            state: UiState::new(),
        }
    }
}

impl AppFlow {
    pub fn new() -> Self {
        Self::default()
    }

    /// Read-only view of the underlying state machine (history, settings, ...).
    pub fn state(&self) -> &UiState {
        &self.state
    }

    /// Mutable view for GUI code that needs settings screens. Flow mutations
    /// should go through the named methods below so validation cannot be
    /// bypassed.
    pub fn state_mut(&mut self) -> &mut UiState {
        &mut self.state
    }

    pub fn screen(&self) -> Screen {
        self.state.screen()
    }

    /// Contract entry point: navigate through the closed transition table.
    /// `FlightSetup -> Simulation` is guarded by `FlightSetup::validate`.
    pub fn navigate(&mut self, screen: Screen) -> Result<(), SimError> {
        self.state.navigate(screen)
    }

    pub fn back(&mut self) -> Result<(), SimError> {
        self.state.back()
    }

    /// Contract entry point: the current (possibly still incomplete) form.
    pub fn setup(&self) -> &FlightSetup {
        self.state.flight_setup()
    }

    pub fn selected_aircraft_id(&self) -> Option<AircraftId> {
        self.state.selected_aircraft_id()
    }

    /// True once the flow has reached a flying/debrief state.
    pub fn is_launched(&self) -> bool {
        matches!(
            self.screen(),
            Screen::Simulation | Screen::PauseMenu | Screen::Debriefing
        )
    }

    // -- guided steps (each validates before mutating) -----------------------

    pub fn select_a320(&mut self) -> Result<(), SimError> {
        self.state.select_a320()
    }

    pub fn select_airport(&mut self, icao: &str) -> Result<(), SimError> {
        self.state.select_airport(icao)
    }

    pub fn select_runway(&mut self, id: &str) -> Result<(), SimError> {
        self.state.select_runway(id)
    }

    pub fn configure_weather(&mut self, weather: WeatherPreset) -> Result<(), SimError> {
        self.state.configure_weather(weather)
    }

    pub fn configure_time(&mut self, time_of_day: TimeOfDay) -> Result<(), SimError> {
        self.state.configure_time(time_of_day)
    }

    pub fn configure_start_mode(&mut self, mode: StartMode) -> Result<(), SimError> {
        self.state.configure_start_mode(mode)
    }

    pub fn configure_speed(&mut self, factor: f64) -> Result<(), SimError> {
        self.state.configure_speed(factor)
    }

    /// Final gate; on success the flow is on the `Simulation` screen.
    pub fn enter_cockpit(&mut self) -> Result<(), SimError> {
        self.state.enter_cockpit()
    }

    pub fn pause(&mut self) -> Result<(), SimError> {
        self.state.pause()
    }

    pub fn resume(&mut self) -> Result<(), SimError> {
        self.state.resume()
    }

    pub fn debrief(&mut self) -> Result<(), SimError> {
        self.state.debrief()
    }

    pub fn exit_to_menu(&mut self) -> Result<(), SimError> {
        self.state.exit_to_menu()
    }

    pub fn restart_flight(&mut self) -> Result<(), SimError> {
        self.state.restart_flight()
    }

    pub fn launch_default(&mut self) -> Result<(), SimError> {
        self.state.launch_default()
    }

    // -- deterministic menu click dispatch -----------------------------------

    /// Every clickable region on the current screen, in draw order. A GUI can
    /// render widgets from these rectangles and feed pointer positions back
    /// through [`handle_click`](Self::handle_click).
    pub fn regions(&self) -> Vec<MenuRegion> {
        menu_regions(&self.state)
    }

    /// The region producing `action` on the current screen, if it exists.
    /// Useful for scripted/GUI tests and for keyboard accelerators that should
    /// follow exactly the same path as a pointer click.
    pub fn region_for_action(&self, action: MenuAction) -> Option<MenuRegion> {
        self.regions().into_iter().find(|region| region.action == action)
    }

    /// Resolve a normalised `(x, y)` click and apply the resulting
    /// [`MenuAction`] through the validated guided steps.
    ///
    /// Returns `Ok(true)` when a hotspot was hit and the action applied,
    /// `Ok(false)` for a miss (dead space, unknown screen or non-finite
    /// coordinates), and `Err` when a hit action was rejected by validation —
    /// in which case the flow is left unchanged. No `AircraftState` is read or
    /// written.
    pub fn handle_click(&mut self, x: f64, y: f64) -> Result<bool, SimError> {
        let Some(action) = crate::hit_test::hit_test(&self.state, x, y) else {
            return Ok(false);
        };
        self.apply_menu_action(action)?;
        Ok(true)
    }

    /// Apply several clicks in order. Returns the number that hit a hotspot;
    /// the first rejected action stops the sequence and propagates its error.
    pub fn handle_clicks(&mut self, clicks: &[(f64, f64)]) -> Result<usize, SimError> {
        let mut hits = 0;
        for &(x, y) in clicks {
            if self.handle_click(x, y)? {
                hits += 1;
            }
        }
        Ok(hits)
    }

    /// Apply one menu action. Every `Navigate` that has a stricter guided
    /// equivalent (entering the cockpit, pausing, resuming, debriefing and
    /// exiting to the menu) uses it, so a click can never skip validation.
    pub fn apply_menu_action(&mut self, action: MenuAction) -> Result<(), SimError> {
        match action {
            MenuAction::Navigate(Screen::Simulation) if self.screen() == Screen::FlightSetup => {
                self.enter_cockpit()
            }
            MenuAction::Navigate(Screen::PauseMenu) if self.screen() == Screen::Simulation => {
                self.pause()
            }
            MenuAction::Navigate(Screen::Debriefing) if self.screen() == Screen::Simulation => {
                self.debrief()
            }
            MenuAction::Navigate(Screen::Simulation) if self.screen() == Screen::PauseMenu => {
                self.resume()
            }
            MenuAction::Navigate(Screen::MainMenu) if self.screen() == Screen::PauseMenu => {
                self.exit_to_menu()
            }
            MenuAction::Navigate(target) => self.navigate(target),
            MenuAction::Back => self.back(),
            MenuAction::SelectA320 => self.select_a320(),
            MenuAction::SelectAirport(icao) => self.select_airport(icao),
            MenuAction::SelectRunway(id) => self.select_runway(id),
            MenuAction::SetWeather(weather) => self.configure_weather(weather),
            MenuAction::SetTime(time) => self.configure_time(time),
            MenuAction::SetStartMode(mode) => self.configure_start_mode(mode),
            MenuAction::SetSpeed(factor) => self.configure_speed(factor),
        }
    }

    /// The **result** of the whole menu/setup flow: an owned `FlightSetup` that
    /// is safe to hand to `Simulator::configure(setup)` (or `gui::run(setup)`).
    ///
    /// Checks, in order: an A320 must be selected, every field must satisfy
    /// `FlightSetup::validate`, and the airport/runway pair must exist in the
    /// demonstration catalogue. No `AircraftState` is read or written. This is
    /// intentionally callable before `enter_cockpit` as well, so a GUI can
    /// preview or apply the setup at any point after configuration.
    pub fn validated_setup(&self) -> Result<FlightSetup, SimError> {
        if self.state.selected_aircraft_id() != Some(AircraftId::A320) {
            return Err(flow_error(
                "an A320 must be selected before a flight setup can be produced",
            ));
        }
        let setup = self.setup().clone();
        setup.validate()?;
        if !is_known_runway(&setup.airport_icao, &setup.runway_id) {
            return Err(flow_error(format!(
                "airport/runway pair {}/{} is not in the demonstration catalogue",
                setup.airport_icao, setup.runway_id
            )));
        }
        Ok(setup)
    }

    /// Consuming variant of [`validated_setup`](Self::validated_setup), for
    /// callers that hand the flow off to the simulator and never reuse it.
    pub fn into_setup(self) -> Result<FlightSetup, SimError> {
        self.validated_setup()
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

    #[test]
    fn app_flow_exposes_the_contract_surface() {
        let mut flow = AppFlow::new();
        assert_eq!(flow, AppFlow::default());
        assert_eq!(flow.screen(), Screen::MainMenu);
        assert!(!flow.is_launched());
        assert_eq!(flow.setup(), flow.state().flight_setup());
        flow.navigate(Screen::AircraftSelection).unwrap();
        assert_eq!(flow.screen(), Screen::AircraftSelection);
        flow.back().unwrap();
        assert_eq!(flow.screen(), Screen::MainMenu);
    }

    #[test]
    fn app_flow_produces_a_configure_ready_setup() {
        let mut flow = AppFlow::new();
        // No airframe selected yet: no setup result may escape the flow.
        assert!(flow.validated_setup().is_err());
        flow.navigate(Screen::AircraftSelection).unwrap();
        flow.select_a320().unwrap();
        flow.navigate(Screen::FlightSetup).unwrap();
        flow.select_airport("EGLL").unwrap();
        flow.select_runway("27R").unwrap();
        flow.configure_weather(WeatherPreset::Overcast).unwrap();
        flow.configure_time(TimeOfDay::Dusk).unwrap();
        flow.configure_start_mode(StartMode::ReadyForTakeoff).unwrap();
        flow.configure_speed(1.5).unwrap();

        let setup = flow.validated_setup().unwrap();
        assert_eq!(setup.airport_icao, "EGLL");
        assert_eq!(setup.runway_id, "27R");
        assert_eq!(setup.weather, WeatherPreset::Overcast);
        assert_eq!(setup.time_of_day, TimeOfDay::Dusk);
        assert_eq!(setup.start_mode, StartMode::ReadyForTakeoff);
        assert_eq!(setup.sim_speed_factor, 1.5);
        assert!(setup.validate().is_ok());
        assert_eq!(flow.setup(), &setup);

        flow.enter_cockpit().unwrap();
        assert!(flow.is_launched());
        assert_eq!(flow.into_setup().unwrap(), setup);
    }

    #[test]
    fn app_flow_never_returns_an_invalid_setup() {
        let mut flow = AppFlow::new();
        flow.navigate(Screen::AircraftSelection).unwrap();
        flow.select_a320().unwrap();
        flow.navigate(Screen::FlightSetup).unwrap();
        // `state_mut` lets GUI code corrupt a field; the result gate rejects it.
        flow.state_mut().flight_setup_mut().airport_icao = "LFP!".to_string();
        assert!(flow.validated_setup().is_err());
        flow.state_mut().flight_setup_mut().airport_icao = "LFPG".to_string();
        // A runway from a different airport is rejected by the catalogue check.
        flow.state_mut().flight_setup_mut().runway_id = "28R".to_string();
        assert!(flow.validated_setup().is_err());
        assert!(flow.enter_cockpit().is_err());
        flow.select_runway("26R").unwrap();
        assert!(flow.validated_setup().is_ok());
    }
}
