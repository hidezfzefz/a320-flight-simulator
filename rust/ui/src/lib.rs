//! # ui
//!
//! User-experience model for the A320 desktop simulator: a screen state
//! machine, a validated flight-setup form, persisted settings and a
//! deterministic text-menu renderer.
//!
//! **There is no GUI toolkit in this crate.** It does not open a window, draw
//! pixels, play audio or read a mouse/keyboard. The model is toolkit-agnostic:
//! a future `wgpu`/`egui` backend can consume [`AppFlow`]/[`UiState`],
//! [`FlightSetup`] and [`Settings`], while the current CLI integration prints
//! [`render_menu`](menu::render_menu) as plain text. [`AppFlow`] is the stable
//! B2 entry point: it drives the menu → aircraft → airport/runway → conditions
//! → cockpit → pause/debrief state machine and returns a validated
//! `FlightSetup` through [`AppFlow::validated_setup`], ready for
//! `Simulator::configure`. [`AppFlow::handle_click`] adds deterministic,
//! normalized menu hit-testing: a click resolves to a [`MenuAction`] and is
//! applied through those same validated steps, so pointer input cannot bypass
//! the flow's gates. See `rust/ui/README.md` for the supported scope and
//! explicit approximations.
//!
//! Design rules followed here: fixed defaults (no wall-clock reads), bounded
//! navigation history, no global mutable state, no `unsafe`, and no writes to
//! fields of `AircraftState` that this crate does not own.

#![forbid(unsafe_code)]

mod aircraft;
mod airport;
mod flight_setup;
pub mod flow;
pub mod hit_test;
mod json;
mod menu;
mod screen;
mod settings;

pub use aircraft::{
    aircraft_by_id, is_supported, parse_aircraft_id, AircraftId, AircraftInfo, AIRCRAFT_CATALOG,
    A320,
};
pub use airport::{
    airport_by_icao, is_known_airport, is_known_runway, runway_by_id, AirportInfo, RunwayInfo,
    AIRPORTS, EGLL, KJFK, KSEA, LFPG, KSFO,
};
pub use flight_setup::{
    FlightSetup, StartMode, TimeOfDay, WeatherPreset, SIM_SPEED_MAX, SIM_SPEED_MIN,
};
pub use flow::AppFlow;
pub use hit_test::{menu_regions, MenuAction, MenuRect, MenuRegion, SPEED_PRESETS};
pub use menu::render_menu;
pub use screen::{allowed_transitions, can_transition, Screen, UiState, MAX_HISTORY};
pub use settings::{
    ControlSettings, GraphicsSettings, RenderQuality, Settings, SETTINGS_SCHEMA_VERSION,
};

use sim_types::{AircraftState, Environment, SimError, Subsystem};

/// Stable crate name used in telemetry and error messages.
pub fn module_name() -> &'static str {
    "ui"
}

/// The application-shell subsystem. It owns only UI state, never simulation
/// state.
#[derive(Clone, Debug, PartialEq)]
pub struct Ui {
    state: UiState,
}

impl Default for Ui {
    fn default() -> Self {
        Self {
            state: UiState::default(),
        }
    }
}

impl Ui {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn state(&self) -> &UiState {
        &self.state
    }

    pub fn state_mut(&mut self) -> &mut UiState {
        &mut self.state
    }
}

impl Subsystem for Ui {
    fn name(&self) -> &'static str {
        module_name()
    }

    /// Intentionally a no-op over `AircraftState`: UI runs at frame rate and
    /// only *reads* state (INTERFACES.md §6), and this crate owns no field in
    /// `AircraftState` (§5). No copy of simulation state is cached here.
    fn update(&mut self, _state: &mut AircraftState, _env: &Environment) -> Result<(), SimError> {
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn module_contract() {
        assert_eq!(module_name(), "ui");
        let mut ui = Ui::new();
        assert_eq!(ui.name(), "ui");
        assert_eq!(ui.state(), &UiState::default());
        let mut state = AircraftState::default();
        let env = Environment {
            dt: 1.0 / 120.0,
            time_of_day_s: 0.0,
            sea_level_pressure_pa: 101_325.0,
            sea_level_temperature_k: 288.15,
        };
        assert!(ui.update(&mut state, &env).is_ok());
        assert_eq!(state, AircraftState::default());
    }
}
