//! Deterministic plain-text menu renderer.
//!
//! This is the only "view" in the crate: it formats an [`UiState`] into a
//! string that the CLI integration can print. There is no window, no event
//! loop and no GPU usage. A later wgpu/egui backend can render the same state
//! without changing the model.

use crate::screen::{allowed_transitions, Screen, UiState};
use std::fmt::Write as _;

const WIDTH: usize = 54;

/// Render the current screen as text. The output depends only on `state`:
/// no clock, locale or environment values are consulted.
pub fn render_menu(state: &UiState) -> String {
    let mut out = String::new();
    let rule = "=".repeat(WIDTH);
    let _ = writeln!(out, "{}", rule);
    let _ = writeln!(out, "A320 Flight Simulator - {}", state.screen().title());
    let _ = writeln!(out, "{}", rule);
    let _ = writeln!(out);

    let _ = writeln!(out, "Available:");
    for (index, screen) in allowed_transitions(state.screen()).iter().enumerate() {
        let _ = writeln!(out, "  {}. {}", index + 1, screen.title());
    }
    let _ = writeln!(out);

    let aircraft = match state.selected_aircraft() {
        Some(id) => crate::aircraft::aircraft_by_id(id)
            .map(|info| info.label)
            .unwrap_or(id),
        None => "(none selected)",
    };
    let _ = writeln!(out, "Aircraft: {}", aircraft);
    if state.screen() == Screen::AircraftSelection {
        let _ = writeln!(out, "Supported aircraft (only one):");
        for info in crate::aircraft::AIRCRAFT_CATALOG {
            let _ = writeln!(out, "  - {} :: {}", info.label, info.note);
        }
    }
    let setup = state.flight_setup();
    let _ = writeln!(out, "Flight setup:");
    let _ = writeln!(out, "  Airport     : {}", setup.airport_icao);
    let _ = writeln!(out, "  Runway      : {}", setup.runway_id);
    let _ = writeln!(out, "  Weather     : {}", setup.weather.label());
    let _ = writeln!(out, "  Time of day : {}", setup.time_of_day.label());
    let _ = writeln!(out, "  Start       : {}", setup.start_mode.label());
    let _ = writeln!(out, "  Speed       : {:.2}x", setup.sim_speed_factor);
    if state.screen() == Screen::FlightSetup {
        let _ = writeln!(out, "Airports available (demonstration catalogue):");
        for airport in crate::airport::AIRPORTS {
            let runways: Vec<&str> = airport.runways.iter().map(|r| r.id).collect();
            let _ = writeln!(
                out,
                "  - {} : {} [{}]",
                airport.icao,
                airport.name,
                runways.join(", ")
            );
        }
    }
    let _ = writeln!(out);

    if state.history().is_empty() {
        let _ = writeln!(out, "Enter a number to navigate, or 'q' to quit.");
    } else {
        let _ = writeln!(out, "Enter a number to navigate, 'b' to go back, or 'q' to quit.");
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::screen::Screen;

    #[test]
    fn menu_contains_labels_and_is_deterministic() {
        let state = UiState::default();
        let first = render_menu(&state);
        assert_eq!(first, render_menu(&state));
        assert_eq!(first, render_menu(&UiState::default()));
        assert!(first.contains("Main Menu"));
        assert!(first.contains("Aircraft Selection"));
        assert!(first.contains("Control Configuration"));
        assert!(first.contains("Graphics Settings"));
        assert!(first.contains("Flight setup:"));
        assert!(first.contains("LFPG"));
        assert!(first.contains("Cold and dark"));
    }

    #[test]
    fn menu_reflects_current_screen() {
        let mut state = UiState::default();
        state.navigate(Screen::AircraftSelection).unwrap();
        state.navigate(Screen::FlightSetup).unwrap();
        state.navigate(Screen::Simulation).unwrap();
        let text = render_menu(&state);
        assert!(text.contains("Simulation"));
        assert!(text.contains("Pause Menu"));
        assert!(text.contains("Debriefing"));
        assert!(text.contains("'b' to go back"));
    }
}
