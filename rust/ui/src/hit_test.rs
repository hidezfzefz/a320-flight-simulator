//! Deterministic, toolkit-independent hit-testing for the menu screens.
//!
//! A GUI passes a normalised pointer position `(x, y)` in `[0, 1]` (origin at
//! the top-left of the menu) to [`hit_test`]. The hit test is a pure function of
//! the current [`UiState`]: a static, documented grid of rectangles derived
//! from the same data that [`render_menu`](crate::render_menu) displays. There
//! is no clock, no randomness and no hidden state, and overlapping regions are
//! resolved by "last declared wins" so the result is always reproducible.
//!
//! A hit returns a [`MenuAction`]; applying it is the caller's choice. The
//! recommended path is [`AppFlow::handle_click`](crate::AppFlow::handle_click),
//! which applies the action through the *same* validated guided steps used by
//! the named methods — no validation is bypassed and no `AircraftState` is
//! written. The rectangles are exposed through [`menu_regions`] so a backend can
//! draw widgets that match the hit targets exactly.
//!
//! This is a layout model, not a GUI: it opens no window and draws no pixels.

#![forbid(unsafe_code)]

use crate::aircraft::A320;
use crate::airport::{airport_by_icao, AIRPORTS};
use crate::flight_setup::{StartMode, TimeOfDay, WeatherPreset};
use crate::screen::{allowed_transitions, Screen, UiState};

/// A normalised rectangle. Both axes run `0.0..=1.0`; `y` grows downwards.
#[derive(Copy, Clone, Debug, PartialEq)]
pub struct MenuRect {
    pub x0: f64,
    pub y0: f64,
    pub x1: f64,
    pub y1: f64,
}

impl MenuRect {
    pub const fn new(x0: f64, y0: f64, x1: f64, y1: f64) -> Self {
        Self { x0, y0, x1, y1 }
    }

    /// Non-finite and out-of-range coordinates are a miss, never a panic.
    pub fn contains(self, x: f64, y: f64) -> bool {
        x.is_finite()
            && y.is_finite()
            && x >= self.x0
            && x <= self.x1
            && y >= self.y0
            && y <= self.y1
    }

    /// Centre point, the canonical click position for a region.
    pub fn centre(self) -> (f64, f64) {
        ((self.x0 + self.x1) / 2.0, (self.y0 + self.y1) / 2.0)
    }
}

/// The only effects a menu click can request. Every variant is applied through
/// a validated `AppFlow` method; there is no raw `AircraftState` write.
#[derive(Copy, Clone, Debug, PartialEq)]
pub enum MenuAction {
    /// Follow one of the documented screen transitions (the "Available:" list
    /// rendered by `render_menu`).
    Navigate(Screen),
    /// Go back through the bounded screen history.
    Back,
    SelectA320,
    SelectAirport(&'static str),
    SelectRunway(&'static str),
    SetWeather(WeatherPreset),
    SetTime(TimeOfDay),
    SetStartMode(StartMode),
    SetSpeed(f64),
}

/// One drawable/clickable region. `label` is stable text a backend can render;
/// the hit test never depends on it.
#[derive(Clone, Debug, PartialEq)]
pub struct MenuRegion {
    pub rect: MenuRect,
    pub action: MenuAction,
    pub label: String,
}

/// Discrete speed buttons offered by the click layout. All lie inside the
/// `FlightSetup` speed bounds; the setter is still applied on every click.
pub const SPEED_PRESETS: [f64; 4] = [0.5, 1.0, 2.0, 5.0];

const ALL_WEATHER: [WeatherPreset; 5] = [
    WeatherPreset::Clear,
    WeatherPreset::Overcast,
    WeatherPreset::Rain,
    WeatherPreset::Thunderstorm,
    WeatherPreset::Fog,
];
const ALL_TIMES: [TimeOfDay; 4] = [TimeOfDay::Dawn, TimeOfDay::Day, TimeOfDay::Dusk, TimeOfDay::Night];
const ALL_START_MODES: [StartMode; 4] = [
    StartMode::ColdAndDark,
    StartMode::Powered,
    StartMode::ReadyForTakeoff,
    StartMode::InFlight,
];

// Navigation list: the same order as `render_menu`'s "Available:" section.
const NAV_X0: f64 = 0.05;
const NAV_X1: f64 = 0.40;
const NAV_Y0: f64 = 0.08;

// Selection grids. Airports on the left, the selected airport's runways on the
// right, conditions in four rows below. Rows never overlap by construction.
const LIST_X0: f64 = 0.05;
const AIRPORT_X1: f64 = 0.35;
const RUNWAY_X0: f64 = 0.40;
const RUNWAY_X1: f64 = 0.70;
const LIST_Y0: f64 = 0.28;

const CONDITION_X0: f64 = 0.05;
const CONDITION_STEP: f64 = 0.09;
const CONDITION_WIDTH: f64 = 0.08;
const CONDITION_Y: [f64; 4] = [0.72, 0.78, 0.84, 0.90];

const ROW_STEP: f64 = 0.05;
const ROW_HEIGHT: f64 = 0.04;
const AIRCRAFT_RECT: MenuRect = MenuRect { x0: LIST_X0, y0: 0.32, x1: NAV_X1, y1: 0.38 };
const BACK_RECT: MenuRect = MenuRect { x0: 0.75, y0: 0.96, x1: 0.95, y1: 1.0 };

fn row_rect(x0: f64, x1: f64, y0: f64, index: usize) -> MenuRect {
    let y = y0 + index as f64 * ROW_STEP;
    MenuRect::new(x0, y, x1, y + ROW_HEIGHT)
}

fn condition_rect(row: usize, column: usize) -> MenuRect {
    let x = CONDITION_X0 + column as f64 * CONDITION_STEP;
    let y = CONDITION_Y[row];
    MenuRect::new(x, y, x + CONDITION_WIDTH, y + ROW_HEIGHT)
}

/// Every clickable region on the current screen, in draw order. Later regions
/// win an overlap, so callers can use this order to render matching widgets.
pub fn menu_regions(state: &UiState) -> Vec<MenuRegion> {
    let mut regions = Vec::new();

    for (index, target) in allowed_transitions(state.screen()).iter().enumerate() {
        regions.push(MenuRegion {
            rect: row_rect(NAV_X0, NAV_X1, NAV_Y0, index),
            action: MenuAction::Navigate(*target),
            label: format!("{}. {}", index + 1, target.title()),
        });
    }

    match state.screen() {
        Screen::AircraftSelection => regions.push(MenuRegion {
            rect: AIRCRAFT_RECT,
            action: MenuAction::SelectA320,
            label: A320.label.to_string(),
        }),
        Screen::FlightSetup => {
            for (index, airport) in AIRPORTS.iter().enumerate() {
                regions.push(MenuRegion {
                    rect: row_rect(LIST_X0, AIRPORT_X1, LIST_Y0, index),
                    action: MenuAction::SelectAirport(airport.icao),
                    label: format!("Airport {}", airport.icao),
                });
            }
            // Runways belong to the airport currently on the form, so a click
            // can never pair a runway with the wrong airport.
            if let Some(airport) = airport_by_icao(&state.flight_setup().airport_icao) {
                for (index, runway) in airport.runways.iter().enumerate() {
                    regions.push(MenuRegion {
                        rect: row_rect(RUNWAY_X0, RUNWAY_X1, LIST_Y0, index),
                        action: MenuAction::SelectRunway(runway.id),
                        label: format!("Runway {}", runway.id),
                    });
                }
            }
            for (index, weather) in ALL_WEATHER.iter().enumerate() {
                regions.push(MenuRegion {
                    rect: condition_rect(0, index),
                    action: MenuAction::SetWeather(*weather),
                    label: format!("Weather {}", weather.label()),
                });
            }
            for (index, time) in ALL_TIMES.iter().enumerate() {
                regions.push(MenuRegion {
                    rect: condition_rect(1, index),
                    action: MenuAction::SetTime(*time),
                    label: format!("Time {}", time.label()),
                });
            }
            for (index, mode) in ALL_START_MODES.iter().enumerate() {
                regions.push(MenuRegion {
                    rect: condition_rect(2, index),
                    action: MenuAction::SetStartMode(*mode),
                    label: format!("Start {}", mode.label()),
                });
            }
            for (index, speed) in SPEED_PRESETS.iter().enumerate() {
                regions.push(MenuRegion {
                    rect: condition_rect(3, index),
                    action: MenuAction::SetSpeed(*speed),
                    label: format!("Speed {:.2}x", speed),
                });
            }
        }
        _ => {}
    }

    if !state.history().is_empty() {
        regions.push(MenuRegion {
            rect: BACK_RECT,
            action: MenuAction::Back,
            label: "b: Back".to_string(),
        });
    }

    regions
}

/// The full region under `(x, y)`, if any. Non-finite and out-of-range
/// coordinates return `None`.
pub fn region_at(state: &UiState, x: f64, y: f64) -> Option<MenuRegion> {
    menu_regions(state)
        .into_iter()
        .rev()
        .find(|region| region.rect.contains(x, y))
}

/// Resolve a click to an action. Pure, deterministic and side-effect free.
pub fn hit_test(state: &UiState, x: f64, y: f64) -> Option<MenuAction> {
    region_at(state, x, y).map(|region| region.action)
}

#[cfg(test)]
mod tests {
    use super::*;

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
            _ => panic!("layout test only covers the setup screens"),
        }
        state
    }

    #[test]
    fn layout_is_deterministic_and_centres_resolve() {
        for screen in [Screen::MainMenu, Screen::AircraftSelection, Screen::FlightSetup] {
            let state = state_at(screen);
            let regions = menu_regions(&state);
            assert_eq!(regions, menu_regions(&state), "{:?} layout drifted", screen);
            assert!(!regions.is_empty());
            for region in &regions {
                let (x, y) = region.rect.centre();
                assert_eq!(region_at(&state, x, y).as_ref(), Some(region), "{:?}", region.label);
                assert_eq!(hit_test(&state, x, y), Some(region.action));
            }
        }
    }

    #[test]
    fn invalid_coordinates_never_hit() {
        let state = state_at(Screen::FlightSetup);
        for (x, y) in [
            (f64::NAN, 0.5),
            (0.5, f64::NAN),
            (f64::INFINITY, 0.5),
            (-0.1, 0.5),
            (1.1, 0.5),
            (0.5, -0.1),
            (0.5, 1.1),
        ] {
            assert_eq!(hit_test(&state, x, y), None, "({}, {})", x, y);
        }
    }
}
