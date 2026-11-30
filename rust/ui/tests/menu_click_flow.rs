//! Public-API tests for deterministic menu click dispatch on `ui::AppFlow`.
//!
//! A GUI backend renders [`AppFlow::regions`] and forwards normalised pointer
//! positions to [`AppFlow::handle_click`]. These tests drive that exact path:
//! from a main menu click to a fully validated `FlightSetup`, through
//! pause/debrief, and verify that misses and rejected clicks are harmless.
//! Run with `cargo test -p ui`.

use sim_types::SimError;
use ui::{
    hit_test, AppFlow, FlightSetup, MenuAction, Screen, StartMode, TimeOfDay, WeatherPreset,
};

/// Click the centre of the region producing `action` on the current screen.
fn click_action(flow: &mut AppFlow, action: MenuAction) {
    let region = flow
        .region_for_action(action)
        .unwrap_or_else(|| panic!("no click region for {:?} on {:?}", action, flow.screen()));
    let (x, y) = region.rect.centre();
    assert!(
        flow.handle_click(x, y).unwrap(),
        "centre of '{}' did not hit",
        region.label
    );
}

fn centre_for(flow: &AppFlow, action: MenuAction) -> (f64, f64) {
    flow.region_for_action(action)
        .unwrap_or_else(|| panic!("no click region for {:?} on {:?}", action, flow.screen()))
        .rect
        .centre()
}

#[test]
fn menu_regions_are_deterministic_and_centres_resolve() {
    let mut flow = AppFlow::new();

    // Main menu: the click list is the rendered "Available:" list.
    assert_eq!(flow.screen(), Screen::MainMenu);
    let regions = flow.regions();
    assert_eq!(regions, flow.regions());
    assert_eq!(regions.len(), 3);
    assert_eq!(regions[0].action, MenuAction::Navigate(Screen::AircraftSelection));
    assert!(regions.iter().all(|region| region.label.contains(". ")));
    for region in &regions {
        let (x, y) = region.rect.centre();
        assert_eq!(hit_test::hit_test(flow.state(), x, y), Some(region.action));
    }

    // Aircraft selection adds the labelled A320 button; flight setup adds the
    // airport, runway and condition grids. None of them overlap.
    click_action(&mut flow, MenuAction::Navigate(Screen::AircraftSelection));
    let selection = flow.regions();
    assert!(selection.iter().any(|region| region.action == MenuAction::SelectA320));
    click_action(&mut flow, MenuAction::Navigate(Screen::FlightSetup));
    let setup_regions = flow.regions();
    assert_eq!(setup_regions, flow.regions());
    for left in &setup_regions {
        for right in &setup_regions {
            if std::ptr::eq(left, right) {
                continue;
            }
            assert!(
                left.rect.x1 <= right.rect.x0
                    || right.rect.x1 <= left.rect.x0
                    || left.rect.y1 <= right.rect.y0
                    || right.rect.y1 <= left.rect.y0,
                "overlapping regions: '{}' and '{}'",
                left.label,
                right.label
            );
        }
    }
    assert!(setup_regions
        .iter()
        .any(|region| region.action == MenuAction::SelectAirport("EGLL")));
    assert!(setup_regions
        .iter()
        .any(|region| region.action == MenuAction::SelectRunway("08L")));
    assert!(setup_regions
        .iter()
        .any(|region| region.action == MenuAction::SetSpeed(1.0)));
}

#[test]
fn click_sequence_produces_a_validated_flight_setup() {
    let mut flow = AppFlow::new();
    assert!(flow.validated_setup().is_err(), "no A320 selected yet");

    // Main menu -> aircraft -> A320 -> flight setup.
    click_action(&mut flow, MenuAction::Navigate(Screen::AircraftSelection));
    click_action(&mut flow, MenuAction::SelectA320);
    click_action(&mut flow, MenuAction::Navigate(Screen::FlightSetup));

    // Airport first: the runway grid then shows that airport's runways.
    click_action(&mut flow, MenuAction::SelectAirport("EGLL"));
    assert!(!flow.regions().iter().any(|r| r.action == MenuAction::SelectRunway("28R")));
    click_action(&mut flow, MenuAction::SelectRunway("27R"));

    // Four condition buttons applied in one batched click sequence.
    let clicks = [
        centre_for(&flow, MenuAction::SetWeather(WeatherPreset::Overcast)),
        centre_for(&flow, MenuAction::SetTime(TimeOfDay::Dusk)),
        centre_for(&flow, MenuAction::SetStartMode(StartMode::ReadyForTakeoff)),
        centre_for(&flow, MenuAction::SetSpeed(2.0)),
    ];
    assert_eq!(flow.handle_clicks(&clicks).unwrap(), 4);

    // Clicking "Simulation" goes through the strict cockpit gate.
    click_action(&mut flow, MenuAction::Navigate(Screen::Simulation));
    assert_eq!(flow.screen(), Screen::Simulation);
    assert!(flow.is_launched());

    let expected = FlightSetup {
        airport_icao: "EGLL".to_string(),
        runway_id: "27R".to_string(),
        weather: WeatherPreset::Overcast,
        time_of_day: TimeOfDay::Dusk,
        start_mode: StartMode::ReadyForTakeoff,
        sim_speed_factor: 2.0,
    };
    assert!(expected.validate().is_ok());
    assert_eq!(flow.validated_setup().unwrap(), expected);
    assert_eq!(flow.into_setup().unwrap(), expected);
}

#[test]
fn click_sequence_covers_pause_debrief_and_restart() {
    let mut flow = AppFlow::new();
    for action in [
        MenuAction::Navigate(Screen::AircraftSelection),
        MenuAction::SelectA320,
        MenuAction::Navigate(Screen::FlightSetup),
        MenuAction::Navigate(Screen::Simulation),
    ] {
        click_action(&mut flow, action);
    }
    let setup = flow.validated_setup().unwrap();

    click_action(&mut flow, MenuAction::Navigate(Screen::PauseMenu));
    assert_eq!(flow.screen(), Screen::PauseMenu);
    click_action(&mut flow, MenuAction::Navigate(Screen::Simulation));
    assert_eq!(flow.screen(), Screen::Simulation);
    click_action(&mut flow, MenuAction::Navigate(Screen::Debriefing));
    assert_eq!(flow.screen(), Screen::Debriefing);
    assert_eq!(flow.validated_setup().unwrap(), setup);

    // Debrief -> FlightSetup -> Simulation is a restart using only clicks.
    click_action(&mut flow, MenuAction::Navigate(Screen::FlightSetup));
    click_action(&mut flow, MenuAction::Navigate(Screen::Simulation));
    assert_eq!(flow.screen(), Screen::Simulation);
    assert_eq!(flow.validated_setup().unwrap(), setup);

    click_action(&mut flow, MenuAction::Navigate(Screen::PauseMenu));
    click_action(&mut flow, MenuAction::Navigate(Screen::MainMenu));
    assert_eq!(flow.screen(), Screen::MainMenu);
    assert!(!flow.is_launched());
}

#[test]
fn missed_and_rejected_clicks_leave_the_flow_unchanged() {
    let mut flow = AppFlow::new();
    let before = flow.clone();
    assert!(!flow.handle_click(f64::NAN, 0.5).unwrap());
    assert!(!flow.handle_click(0.5, f64::INFINITY).unwrap());
    assert!(!flow.handle_click(-0.1, 0.5).unwrap());
    assert!(!flow.handle_click(1.5, 0.5).unwrap());
    assert!(!flow.handle_click(0.5, 0.5).unwrap());
    assert_eq!(flow, before);

    // A condition button computed on the setup screen is dead space on the
    // main menu; a miss is never an error.
    let mut reference = AppFlow::new();
    for action in [
        MenuAction::Navigate(Screen::AircraftSelection),
        MenuAction::SelectA320,
        MenuAction::Navigate(Screen::FlightSetup),
    ] {
        click_action(&mut reference, action);
    }
    let (x, y) = centre_for(&reference, MenuAction::SetWeather(WeatherPreset::Fog));
    assert!(!flow.handle_click(x, y).unwrap());
    assert_eq!(flow, before);

    // Reaching FlightSetup without selecting the A320: the cockpit click is a
    // hit but is rejected, and the flow stays byte-for-byte unchanged.
    click_action(&mut flow, MenuAction::Navigate(Screen::AircraftSelection));
    click_action(&mut flow, MenuAction::Navigate(Screen::FlightSetup));
    let blocked = flow.clone();
    let (x, y) = centre_for(&flow, MenuAction::Navigate(Screen::Simulation));
    assert!(matches!(
        flow.handle_click(x, y),
        Err(SimError::InvalidConfiguration(_))
    ));
    assert_eq!(flow, blocked);
    assert_eq!(flow.screen(), Screen::FlightSetup);
}
