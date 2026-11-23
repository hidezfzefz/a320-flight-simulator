//! ND tests: completeness, provenance and state-change sensitivity.

use crate::pfd::test_support::{
    assert_ids_present, assert_no_extra_values, assert_sensitive, assert_well_formed,
    fallback_state, flight_state,
};
use instruments::compute_instruments;
use sim_types::state::AircraftState;

use super::*;

const IDS: &[&str] = &[
    "nd.lat",
    "nd.lon",
    "nd.heading",
    "nd.track",
    "nd.gs",
    "nd.wpt",
    "nd.route_len",
    "nd.wind_dir",
    "nd.wind_spd",
    "nd.oat",
    "nd.vis",
    "nd.qnh",
];

fn other_waypoint(state: &mut AircraftState) {
    state.nav.active_waypoint = *b"KLAX    ";
}

#[test]
fn nd_advertises_every_reading_and_ascii_matches_display_list() {
    let state = flight_state();
    let list = render_nd(&state);
    assert_eq!(list.screen, Screen::Nd);
    assert_well_formed(&list);
    assert_ids_present(&list, IDS);
    assert_no_extra_values(&list, IDS);
    assert_eq!(list, render_nd_data(&compute_instruments(&state)));
    assert_eq!(render_nd_ascii(&state), render_nd_data_ascii(&compute_instruments(&state)));
    assert!(list.notes.iter().any(|n| n.contains("schematic")));
}

#[test]
fn every_nd_reading_follows_its_state_field() {
    let base = flight_state();
    let cases: &[(&str, fn(&mut AircraftState))] = &[
        ("nd.lat", |s| s.nav.latitude_deg += 0.5),
        ("nd.lon", |s| s.nav.longitude_deg += 0.5),
        ("nd.heading", |s| s.nav.heading_true_deg += 12.0),
        ("nd.track", |s| s.nav.track_deg += 14.0),
        ("nd.gs", |s| s.nav.ground_speed_kt += 30.0),
        ("nd.wpt", other_waypoint),
        ("nd.route_len", |s| s.nav.route_len += 2),
        ("nd.wind_dir", |s| s.weather.wind_direction_deg += 20.0),
        ("nd.wind_spd", |s| s.weather.wind_speed_kt += 10.0),
        ("nd.oat", |s| s.weather.temperature_c += 5.0),
        ("nd.vis", |s| s.weather.visibility_m += 1_000.0),
        ("nd.qnh", |s| s.weather.qnh_pa -= 500.0),
    ];
    assert_eq!(cases.len(), IDS.len());
    for (id, mutate) in cases {
        assert_sensitive(&base, id, mutate, render_nd_data);
    }
}

#[test]
fn waypoint_fallback_is_labelled() {
    let list = render_nd(&fallback_state());
    match &list.value("nd.wpt").unwrap().truth {
        Truth::Fallback { reason } => assert!(reason.contains("active waypoint unavailable")),
        other => panic!("waypoint should be fallback-labelled, got {:?}", other),
    }
    assert_eq!(list.value("nd.lat").unwrap().truth, Truth::Real);
    assert_eq!(list.fallback_values().len(), 1);
    assert!(render_nd(&flight_state()).fallback_values().is_empty());

    let mut recovered = fallback_state();
    recovered.nav.active_waypoint = *b"KSFO    ";
    let recovered_list = render_nd(&recovered);
    assert_eq!(recovered_list.value("nd.wpt").unwrap().truth, Truth::Real);
    assert_ne!(
        recovered_list.value("nd.wpt").unwrap().text,
        list.value("nd.wpt").unwrap().text
    );
}

#[test]
fn heading_geometry_follows_nav_heading() {
    let base = flight_state();
    let before = render_nd(&base);
    let mut changed = base;
    changed.nav.heading_true_deg += 30.0;
    let after = render_nd(&changed);

    fn shapes(list: &DisplayList) -> Vec<Shape> {
        list.items
            .iter()
            .filter_map(|item| match item {
                DisplayItem::Shape(s) => Some(s.clone()),
                _ => None,
            })
            .collect()
    }
    assert_ne!(shapes(&before), shapes(&after));
}
