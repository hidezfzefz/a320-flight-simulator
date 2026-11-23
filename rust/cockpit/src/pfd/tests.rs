//! PFD tests: completeness, provenance and state-change sensitivity.

use super::test_support::{
    assert_ids_present, assert_no_extra_values, assert_sensitive, assert_well_formed,
    fallback_state, flight_state, rotate_pitch, rotate_roll,
};
use super::*;
use instruments::compute_instruments;
use sim_types::state::AircraftState;

const IDS: &[&str] = &[
    "pfd.ias",
    "pfd.eas",
    "pfd.tas",
    "pfd.mach",
    "pfd.gs",
    "pfd.pitch",
    "pfd.roll",
    "pfd.g",
    "pfd.alpha",
    "pfd.beta",
    "pfd.press_alt",
    "pfd.radio_alt",
    "pfd.vsi",
    "pfd.heading",
    "pfd.track",
    "pfd.fd_roll",
    "pfd.fd_pitch",
    "pfd.sel_hdg",
    "pfd.sel_alt",
    "pfd.sel_spd",
    "pfd.fma_ap",
    "pfd.fma_fd",
    "pfd.fma_athr",
    "pfd.fma_lat",
    "pfd.fma_vert",
    "pfd.fma_arm_lat",
    "pfd.fma_arm_vert",
];

fn pitch_up(state: &mut AircraftState) {
    rotate_pitch(state, 9.0);
}

fn roll_right(state: &mut AircraftState) {
    rotate_roll(state, 9.0);
}

#[test]
fn pfd_advertises_every_reading_and_ascii_matches_display_list() {
    let state = flight_state();
    let list = render_pfd(&state);
    assert_eq!(list.screen, Screen::Pfd);
    assert_well_formed(&list);
    assert_ids_present(&list, IDS);
    assert_no_extra_values(&list, IDS);
    assert_eq!(list, render_pfd_data(&compute_instruments(&state)));
    assert_eq!(render_pfd_ascii(&state), render_pfd_data_ascii(&compute_instruments(&state)));
    assert_eq!(render_pfd(&state), render_pfd(&state));
}

#[test]
fn every_pfd_reading_follows_its_state_field() {
    let base = flight_state();
    let cases: &[(&str, fn(&mut AircraftState))] = &[
        ("pfd.ias", |s| s.physics.eas_m_s += 40.0),
        ("pfd.eas", |s| s.physics.eas_m_s += 40.0),
        ("pfd.tas", |s| s.physics.tas_m_s += 45.0),
        ("pfd.mach", |s| s.physics.mach += 0.1),
        ("pfd.gs", |s| s.nav.ground_speed_kt += 30.0),
        ("pfd.pitch", pitch_up),
        ("pfd.roll", roll_right),
        ("pfd.g", |s| s.physics.g_load += 0.4),
        ("pfd.alpha", |s| s.physics.alpha_rad += 0.1),
        ("pfd.beta", |s| s.physics.beta_rad += 0.1),
        ("pfd.press_alt", |s| s.physics.pressure_pa -= 6_000.0),
        ("pfd.radio_alt", |s| s.physics.position_ned[2] -= 200.0),
        ("pfd.vsi", |s| s.physics.velocity_ned[2] -= 3.0),
        ("pfd.heading", |s| s.nav.heading_true_deg += 12.0),
        ("pfd.track", |s| s.nav.track_deg += 14.0),
        ("pfd.fd_roll", |s| s.autoflight.selected_heading_deg += 9.0),
        ("pfd.fd_pitch", |s| s.autoflight.selected_altitude_ft += 500.0),
        ("pfd.sel_hdg", |s| s.autoflight.selected_heading_deg += 8.0),
        ("pfd.sel_alt", |s| s.autoflight.selected_altitude_ft += 500.0),
        ("pfd.sel_spd", |s| s.autoflight.selected_speed_kt += 20.0),
        ("pfd.fma_ap", |s| s.autoflight.engaged = false),
        ("pfd.fma_fd", |s| s.autoflight.flight_director_on = false),
        ("pfd.fma_athr", |s| s.autoflight.auto_thrust = true),
        ("pfd.fma_lat", |s| s.autoflight.active_lateral_mode += 1),
        ("pfd.fma_vert", |s| s.autoflight.active_vertical_mode += 1),
        ("pfd.fma_arm_lat", |s| s.autoflight.armed_lateral_mode += 1),
        ("pfd.fma_arm_vert", |s| s.autoflight.armed_vertical_mode += 1),
    ];
    assert_eq!(cases.len(), IDS.len(), "sensitivity matrix covers every PFD value");
    for (id, mutate) in cases {
        assert_sensitive(&base, id, mutate, render_pfd_data);
    }
}

fn first_thick_line(list: &DisplayList) -> (f64, f64, f64, f64) {
    for item in &list.items {
        if let DisplayItem::Shape(Shape::Line {
            x1,
            y1,
            x2,
            y2,
            width,
            ..
        }) = item
        {
            if (*width - STROKE_THICK).abs() < 1e-12 {
                return (*x1, *y1, *x2, *y2);
            }
        }
    }
    panic!("no thick line in PFD display list");
}

#[test]
fn attitude_and_fd_geometry_follow_state() {
    let base = flight_state();
    let baseline = render_pfd(&base);
    let horizon = first_thick_line(&baseline);

    let mut pitched = base;
    pitch_up(&mut pitched);
    assert_ne!(first_thick_line(&render_pfd(&pitched)), horizon);

    let mut fd_changed = base;
    fd_changed.autoflight.selected_heading_deg += 12.0;
    let fd_list = render_pfd(&fd_changed);
    assert_ne!(fd_list.items, baseline.items);
    assert_ne!(
        fd_list.value("pfd.fd_roll").unwrap().numeric,
        baseline.value("pfd.fd_roll").unwrap().numeric
    );
}

#[test]
fn fallbacks_are_labelled_with_instruments_reasons() {
    let list = render_pfd(&fallback_state());
    for id in ["pfd.pitch", "pfd.roll"] {
        match &list.value(id).unwrap().truth {
            Truth::Fallback { reason } => assert!(reason.contains("degenerate quaternion")),
            other => panic!("{} should be fallback-labelled, got {:?}", id, other),
        }
    }
    match &list.value("pfd.press_alt").unwrap().truth {
        Truth::Fallback { reason } => assert!(reason.contains("invalid static pressure")),
        other => panic!("pressure altitude should be fallback-labelled, got {:?}", other),
    }
    match &list.value("pfd.radio_alt").unwrap().truth {
        Truth::Fallback { reason } => assert!(reason.contains("radio altitude below terrain datum")),
        other => panic!("radio altitude should be fallback-labelled, got {:?}", other),
    }
    // Supersonic Mach is an extrapolation, not a substituted state field.
    assert_eq!(list.value("pfd.ias").unwrap().truth, Truth::Real);
    assert!(list.value("pfd.ias").unwrap().approximation.is_some());
    assert_eq!(list.value("pfd.heading").unwrap().truth, Truth::Real);
    assert!(list.ascii().contains("FALLBACK("));

    let clean = render_pfd(&flight_state());
    assert!(clean.fallback_values().is_empty());
    assert_eq!(clean.real_values().len(), IDS.len());

    // Restoring the primary state field removes the fallback and changes the
    // reading, proving the fallback itself is still state-traceable.
    let mut recovered = fallback_state();
    recovered.physics.quat = [1.0, 0.0, 0.0, 0.0];
    rotate_pitch(&mut recovered, 8.0);
    let recovered_list = render_pfd(&recovered);
    assert_eq!(
        recovered_list.value("pfd.pitch").unwrap().truth,
        Truth::Real
    );
    assert_ne!(
        recovered_list.value("pfd.pitch").unwrap().numeric,
        list.value("pfd.pitch").unwrap().numeric
    );
}
