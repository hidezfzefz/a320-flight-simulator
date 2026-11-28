//! Navigation Display renderer.
//!
//! Uses only the instruments snapshot: aircraft position comes from
//! `nav.latitude_deg` / `nav.longitude_deg` as carried by
//! `NavigationDisplay`, heading/track from the attitude block, route/active
//! waypoint from `nav.active_waypoint` / `nav.route_len`, and wind from
//! `weather.wind_direction_deg` / `weather.wind_speed_kt`.
//!
//! Fidelity: this is a **schematic heading-up** display. No bearing-to-waypoint
//! computation, map projection, navaid geometry or terrain is available in
//! the supplied state, so none is invented; the route leg is drawn as a
//! schematic line to a waypoint symbol. The readout itself is real state data.

#[cfg(test)]
mod tests;

pub use crate::pfd::display_list::{
    Color, DisplayBuilder, DisplayItem, DisplayList, DisplayValue, Screen, Shape, TextAlign,
    TextItem, TextLayout, Truth,
};

use crate::pfd::display_list::{label_layout, reading_layout, truth_from_notes};
use instruments::{compute_instruments, InstrumentData};
use sim_types::state::AircraftState;

const STROKE_THIN: f64 = 0.002;
const STROKE_THICK: f64 = 0.005;
const WAYPOINT_NOTE: &str =
    "ND route line is schematic: no bearing-to-waypoint or map projection is computed";

const SRC_LAT: &[&str] = &["nav.latitude_deg"];
const SRC_LON: &[&str] = &["nav.longitude_deg"];
const SRC_HEADING: &[&str] = &["nav.heading_true_deg"];
const SRC_TRACK: &[&str] = &["nav.track_deg"];
const SRC_GS: &[&str] = &["nav.ground_speed_kt"];
const SRC_WPT: &[&str] = &["nav.active_waypoint"];
const SRC_ROUTE: &[&str] = &["nav.route_len"];
const SRC_WIND_DIR: &[&str] = &["weather.wind_direction_deg"];
const SRC_WIND_SPD: &[&str] = &["weather.wind_speed_kt"];
const SRC_OAT: &[&str] = &["weather.temperature_c"];
const SRC_VIS: &[&str] = &["weather.visibility_m"];
const SRC_QNH: &[&str] = &["weather.qnh_pa"];

fn view(value: f64, min: f64, max: f64) -> f64 {
    if value.is_finite() {
        value.clamp(min, max)
    } else {
        (min + max) * 0.5
    }
}

/// Renders an ND for the supplied state, computing the instrument snapshot.
pub fn render_nd(state: &AircraftState) -> DisplayList {
    render_nd_data(&compute_instruments(state))
}

/// Renders an ND from an existing instruments snapshot (read-only).
pub fn render_nd_data(data: &InstrumentData) -> DisplayList {
    let mut b = DisplayBuilder::new();
    let nav = &data.navigation;
    let heading = data.attitude.heading_true_deg;

    b.rect(0.01, 0.01, 0.98, 0.98, Color::Secondary, false);
    b.annotation("ND (heading up, schematic)", label_layout(0.02, 0.03, Color::Secondary));

    // ---- Heading ring, rotated by the real nav heading --------------------
    let ring_cx = 0.50;
    let ring_cy = 0.42;
    let ring_r = 0.27;
    b.circle(ring_cx, ring_cy, ring_r, Color::Secondary, false);
    for tick in [-90.0, -45.0, 0.0, 45.0, 90.0] {
        let mark_heading = (heading + tick).rem_euclid(360.0);
        let angle = mark_heading.to_radians();
        let x = view(ring_cx + ring_r * angle.sin(), 0.02, 0.98);
        let y = view(ring_cy - ring_r * angle.cos(), 0.02, 0.98);
        b.line(x, y, view(x + 0.01 * angle.sin(), 0.02, 0.98),
            view(y - 0.01 * angle.cos(), 0.02, 0.98), Color::Primary, STROKE_THIN);
        b.annotation(
            format!("{:03}", mark_heading.round() as i64),
            TextLayout {
                x: view(x + 0.025 * angle.sin(), 0.02, 0.98),
                y: view(y - 0.025 * angle.cos(), 0.02, 0.98),
                size: 0.019,
                align: TextAlign::Center,
                color: Color::Secondary,
            },
        );
    }

    // ---- Aircraft symbol (always centred in heading-up mode) -------------
    b.polyline(
        vec![(0.50, 0.37), (0.46, 0.47), (0.50, 0.44), (0.54, 0.47), (0.50, 0.37)],
        Color::Accent,
        STROKE_THICK,
    );

    // ---- Route leg to the active waypoint (schematic, no bearing) --------
    let waypoint_truth = truth_from_notes(data, "active waypoint unavailable");
    b.line(0.50, 0.37, 0.50, 0.17, Color::Accent, STROKE_THIN);
    b.circle(0.50, 0.15, 0.014, Color::Accent, false);
    b.text(
        "nd.wpt",
        "TO WAYPOINT",
        nav.active_waypoint.clone(),
        label_layout(0.56, 0.13, Color::Accent),
        SRC_WPT,
        waypoint_truth,
        Some("waypoint label only; no bearing or distance is computed"),
    );
    b.integer(
        "nd.route_len",
        "ROUTE LEN",
        nav.route_len as f64,
        "legs",
        label_layout(0.56, 0.17, Color::Primary),
        SRC_ROUTE,
        Truth::Real,
        None,
    );

    // ---- Wind arrow: direction and length both from weather state --------
    let wind_dir_rad = nav.wind_direction_deg.to_radians();
    let wind_len = view(nav.wind_speed_kt / 50.0, 0.02, 0.12);
    let wx = 0.12;
    let wy = 0.84;
    let tip_x = view(wx + wind_len * wind_dir_rad.sin(), 0.02, 0.98);
    let tip_y = view(wy - wind_len * wind_dir_rad.cos(), 0.02, 0.98);
    b.line(wx, wy, tip_x, tip_y, Color::Secondary, STROKE_THICK);
    b.polyline(
        vec![
            (tip_x - 0.012 * wind_dir_rad.cos(), tip_y - 0.012 * wind_dir_rad.sin()),
            (tip_x, tip_y),
            (tip_x + 0.012 * wind_dir_rad.cos(), tip_y + 0.012 * wind_dir_rad.sin()),
        ],
        Color::Secondary,
        STROKE_THIN,
    );

    // ---- Position / heading / track block --------------------------------
    b.number(
        "nd.lat",
        "LAT",
        nav.latitude_deg,
        "deg",
        4,
        reading_layout(0.35, 0.74, Color::Primary),
        SRC_LAT,
        Truth::Real,
        Some("raw nav latitude readout; no map projection"),
    );
    b.number(
        "nd.lon",
        "LON",
        nav.longitude_deg,
        "deg",
        4,
        reading_layout(0.55, 0.74, Color::Primary),
        SRC_LON,
        Truth::Real,
        Some("raw nav longitude readout; no map projection"),
    );
    b.number(
        "nd.heading",
        "HDG TRUE",
        heading,
        "deg",
        1,
        label_layout(0.04, 0.70, Color::Accent),
        SRC_HEADING,
        Truth::Real,
        Some("true heading; magnetic variation not modelled"),
    );
    b.number(
        "nd.track",
        "TRACK",
        data.attitude.track_deg,
        "deg",
        1,
        label_layout(0.04, 0.74, Color::Primary),
        SRC_TRACK,
        Truth::Real,
        None,
    );
    b.number(
        "nd.gs",
        "GS",
        data.airspeed.ground_speed_kt,
        "kt",
        1,
        label_layout(0.04, 0.78, Color::Primary),
        SRC_GS,
        Truth::Real,
        None,
    );

    // ---- Wind / weather block ---------------------------------------------
    b.number(
        "nd.wind_dir",
        "WIND DIR",
        nav.wind_direction_deg,
        "deg",
        1,
        label_layout(0.68, 0.70, Color::Primary),
        SRC_WIND_DIR,
        Truth::Real,
        None,
    );
    b.number(
        "nd.wind_spd",
        "WIND SPD",
        nav.wind_speed_kt,
        "kt",
        1,
        label_layout(0.68, 0.74, Color::Primary),
        SRC_WIND_SPD,
        Truth::Real,
        None,
    );
    b.number(
        "nd.oat",
        "OAT",
        nav.outside_air_temp_c,
        "C",
        1,
        label_layout(0.68, 0.78, Color::Primary),
        SRC_OAT,
        Truth::Real,
        None,
    );
    b.integer(
        "nd.vis",
        "VISIBILITY",
        nav.visibility_m,
        "m",
        label_layout(0.68, 0.82, Color::Primary),
        SRC_VIS,
        Truth::Real,
        None,
    );
    b.number(
        "nd.qnh",
        "QNH",
        nav.qnh_pa,
        "Pa",
        0,
        label_layout(0.68, 0.86, Color::Primary),
        SRC_QNH,
        Truth::Real,
        None,
    );

    let mut notes = data.notes.clone();
    notes.push(WAYPOINT_NOTE.to_string());
    b.finish(Screen::Nd, notes)
}

/// ASCII fallback built from the same display list the renderer would draw.
pub fn render_nd_data_ascii(data: &InstrumentData) -> String {
    render_nd_data(data).ascii()
}

/// ASCII fallback for a state (computes the snapshot first).
pub fn render_nd_ascii(state: &AircraftState) -> String {
    render_nd(state).ascii()
}

/// Stable view handle for the Phase 4 integration contract.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct NdView;

impl NdView {
    pub fn new() -> Self {
        Self
    }

    /// Produce the ND display list from an existing instruments snapshot.
    pub fn render(&self, data: &InstrumentData) -> DisplayList {
        render_nd_data(data)
    }

    /// Convenience: compute the snapshot from a state, then render.
    pub fn render_state(&self, state: &AircraftState) -> DisplayList {
        render_nd(state)
    }

    pub fn ascii(&self, data: &InstrumentData) -> String {
        render_nd_data_ascii(data)
    }
}
