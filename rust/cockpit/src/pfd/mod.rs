//! Primary Flight Display renderer.
//!
//! Consumes only [`instruments::compute_instruments`] output (optionally via
//! [`InstrumentData`] supplied by the caller) and produces a backend-neutral
//! [`DisplayList`] plus an [`ascii`](DisplayList::ascii) text fallback. It
//! never reads or writes `AircraftState` itself.
//!
//! Fidelity: the PFD shows the state-derived values computed by the
//! instruments layer (attitude from `physics.quat`, airspeed from
//! `physics.eas_m_s`/`mach`, pressure altitude, VSI, nav heading/track, FD
//! commands and FMA decoding). Airbus-specific tape/logic fidelity is **not**
//! claimed; tick spacing and panel positions are presentation geometry only.

pub mod display_list;

#[cfg(test)]
pub(crate) mod test_support;
#[cfg(test)]
mod tests;

pub use display_list::{
    Color, DisplayBuilder, DisplayItem, DisplayList, DisplayValue, Screen, Shape, TextAlign,
    TextItem, TextLayout, Truth,
};

use display_list::{label_layout, reading_layout, truth_from_notes};
use instruments::{compute_instruments, InstrumentData};
use sim_types::state::AircraftState;

// Presentation geometry. These are layout scales, never displayed values.
const PITCH_TO_VIEW: f64 = 0.011;
const SPEED_TO_VIEW: f64 = 0.0012;
const ALT_TO_VIEW: f64 = 0.000_035;
const VSI_TO_VIEW: f64 = 0.000_16;
const HEADING_TO_VIEW: f64 = 0.0011;
const FD_PITCH_TO_VIEW: f64 = 0.008;
const STROKE_THIN: f64 = 0.002;
const STROKE_THICK: f64 = 0.005;

// Provenance: state fields behind each instruments value.
const SRC_IAS: &[&str] = &["physics.eas_m_s", "physics.mach"];
const SRC_EAS: &[&str] = &["physics.eas_m_s"];
const SRC_TAS: &[&str] = &["physics.tas_m_s"];
const SRC_MACH: &[&str] = &["physics.mach"];
const SRC_GS: &[&str] = &["nav.ground_speed_kt"];
const SRC_PITCH: &[&str] = &["physics.quat"];
const SRC_ROLL: &[&str] = &["physics.quat"];
const SRC_G: &[&str] = &["physics.g_load"];
const SRC_ALPHA: &[&str] = &["physics.alpha_rad"];
const SRC_BETA: &[&str] = &["physics.beta_rad"];
const SRC_PRESS_ALT: &[&str] = &["physics.pressure_pa", "physics.position_ned[2]"];
const SRC_RADIO_ALT: &[&str] = &["physics.position_ned[2]", "physics.ground_elevation_m"];
const SRC_VSI: &[&str] = &["physics.velocity_ned[2]"];
const SRC_HEADING: &[&str] = &["nav.heading_true_deg"];
const SRC_TRACK: &[&str] = &["nav.track_deg"];
const SRC_FD_ROLL: &[&str] = &["autoflight.selected_heading_deg", "nav.heading_true_deg"];
const SRC_FD_PITCH: &[&str] = &[
    "autoflight.selected_altitude_ft",
    "autoflight.selected_speed_kt",
    "physics.pressure_pa",
    "physics.velocity_ned[2]",
    "physics.eas_m_s",
    "physics.mach",
];
const SRC_SEL_HDG: &[&str] = &["autoflight.selected_heading_deg"];
const SRC_SEL_ALT: &[&str] = &["autoflight.selected_altitude_ft"];
const SRC_SEL_SPD: &[&str] = &["autoflight.selected_speed_kt"];
const SRC_AP: &[&str] = &["autoflight.engaged"];
const SRC_FD: &[&str] = &["autoflight.flight_director_on"];
const SRC_ATHR: &[&str] = &["autoflight.auto_thrust"];
const SRC_LAT_MODE: &[&str] = &["autoflight.active_lateral_mode"];
const SRC_VERT_MODE: &[&str] = &["autoflight.active_vertical_mode"];
const SRC_ARM_LAT: &[&str] = &["autoflight.armed_lateral_mode"];
const SRC_ARM_VERT: &[&str] = &["autoflight.armed_vertical_mode"];

const APPROX_IAS: &str = "subsonic EAS-to-IAS correction; no installation error";
const APPROX_HEADING: &str = "true heading; magnetic variation not modelled";
const APPROX_FD: &str = "FD bars from FCU selections, not a certified guidance law";
const APPROX_FMA: &str = "mode labels mirror instruments::fma code convention";

/// Geometry-only guard: keeps drawable coordinates inside the normalised view
/// even if a state value is non-finite. The displayed text is never changed.
fn view(value: f64, min: f64, max: f64) -> f64 {
    if value.is_finite() {
        value.clamp(min, max)
    } else {
        (min + max) * 0.5
    }
}

/// Renders a PFD for the supplied state, computing the instrument snapshot.
pub fn render_pfd(state: &AircraftState) -> DisplayList {
    render_pfd_data(&compute_instruments(state))
}

/// Renders a PFD from an existing instruments snapshot (read-only).
pub fn render_pfd_data(data: &InstrumentData) -> DisplayList {
    let mut b = DisplayBuilder::new();

    // Panel frame and region dividers (static presentation geometry).
    b.rect(0.01, 0.01, 0.98, 0.98, Color::Secondary, false);
    b.line(0.02, 0.84, 0.98, 0.84, Color::Secondary, STROKE_THIN);
    b.line(0.34, 0.02, 0.34, 0.84, Color::Secondary, STROKE_THIN);
    b.line(0.66, 0.02, 0.66, 0.84, Color::Secondary, STROKE_THIN);
    b.annotation("PFD", label_layout(0.02, 0.03, Color::Secondary));

    let attitude_truth = truth_from_notes(data, "degenerate quaternion");
    let altitude_truth = truth_from_notes(data, "invalid static pressure");
    let radio_truth = truth_from_notes(data, "radio altitude below terrain datum");

    // ---- Attitude indicator -----------------------------------------------
    let cx = 0.5;
    let cy = 0.46;
    let pitch = data.attitude.pitch_deg;
    let roll = data.attitude.roll_deg;
    let horizon_y = view(0.46 - pitch * PITCH_TO_VIEW, 0.10, 0.82);
    let roll_rad = roll.to_radians();
    let half_span = 0.14 * roll_rad.cos();
    let half_tilt = 0.14 * roll_rad.sin();
    b.line(
        cx - half_span,
        horizon_y - half_tilt,
        cx + half_span,
        horizon_y + half_tilt,
        Color::Primary,
        STROKE_THICK,
    );
    b.circle(cx, cy, 0.012, Color::Accent, false);
    b.line(cx - 0.08, cy, cx - 0.02, cy, Color::Accent, STROKE_THIN);
    b.line(cx + 0.02, cy, cx + 0.08, cy, Color::Accent, STROKE_THIN);

    // ---- Airspeed tape (tape centred on the FCU-selected speed) -----------
    let speed_x = 0.18;
    let selected_speed = data.fma.selected_speed_kt;
    let speed_y = view(
        0.46 - (data.airspeed.ias_kt - selected_speed) * SPEED_TO_VIEW,
        0.12,
        0.80,
    );
    b.line(speed_x + 0.05, 0.10, speed_x + 0.05, 0.82, Color::Secondary, STROKE_THIN);
    b.rect(speed_x - 0.01, speed_y - 0.02, 0.10, 0.04, Color::Accent, false);
    b.number(
        "pfd.ias",
        "IAS",
        data.airspeed.ias_kt,
        "kt",
        1,
        reading_layout(speed_x + 0.11, speed_y + 0.011, Color::Accent),
        SRC_IAS,
        Truth::Real,
        Some(APPROX_IAS),
    );
    b.number(
        "pfd.eas",
        "EAS",
        data.airspeed.eas_kt,
        "kt",
        1,
        label_layout(0.03, 0.90, Color::Primary),
        SRC_EAS,
        Truth::Real,
        None,
    );
    b.number(
        "pfd.tas",
        "TAS",
        data.airspeed.tas_kt,
        "kt",
        1,
        label_layout(0.03, 0.93, Color::Primary),
        SRC_TAS,
        Truth::Real,
        None,
    );
    b.number(
        "pfd.mach",
        "MACH",
        data.airspeed.mach,
        "",
        3,
        label_layout(0.12, 0.90, Color::Primary),
        SRC_MACH,
        Truth::Real,
        Some(APPROX_IAS),
    );
    b.number(
        "pfd.gs",
        "GS",
        data.airspeed.ground_speed_kt,
        "kt",
        1,
        label_layout(0.12, 0.93, Color::Primary),
        SRC_GS,
        Truth::Real,
        None,
    );

    // ---- Attitude cross-check values --------------------------------------
    b.number(
        "pfd.pitch",
        "PITCH",
        pitch,
        "deg",
        1,
        label_layout(0.36, 0.58, Color::Primary),
        SRC_PITCH,
        attitude_truth.clone(),
        None,
    );
    b.number(
        "pfd.roll",
        "ROLL",
        roll,
        "deg",
        1,
        label_layout(0.36, 0.61, Color::Primary),
        SRC_ROLL,
        attitude_truth.clone(),
        None,
    );
    b.number(
        "pfd.g",
        "G",
        data.attitude.load_factor_g,
        "g",
        2,
        label_layout(0.36, 0.64, Color::Primary),
        SRC_G,
        Truth::Real,
        None,
    );
    b.number(
        "pfd.alpha",
        "AOA",
        data.attitude.alpha_deg,
        "deg",
        1,
        label_layout(0.36, 0.67, Color::Primary),
        SRC_ALPHA,
        Truth::Real,
        None,
    );
    b.number(
        "pfd.beta",
        "BETA",
        data.attitude.beta_deg,
        "deg",
        1,
        label_layout(0.36, 0.70, Color::Primary),
        SRC_BETA,
        Truth::Real,
        None,
    );

    // ---- Altitude tape and vertical speed ---------------------------------
    let alt_x = 0.72;
    let selected_altitude = data.fma.selected_altitude_ft;
    let altitude_y = view(
        0.46 - (data.altitude.pressure_altitude_ft - selected_altitude) * ALT_TO_VIEW,
        0.12,
        0.80,
    );
    b.line(alt_x - 0.04, 0.10, alt_x - 0.04, 0.82, Color::Secondary, STROKE_THIN);
    b.rect(alt_x - 0.06, altitude_y - 0.02, 0.10, 0.04, Color::Accent, false);
    b.integer(
        "pfd.press_alt",
        "PRESS ALT",
        data.altitude.pressure_altitude_ft,
        "ft",
        label_layout(alt_x - 0.02, altitude_y + 0.011, Color::Accent),
        SRC_PRESS_ALT,
        altitude_truth,
        None,
    );
    b.integer(
        "pfd.radio_alt",
        "RADIO ALT",
        data.altitude.radio_altitude_ft,
        "ft",
        label_layout(0.83, 0.90, Color::Primary),
        SRC_RADIO_ALT,
        radio_truth,
        None,
    );
    let vsi_y = view(0.46 - data.altitude.vertical_speed_fpm * VSI_TO_VIEW, 0.14, 0.78);
    b.circle(0.93, 0.46, 0.05, Color::Secondary, false);
    b.line(0.93, 0.46, 0.96, vsi_y, Color::Accent, STROKE_THICK);
    b.integer(
        "pfd.vsi",
        "V/S",
        data.altitude.vertical_speed_fpm,
        "fpm",
        label_layout(0.83, 0.93, Color::Primary),
        SRC_VSI,
        Truth::Real,
        None,
    );

    // ---- Heading tape ------------------------------------------------------
    let heading = data.attitude.heading_true_deg;
    for tick in [-60.0, -30.0, 0.0, 30.0, 60.0] {
        let x = view(0.5 + tick * HEADING_TO_VIEW, 0.05, 0.95);
        let hdg_mark = (heading + tick).rem_euclid(360.0);
        b.line(x, 0.07, x, 0.10, Color::Secondary, STROKE_THIN);
        b.annotation(
            format!("{:03}", hdg_mark.round() as i64),
            TextLayout {
                x,
                y: 0.115,
                size: 0.020,
                align: TextAlign::Center,
                color: Color::Secondary,
            },
        );
    }
    b.rect(0.47, 0.045, 0.06, 0.025, Color::Accent, false);
    b.number(
        "pfd.heading",
        "HDG TRUE",
        heading,
        "deg",
        1,
        label_layout(0.36, 0.73, Color::Primary),
        SRC_HEADING,
        Truth::Real,
        Some(APPROX_HEADING),
    );
    b.number(
        "pfd.track",
        "TRACK",
        data.attitude.track_deg,
        "deg",
        1,
        label_layout(0.36, 0.76, Color::Primary),
        SRC_TRACK,
        Truth::Real,
        None,
    );

    // ---- Flight director bars ---------------------------------------------
    let fd_roll = data.fma.fd_roll_command_deg;
    let fd_pitch = data.fma.fd_pitch_command_deg;
    let fd_y = view(0.46 - fd_pitch * FD_PITCH_TO_VIEW, 0.22, 0.70);
    let fd_rad = fd_roll.to_radians();
    let fd_dx = 0.11 * fd_rad.cos();
    let fd_dy = 0.11 * fd_rad.sin();
    b.line(cx - fd_dx, fd_y - fd_dy, cx + fd_dx, fd_y + fd_dy, Color::Accent, STROKE_THICK);
    b.line(cx, fd_y - 0.03, cx, fd_y + 0.03, Color::Accent, STROKE_THIN);
    b.number(
        "pfd.fd_roll",
        "FD ROLL",
        fd_roll,
        "deg",
        1,
        label_layout(0.68, 0.60, Color::Accent),
        SRC_FD_ROLL,
        Truth::Real,
        Some(APPROX_FD),
    );
    b.number(
        "pfd.fd_pitch",
        "FD PITCH",
        fd_pitch,
        "deg",
        1,
        label_layout(0.68, 0.63, Color::Accent),
        SRC_FD_PITCH,
        Truth::Real,
        Some(APPROX_FD),
    );
    b.number(
        "pfd.sel_hdg",
        "SEL HDG",
        data.fma.selected_heading_deg,
        "deg",
        0,
        label_layout(0.68, 0.66, Color::Primary),
        SRC_SEL_HDG,
        Truth::Real,
        None,
    );
    b.integer(
        "pfd.sel_alt",
        "SEL ALT",
        data.fma.selected_altitude_ft,
        "ft",
        label_layout(0.68, 0.69, Color::Primary),
        SRC_SEL_ALT,
        Truth::Real,
        None,
    );
    b.number(
        "pfd.sel_spd",
        "SEL SPD",
        data.fma.selected_speed_kt,
        "kt",
        0,
        label_layout(0.68, 0.72, Color::Primary),
        SRC_SEL_SPD,
        Truth::Real,
        None,
    );

    // ---- Flight Mode Annunciator ------------------------------------------
    b.flag(
        "pfd.fma_ap",
        "AP",
        data.fma.autopilot_engaged,
        label_layout(0.04, 0.87, Color::Accent),
        SRC_AP,
        Truth::Real,
        Some(APPROX_FMA),
    );
    b.flag(
        "pfd.fma_fd",
        "FD",
        data.fma.flight_director_on,
        label_layout(0.04, 0.90, Color::Accent),
        SRC_FD,
        Truth::Real,
        Some(APPROX_FMA),
    );
    b.flag(
        "pfd.fma_athr",
        "A/THR",
        data.fma.auto_thrust,
        label_layout(0.04, 0.93, Color::Accent),
        SRC_ATHR,
        Truth::Real,
        Some(APPROX_FMA),
    );
    b.text(
        "pfd.fma_lat",
        "LATERAL",
        data.fma.active_lateral.clone(),
        label_layout(0.40, 0.87, Color::Primary),
        SRC_LAT_MODE,
        Truth::Real,
        Some(APPROX_FMA),
    );
    b.text(
        "pfd.fma_vert",
        "VERTICAL",
        data.fma.active_vertical.clone(),
        label_layout(0.40, 0.90, Color::Primary),
        SRC_VERT_MODE,
        Truth::Real,
        Some(APPROX_FMA),
    );
    b.text(
        "pfd.fma_arm_lat",
        "ARM LAT",
        data.fma.armed_lateral.clone(),
        label_layout(0.68, 0.87, Color::Secondary),
        SRC_ARM_LAT,
        Truth::Real,
        Some(APPROX_FMA),
    );
    b.text(
        "pfd.fma_arm_vert",
        "ARM VERT",
        data.fma.armed_vertical.clone(),
        label_layout(0.68, 0.90, Color::Secondary),
        SRC_ARM_VERT,
        Truth::Real,
        Some(APPROX_FMA),
    );

    b.finish(Screen::Pfd, data.notes.clone())
}

/// ASCII fallback built from the same display list the renderer would draw.
pub fn render_pfd_data_ascii(data: &InstrumentData) -> String {
    render_pfd_data(data).ascii()
}

/// ASCII fallback for a state (computes the snapshot first).
pub fn render_pfd_ascii(state: &AircraftState) -> String {
    render_pfd(state).ascii()
}

/// Stable view handle for the Phase 4 integration contract.
///
/// It is a zero-sized, read-only adapter around [`render_pfd_data`]; callers
/// may use either the free functions or this handle. Rasterising the returned
/// list is the job of [`crate::raster::Rasterizer`].
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct PfdView;

impl PfdView {
    pub fn new() -> Self {
        Self
    }

    /// Produce the PFD display list from an existing instruments snapshot.
    pub fn render(&self, data: &InstrumentData) -> DisplayList {
        render_pfd_data(data)
    }

    /// Convenience: compute the snapshot from a state, then render.
    pub fn render_state(&self, state: &AircraftState) -> DisplayList {
        render_pfd(state)
    }

    pub fn ascii(&self, data: &InstrumentData) -> String {
        render_pfd_data_ascii(data)
    }
}
