//! Electronic Centralised Aircraft Monitor renderer.
//!
//! Every reading comes from the instruments snapshot: engine N1/N2/EGT/fuel
//! flow/thrust/running/fuel-on, electrical buses and sources, hydraulic
//! pressures, gear/brakes, fuel quantities and the alert list with master
//! warning/caution flags. No aircraft-system model is implemented here; this
//! module only draws and labels the state that other subsystems produced.
//!
//! Fidelity: numeric values and alert strings are real state-derived data.
//! Gauge arcs/bars are schematic, threshold colours are presentation choices,
//! and warning *bit assignments* are the documented convention in
//! `instruments::alerts`, not certified A320 data.

#[cfg(test)]
mod tests;

pub use crate::pfd::display_list::{
    Color, DisplayBuilder, DisplayItem, DisplayList, DisplayValue, Screen, Shape, TextAlign,
    TextItem, TextLayout, Truth,
};

use crate::pfd::display_list::label_layout;
use instruments::{compute_instruments, Alert, AlertSeverity, InstrumentData};
use sim_types::state::AircraftState;

const STROKE_THIN: f64 = 0.002;

const SRC_N1: [&[&str]; 2] = [&["engines[0].n1"], &["engines[1].n1"]];
const SRC_N2: [&[&str]; 2] = [&["engines[0].n2"], &["engines[1].n2"]];
const SRC_EGT: [&[&str]; 2] = [&["engines[0].egt_c"], &["engines[1].egt_c"]];
const SRC_FF: [&[&str]; 2] = [&["engines[0].fuel_flow_kg_s"], &["engines[1].fuel_flow_kg_s"]];
const SRC_THRUST: [&[&str]; 2] = [&["engines[0].thrust_n"], &["engines[1].thrust_n"]];
const SRC_RUNNING: [&[&str]; 2] = [&["engines[0].running"], &["engines[1].running"]];
const SRC_FUEL_ON: [&[&str]; 2] = [&["engines[0].fuel_on"], &["engines[1].fuel_on"]];

const SRC_FUEL_TOTAL: &[&str] = &["fuel.total_kg"];
const SRC_FUEL_OUTER_L: &[&str] = &["fuel.outer_left_kg"];
const SRC_FUEL_INNER_L: &[&str] = &["fuel.inner_left_kg"];
const SRC_FUEL_CENTER: &[&str] = &["fuel.center_kg"];
const SRC_FUEL_INNER_R: &[&str] = &["fuel.inner_right_kg"];
const SRC_FUEL_OUTER_R: &[&str] = &["fuel.outer_right_kg"];
const SRC_PUMPS: &[&str] = &["fuel.pumps_on"];

const SRC_BAT_V: &[&str] = &["electrical.battery_v"];
const SRC_BAT_SOC: &[&str] = &["electrical.battery_soc"];
const SRC_AC1: &[&str] = &["electrical.ac_bus_1_v"];
const SRC_AC2: &[&str] = &["electrical.ac_bus_2_v"];
const SRC_DC1: &[&str] = &["electrical.dc_bus_1_v"];
const SRC_DC2: &[&str] = &["electrical.dc_bus_2_v"];
const SRC_APU_RUN: &[&str] = &["electrical.apu_running"];
const SRC_APU_GEN: &[&str] = &["electrical.apu_gen_on"];
const SRC_EXT_PWR: &[&str] = &["electrical.external_power"];
const SRC_GEN1: &[&str] = &["electrical.gen_1_on"];
const SRC_GEN2: &[&str] = &["electrical.gen_2_on"];

const SRC_HYD_G: &[&str] = &["hydraulic.pressure_pa[0]"];
const SRC_HYD_Y: &[&str] = &["hydraulic.pressure_pa[1]"];
const SRC_HYD_B: &[&str] = &["hydraulic.pressure_pa[2]"];

const SRC_GEAR_POS: &[&str] = &["gear.position"];
const SRC_GEAR_STATUS: &[&str] = &["gear.position", "gear.down_and_locked"];
const SRC_DOORS: &[&str] = &["gear.doors_open"];
const SRC_LOCK_NOSE: &[&str] = &["gear.down_and_locked[0]"];
const SRC_LOCK_LEFT: &[&str] = &["gear.down_and_locked[1]"];
const SRC_LOCK_RIGHT: &[&str] = &["gear.down_and_locked[2]"];
const SRC_BRAKE_L: &[&str] = &["gear.brakes[0]"];
const SRC_BRAKE_R: &[&str] = &["gear.brakes[1]"];
const SRC_PARK_BRAKE: &[&str] = &["gear.parking_brake"];
const SRC_MASTER: &[&str] = &[
    "warnings",
    "failure_active",
    "engines[].running",
    "electrical",
    "hydraulic.pressure_pa",
    "fuel.total_kg",
    "gear",
];

const APPROX_GAUGE: &str = "schematic gauge geometry; numeric reading is state-derived";
const APPROX_PSI: &str = "pressure converted from Pa by the instruments layer";
const APPROX_ALERT: &str = "alert text and severity from instruments::alerts convention";

fn view(value: f64, min: f64, max: f64) -> f64 {
    if value.is_finite() {
        value.clamp(min, max)
    } else {
        (min + max) * 0.5
    }
}

fn number(
    b: &mut DisplayBuilder,
    id: &'static str,
    label: &'static str,
    value: f64,
    unit: &'static str,
    digits: usize,
    x: f64,
    y: f64,
    sources: &'static [&'static str],
    approximation: Option<&'static str>,
) {
    b.number(
        id,
        label,
        value,
        unit,
        digits,
        label_layout(x, y, Color::Primary),
        sources,
        Truth::Real,
        approximation,
    );
}

fn flag(
    b: &mut DisplayBuilder,
    id: &'static str,
    label: &'static str,
    value: bool,
    x: f64,
    y: f64,
    sources: &'static [&'static str],
) {
    b.flag(
        id,
        label,
        value,
        label_layout(x, y, Color::Primary),
        sources,
        Truth::Real,
        None,
    );
}

/// Maps an alert id back to the state field(s) that triggered it.
fn alert_sources(alert: &Alert) -> &'static [&'static str] {
    match alert.id.as_str() {
        "SYS_FAILURE" => &["failure_active"],
        "ENG_1_NOT_RUNNING" => &["engines[0].running"],
        "ENG_2_NOT_RUNNING" => &["engines[1].running"],
        "AC_BUS_1_LO" => &["electrical.ac_bus_1_v"],
        "AC_BUS_2_LO" => &["electrical.ac_bus_2_v"],
        "DC_BUS_1_LO" => &["electrical.dc_bus_1_v"],
        "DC_BUS_2_LO" => &["electrical.dc_bus_2_v"],
        "BAT_LO" => &["electrical.battery_v"],
        "HYD_GREEN_PRESS_LO" => &["hydraulic.pressure_pa[0]"],
        "HYD_YELLOW_PRESS_LO" => &["hydraulic.pressure_pa[1]"],
        "HYD_BLUE_PRESS_LO" => &["hydraulic.pressure_pa[2]"],
        "FUEL_LOW_QTY" => &["fuel.total_kg"],
        "GEAR_NOT_DOWN" | "GEAR_IN_TRANSIT" => &["gear.position", "gear.down_and_locked"],
        _ => &["warnings"],
    }
}

fn severity_color(severity: AlertSeverity) -> Color {
    match severity {
        AlertSeverity::Warning => Color::Warning,
        AlertSeverity::Caution => Color::Caution,
        AlertSeverity::Advisory => Color::Advisory,
    }
}

/// Renders an ECAM page for the supplied state, computing the snapshot.
pub fn render_ecam(state: &AircraftState) -> DisplayList {
    render_ecam_data(&compute_instruments(state))
}

/// Renders an ECAM page from an existing instruments snapshot (read-only).
pub fn render_ecam_data(data: &InstrumentData) -> DisplayList {
    let mut b = DisplayBuilder::new();
    b.rect(0.01, 0.01, 0.98, 0.98, Color::Secondary, false);
    b.line(0.02, 0.32, 0.98, 0.32, Color::Secondary, STROKE_THIN);
    b.line(0.02, 0.62, 0.98, 0.62, Color::Secondary, STROKE_THIN);
    b.line(0.02, 0.84, 0.98, 0.84, Color::Secondary, STROKE_THIN);
    b.annotation("ECAM", label_layout(0.02, 0.03, Color::Secondary));

    // ---- Engines: two columns of state-derived gauges ---------------------
    for (i, engine) in data.engines.iter().enumerate() {
        let col = if i == 0 { 0.03 } else { 0.51 };
        b.annotation(
            format!("ENG {}", i + 1),
            label_layout(col, 0.07, Color::Accent),
        );
        b.rect(col, 0.10, 0.44, 0.19, Color::Secondary, false);

        number(&mut b, if i == 0 { "ecam.n1_1" } else { "ecam.n1_2" }, "N1",
            engine.n1_percent, "%", 1, col + 0.01, 0.12, SRC_N1[i], Some(APPROX_GAUGE));
        b.rect(col + 0.10, 0.135, 0.32 * view(engine.n1_percent / 100.0, 0.0, 1.0),
            0.006, Color::Primary, true);

        number(&mut b, if i == 0 { "ecam.n2_1" } else { "ecam.n2_2" }, "N2",
            engine.n2_percent, "%", 1, col + 0.01, 0.16, SRC_N2[i], None);
        number(&mut b, if i == 0 { "ecam.egt_1" } else { "ecam.egt_2" }, "EGT",
            engine.egt_c, "C", 0, col + 0.01, 0.20, SRC_EGT[i], None);
        number(&mut b, if i == 0 { "ecam.ff_1" } else { "ecam.ff_2" }, "FF",
            engine.fuel_flow_kg_s, "kg/s", 3, col + 0.01, 0.24, SRC_FF[i], None);
        number(&mut b, if i == 0 { "ecam.thrust_1" } else { "ecam.thrust_2" }, "THR",
            engine.thrust_n, "N", 0, col + 0.25, 0.24, SRC_THRUST[i], None);
        flag(&mut b, if i == 0 { "ecam.running_1" } else { "ecam.running_2" }, "RUN",
            engine.running, col + 0.01, 0.27, SRC_RUNNING[i]);
        flag(&mut b, if i == 0 { "ecam.fuel_on_1" } else { "ecam.fuel_on_2" }, "FUEL",
            engine.fuel_on, col + 0.25, 0.27, SRC_FUEL_ON[i]);
    }

    // ---- Fuel quantities --------------------------------------------------
    b.annotation("FUEL", label_layout(0.02, 0.34, Color::Accent));
    number(&mut b, "ecam.fuel_total", "TOTAL", data.fuel.total_kg, "kg", 1,
        0.02, 0.38, SRC_FUEL_TOTAL, None);
    number(&mut b, "ecam.fuel_outer_l", "OUT L", data.fuel.outer_left_kg, "kg", 1,
        0.02, 0.42, SRC_FUEL_OUTER_L, None);
    number(&mut b, "ecam.fuel_inner_l", "IN L", data.fuel.inner_left_kg, "kg", 1,
        0.02, 0.46, SRC_FUEL_INNER_L, None);
    number(&mut b, "ecam.fuel_center", "CTR", data.fuel.center_kg, "kg", 1,
        0.02, 0.50, SRC_FUEL_CENTER, None);
    number(&mut b, "ecam.fuel_inner_r", "IN R", data.fuel.inner_right_kg, "kg", 1,
        0.02, 0.54, SRC_FUEL_INNER_R, None);
    number(&mut b, "ecam.fuel_outer_r", "OUT R", data.fuel.outer_right_kg, "kg", 1,
        0.02, 0.58, SRC_FUEL_OUTER_R, None);
    flag(&mut b, "ecam.fuel_pumps", "PUMPS", data.fuel.pumps_on, 0.02, 0.62 - 0.015,
        SRC_PUMPS);

    // ---- Electrical buses -------------------------------------------------
    b.annotation("ELEC", label_layout(0.26, 0.34, Color::Accent));
    number(&mut b, "ecam.ac_bus_1", "AC1", data.electrical.ac_bus_1_v, "V", 1,
        0.26, 0.38, SRC_AC1, None);
    number(&mut b, "ecam.ac_bus_2", "AC2", data.electrical.ac_bus_2_v, "V", 1,
        0.26, 0.42, SRC_AC2, None);
    number(&mut b, "ecam.dc_bus_1", "DC1", data.electrical.dc_bus_1_v, "V", 1,
        0.26, 0.46, SRC_DC1, None);
    number(&mut b, "ecam.dc_bus_2", "DC2", data.electrical.dc_bus_2_v, "V", 1,
        0.26, 0.50, SRC_DC2, None);
    number(&mut b, "ecam.bat_v", "BAT V", data.electrical.battery_v, "V", 1,
        0.26, 0.54, SRC_BAT_V, None);
    number(&mut b, "ecam.bat_soc", "BAT %", data.electrical.battery_soc, "", 2,
        0.26, 0.58, SRC_BAT_SOC, None);

    // ---- Hydraulic pressures ----------------------------------------------
    b.annotation("HYD", label_layout(0.52, 0.34, Color::Accent));
    let pressures = [
        ("ecam.hyd_green", "GREEN", data.hydraulic.green_psi, SRC_HYD_G),
        ("ecam.hyd_yellow", "YELLOW", data.hydraulic.yellow_psi, SRC_HYD_Y),
        ("ecam.hyd_blue", "BLUE", data.hydraulic.blue_psi, SRC_HYD_B),
    ];
    for (row, (id, label, psi, sources)) in pressures.iter().enumerate() {
        let y = 0.38 + row as f64 * 0.055;
        number(&mut b, id, label, *psi, "psi", 0, 0.52, y, sources, Some(APPROX_PSI));
        b.rect(0.65, y + 0.006, 0.22 * view(*psi / 3_000.0, 0.0, 1.0),
            0.006, Color::Primary, true);
    }

    // ---- Electrical sources and gear --------------------------------------
    flag(&mut b, "ecam.apu_running", "APU", data.electrical.apu_running,
        0.74, 0.38, SRC_APU_RUN);
    flag(&mut b, "ecam.apu_gen", "APU GEN", data.electrical.apu_gen_on,
        0.74, 0.42, SRC_APU_GEN);
    flag(&mut b, "ecam.ext_pwr", "EXT PWR", data.electrical.external_power,
        0.74, 0.46, SRC_EXT_PWR);
    flag(&mut b, "ecam.gen_1", "GEN 1", data.electrical.gen_1_on,
        0.74, 0.50, SRC_GEN1);
    flag(&mut b, "ecam.gen_2", "GEN 2", data.electrical.gen_2_on,
        0.74, 0.54, SRC_GEN2);

    b.annotation("GEAR", label_layout(0.52, 0.64, Color::Accent));
    number(&mut b, "ecam.gear_pos", "POS", data.gear.position, "", 2,
        0.52, 0.68, SRC_GEAR_POS, None);
    b.text(
        "ecam.gear_status",
        "STATUS",
        data.gear.status.clone(),
        label_layout(0.62, 0.68, Color::Primary),
        SRC_GEAR_STATUS,
        Truth::Real,
        None,
    );
    number(&mut b, "ecam.gear_doors", "DOORS", data.gear.doors_open, "", 2,
        0.52, 0.72, SRC_DOORS, None);
    flag(&mut b, "ecam.gear_nose_locked", "NOSE", data.gear.down_and_locked[0],
        0.52, 0.76, SRC_LOCK_NOSE);
    flag(&mut b, "ecam.gear_left_locked", "L", data.gear.down_and_locked[1],
        0.62, 0.76, SRC_LOCK_LEFT);
    flag(&mut b, "ecam.gear_right_locked", "R", data.gear.down_and_locked[2],
        0.70, 0.76, SRC_LOCK_RIGHT);
    number(&mut b, "ecam.brake_left", "BRK L", data.gear.brakes[0], "", 2,
        0.52, 0.80, SRC_BRAKE_L, None);
    number(&mut b, "ecam.brake_right", "BRK R", data.gear.brakes[1], "", 2,
        0.62, 0.80, SRC_BRAKE_R, None);
    flag(&mut b, "ecam.park_brake", "PARK", data.gear.parking_brake,
        0.74, 0.80, SRC_PARK_BRAKE);

    // ---- Warnings and master annunciators ---------------------------------
    flag(&mut b, "ecam.master_warning", "MASTER WARN", data.master_warning,
        0.02, 0.86, SRC_MASTER);
    flag(&mut b, "ecam.master_caution", "MASTER CAUT", data.master_caution,
        0.28, 0.86, SRC_MASTER);

    // Fit every alert row inside the lower panel regardless of alert count.
    let alert_count = data.alerts.len().max(1) as f64;
    let alert_step = 0.10 / alert_count;
    let mut alert_y = 0.89;
    for alert in &data.alerts {
        let id = format!("ecam.alert.{}", alert.id);
        b.text(
            &id,
            "ALERT",
            alert.text.clone(),
            label_layout(0.02, alert_y, severity_color(alert.severity)),
            alert_sources(alert),
            Truth::Real,
            Some(APPROX_ALERT),
        );
        alert_y += alert_step;
    }

    b.finish(Screen::Ecam, data.notes.clone())
}

/// ASCII fallback built from the same display list the renderer would draw.
pub fn render_ecam_data_ascii(data: &InstrumentData) -> String {
    render_ecam_data(data).ascii()
}

/// ASCII fallback for a state (computes the snapshot first).
pub fn render_ecam_ascii(state: &AircraftState) -> String {
    render_ecam(state).ascii()
}

/// Stable view handle for the Phase 4 integration contract.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct EcamView;

impl EcamView {
    pub fn new() -> Self {
        Self
    }

    /// Produce the ECAM display list from an existing instruments snapshot.
    pub fn render(&self, data: &InstrumentData) -> DisplayList {
        render_ecam_data(data)
    }

    /// Convenience: compute the snapshot from a state, then render.
    pub fn render_state(&self, state: &AircraftState) -> DisplayList {
        render_ecam(state)
    }

    pub fn ascii(&self, data: &InstrumentData) -> String {
        render_ecam_data_ascii(data)
    }
}
