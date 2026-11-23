//! ECAM tests: completeness, provenance and state-change sensitivity.

use crate::pfd::test_support::{
    assert_ids_present, assert_sensitive, assert_well_formed, flight_state,
};
use instruments::compute_instruments;
use instruments::alerts::warning_bits;
use sim_types::state::AircraftState;

use super::*;

const IDS: &[&str] = &[
    "ecam.n1_1", "ecam.n2_1", "ecam.egt_1", "ecam.ff_1", "ecam.thrust_1",
    "ecam.running_1", "ecam.fuel_on_1",
    "ecam.n1_2", "ecam.n2_2", "ecam.egt_2", "ecam.ff_2", "ecam.thrust_2",
    "ecam.running_2", "ecam.fuel_on_2",
    "ecam.fuel_total", "ecam.fuel_outer_l", "ecam.fuel_inner_l", "ecam.fuel_center",
    "ecam.fuel_inner_r", "ecam.fuel_outer_r", "ecam.fuel_pumps",
    "ecam.bat_v", "ecam.bat_soc", "ecam.ac_bus_1", "ecam.ac_bus_2",
    "ecam.dc_bus_1", "ecam.dc_bus_2", "ecam.apu_running", "ecam.apu_gen",
    "ecam.ext_pwr", "ecam.gen_1", "ecam.gen_2",
    "ecam.hyd_green", "ecam.hyd_yellow", "ecam.hyd_blue",
    "ecam.gear_pos", "ecam.gear_status", "ecam.gear_doors",
    "ecam.gear_nose_locked", "ecam.gear_left_locked", "ecam.gear_right_locked",
    "ecam.brake_left", "ecam.brake_right", "ecam.park_brake",
    "ecam.master_warning", "ecam.master_caution",
];

fn gear_locked(state: &mut AircraftState) {
    state.gear.down_and_locked = [true; 3];
    state.gear.position = 1.0;
}

#[test]
fn ecam_advertises_every_reading_and_ascii_matches_display_list() {
    let state = flight_state();
    let list = render_ecam(&state);
    assert_eq!(list.screen, Screen::Ecam);
    assert_well_formed(&list);
    assert_ids_present(&list, IDS);
    let alert_rows = list
        .values
        .iter()
        .filter(|v| v.id.starts_with("ecam.alert."))
        .count();
    assert_eq!(list.values.len(), IDS.len() + alert_rows);
    assert_eq!(list, render_ecam_data(&compute_instruments(&state)));
    assert_eq!(render_ecam_ascii(&state), render_ecam_data_ascii(&compute_instruments(&state)));
    // The base snapshot's gear alert is itself a fully traceable reading.
    let alert = list.value("ecam.alert.GEAR_NOT_DOWN").unwrap();
    assert_eq!(alert.text, "GEAR NOT DOWN");
    assert_eq!(alert.sources, &["gear.position", "gear.down_and_locked"]);
    assert!(list.ascii().contains("GEAR NOT DOWN"));
}

#[test]
fn every_ecam_reading_follows_its_state_field() {
    let base = flight_state();
    let cases: &[(&str, fn(&mut AircraftState))] = &[
        ("ecam.n1_1", |s| s.engines[0].n1 += 5.0),
        ("ecam.n2_1", |s| s.engines[0].n2 += 6.0),
        ("ecam.egt_1", |s| s.engines[0].egt_c += 50.0),
        ("ecam.ff_1", |s| s.engines[0].fuel_flow_kg_s += 0.2),
        ("ecam.thrust_1", |s| s.engines[0].thrust_n += 3_000.0),
        ("ecam.running_1", |s| s.engines[0].running = false),
        ("ecam.fuel_on_1", |s| s.engines[0].fuel_on = false),
        ("ecam.n1_2", |s| s.engines[1].n1 += 5.0),
        ("ecam.n2_2", |s| s.engines[1].n2 += 6.0),
        ("ecam.egt_2", |s| s.engines[1].egt_c += 50.0),
        ("ecam.ff_2", |s| s.engines[1].fuel_flow_kg_s += 0.2),
        ("ecam.thrust_2", |s| s.engines[1].thrust_n += 3_000.0),
        ("ecam.running_2", |s| s.engines[1].running = false),
        ("ecam.fuel_on_2", |s| s.engines[1].fuel_on = false),
        ("ecam.fuel_total", |s| s.fuel.total_kg += 500.0),
        ("ecam.fuel_outer_l", |s| s.fuel.outer_left_kg += 100.0),
        ("ecam.fuel_inner_l", |s| s.fuel.inner_left_kg += 100.0),
        ("ecam.fuel_center", |s| s.fuel.center_kg += 100.0),
        ("ecam.fuel_inner_r", |s| s.fuel.inner_right_kg += 100.0),
        ("ecam.fuel_outer_r", |s| s.fuel.outer_right_kg += 100.0),
        ("ecam.fuel_pumps", |s| s.fuel.pumps_on = false),
        ("ecam.bat_v", |s| s.electrical.battery_v += 2.0),
        ("ecam.bat_soc", |s| s.electrical.battery_soc -= 0.2),
        ("ecam.ac_bus_1", |s| s.electrical.ac_bus_1_v += 5.0),
        ("ecam.ac_bus_2", |s| s.electrical.ac_bus_2_v += 5.0),
        ("ecam.dc_bus_1", |s| s.electrical.dc_bus_1_v += 2.0),
        ("ecam.dc_bus_2", |s| s.electrical.dc_bus_2_v += 2.0),
        ("ecam.apu_running", |s| s.electrical.apu_running = true),
        ("ecam.apu_gen", |s| s.electrical.apu_gen_on = true),
        ("ecam.ext_pwr", |s| s.electrical.external_power = false),
        ("ecam.gen_1", |s| s.electrical.gen_1_on = false),
        ("ecam.gen_2", |s| s.electrical.gen_2_on = false),
        ("ecam.hyd_green", |s| s.hydraulic.pressure_pa[0] += 1.0e6),
        ("ecam.hyd_yellow", |s| s.hydraulic.pressure_pa[1] -= 1.0e6),
        ("ecam.hyd_blue", |s| s.hydraulic.pressure_pa[2] += 2.0e6),
        ("ecam.gear_pos", |s| s.gear.position = 0.8),
        ("ecam.gear_status", |s| s.gear.position = 1.0),
        ("ecam.gear_doors", |s| s.gear.doors_open = 0.2),
        ("ecam.gear_nose_locked", |s| s.gear.down_and_locked[0] = false),
        ("ecam.gear_left_locked", |s| s.gear.down_and_locked[1] = true),
        ("ecam.gear_right_locked", |s| s.gear.down_and_locked[2] = false),
        ("ecam.brake_left", |s| s.gear.brakes[0] = 0.7),
        ("ecam.brake_right", |s| s.gear.brakes[1] = 0.8),
        ("ecam.park_brake", |s| s.gear.parking_brake = true),
        ("ecam.master_warning", |s| s.warnings |= warning_bits::ENG_FIRE),
        ("ecam.master_caution", gear_locked),
    ];
    assert_eq!(cases.len(), IDS.len(), "sensitivity matrix covers every ECAM value");
    for (id, mutate) in cases {
        assert_sensitive(&base, id, mutate, render_ecam_data);
    }
}

#[test]
fn alerts_appear_disappear_and_keep_their_provenance() {
    let base = flight_state();
    let before = render_ecam(&base);
    assert!(before.value("ecam.alert.ENG_FIRE").is_none());

    let mut warned = base;
    warned.warnings |= warning_bits::ENG_FIRE;
    let after = render_ecam(&warned);
    let alert = after.value("ecam.alert.ENG_FIRE").unwrap();
    assert_eq!(alert.text, "ENG FIRE");
    assert_eq!(alert.sources, &["warnings"]);
    assert_eq!(alert.truth, Truth::Real);
    assert_well_formed(&after);
    assert_eq!(after.value("ecam.master_warning").unwrap().text, "ON");

    let mut failure = base;
    failure.failure_active = true;
    let failed = render_ecam(&failure);
    assert_eq!(failed.value("ecam.alert.SYS_FAILURE").unwrap().sources,
        &["failure_active"]);

    let unlocked = render_ecam(&{
        let mut s = base;
        gear_locked(&mut s);
        s
    });
    assert!(unlocked.value("ecam.alert.GEAR_NOT_DOWN").is_none());
    assert_eq!(unlocked.value("ecam.master_caution").unwrap().text, "OFF");
}

#[test]
fn every_alert_kind_is_state_sensitive_and_traceable() {
    let base = flight_state();
    let warning_bits_table: &[(u64, &str)] = &[
        (warning_bits::ENG_FIRE, "ENG_FIRE"),
        (warning_bits::ENG_FAIL, "ENG_FAIL"),
        (warning_bits::HYD_PRESS_LOW, "HYD_PRESS_LOW"),
        (warning_bits::GEAR_UNSAFE, "GEAR_UNSAFE"),
        (warning_bits::CAB_PRESS_LOW, "CAB_PRESS_LO"),
        (warning_bits::ELEC_FAIL, "ELEC_FAIL"),
        (warning_bits::FUEL_LOW, "FUEL_LOW"),
        (warning_bits::OVERSPEED, "OVERSPEED"),
        (warning_bits::STALL, "STALL"),
        (warning_bits::GPWS, "GPWS"),
        (warning_bits::TCAS, "TCAS"),
        (warning_bits::APU_FIRE, "APU_FIRE"),
        (warning_bits::ICE, "ICE"),
        (warning_bits::FCU_FAULT, "FCU_FAULT"),
    ];
    for (bit, id) in warning_bits_table {
        let mut state = base;
        state.warnings = *bit;
        let list = render_ecam(&state);
        let row = list
            .value(&format!("ecam.alert.{}", id))
            .unwrap_or_else(|| panic!("missing alert row {}", id));
        assert_eq!(row.sources, &["warnings"]);
        assert!(!row.text.is_empty());
        assert_well_formed(&list);
    }

    let subsystem_cases: &[(&str, fn(&mut AircraftState))] = &[
        ("ENG_1_NOT_RUNNING", |s| s.engines[0].running = false),
        ("ENG_2_NOT_RUNNING", |s| s.engines[1].running = false),
        ("AC_BUS_1_LO", |s| s.electrical.ac_bus_1_v = 50.0),
        ("AC_BUS_2_LO", |s| s.electrical.ac_bus_2_v = 50.0),
        ("DC_BUS_1_LO", |s| s.electrical.dc_bus_1_v = 10.0),
        ("DC_BUS_2_LO", |s| s.electrical.dc_bus_2_v = 10.0),
        ("BAT_LO", |s| s.electrical.battery_v = 10.0),
        ("HYD_GREEN_PRESS_LO", |s| s.hydraulic.pressure_pa[0] = 1.0e6),
        ("HYD_YELLOW_PRESS_LO", |s| s.hydraulic.pressure_pa[1] = 1.0e6),
        ("HYD_BLUE_PRESS_LO", |s| s.hydraulic.pressure_pa[2] = 1.0e6),
        ("FUEL_LOW_QTY", |s| s.fuel.total_kg = 500.0),
        ("GEAR_IN_TRANSIT", |s| s.gear.position = 0.6),
        ("SYS_FAILURE", |s| s.failure_active = true),
    ];
    for (id, mutate) in subsystem_cases {
        let mut state = base;
        mutate(&mut state);
        let list = render_ecam(&state);
        let row = list
            .value(&format!("ecam.alert.{}", id))
            .unwrap_or_else(|| panic!("missing alert row {}", id));
        assert!(!row.sources.is_empty(), "alert {} has no source", id);
        assert!(!row.text.is_empty());
        assert_well_formed(&list);
    }
}

#[test]
fn ecam_has_no_fallback_values_for_supported_readings() {
    for state in [flight_state(), crate::pfd::test_support::fallback_state()] {
        let list = render_ecam(&state);
        assert!(list.fallback_values().is_empty());
        assert_eq!(list.real_values().len(), list.values.len());
    }
}
