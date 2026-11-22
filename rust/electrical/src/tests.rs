//! Unit tests for the electrical subsystem. Every test advances deterministic
//! simulation time through `Subsystem::update` with an `Environment` -- no wall
//! clock and no hidden state.

use super::*;
use sim_types::{AircraftState, Environment};

fn env(dt: f64) -> Environment {
    Environment {
        dt,
        time_of_day_s: 0.0,
        sea_level_pressure_pa: 101_325.0,
        sea_level_temperature_k: 288.15,
    }
}

fn run(e: &mut Electrical, s: &mut AircraftState, dt: f64, steps: usize) {
    for _ in 0..steps {
        e.update(s, &env(dt)).expect("update must succeed");
    }
}

fn assert_close(actual: f64, expected: f64, tol: f64) {
    assert!(
        (actual - expected).abs() <= tol,
        "expected {} +/- {}, got {}",
        expected,
        tol,
        actual
    );
}

#[test]
fn battery_only_power() {
    // Cold and dark: charged battery, no GPU, APU off, engines off.
    let mut e = Electrical::new();
    let mut s = AircraftState::default();
    e.update(&mut s, &env(0.01)).unwrap();

    assert!(s.electrical.battery_v > 20.0, "battery must have voltage");
    assert_close(s.electrical.battery_soc, 1.0, 0.01);
    assert!(
        s.electrical.dc_bus_1_v > 0.0 && s.electrical.dc_bus_2_v > 0.0,
        "battery should energise both DC buses"
    );
    assert_eq!(s.electrical.ac_bus_1_v, 0.0);
    assert_eq!(s.electrical.ac_bus_2_v, 0.0);
    assert!(e.is_powered());
    assert!(e.ac_essential_v() > 0.0, "static inverter backs AC ESS");
    assert!(e.dc_essential_v() > 0.0);
    assert!(!e.apu_bleed_available());
}

#[test]
fn battery_discharges_under_load() {
    let mut e = Electrical::new();
    let mut s = AircraftState::default();
    let soc0 = e.battery_soc();
    // 60 s of battery-only load at dt = 0.1.
    run(&mut e, &mut s, 0.1, 600);
    assert!(e.battery_soc() < soc0, "battery SOC must decrease on battery");
    assert!(s.electrical.battery_v < 28.0);
}

#[test]
fn external_power_takeover() {
    let mut e = Electrical::new();
    let mut s = AircraftState::default();
    e.update(&mut s, &env(0.01)).unwrap();
    assert_eq!(s.electrical.ac_bus_1_v, 0.0);

    e.set_external_power(true);
    e.update(&mut s, &env(0.01)).unwrap();

    assert!(s.electrical.external_power);
    assert_close(s.electrical.ac_bus_1_v, AC_NOMINAL_V, 0.1);
    assert_close(s.electrical.ac_bus_2_v, AC_NOMINAL_V, 0.1);
    assert_close(s.electrical.dc_bus_1_v, DC_NOMINAL_V, 0.1);
    assert_close(s.electrical.dc_bus_2_v, DC_NOMINAL_V, 0.1);

    // With an AC source the battery charges rather than discharges.
    let soc0 = e.battery_soc();
    run(&mut e, &mut s, 0.1, 600);
    assert!(e.battery_soc() > soc0, "battery should charge from GPU");

    // Switching external power off returns to battery-only DC.
    e.set_external_power(false);
    e.update(&mut s, &env(0.01)).unwrap();
    assert!(!s.electrical.external_power);
    assert_eq!(s.electrical.ac_bus_1_v, 0.0);
    assert!(s.electrical.dc_bus_1_v > 0.0);
}

#[test]
fn apu_generator_available_after_spool() {
    let mut e = Electrical::new();
    let mut s = AircraftState::default();
    e.set_apu_master(true);
    e.set_apu_start(true);
    e.update(&mut s, &env(0.01)).unwrap();
    assert!(e.apu_starting());

    // 10 s into the sequence: still cranking, no APU gen, battery draining.
    let soc0 = e.battery_soc();
    run(&mut e, &mut s, 0.1, 100);
    assert_eq!(s.electrical.apu_running, false);
    assert_eq!(s.electrical.apu_gen_on, false);
    assert!(e.battery_soc() < soc0, "APU start consumes battery");
    assert!(!e.apu_bleed_available());

    // Total 45 s: APU gen is available and both AC buses come alive.
    run(&mut e, &mut s, 0.1, 350);
    assert!(s.electrical.apu_running);
    assert!(s.electrical.apu_gen_on);
    assert_close(s.electrical.ac_bus_1_v, AC_NOMINAL_V, 0.1);
    assert_close(s.electrical.ac_bus_2_v, AC_NOMINAL_V, 0.1);
    assert!(!e.apu_bleed_available(), "bleed needs an extra delay");

    // 5 s later: bleed available.
    run(&mut e, &mut s, 0.1, 50);
    assert!(e.apu_bleed_available());
}

#[test]
fn engine_gens_require_running_engines() {
    let mut e = Electrical::new();
    let mut s = AircraftState::default();
    e.set_gen(0, true);
    e.set_gen(1, true);
    e.update(&mut s, &env(0.01)).unwrap();
    assert!(!s.electrical.gen_1_on, "switch alone must not make a gen live");
    assert_eq!(s.electrical.ac_bus_1_v, 0.0);

    s.engines[0].running = true;
    e.update(&mut s, &env(0.01)).unwrap();
    assert!(s.electrical.gen_1_on);
    assert_close(s.electrical.ac_bus_1_v, AC_NOMINAL_V, 0.1);
    assert_eq!(s.electrical.ac_bus_2_v, 0.0, "gen 2 engine still off");
    assert!(!s.electrical.gen_2_on);

    s.engines[1].running = true;
    e.update(&mut s, &env(0.01)).unwrap();
    assert!(s.electrical.gen_2_on);
    assert_close(s.electrical.ac_bus_2_v, AC_NOMINAL_V, 0.1);
}

#[test]
fn bus_tie_restores_power_after_one_gen_fails() {
    let mut e = Electrical::new();
    let mut s = AircraftState::default();
    s.engines[0].running = true;
    s.engines[1].running = true;
    e.set_gen(0, true);
    e.set_gen(1, true);
    e.set_bus_tie(true);

    e.update(&mut s, &env(0.01)).unwrap();
    assert!(s.electrical.gen_1_on && s.electrical.gen_2_on);

    e.set_failure("gen1", true);
    e.update(&mut s, &env(0.01)).unwrap();
    assert!(!s.electrical.gen_1_on);
    assert!(
        s.electrical.ac_bus_1_v > AC_MIN_V,
        "bus tie must backfeed AC BUS 1 from GEN 2"
    );
    assert_close(s.electrical.dc_bus_1_v, DC_NOMINAL_V, 0.1);

    // With the tie open the failed side goes dark (except battery DC).
    let mut e2 = Electrical::new();
    let mut s2 = AircraftState::default();
    s2.engines[0].running = true;
    s2.engines[1].running = true;
    e2.set_gen(0, true);
    e2.set_gen(1, true);
    e2.set_bus_tie(false);
    e2.update(&mut s2, &env(0.01)).unwrap();
    e2.set_failure("gen1", true);
    e2.update(&mut s2, &env(0.01)).unwrap();
    assert_eq!(s2.electrical.ac_bus_1_v, 0.0);
    assert_close(s2.electrical.ac_bus_2_v, AC_NOMINAL_V, 0.1);
}

#[test]
fn losing_both_gens_keeps_essential_power_but_sheds() {
    let mut e = Electrical::new();
    let mut s = AircraftState::default();
    s.engines[0].running = true;
    s.engines[1].running = true;
    e.set_gen(0, true);
    e.set_gen(1, true);
    e.set_bus_tie(true);
    e.update(&mut s, &env(0.01)).unwrap();
    assert!(s.electrical.dc_bus_2_v > 20.0);

    // Both IDGs fail in flight: only battery-backed DC ESS remains.
    e.set_failure("gen1", true);
    e.set_failure("gen2", true);
    e.update(&mut s, &env(0.01)).unwrap();
    assert!(e.is_powered());
    assert!(e.dc_essential_v() > 0.0);
    assert!(s.electrical.battery_v > 0.0);
}

#[test]
fn load_shedding_on_low_battery_voltage() {
    let mut e = Electrical::new();
    let mut s = AircraftState::default();
    e.set_battery_soc(0.20); // depleted battery, no AC source
    e.update(&mut s, &env(0.01)).unwrap();

    assert!(e.load_shedding(), "non-essential loads should be shed");
    assert!(s.electrical.battery_v < LOAD_SHED_ON_V);
    assert!(s.electrical.dc_bus_1_v > 0.0, "essential DC must survive");
    assert_eq!(s.electrical.dc_bus_2_v, 0.0, "non-essential DC bus shed");
    assert!(e.dc_essential_v() > 0.0);
    assert!(e.is_powered());

    // Restoring an AC source clears shedding and powers both DC buses.
    e.set_external_power(true);
    e.update(&mut s, &env(0.01)).unwrap();
    assert!(!e.load_shedding());
    assert_close(s.electrical.dc_bus_2_v, DC_NOMINAL_V, 0.1);
}

#[test]
fn failure_kinds_are_applied() {
    let mut e = Electrical::new();
    let mut s = AircraftState::default();
    e.set_external_power(true);
    e.update(&mut s, &env(0.01)).unwrap();
    assert!(s.electrical.external_power);

    e.set_failure("GPU", true);
    e.update(&mut s, &env(0.01)).unwrap();
    assert!(!s.electrical.external_power);
    assert_eq!(s.electrical.ac_bus_1_v, 0.0);

    e.set_failure("GPU", false);
    e.set_failure("ac_bus_1", true);
    e.update(&mut s, &env(0.01)).unwrap();
    assert!(s.electrical.external_power);
    assert_eq!(s.electrical.ac_bus_1_v, 0.0);
    assert_close(s.electrical.ac_bus_2_v, AC_NOMINAL_V, 0.1);

    e.set_failure("battery", true);
    e.set_external_power(false);
    e.update(&mut s, &env(0.01)).unwrap();
    assert_eq!(s.electrical.battery_v, 0.0);
    assert_eq!(s.electrical.dc_bus_1_v, 0.0);

    // Unknown kinds must not panic or change behaviour.
    e.set_failure("not_a_real_failure", true);
    e.update(&mut s, &env(0.01)).unwrap();
    assert_eq!(s.electrical.battery_v, 0.0);
}

#[test]
fn deterministic_repeat() {
    fn scenario() -> (Electrical, AircraftState) {
        let mut e = Electrical::new();
        let mut s = AircraftState::default();
        s.engines[0].running = true;
        e.set_apu_master(true);
        e.set_apu_start(true);
        run(&mut e, &mut s, 0.05, 200); // 10 s of APU start on battery
        e.set_external_power(true);
        run(&mut e, &mut s, 0.05, 100); // 5 s on GPU
        e.set_external_power(false);
        e.set_bus_tie(true);
        e.set_gen(0, true);
        e.set_gen(1, true);
        run(&mut e, &mut s, 0.05, 100);
        e.set_failure("gen1", true);
        run(&mut e, &mut s, 0.05, 50);
        (e, s)
    }

    let (e1, s1) = scenario();
    let (e2, s2) = scenario();

    assert_eq!(s1.electrical, s2.electrical);
    assert_eq!(e1.battery_soc(), e2.battery_soc());
    assert_eq!(e1.battery_voltage_v(), e2.battery_voltage_v());
    assert_eq!(e1.apu_bleed_available(), e2.apu_bleed_available());
    assert_eq!(e1.load_shedding(), e2.load_shedding());
    assert_eq!(e1.sim_time_s(), e2.sim_time_s());
    assert_eq!(module_name(), "electrical");
}

#[test]
fn subsystem_name_and_invalid_dt() {
    let mut e = Electrical::new();
    let mut s = AircraftState::default();
    assert_eq!(e.name(), "electrical");
    e.update(&mut s, &env(0.01)).unwrap();
    let before = s.electrical;
    // Zero / negative / non-finite dt must not integrate energy or panic.
    e.update(&mut s, &env(0.0)).unwrap();
    e.update(&mut s, &env(-1.0)).unwrap();
    e.update(&mut s, &env(f64::NAN)).unwrap();
    assert_eq!(before, s.electrical);
}
