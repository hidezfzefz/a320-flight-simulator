//! Integration tests for the public `fbw` API.
//!
//! All expected numeric values are documented approximations (see README);
//! the assertions check the functional contract rather than Airbus data.

use fbw::{ControlLaw, DemandedRates, FlyByWire, SurfaceCommands};
use sim_types::state::{A320PhysicsState, AircraftState, Environment};
use sim_types::traits::Subsystem;
use sim_types::units::{deg_to_rad, P0_PA, T0_K};

const DT: f64 = 1.0 / 120.0;

fn env() -> Environment {
    Environment {
        dt: DT,
        time_of_day_s: 0.0,
        sea_level_pressure_pa: P0_PA,
        sea_level_temperature_k: T0_K,
    }
}

/// Fully powered, fully pressurised aircraft in level flight.
fn healthy_state() -> AircraftState {
    let mut s = AircraftState::default();
    s.physics = A320PhysicsState::parked();
    s.electrical.ac_bus_1_v = 115.0;
    s.electrical.ac_bus_2_v = 115.0;
    s.electrical.dc_bus_1_v = 28.0;
    s.electrical.dc_bus_2_v = 28.0;
    s.hydraulic.pressure_pa = [20.7e6; 3];
    s
}

fn unpowered_state() -> AircraftState {
    // Default electrical/hydraulic state is all zeros -> Direct law.
    let mut s = AircraftState::default();
    s.physics = A320PhysicsState::parked();
    s
}

fn run(fbw: &mut FlyByWire, state: &mut AircraftState, steps: usize) {
    for _ in 0..steps {
        fbw.update(state, &env()).expect("fbw update must succeed");
    }
}

fn banked_state(bank_deg: f64) -> AircraftState {
    let mut s = healthy_state();
    let half = deg_to_rad(bank_deg) * 0.5;
    s.physics.quat = [half.cos(), half.sin(), 0.0, 0.0];
    s
}

#[test]
fn normal_law_pitch_and_roll_commands_respond() {
    let mut s = healthy_state();
    let mut f = FlyByWire::new();
    f.set_sidestick(1.0, 0.0);
    run(&mut f, &mut s, 120);

    assert_eq!(f.law(), ControlLaw::Normal);
    assert!(f.demanded_rates().pitch_rate_rad_s > 0.1, "pitch rate demand");
    assert!(s.physics.elevator_rad > 0.05, "nose-up elevator command");
    // Aileron/rudder stay near neutral for a pure pitch input.
    assert!(s.physics.aileron_rad.abs() < 1e-9);
    assert!(s.physics.rudder_rad.abs() < 1e-9);

    let mut s2 = healthy_state();
    let mut f2 = FlyByWire::new();
    f2.set_sidestick(0.0, 1.0);
    run(&mut f2, &mut s2, 120);
    assert!(f2.demanded_rates().roll_rate_rad_s > 0.1, "roll rate demand");
    // Aero convention: positive roll-rate command needs negative aileron.
    assert!(s2.physics.aileron_rad < -0.05, "right-roll aileron command");
}

#[test]
fn bank_angle_protection_clamps_further_bank_at_about_67_deg() {
    // Well past the ~67 deg limit and rolling further in the same direction.
    let mut s = banked_state(70.0);
    let mut f = FlyByWire::new();
    f.set_sidestick(0.0, 1.0);
    run(&mut f, &mut s, 60);

    assert!(f.protection_flags().bank_angle);
    assert!(
        f.demanded_rates().roll_rate_rad_s.abs() < 1e-6,
        "further bank increase must be suppressed"
    );
    assert!(s.physics.aileron_rad.abs() < 1e-6);

    // Recovery against the bank must remain fully available.
    let mut s2 = banked_state(70.0);
    let mut f2 = FlyByWire::new();
    f2.set_sidestick(0.0, -1.0);
    run(&mut f2, &mut s2, 60);
    assert!(
        f2.demanded_rates().roll_rate_rad_s < -0.1,
        "recovery roll must not be clamped"
    );
    assert!(s2.physics.aileron_rad > 0.05);

    // Exactly at the hard limit the demand is also zero.
    let mut s3 = banked_state(67.0);
    let mut f3 = FlyByWire::new();
    f3.set_sidestick(0.0, 1.0);
    run(&mut f3, &mut s3, 60);
    assert!(f3.demanded_rates().roll_rate_rad_s.abs() < 1e-6);
}

#[test]
fn angle_of_attack_protection_limits_nose_up_demand() {
    let mut baseline = healthy_state();
    let mut f_base = FlyByWire::new();
    f_base.set_sidestick(1.0, 0.0);
    run(&mut f_base, &mut baseline, 120);
    let q_base = f_base.demanded_rates().pitch_rate_rad_s;

    let mut high_alpha = healthy_state();
    high_alpha.physics.alpha_rad = deg_to_rad(18.0);
    let mut f_alpha = FlyByWire::new();
    f_alpha.set_sidestick(1.0, 0.0);
    run(&mut f_alpha, &mut high_alpha, 120);
    let q_alpha = f_alpha.demanded_rates().pitch_rate_rad_s;

    assert!(q_base > 0.1);
    assert!(f_alpha.protection_flags().angle_of_attack);
    assert!(
        q_alpha < 0.25 * q_base,
        "high alpha must strongly reduce nose-up demand (base={q_base}, alpha={q_alpha})"
    );
    assert!(high_alpha.physics.elevator_rad < 0.25 * baseline.physics.elevator_rad);

    // Nose-down command stays available at high alpha.
    let mut recover = healthy_state();
    recover.physics.alpha_rad = deg_to_rad(18.0);
    let mut f_rec = FlyByWire::new();
    f_rec.set_sidestick(-1.0, 0.0);
    run(&mut f_rec, &mut recover, 120);
    assert!(f_rec.demanded_rates().pitch_rate_rad_s < -0.1);
}

#[test]
fn law_downgrades_when_electrical_or_hydraulic_power_is_lost() {
    // Baseline: fully powered.
    let mut s = healthy_state();
    let mut f = FlyByWire::new();
    f.update(&mut s, &env()).unwrap();
    assert_eq!(f.law(), ControlLaw::Normal);

    // Total electrical loss -> Direct.
    s.electrical.ac_bus_1_v = 0.0;
    s.electrical.ac_bus_2_v = 0.0;
    s.electrical.dc_bus_1_v = 0.0;
    s.electrical.dc_bus_2_v = 0.0;
    f.update(&mut s, &env()).unwrap();
    assert_eq!(f.law(), ControlLaw::Direct);

    // Battery/DC only -> Alternate even with full hydraulics.
    s.electrical.dc_bus_1_v = 28.0;
    f.update(&mut s, &env()).unwrap();
    assert_eq!(f.law(), ControlLaw::Alternate);

    // AC restored: two hydraulic systems still give Normal.
    s.electrical.ac_bus_1_v = 115.0;
    f.update(&mut s, &env()).unwrap();
    assert_eq!(f.law(), ControlLaw::Normal);

    // Only one hydraulic system -> Alternate (reduced protections).
    s.hydraulic.pressure_pa = [20.7e6, 0.0, 0.0];
    f.update(&mut s, &env()).unwrap();
    assert_eq!(f.law(), ControlLaw::Alternate);

    // In Alternate law the bank-angle protection is dropped: the same
    // over-bank command that was clamped in Normal law remains available.
    let half = deg_to_rad(70.0) * 0.5;
    s.physics.quat = [half.cos(), half.sin(), 0.0, 0.0];
    let mut f_alt = FlyByWire::new();
    f_alt.set_sidestick(0.0, 1.0);
    run(&mut f_alt, &mut s, 60);
    assert_eq!(f_alt.law(), ControlLaw::Alternate);
    assert!(!f_alt.protection_flags().bank_angle);
    assert!(f_alt.demanded_rates().roll_rate_rad_s > 0.1);

    // No hydraulics -> Direct.
    s.hydraulic.pressure_pa = [0.0; 3];
    f.update(&mut s, &env()).unwrap();
    assert_eq!(f.law(), ControlLaw::Direct);
    assert_eq!(f.demanded_rates(), DemandedRates::default());
}

#[test]
fn direct_law_is_proportional_to_input() {
    let mut s = unpowered_state();
    let mut f = FlyByWire::new();
    f.set_sidestick(0.5, -0.5);
    f.set_rudder(0.5);
    run(&mut f, &mut s, 240); // 2 s converges the filters/slew limiters

    assert_eq!(f.law(), ControlLaw::Direct);
    let expected = SurfaceCommands {
        elevator_rad: 0.5 * deg_to_rad(25.0),
        aileron_rad: 0.5 * deg_to_rad(20.0),
        rudder_rad: 0.5 * deg_to_rad(30.0),
    };
    let actual = f.surface_commands();
    assert!((actual.elevator_rad - expected.elevator_rad).abs() < 0.01);
    assert!((actual.aileron_rad - expected.aileron_rad).abs() < 0.01);
    assert!((actual.rudder_rad - expected.rudder_rad).abs() < 0.01);
    assert_eq!(actual, SurfaceCommands {
        elevator_rad: s.physics.elevator_rad,
        aileron_rad: s.physics.aileron_rad,
        rudder_rad: s.physics.rudder_rad,
    });
}

#[test]
fn identical_inputs_produce_identical_outputs() {
    fn scenario() -> (FlyByWire, AircraftState) {
        let mut s = healthy_state();
        s.physics.alpha_rad = deg_to_rad(12.0);
        s.physics.beta_rad = deg_to_rad(2.0);
        s.physics.eas_m_s = 120.0;
        s.physics.pqr = [deg_to_rad(4.0), deg_to_rad(2.0), deg_to_rad(1.0)];
        let mut f = FlyByWire::new();
        f.set_sidestick(0.6, -0.3);
        f.set_rudder(0.2);
        f.set_pitch_trim(0.1);
        run(&mut f, &mut s, 600);
        (f, s)
    }

    let (f1, s1) = scenario();
    let (f2, s2) = scenario();
    assert_eq!(f1.law(), f2.law());
    assert_eq!(f1.protection_flags(), f2.protection_flags());
    assert_eq!(f1.demanded_rates(), f2.demanded_rates());
    assert_eq!(f1.surface_commands(), f2.surface_commands());
    assert_eq!(s1.physics.elevator_rad, s2.physics.elevator_rad);
    assert_eq!(s1.physics.aileron_rad, s2.physics.aileron_rad);
    assert_eq!(s1.physics.rudder_rad, s2.physics.rudder_rad);
}

#[test]
fn inputs_are_clamped_and_invalid_dt_is_rejected() {
    let mut s = unpowered_state();
    let mut f = FlyByWire::new();
    f.set_sidestick(99.0, -99.0);
    f.set_rudder(f64::NAN); // NaN must not poison the chain
    run(&mut f, &mut s, 240);
    let c = f.surface_commands();
    assert!((c.elevator_rad - 25.0_f64.to_radians()).abs() < 0.01);
    assert!((c.aileron_rad - 20.0_f64.to_radians()).abs() < 0.01);
    assert!(c.rudder_rad.abs() < 1e-9);

    let bad = Environment { dt: 0.0, ..env() };
    assert!(f.update(&mut s, &bad).is_err());
    let bad = Environment { dt: 0.2, ..env() };
    assert!(f.update(&mut s, &bad).is_err());
}

#[test]
fn surfaces_are_rate_limited_per_step() {
    let mut s = unpowered_state();
    let mut f = FlyByWire::new();
    f.set_sidestick(1.0, 1.0);
    f.set_rudder(1.0);
    let before = f.surface_commands();
    f.update(&mut s, &env()).unwrap();
    let after = f.surface_commands();

    // One 1/120 s step cannot exceed any of the documented slew limits.
    assert!((after.elevator_rad - before.elevator_rad).abs() <= 60.0_f64.to_radians() * DT + 1e-12);
    assert!((after.aileron_rad - before.aileron_rad).abs() <= 80.0_f64.to_radians() * DT + 1e-12);
    assert!((after.rudder_rad - before.rudder_rad).abs() <= 40.0_f64.to_radians() * DT + 1e-12);
}

#[test]
fn module_name_and_subsystem_name_are_stable() {
    assert_eq!(fbw::module_name(), "fbw");
    let f = FlyByWire::new();
    assert_eq!(Subsystem::name(&f), "fbw");
}
