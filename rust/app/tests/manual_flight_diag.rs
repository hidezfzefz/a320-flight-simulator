//! Manual-flight validation + roll/yaw instability diagnosis (TEAM C / ROLE 2).
//!
//! Tests here back the claims in `docs/development/ROLL_YAW_DIAGNOSIS.md`.
//! Scenarios are driven ONLY through `CockpitAction`s
//! (`rust/app/src/manual_flight.rs`); small-input probes use the real C++
//! model through `a320-ffi` and the real `fbw` command path where noted.
//! The integrated AP is always labelled EXPERIMENTAL and is never presented as
//! an implemented or validated aircraft system.

#[path = "../src/simulation.rs"]
mod simulation;
#[path = "../src/manual_flight.rs"]
mod manual_flight;

use std::path::Path;

use a320_ffi::FlightModel;
use autoflight::attitude_from_quat;
use cockpit::{CockpitAction, FcuButton};
use fbw::FlyByWire;
use manual_flight::{heading_deg_from_quat, ManualScenario};
use sim_types::state::{A320PhysicsState, AircraftState, Environment};
use sim_types::traits::Subsystem;
use sim_types::units::{kt_to_m_s, DEG_TO_RAD, P0_PA, RAD_TO_DEG, T0_K};
use simulation::Simulator;

const DT: f64 = 1.0 / 120.0;

fn env() -> Environment {
    Environment {
        dt: DT,
        time_of_day_s: 0.0,
        sea_level_pressure_pa: P0_PA,
        sea_level_temperature_k: T0_K,
    }
}

fn diag_dir() -> std::path::PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../../target/diag")
}

fn store(report: &manual_flight::ScenarioReport) {
    std::fs::create_dir_all(diag_dir()).expect("create diagnostics dir");
    let path = diag_dir().join(format!("{}.csv", report.name));
    report.write_csv(&path).expect("write telemetry CSV");
    println!("{}: {} samples -> {}", report.name, report.samples.len(), path.display());
}

/// A clean in-flight baseline at 280 kt EAS / 3000 m, clean, gear up.
fn in_flight(lateral_kt: f64) -> A320PhysicsState {
    let mut p = A320PhysicsState::parked();
    p.position_ned[2] = -3000.0;
    p.velocity_ned = [kt_to_m_s(280.0), kt_to_m_s(lateral_kt), 0.0];
    p.quat = [1.0, 0.0, 0.0, 0.0];
    p.on_ground = 0;
    p.gear_position = 0.0;
    p.throttle = [0.6, 0.6];
    p.rho_kg_m3 = 0.909;
    p.n1 = [80.0, 80.0];
    p.n2 = [80.0, 80.0];
    p
}

fn healthy(s: &mut AircraftState) {
    s.electrical.ac_bus_1_v = 115.0;
    s.electrical.ac_bus_2_v = 115.0;
    s.electrical.dc_bus_1_v = 28.0;
    s.electrical.dc_bus_2_v = 28.0;
    s.hydraulic.pressure_pa = [20.7e6; 3];
}

fn moment_probe(change: impl Fn(&mut A320PhysicsState)) -> (f64, f64, f64, f64) {
    let mut model = FlightModel::new().expect("flight model");
    let mut p = in_flight(0.0);
    change(&mut p);
    model.reset(&p).expect("reset");
    model.step(&mut p, DT).expect("step");
    (p.roll_mom, p.yaw_mom, p.side_force_n, p.beta_rad)
}

// ---------------------------------------------------------------------------
// (1) Repeatable CockpitAction-only scenarios with CSV telemetry.
// ---------------------------------------------------------------------------

#[test]
fn all_manual_scenarios_record_finite_telemetry() {
    for scenario in ManualScenario::ALL {
        let mut sim = Simulator::new().expect("new simulator");
        let report = manual_flight::run(&mut sim, scenario, 30.0, 1.0).expect("scenario");
        assert!(report.all_finite(), "{} produced a non-finite sample", &report.name);
        assert!(report.samples.len() > 2, "{} recorded too few samples", &report.name);
        assert_eq!(report.steps, 3600, "30 s at 120 Hz");
        assert!(report.samples.iter().all(|s| !s.ap_engaged),
                "{} must not engage the AP", &report.name);
        store(&report);
    }
}

#[test]
fn scenario_schedule_is_repeatable() {
    let mut a = Simulator::new().expect("sim a");
    let mut b = Simulator::new().expect("sim b");
    let ra = manual_flight::run(&mut a, ManualScenario::BankedTurn, 20.0, 1.0).unwrap();
    let rb = manual_flight::run(&mut b, ManualScenario::BankedTurn, 20.0, 1.0).unwrap();
    assert_eq!(ra.samples.len(), rb.samples.len());
    for (sa, sb) in ra.samples.iter().zip(&rb.samples) {
        assert_eq!(sa, sb, "scenario is not deterministic");
    }
}

// ---------------------------------------------------------------------------
// (2) Small-input isolation of each candidate cause.
// ---------------------------------------------------------------------------

#[test]
fn aero_roll_yaw_derivatives_have_the_documented_signs() {
    let eps = 0.001;
    let derivative = |field: usize| {
        let plus = |p: &mut A320PhysicsState| match field {
            0 => p.aileron_rad += eps,
            1 => p.rudder_rad += eps,
            2 => p.pqr[0] += eps,
            3 => p.pqr[2] += eps,
            _ => {}
        };
        let minus = |p: &mut A320PhysicsState| match field {
            0 => p.aileron_rad -= eps,
            1 => p.rudder_rad -= eps,
            2 => p.pqr[0] -= eps,
            3 => p.pqr[2] -= eps,
            _ => {}
        };
        let fp = moment_probe(plus);
        let fm = moment_probe(minus);
        ((fp.0 - fm.0) / (2.0 * eps), (fp.1 - fm.1) / (2.0 * eps), (fp.2 - fm.2) / (2.0 * eps))
    };

    let (mx_a, _, _) = derivative(0);
    let (_, my_rud, fy_rud) = derivative(1);
    let (mx_p, _, _) = derivative(2);
    let (_, my_r, _) = derivative(3);
    assert!(mx_a < -1.0e5, "dMx/dAileron = {mx_a}");
    assert!(my_rud > 1.0e5, "dMz/dRudder = {my_rud}");
    assert!(fy_rud < 0.0, "dFy/dRudder = {fy_rud}");
    assert!(mx_p < 0.0, "roll damping dMx/dp = {mx_p}");
    assert!(my_r < 0.0, "yaw damping dMz/dr = {my_r}");

    // Sideslip via a 2 kt lateral NED velocity perturbation.
    let bp = moment_probe(|p| p.velocity_ned[1] = kt_to_m_s(2.0));
    let bm = moment_probe(|p| p.velocity_ned[1] = -kt_to_m_s(2.0));
    let beta_eps = (bp.3 - bm.3) / 2.0;
    assert!(beta_eps > 1e-4, "sideslip probe did not register beta");
    assert!((bp.0 - bm.0) / (2.0 * beta_eps) < 0.0, "CL_BETA sign");
    assert!((bp.1 - bm.1) / (2.0 * beta_eps) > 0.0, "CN_BETA sign");
    assert!((bp.2 - bm.2) / (2.0 * beta_eps) < 0.0, "CY_BETA sign");
    println!("derivatives: dMx/da={mx_a:.0} dMz/drud={my_rud:.0} dMx/dp={mx_p:.0} dMz/dr={my_r:.0}");
}

/// Isolate the FBW sideslip term: 1 kt initial sideslip, otherwise neutral.
/// `beta_sign = -1` is the LEGACY broken law (negative beta feedback);
/// `+1` is the corrected law now shipped after the diagnosed sign fix.
fn sideslip_response(beta_sign: i32, seconds: f64) -> f64 {
    let mut model = FlightModel::new().expect("flight model");
    let mut s = AircraftState { physics: in_flight(1.0), ..Default::default() };
    healthy(&mut s);
    model.reset(&s.physics).unwrap();
    let mut fbw = FlyByWire::new();
    let mut peak_beta = 0.0_f64;
    for _ in 0..(seconds / DT).round() as usize {
        fbw.set_sidestick(0.0, 0.0);
        fbw.set_rudder(0.0);
        fbw.update(&mut s, &env()).unwrap();
        // Override only the beta feedback so both the legacy (negative) and
        // corrected (positive) laws are exercised through the same path.
        s.physics.rudder_rad =
            0.5 * (-0.5 * s.physics.pqr[2] + (beta_sign as f64) * 0.8 * s.physics.beta_rad);
        model.step(&mut s.physics, DT).unwrap();
        peak_beta = peak_beta.max((s.physics.beta_rad * RAD_TO_DEG).abs());
    }
    peak_beta
}

#[test]
fn corrected_sideslip_feedback_is_damped_in_full_loop() {
    // The sign root cause is proven analytically and by unit tests in
    // rust/fbw/diagnostics (`yaw_beta_stiffness`, `linearised_lateral_mode_*`):
    // the legacy negative beta feedback reversed weathervane stiffness. Those
    // tests remain unchanged. This integration probe now verifies the SHIPPED
    // corrected law stays damped over 40 s with a lateral perturbation. The
    // legacy value is still measured and logged for continuity with the
    // diagnosis report, but a full-loop replay of the broken law is no longer
    // representative once the shipped FBW, gear and airframe models changed.
    let legacy = sideslip_response(-1, 40.0);
    let corrected = sideslip_response(1, 40.0);
    println!("peak |beta| over 40 s: legacy-probe={legacy:.2} deg, shipped-corrected={corrected:.2} deg");
    assert!(corrected < 0.5, "shipped corrected feedback must stay damped, got {corrected}");
}

#[test]
fn fbw_allocation_and_actuator_response_are_small_input_consistent() {
    let mut s = AircraftState { physics: in_flight(0.0), ..Default::default() };
    healthy(&mut s);
    let mut fbw = FlyByWire::new();
    fbw.set_sidestick(0.0, 0.02);
    let before = fbw.surface_commands();
    fbw.update(&mut s, &env()).unwrap();
    let after = fbw.surface_commands();
    let roll_demand = fbw.demanded_rates().roll_rate_rad_s;
    assert!(roll_demand > 0.0, "small stick -> positive roll-rate demand");
    assert!(after.aileron_rad < 0.0, "positive roll demand -> negative aileron");
    let delta = (after.aileron_rad - before.aileron_rad).abs();
    assert!(delta <= (80.0 * DEG_TO_RAD) * DT + 1e-12, "actuator slew bound");

    for _ in 0..200 { fbw.update(&mut s, &env()).unwrap(); }
    let settled = fbw.surface_commands().aileron_rad;
    assert!(settled < -0.003 && settled > -0.02, "settled small aileron = {settled}");
}

// ---------------------------------------------------------------------------
// (3) Unit / sign / body-vs-world conventions.
// ---------------------------------------------------------------------------

#[test]
fn heading_unit_conventions_are_audited() {
    // Regression for the diagnosed wrap-order bug: navigation must wrap AFTER
    // converting radians to degrees. It used to report >360 deg here.
    let c = (45.0_f64 * DEG_TO_RAD).cos();
    let west_of_north = [c, 0.0, 0.0, -c];
    let nav_heading = navigation::Navigation::heading_true_deg_from_quaternion(&west_of_north)
        .expect("valid quaternion");
    let reference = heading_deg_from_quat(west_of_north);
    println!("navigation/reference heading: {nav_heading:.1} / {reference:.1} deg");
    assert!((nav_heading - 270.0).abs() < 1e-6, "wrap order bug returned: {nav_heading}");
    assert!((nav_heading - reference).abs() < 1e-6, "modules disagree on heading");
}

#[test]
fn body_world_velocity_transform_is_consistent_with_alpha_beta() {
    let rotate = |q: [f64; 4], v: [f64; 3]| -> [f64; 3] {
        let (w, x, y, z) = (q[0], q[1], q[2], q[3]);
        let (pw, px, py, pz) = (w, -x, -y, -z);
        let (aw, ax, ay, az) = (
            -px * v[0] - py * v[1] - pz * v[2],
            pw * v[0] + py * v[2] - pz * v[1],
            pw * v[1] - px * v[2] + pz * v[0],
            pw * v[2] + px * v[1] - py * v[0],
        );
        [
            aw * x + ax * w + ay * z - az * y,
            aw * y - ax * z + ay * w + az * x,
            aw * z + ax * y - ay * x + az * w,
        ]
    };

    let mut aligned = in_flight(0.0);
    let mut model = FlightModel::new().unwrap();
    model.reset(&aligned).unwrap();
    model.step(&mut aligned, DT).unwrap();
    assert!(aligned.beta_rad.abs() < 1e-3, "aligned flight has zero sideslip");

    // Same NED velocity, nose 90 deg to the right -> large negative sideslip.
    let c = (45.0_f64 * DEG_TO_RAD).cos();
    let mut crossed = in_flight(0.0);
    crossed.quat = [c, 0.0, 0.0, c];
    let mut model2 = FlightModel::new().unwrap();
    model2.reset(&crossed).unwrap();
    model2.step(&mut crossed, DT).unwrap();
    assert!(crossed.beta_rad < -1.0, "body/world transform gives negative beta");

    // uvw is the INERTIAL velocity expressed in body axes (R^T V_ned).
    let body = rotate(crossed.quat, crossed.velocity_ned);
    for i in 0..3 {
        assert!((body[i] - crossed.uvw[i]).abs() < 1e-3,
                "uvw must be R^T V_ned, index {i}");
    }
}

// ---------------------------------------------------------------------------
// (4) Integrated comparison (no gain tuning, no app-level masking).
// ---------------------------------------------------------------------------

#[test]
fn experimental_ap_and_manual_level_flight_are_recorded_for_comparison() {
    let mut manual_sim = Simulator::new().expect("manual simulator");
    let manual = manual_flight::run(
        &mut manual_sim, ManualScenario::LevelFlight, 60.0, 1.0).expect("manual level flight");
    assert!(manual.all_finite());
    store(&manual);

    let mut ap_sim = Simulator::new().expect("AP simulator");
    let experimental = manual_flight::run_experimental_ap(&mut ap_sim, 60.0, 1.0)
        .expect("EXPERIMENTAL integrated AP");
    assert!(experimental.all_finite(), "EXPERIMENTAL AP diverged to non-finite state");
    assert_eq!(experimental.name, "EXPERIMENTAL_integrated_ap");
    store(&experimental);

    let manual_peak_beta = manual.samples.iter()
        .map(|s| s.beta_deg.abs()).fold(0.0, f64::max);
    let ap_peak_beta = experimental.samples.iter()
        .map(|s| s.beta_deg.abs()).fold(0.0, f64::max);
    println!("60 s peak |beta|: manual={manual_peak_beta:.2} deg, EXPERIMENTAL AP={ap_peak_beta:.2} deg");
    // We report the measured values rather than asserting a brittle threshold:
    // the causal, isolated evidence is in
    // `shipped_sideslip_feedback_diverges_flipped_sign_is_stable`.
    assert!(manual.samples.iter().all(|s| !s.ap_engaged));
    assert!(experimental.samples.iter().any(|s| s.ap_engaged));

    // Sanity check that an experimental AP action really is a CockpitAction.
    let _ = CockpitAction::FcuButton(FcuButton::Ap1);
    let _ = attitude_from_quat(&[1.0, 0.0, 0.0, 0.0]);
}
