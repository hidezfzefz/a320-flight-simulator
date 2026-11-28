//! 30-minute integrated autopilot regression (exit criterion §3 of
//! docs/development/EXPERIMENTAL_AP.md).
//!
//! Cases in one deterministic run: still-air cruise, a +30 deg heading
//! selection, a +2000 ft altitude selection, and a turbulence segment. Every
//! input is a cockpit action or a weather-subsystem setter; no physics state
//! is written directly. The AP is not certified; this only proves bounded,
//! finite closed-loop behaviour in the simulator.

mod gates_common;

use cockpit::{CockpitAction, FcuKnob};
use gates_common::{new_sim, step_n, write_artifact};
use ui::StartMode;

#[test]
fn ap_30_minutes_with_heading_altitude_and_turbulence_changes() {
    let mut sim = new_sim(StartMode::InFlight);
    assert!(sim.state.autoflight.engaged || sim.controls.fcu.ap1_engaged);

    let mut max_bank = 0.0_f64;
    let mut max_beta = 0.0_f64;
    let mut max_load = 0.0_f64;
    let mut min_alt = f64::INFINITY;
    let mut max_alt = f64::NEG_INFINITY;
    let mut min_ias = f64::INFINITY;
    let mut max_ias = f64::NEG_INFINITY;

    for second in 0..1800 {
        if second == 300 {
            for _ in 0..30 {
                sim.apply_action(CockpitAction::FcuKnob(FcuKnob::Heading, 1)).unwrap();
            }
        }
        if second == 900 {
            for _ in 0..20 {
                sim.apply_action(CockpitAction::FcuKnob(FcuKnob::Altitude, 1)).unwrap();
            }
        }
        if second == 1200 {
            sim.weather.set_turbulence(0.4);
        }

        step_n(&mut sim, 120, false);
        let p = &sim.state.physics;
        assert!(p.position_ned.iter().all(|v| v.is_finite()), "position NaN at {second}s");
        assert!(p.velocity_ned.iter().all(|v| v.is_finite()), "velocity NaN at {second}s");
        assert!(p.n1.iter().all(|v| v.is_finite()), "N1 NaN at {second}s");

        let bank = (2.0 * (p.quat[0] * p.quat[1] + p.quat[2] * p.quat[3])).atan2(
            1.0 - 2.0 * (p.quat[1] * p.quat[1] + p.quat[2] * p.quat[2]));
        max_bank = max_bank.max(bank.abs().to_degrees());
        max_beta = max_beta.max(p.beta_rad.abs().to_degrees());
        max_load = max_load.max(p.g_load.abs());
        min_alt = min_alt.min(p.altitude_m());
        max_alt = max_alt.max(p.altitude_m());
        let ias = sim_types::units::m_s_to_kt(p.eas_m_s);
        min_ias = min_ias.min(ias);
        max_ias = max_ias.max(ias);
    }

    let summary = format!(
        "# AP 30-minute regression (simulation output, not certification)\n\
         duration_s,1800\nmax_abs_bank_deg,{max_bank:.4}\nmax_abs_beta_deg,{max_beta:.4}\n\
         max_abs_g,{max_load:.4}\naltitude_range_m,{min_alt:.1}..{max_alt:.1}\n\
         ias_range_kt,{min_ias:.1}..{max_ias:.1}\n\
         ap_engaged_at_end,{}\n",
        sim.state.autoflight.engaged
    );
    write_artifact("ap_30min_regression.txt", &summary);

    assert!(sim.state.autoflight.engaged, "AP disengaged during 30 min");
    assert!(max_bank < 25.0, "lateral divergence: {max_bank:.1} deg");
    assert!(max_beta < 15.0, "sideslip divergence: {max_beta:.1} deg");
    assert!(max_load < 3.0, "load factor excursion: {max_load:.2} g");
    assert!(max_alt - min_alt < 2500.0, "altitude excursion: {:.0} m", max_alt - min_alt);
    assert!(min_ias > 100.0 && max_ias < 400.0, "IAS range: {min_ias:.1}..{max_ias:.1}");
}
