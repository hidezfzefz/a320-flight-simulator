//! Long-duration autopilot regression gate.
//!
//! The integrated AP was previously divergent within ~30-60 s. After the
//! evidence-based FBW sideslip sign correction (see
//! docs/development/ROLL_YAW_DIAGNOSIS.md) this gate requires 120 s of
//! AP-engaged flight with bounded bank and finite state. It does NOT claim
//! certification and does not replace handling-quality validation.

mod gates_common;

use gates_common::{new_sim, step_n, write_artifact};
use ui::StartMode;

#[test]
fn ap_remains_stable_for_120_seconds_with_default_weather() {
    let mut sim = new_sim(StartMode::InFlight);
    // The in-flight preset engages AP1 with HDG/ALT selected.
    assert!(sim.state.autoflight.engaged || sim.controls.fcu.ap1_engaged,
            "in-flight preset must arm the AP for this gate");

    let mut max_abs_bank_deg = 0.0_f64;
    let mut min_alt_m = f64::INFINITY;
    let mut max_alt_m = f64::NEG_INFINITY;
    let mut max_abs_beta_deg = 0.0_f64;

    for k in 0..120 {
        step_n(&mut sim, 120, false);
        let p = &sim.state.physics;
        let bank = (2.0 * (p.quat[0] * p.quat[1] + p.quat[2] * p.quat[3])).atan2(
            1.0 - 2.0 * (p.quat[1] * p.quat[1] + p.quat[2] * p.quat[2]));
        max_abs_bank_deg = max_abs_bank_deg.max(bank.abs().to_degrees());
        max_abs_beta_deg = max_abs_beta_deg.max(p.beta_rad.abs().to_degrees());
        min_alt_m = min_alt_m.min(p.altitude_m());
        max_alt_m = max_alt_m.max(p.altitude_m());
        assert!(p.position_ned.iter().all(|v| v.is_finite()), "non-finite position at {k}s");
        assert!(p.n1.iter().all(|v| v.is_finite()), "non-finite N1 at {k}s");
    }

    let summary = format!(
        "# AP 120 s regression (simulation output, not flight-test data)\n\
         max_abs_bank_deg,{max_abs_bank_deg:.4}\n\
         max_abs_beta_deg,{max_abs_beta_deg:.4}\n\
         min_alt_m,{min_alt_m:.4}\nmax_alt_m,{max_alt_m:.4}\n\
         ap_engaged_at_end,{}\n",
        sim.state.autoflight.engaged
    );
    write_artifact("ap_120s_regression.txt", &summary);

    assert!(sim.state.autoflight.engaged, "AP disengaged during the run");
    assert!(max_abs_bank_deg < 15.0, "lateral divergence: {max_abs_bank_deg:.1} deg");
    assert!(max_abs_beta_deg < 10.0, "sideslip divergence: {max_abs_beta_deg:.1} deg");
    assert!((max_alt_m - min_alt_m) < 1500.0, "altitude excursion: {:.0} m",
            max_alt_m - min_alt_m);
}
