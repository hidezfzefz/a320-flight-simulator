//! On-ground roll restraint under crosswind, driven through the real C++
//! `a320_step` via the frozen `a320-ffi` wrapper.
//!
//! Before the fix (same scenario, 8 kt crosswind, full-throttle takeoff roll):
//! bank grew  0, 2.05, 7.81, 16.77, 30.44, 52.29, 87.70, 129.00 deg
//! at t = 0, 5, 10, 15, 20, 25, 30, 35 s (AGENT 05 measured -126 deg with the
//! opposite crosswind sign). After the fix the ground-roll bank is ~0 deg.

use a320_ffi::FlightModel;
use sim_types::state::A320PhysicsState;
use sim_types::units::KT_TO_M_S;

const DT: f64 = 1.0 / 120.0;
const CROSSWIND_M_S: f64 = 8.0 * KT_TO_M_S;

fn bank_deg(q: &[f64; 4]) -> f64 {
    let r32 = 2.0 * (q[2] * q[3] + q[0] * q[1]);
    let r33 = 1.0 - 2.0 * (q[1] * q[1] + q[2] * q[2]);
    r32.atan2(r33).to_degrees()
}

fn pitch_deg(q: &[f64; 4]) -> f64 {
    let r31 = 2.0 * (q[1] * q[3] - q[0] * q[2]);
    (-r31).clamp(-1.0, 1.0).asin().to_degrees()
}

#[test]
fn crosswind_parked_bank_stays_within_two_degrees() {
    let mut m = FlightModel::new().expect("create model");
    let mut s = A320PhysicsState::parked();
    s.wind_ned[1] = CROSSWIND_M_S;
    m.reset(&s).expect("reset");

    let mut max_bank = 0.0_f64;
    for _ in 0..(60 * 120) {
        m.step(&mut s, DT).expect("step");
        max_bank = max_bank.max(bank_deg(&s.quat).abs());
        assert!(s.quat.iter().all(|v| v.is_finite()));
    }
    println!("parked crosswind: max|bank|={:.6} deg, IAS={:.3} m/s, contact={}",
             max_bank, s.eas_m_s, s.contact);

    // IAS of a stationary aircraft equals the wind speed: physically correct,
    // deliberately unchanged by the ground-contact work.
    assert!((s.eas_m_s - CROSSWIND_M_S).abs() < 0.2,
        "IAS {} should match crosswind {}", s.eas_m_s, CROSSWIND_M_S);
    assert!(max_bank <= 2.0, "parked bank diverged to {:.3} deg", max_bank);
}

#[test]
fn crosswind_takeoff_roll_bank_stays_bounded() {
    let mut m = FlightModel::new().expect("create model");
    let mut s = A320PhysicsState::parked();
    s.wind_ned[1] = CROSSWIND_M_S;
    m.reset(&s).expect("reset");
    for e in 0..2 {
        m.set_engine_control(e, true, true, true).expect("start engine");
    }

    let mut max_bank_on_mains = 0.0_f64;
    let mut max_bank_early = 0.0_f64;
    let mut liftoff_step = None;
    for i in 0..(60 * 120) {
        s.throttle = [1.0, 1.0];
        if i == 1200 { // 10 s crank + light-off
            for e in 0..2 {
                m.set_engine_control(e, true, false, false).expect("engine running");
            }
        }
        // Scripted rotation: a damped pitch-attitude hold to 10 deg once the
        // aircraft is accelerating ( Vr ~ 45 m/s in this model ). A raw
        // elevator pulse overshoots into a stall on the runway with the
        // physically corrected ground friction, so the demonstrator uses the
        // same rate-damped attitude loop as the app's takeoff scenario.
        if i > 1200 && s.uvw[0] > 45.0 {
            let target = 10.0_f64.to_radians();
            s.elevator_rad =
                (0.6 * (target - pitch_deg(&s.quat).to_radians())
                    - 0.8 * s.pqr[1]).clamp(-0.15, 0.15);
        } else {
            s.elevator_rad = 0.0;
        }
        m.step(&mut s, DT).expect("step");

        let bank = bank_deg(&s.quat).abs();
        if (s.contact & 6) != 0 { max_bank_on_mains = max_bank_on_mains.max(bank); }
        max_bank_early = max_bank_early.max(bank);
        if s.on_ground == 0 {
            liftoff_step = Some(i);
            break; // ground module's responsibility ends at liftoff
        }
    }

    println!("takeoff crosswind: max|bank| during ground roll={:.6} deg, \
              max|bank| through rotation={:.6} deg, liftoff step={:?} ({:.2} s), \
              final IAS={:.2} kt pitch={:.2} deg alpha={:.2} deg g={:.3} vz={:.3} contact={} x={:.1}",
             max_bank_on_mains, max_bank_early, liftoff_step,
             liftoff_step.map(|i| i as f64 * DT).unwrap_or(-1.0),
             s.eas_m_s / sim_types::units::KT_TO_M_S,
             pitch_deg(&s.quat), s.alpha_rad.to_degrees(), s.g_load,
             s.velocity_ned[2], s.contact, s.position_ned[0]);

    assert!(liftoff_step.is_some(), "aircraft never became airborne");
    assert!(max_bank_on_mains <= 2.0,
        "bank on main gear diverged to {:.3} deg", max_bank_on_mains);
    assert!(max_bank_early <= 5.0,
        "bank during takeoff/rotation diverged to {:.3} deg", max_bank_early);
    // Beyond liftoff, in-flight roll is commanded by FBW/pilot aileron, not by
    // the ground module, so it is deliberately not asserted here.
}
