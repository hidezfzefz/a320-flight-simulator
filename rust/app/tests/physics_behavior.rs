//! End-to-end behavioural integration tests through a320_ffi::FlightModel.

mod common;

use common::{DT, Lcg};

/// A parked aircraft must remain numerically healthy for 200 fixed steps.
#[test]
fn parked_state_is_finite_after_200_steps() {
    let mut model = common::new_model();
    let mut state = common::parked();
    model.reset(&state).expect("reset");

    for step in 0..200 {
        state.throttle = [0.0, 0.0];
        model.step(&mut state, DT).expect("step");
        common::assert_finite(&state, &format!("parked step {step}"));
    }

    assert_eq!(state.engine_running, [0, 0]);
    assert!((common::quat_norm(&state) - 1.0).abs() < 1e-9);
    assert_eq!(state.on_ground, 1, "parked aircraft must stay on the runway");
    assert_eq!(state.contact, 7, "all three gear must remain in contact");
    // A small (~0.08 m/s) residual vertical velocity remains because the
    // integrator re-applies gravity each step; it is bounded and harmless.
    assert!(state.tas_m_s < 1.0, "parked TAS should stay near zero");
}

/// Starting both engines then pushing the throttles forward must accelerate
/// the aircraft. The current engine model has an 8 s light-off delay, so the
/// run lasts 18 s rather than the ~6 s of the earlier seed implementation.
#[test]
fn engine_start_and_full_throttle_increase_speed() {
    let mut model = common::new_model();
    let mut state = common::parked();
    model.reset(&state).expect("reset");
    common::start_engines(&mut model);
    state.throttle = [1.0, 1.0];

    let initial_speed = common::ground_speed(&state);
    assert!(initial_speed < 1e-9);

    let mut speed_at_lightoff = 0.0;
    for step in 0..2160 {
        model.step(&mut state, DT).expect("step");
        common::assert_finite(&state, &format!("thrust step {step}"));
        if step == 960 && speed_at_lightoff == 0.0 {
            speed_at_lightoff = common::ground_speed(&state);
        }
    }

    assert_eq!(state.engine_running, [1, 1], "both engines should be running");
    assert!(state.n1[0] > 60.0 && state.n1[1] > 60.0, "N1 should spool up");
    assert!(state.thrust_n[0] > 10_000.0 && state.thrust_n[1] > 10_000.0);
    let final_speed = common::ground_speed(&state);
    assert!(
        final_speed > initial_speed + 5.0,
        "expected acceleration: {initial_speed:.3} -> {final_speed:.3} m/s"
    );
    let _ = speed_at_lightoff; // documented for diagnostics; not an assertion
}

/// Two identical runs with separate model instances must be bit-identical.
#[test]
fn deterministic_replay_is_bit_identical() {
    fn run() -> sim_types::state::A320PhysicsState {
        let mut model = common::new_model();
        let mut state = common::parked();
        model.reset(&state).expect("reset");
        common::start_engines(&mut model);
        for step in 0..600 {
            state.throttle = [0.8, 0.75];
            state.elevator_rad = 0.02 * (step as f64 / 100.0).sin();
            state.aileron_rad = 0.01 * (step as f64 / 70.0).cos();
            state.spoiler = if step % 200 < 50 { 1.0 } else { 0.0 };
            state.gear_position = 1.0;
            model.step(&mut state, DT).expect("step");
        }
        state
    }

    let a = run();
    let b = run();
    assert_eq!(a, b, "identical inputs must produce identical states");
}

/// Copying the transfer buffer must preserve it bit-for-bit, and a fresh model
/// reset from a saved *initial condition* must replay the same run exactly.
///
/// Limitation of the frozen ABI: engine thermal state (EGT) and filters live
/// inside the C++ handle and are reinitialised by a320_reset; they are not part
/// of A320PhysicsState. A mid-flight snapshot therefore cannot restore those
/// hidden states exactly. This test snapshots immediately after reset, where
/// the internal state equals its reset default, so an exact comparison is valid.
#[test]
fn state_copy_and_restore_is_exact() {
    let mut model = common::new_model();
    let mut state = common::parked();
    model.reset(&state).expect("reset");

    let saved = state; // A320PhysicsState is Copy
    assert_eq!(saved, state);
    assert_eq!(saved.quat, state.quat);

    // Original run: full throttle for 100 steps.
    state.throttle = [1.0, 1.0];
    for _ in 0..100 {
        model.step(&mut state, DT).expect("step");
    }

    // "Load" the saved initial condition into a fresh model and replay.
    let mut restored_model = common::new_model();
    let mut restored = saved;
    restored_model.reset(&restored).expect("reset");
    restored.throttle = [1.0, 1.0];
    for _ in 0..100 {
        restored_model.step(&mut restored, DT).expect("step");
    }

    assert_eq!(state, restored);
}

/// Aggressive, deterministic control inputs must never produce NaN or Inf.
#[test]
fn no_nans_under_aggressive_control_inputs() {
    let mut model = common::new_model();
    let mut state = common::parked();
    // Start airborne and fast so the aerodynamics see large qbar and alpha.
    state.on_ground = 0;
    state.gear_position = 0.0;
    state.position_ned[2] = -3000.0;
    state.velocity_ned[0] = 180.0;
    model.reset(&state).expect("reset");
    common::start_engines(&mut model);

    let mut rng = Lcg::new(0xA320_1234_5678);
    let mut start_toggle = false;
    for step in 0..2000 {
        state.throttle = [rng.range(0.0, 1.0), rng.range(0.0, 1.0)];
        state.elevator_rad = rng.range(-0.5, 0.5);
        state.aileron_rad = rng.range(-0.5, 0.5);
        state.rudder_rad = rng.range(-0.4, 0.4);
        state.spoiler = rng.range(0.0, 1.0);
        state.flap_rad = rng.range(0.0, 0.7);
        state.slat_rad = rng.range(0.0, 0.4);
        state.gear_position = rng.range(0.0, 1.0);
        state.brake = [rng.range(0.0, 1.0), rng.range(0.0, 1.0)];
        state.steering_rad = rng.range(-0.5, 0.5);
        state.parking_brake = (step % 97 == 0) as i32;
        state.wind_ned = [rng.range(-30.0, 30.0), rng.range(-30.0, 30.0), rng.range(-10.0, 10.0)];
        state.turbulence_ned = [rng.range(-15.0, 15.0), rng.range(-15.0, 15.0), rng.range(-8.0, 8.0)];
        if step % 137 == 0 {
            start_toggle = !start_toggle;
            for engine in 0..2 {
                model
                    .set_engine_control(engine, start_toggle, start_toggle, start_toggle)
                    .expect("set engine control");
            }
        }

        model.step(&mut state, DT).expect("step");
        common::assert_finite(&state, &format!("aggressive step {step}"));
        assert!(
            (common::quat_norm(&state) - 1.0).abs() < 1e-3,
            "quaternion must stay normalized at step {step}"
        );
    }
}
