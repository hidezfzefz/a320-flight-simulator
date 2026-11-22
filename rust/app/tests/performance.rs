//! Performance regression guard for the C ABI step function.
//!
//! Run with `cargo test -p a320-sim --test performance -- --nocapture` to see
//! the measured value. The C++ library is always built in Release mode by
//! rust/ffi/build.rs, even though `cargo test` uses the debug Rust profile.

mod common;

use std::time::Instant;

#[test]
fn average_step_time_is_under_50_microseconds() {
    let mut model = common::new_model();
    let mut state = common::parked();
    model.reset(&state).expect("reset");
    common::start_engines(&mut model);
    state.throttle = [1.0, 1.0];

    // Warm up caches / lazy initialisation; not included in the measurement.
    for _ in 0..1_000 {
        model.step(&mut state, common::DT).expect("warmup step");
    }

    const STEPS: usize = 10_000;
    let start = Instant::now();
    for _ in 0..STEPS {
        model.step(&mut state, common::DT).expect("bench step");
    }
    let elapsed = start.elapsed();

    let average_us = elapsed.as_secs_f64() * 1_000_000.0 / STEPS as f64;
    eprintln!(
        "[bench] a320_step: {average_us:.3} us/step over {STEPS} steps \
         ({:.3} ms total)",
        elapsed.as_secs_f64() * 1_000.0
    );

    // Generous bound: catches accidental O(n^2) work or a debug C++ build while
    // tolerating slow CI runners. The 6-DOF step at 120 Hz needs < 8333 us.
    assert!(
        average_us < 50.0,
        "a320_step too slow: {average_us:.3} us/step (limit 50 us)"
    );
    common::assert_finite(&state, "after benchmark");
}
