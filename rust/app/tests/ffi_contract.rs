//! Integration tests for the frozen Rust <-> C++ ABI contract.

mod common;

use a320_ffi::{self, Status};
use sim_types::state::A320PhysicsState;

#[test]
fn abi_version_is_one() {
    assert_eq!(a320_ffi::API_VERSION, 1);
    assert_eq!(a320_ffi::abi_version(), a320_ffi::API_VERSION);
}

#[test]
fn version_string_is_available() {
    let version = a320_ffi::version_string();
    assert!(!version.is_empty());
    assert!(version.chars().all(|c| !c.is_control()));
}

#[test]
fn default_config_is_sane() {
    let c = a320_ffi::default_config();
    assert_eq!(c.mass_empty_kg, 42_100.0);
    assert_eq!(c.mass_max_takeoff_kg, 77_000.0);
    assert!(c.mass_empty_kg < c.mass_max_takeoff_kg);
    assert_eq!(c.wing_area_m2, 122.6);
    assert_eq!(c.wing_span_m, 34.1);
    assert_eq!(c.mac_m, 4.19);
    assert!(c.thrust_max_per_engine_n > 50_000.0);
    assert!(c.thrust_max_per_engine_n < 200_000.0);
    assert!(c.engine_spool_time_s > 0.0);
    assert!(c.cd0 > 0.0 && c.cd0 < 0.1);
    assert!(c.oswald_efficiency > 0.0 && c.oswald_efficiency <= 1.0);
    assert!(c.cl_alpha > 0.0);
    assert!(c.cl_max_landing > c.cl_max_clean);
    assert!(c.stall_alpha_deg > 0.0);
    assert!(c.gear_height_m > 0.0);
    assert!(c.wheelbase_m > 0.0);
    assert!(c.track_m > 0.0);
    assert!(c.ixx > 0.0 && c.iyy > 0.0 && c.izz > 0.0);
}

#[test]
fn physics_state_layout_matches_frozen_c_struct() {
    // Verified against sizeof(A320PhysicsState) in the C++ ABI test.
    assert_eq!(std::mem::size_of::<A320PhysicsState>(), 688);
    assert!(std::mem::align_of::<A320PhysicsState>() >= 8);
    // Copy/Clone/PartialEq are required by the save/load tests.
    let s = A320PhysicsState::parked();
    let copy = s;
    assert_eq!(s, copy);
}

#[test]
fn invalid_dt_is_rejected() {
    let mut model = common::new_model();
    let mut state = common::parked();
    model.reset(&state).expect("reset");
    for bad in [0.0_f64, -0.1, -1e-9, 0.100_001, 1.0, f64::NAN, f64::INFINITY] {
        let result = model.step(&mut state, bad);
        assert!(result.is_err(), "dt={bad} should be rejected");
        assert_eq!(result.unwrap_err(), Status::InvalidArgument);
    }
    // The maximum legal step is accepted.
    assert!(model.step(&mut state, 0.1).is_ok());
}

#[test]
fn engine_control_rejects_out_of_range_index() {
    let mut model = common::new_model();
    assert_eq!(
        model.set_engine_control(2, true, true, true),
        Err(Status::InvalidArgument)
    );
    assert!(model.set_engine_control(0, true, true, true).is_ok());
    assert!(model.set_engine_control(1, true, true, true).is_ok());
}

#[test]
fn step_requires_reset() {
    let mut model = common::new_model();
    let mut state = common::parked();
    let result = model.step(&mut state, common::DT);
    assert_eq!(result, Err(Status::NotInitialized));
    model.reset(&state).expect("reset");
    assert!(model.step(&mut state, common::DT).is_ok());
}
