//! Shared helpers for the `a320-sim` integration tests.
//! Not a test binary: Cargo only treats top-level files in tests/ as such.

#![allow(dead_code)]

use a320_ffi::FlightModel;
use sim_types::state::A320PhysicsState;

/// Fixed physics step used by the application and all integration tests.
pub const DT: f64 = 1.0 / 120.0;

pub fn new_model() -> FlightModel {
    FlightModel::new().expect("create flight model")
}

pub fn parked() -> A320PhysicsState {
    A320PhysicsState::parked()
}

/// Start both engines (fuel, starter and igniter on) through the FFI.
pub fn start_engines(model: &mut FlightModel) {
    for engine in 0..2 {
        model
            .set_engine_control(engine, true, true, true)
            .expect("set engine control");
    }
}

pub fn ground_speed(state: &A320PhysicsState) -> f64 {
    state.velocity_ned[0].hypot(state.velocity_ned[1])
}

pub fn quat_norm(state: &A320PhysicsState) -> f64 {
    state.quat.iter().map(|q| q * q).sum::<f64>().sqrt()
}

/// Assert that every floating-point field in the frozen ABI struct is finite.
/// Written out field-by-field on purpose: a new field must be added here too.
pub fn assert_finite(s: &A320PhysicsState, context: &str) {
    let arrays: Vec<(&str, &[f64])> = vec![
        ("position_ned", &s.position_ned),
        ("velocity_ned", &s.velocity_ned),
        ("uvw", &s.uvw),
        ("quat", &s.quat),
        ("pqr", &s.pqr),
        ("cg_offset", &s.cg_offset),
        ("inertia", &s.inertia),
        ("throttle", &s.throttle),
        ("brake", &s.brake),
        ("wind_ned", &s.wind_ned),
        ("turbulence_ned", &s.turbulence_ned),
        ("n1", &s.n1),
        ("n2", &s.n2),
        ("egt_c", &s.egt_c),
        ("fuel_flow_kg_s", &s.fuel_flow_kg_s),
        ("thrust_n", &s.thrust_n),
        ("oil_pressure_psi", &s.oil_pressure_psi),
        ("vibration", &s.vibration),
        ("accel_body", &s.accel_body),
        ("gear_compression", &s.gear_compression),
        ("wheel_speed", &s.wheel_speed),
    ];
    for (name, values) in arrays {
        for (index, value) in values.iter().enumerate() {
            assert!(
                value.is_finite(),
                "{context}: {name}[{index}] is not finite: {value}"
            );
        }
    }

    let scalars: Vec<(&str, f64)> = vec![
        ("mass_kg", s.mass_kg),
        ("elevator_rad", s.elevator_rad),
        ("aileron_rad", s.aileron_rad),
        ("rudder_rad", s.rudder_rad),
        ("spoiler", s.spoiler),
        ("flap_rad", s.flap_rad),
        ("slat_rad", s.slat_rad),
        ("gear_position", s.gear_position),
        ("steering_rad", s.steering_rad),
        ("rho_kg_m3", s.rho_kg_m3),
        ("temperature_k", s.temperature_k),
        ("pressure_pa", s.pressure_pa),
        ("speed_of_sound", s.speed_of_sound),
        ("ground_elevation_m", s.ground_elevation_m),
        ("qbar_pa", s.qbar_pa),
        ("alpha_rad", s.alpha_rad),
        ("beta_rad", s.beta_rad),
        ("tas_m_s", s.tas_m_s),
        ("eas_m_s", s.eas_m_s),
        ("mach", s.mach),
        ("lift_n", s.lift_n),
        ("drag_n", s.drag_n),
        ("side_force_n", s.side_force_n),
        ("pitch_mom", s.pitch_mom),
        ("roll_mom", s.roll_mom),
        ("yaw_mom", s.yaw_mom),
        ("g_load", s.g_load),
    ];
    for (name, value) in scalars {
        assert!(value.is_finite(), "{context}: {name} is not finite: {value}");
    }
}

/// Small deterministic LCG for hostile-input tests (no unseeded randomness).
pub struct Lcg(u64);

impl Lcg {
    pub fn new(seed: u64) -> Self {
        Self(seed)
    }
    /// Uniform in [0, 1).
    pub fn unit(&mut self) -> f64 {
        self.0 = self
            .0
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        ((self.0 >> 11) as f64) / ((1u64 << 53) as f64)
    }
    /// Uniform in [lo, hi].
    pub fn range(&mut self, lo: f64, hi: f64) -> f64 {
        lo + self.unit() * (hi - lo)
    }
}
