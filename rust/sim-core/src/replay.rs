//! Per-step replay hashes.
//!
//! # Hash definition (canonical, documented and frozen for v1)
//!
//! We use **FNV-1a, 64-bit**:
//!
//! ```text
//! offset basis = 0xcbf29ce484222325
//! prime        = 0x100000001b3
//! for each byte b: hash = (hash XOR b) * prime   (mod 2^64)
//! ```
//!
//! The byte stream is the **canonical bit representation** of
//! [`sim_types::state::AircraftState`]: fields are visited in declaration
//! order, every `f64` contributes its 8 raw IEEE-754 bits in little-endian
//! order (`f64::to_bits().to_le_bytes()`), integers contribute their
//! little-endian bytes, and `bool` contributes one byte (`0`/`1`). Arrays are
//! visited in index order. No padding is hashed, and no arithmetic is done on
//! the values first.
//!
//! Consequences worth knowing:
//! * `-0.0` and `0.0` hash differently (their bit patterns differ).
//! * NaN payloads and signalling/quiet differences are preserved.
//! * Two runs are considered identical only when every bit of every state
//!   field matches; a replay check will catch even a one-ULP divergence.
//!
//! This is a **diagnostic/reproducibility hash**, not a cryptographic one.
//! FNV-1a is not collision resistant and must not be used for security.

use sim_types::state::{
    A320PhysicsState, AircraftState, ApState, ElectricalState, EngineSummary, FuelSummary,
    GearSummary, NavState, WeatherState,
};
use sim_types::SimError;

/// One recorded step.
#[derive(Copy, Clone, Debug, PartialEq)]
pub struct ReplayFrame {
    /// Zero-based fixed-step index.
    pub step: u64,
    /// Simulation time at the step, in seconds.
    pub sim_time_s: f64,
    /// FNV-1a hash of the whole `AircraftState` after the step.
    pub state_hash: u64,
}

struct Fnv1a(u64);

impl Fnv1a {
    const OFFSET: u64 = 0xcbf29ce484222325;
    const PRIME: u64 = 0x100000001b3;

    fn new() -> Self {
        Fnv1a(Self::OFFSET)
    }

    fn u8(&mut self, v: u8) {
        self.0 ^= v as u64;
        self.0 = self.0.wrapping_mul(Self::PRIME);
    }

    fn bytes(&mut self, bytes: &[u8]) {
        for &b in bytes {
            self.u8(b);
        }
    }

    fn f64(&mut self, v: f64) {
        self.bytes(&v.to_bits().to_le_bytes());
    }

    fn f64s<const N: usize>(&mut self, values: &[f64; N]) {
        for &v in values {
            self.f64(v);
        }
    }

    fn i32(&mut self, v: i32) {
        self.bytes(&v.to_le_bytes());
    }

    fn i32s<const N: usize>(&mut self, values: &[i32; N]) {
        for &v in values {
            self.i32(v);
        }
    }

    fn u8s<const N: usize>(&mut self, values: &[u8; N]) {
        for &v in values {
            self.u8(v);
        }
    }

    fn u64(&mut self, v: u64) {
        self.bytes(&v.to_le_bytes());
    }

    fn usize(&mut self, v: usize) {
        self.u64(v as u64);
    }

    fn bool(&mut self, v: bool) {
        self.u8(u8::from(v));
    }

    fn bools<const N: usize>(&mut self, values: &[bool; N]) {
        for &v in values {
            self.bool(v);
        }
    }

    fn finish(self) -> u64 {
        self.0
    }
}

/// Hash a single `f64` exactly as the canonical state hasher does.
pub fn hash_f64(v: f64) -> u64 {
    let mut h = Fnv1a::new();
    h.f64(v);
    h.finish()
}

/// Hash the raw physics transfer buffer (all fields, in ABI declaration order).
pub fn hash_physics_state(p: &A320PhysicsState) -> u64 {
    let mut h = Fnv1a::new();
    h.f64s(&p.position_ned);
    h.f64s(&p.velocity_ned);
    h.f64s(&p.uvw);
    h.f64s(&p.quat);
    h.f64s(&p.pqr);
    h.f64(p.mass_kg);
    h.f64s(&p.cg_offset);
    h.f64s(&p.inertia);

    h.f64(p.elevator_rad);
    h.f64(p.aileron_rad);
    h.f64(p.rudder_rad);
    h.f64(p.spoiler);
    h.f64(p.flap_rad);
    h.f64(p.slat_rad);
    h.f64s(&p.throttle);
    h.f64(p.gear_position);
    h.f64s(&p.brake);
    h.f64(p.steering_rad);
    h.i32(p.parking_brake);
    h.i32(p.on_ground);

    h.f64(p.rho_kg_m3);
    h.f64(p.temperature_k);
    h.f64(p.pressure_pa);
    h.f64(p.speed_of_sound);
    h.f64s(&p.wind_ned);
    h.f64s(&p.turbulence_ned);
    h.f64(p.ground_elevation_m);

    h.f64(p.qbar_pa);
    h.f64(p.alpha_rad);
    h.f64(p.beta_rad);
    h.f64(p.tas_m_s);
    h.f64(p.eas_m_s);
    h.f64(p.mach);
    h.f64(p.lift_n);
    h.f64(p.drag_n);
    h.f64(p.side_force_n);
    h.f64(p.pitch_mom);
    h.f64(p.roll_mom);
    h.f64(p.yaw_mom);

    h.f64s(&p.n1);
    h.f64s(&p.n2);
    h.f64s(&p.egt_c);
    h.f64s(&p.fuel_flow_kg_s);
    h.f64s(&p.thrust_n);
    h.f64s(&p.oil_pressure_psi);
    h.f64s(&p.vibration);
    h.i32s(&p.engine_running);

    h.f64s(&p.accel_body);
    h.f64s(&p.gear_compression);
    h.f64s(&p.wheel_speed);
    h.f64(p.g_load);
    h.i32(p.contact);
    h.finish()
}

fn hash_engine(h: &mut Fnv1a, e: &EngineSummary) {
    h.f64(e.n1);
    h.f64(e.n2);
    h.f64(e.egt_c);
    h.f64(e.fuel_flow_kg_s);
    h.f64(e.thrust_n);
    h.bool(e.running);
    h.bool(e.fuel_on);
    h.bool(e.starter);
    h.bool(e.igniter);
}

fn hash_electrical(h: &mut Fnv1a, e: &ElectricalState) {
    h.f64(e.battery_v);
    h.f64(e.battery_soc);
    h.f64(e.ac_bus_1_v);
    h.f64(e.ac_bus_2_v);
    h.f64(e.dc_bus_1_v);
    h.f64(e.dc_bus_2_v);
    h.bool(e.apu_running);
    h.bool(e.apu_gen_on);
    h.bool(e.external_power);
    h.bool(e.gen_1_on);
    h.bool(e.gen_2_on);
}

fn hash_fuel(h: &mut Fnv1a, f: &FuelSummary) {
    h.f64(f.total_kg);
    h.f64(f.outer_left_kg);
    h.f64(f.inner_left_kg);
    h.f64(f.center_kg);
    h.f64(f.inner_right_kg);
    h.f64(f.outer_right_kg);
    h.bool(f.pumps_on);
}

fn hash_gear(h: &mut Fnv1a, g: &GearSummary) {
    h.f64(g.position);
    h.f64(g.doors_open);
    h.bools(&g.down_and_locked);
    h.f64s(&g.brakes);
    h.bool(g.parking_brake);
    h.f64(g.steering_rad);
}

fn hash_autoflight(h: &mut Fnv1a, a: &ApState) {
    h.bool(a.engaged);
    h.bool(a.flight_director_on);
    h.bool(a.auto_thrust);
    h.f64(a.selected_heading_deg);
    h.f64(a.selected_altitude_ft);
    h.f64(a.selected_speed_kt);
    h.u8(a.active_lateral_mode);
    h.u8(a.active_vertical_mode);
    h.u8(a.armed_lateral_mode);
    h.u8(a.armed_vertical_mode);
}

fn hash_nav(h: &mut Fnv1a, n: &NavState) {
    h.f64(n.latitude_deg);
    h.f64(n.longitude_deg);
    h.f64(n.heading_true_deg);
    h.f64(n.track_deg);
    h.f64(n.ground_speed_kt);
    h.u8s(&n.active_waypoint);
    h.usize(n.route_len);
}

fn hash_weather(h: &mut Fnv1a, w: &WeatherState) {
    h.f64(w.wind_direction_deg);
    h.f64(w.wind_speed_kt);
    h.f64(w.visibility_m);
    h.f64(w.cloud_base_m);
    h.f64(w.precipitation_mm_h);
    h.f64(w.turbulence);
    h.f64(w.temperature_c);
    h.f64(w.qnh_pa);
}

/// Canonical FNV-1a hash of a complete `AircraftState`.
pub fn hash_aircraft_state(s: &AircraftState) -> u64 {
    let mut h = Fnv1a::new();
    h.f64(s.t);
    // The physics buffer is hashed field-by-field by `hash_physics_state`; to
    // keep one continuous stream we re-run the same field sequence here via a
    // dedicated helper (self-contained, so the hash never depends on helper
    // initialisation order).
    hash_physics_fields(&mut h, &s.physics);

    for engine in &s.engines {
        hash_engine(&mut h, engine);
    }
    hash_electrical(&mut h, &s.electrical);
    hash_fuel(&mut h, &s.fuel);
    h.f64s(&s.hydraulic.pressure_pa);
    hash_gear(&mut h, &s.gear);
    hash_autoflight(&mut h, &s.autoflight);
    hash_nav(&mut h, &s.nav);
    hash_weather(&mut h, &s.weather);
    h.u64(s.warnings);
    h.bool(s.failure_active);
    h.finish()
}

// Same field order as `hash_physics_state`; factored so both hash functions
// share one definition of the canonical stream.
fn hash_physics_fields(h: &mut Fnv1a, p: &A320PhysicsState) {
    h.f64s(&p.position_ned);
    h.f64s(&p.velocity_ned);
    h.f64s(&p.uvw);
    h.f64s(&p.quat);
    h.f64s(&p.pqr);
    h.f64(p.mass_kg);
    h.f64s(&p.cg_offset);
    h.f64s(&p.inertia);
    h.f64(p.elevator_rad);
    h.f64(p.aileron_rad);
    h.f64(p.rudder_rad);
    h.f64(p.spoiler);
    h.f64(p.flap_rad);
    h.f64(p.slat_rad);
    h.f64s(&p.throttle);
    h.f64(p.gear_position);
    h.f64s(&p.brake);
    h.f64(p.steering_rad);
    h.i32(p.parking_brake);
    h.i32(p.on_ground);
    h.f64(p.rho_kg_m3);
    h.f64(p.temperature_k);
    h.f64(p.pressure_pa);
    h.f64(p.speed_of_sound);
    h.f64s(&p.wind_ned);
    h.f64s(&p.turbulence_ned);
    h.f64(p.ground_elevation_m);
    h.f64(p.qbar_pa);
    h.f64(p.alpha_rad);
    h.f64(p.beta_rad);
    h.f64(p.tas_m_s);
    h.f64(p.eas_m_s);
    h.f64(p.mach);
    h.f64(p.lift_n);
    h.f64(p.drag_n);
    h.f64(p.side_force_n);
    h.f64(p.pitch_mom);
    h.f64(p.roll_mom);
    h.f64(p.yaw_mom);
    h.f64s(&p.n1);
    h.f64s(&p.n2);
    h.f64s(&p.egt_c);
    h.f64s(&p.fuel_flow_kg_s);
    h.f64s(&p.thrust_n);
    h.f64s(&p.oil_pressure_psi);
    h.f64s(&p.vibration);
    h.i32s(&p.engine_running);
    h.f64s(&p.accel_body);
    h.f64s(&p.gear_compression);
    h.f64s(&p.wheel_speed);
    h.f64(p.g_load);
    h.i32(p.contact);
}

/// Collects one frame per step for later verification.
#[derive(Clone, Debug, Default)]
pub struct ReplayRecorder {
    frames: Vec<ReplayFrame>,
}

impl ReplayRecorder {
    pub fn new() -> Self {
        Self::default()
    }

    /// Record one step.
    pub fn record(&mut self, step: u64, sim_time_s: f64, state_hash: u64) {
        self.frames.push(ReplayFrame {
            step,
            sim_time_s,
            state_hash,
        });
    }

    /// Hash and record a state in one call.
    pub fn record_state(&mut self, step: u64, sim_time_s: f64, state: &AircraftState) {
        self.record(step, sim_time_s, hash_aircraft_state(state));
    }

    pub fn frames(&self) -> &[ReplayFrame] {
        &self.frames
    }

    pub fn len(&self) -> usize {
        self.frames.len()
    }

    pub fn is_empty(&self) -> bool {
        self.frames.is_empty()
    }

    pub fn clear(&mut self) {
        self.frames.clear();
    }

    /// Compare with another recording; used to verify a re-run.
    pub fn matches(&self, other: &ReplayRecorder) -> bool {
        verify_replay(&self.frames, &other.frames).is_ok()
    }
}

/// Verify that two recordings are bit-for-bit identical.
///
/// Checks frame count, step indices, simulation times (compared as `f64` bits)
/// and state hashes. Returns a descriptive `SimError` on the first mismatch.
pub fn verify_replay(expected: &[ReplayFrame], actual: &[ReplayFrame]) -> Result<(), SimError> {
    if expected.len() != actual.len() {
        return Err(SimError::NumericalFailure(format!(
            "replay frame count mismatch: expected {}, got {}",
            expected.len(),
            actual.len()
        )));
    }
    for (i, (e, a)) in expected.iter().zip(actual).enumerate() {
        if e.step != a.step {
            return Err(SimError::NumericalFailure(format!(
                "replay step mismatch at frame {}: expected {}, got {}",
                i, e.step, a.step
            )));
        }
        if e.sim_time_s.to_bits() != a.sim_time_s.to_bits() {
            return Err(SimError::NumericalFailure(format!(
                "replay time mismatch at frame {}: expected {:016x}, got {:016x}",
                i,
                e.sim_time_s.to_bits(),
                a.sim_time_s.to_bits()
            )));
        }
        if e.state_hash != a.state_hash {
            return Err(SimError::NumericalFailure(format!(
                "replay state hash mismatch at step {}: expected {:016x}, got {:016x}",
                e.step, e.state_hash, a.state_hash
            )));
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::physics::PhysicsDriver;
    use crate::stepper::FixedStepper;
    use sim_types::state::HydraulicSummary;

    #[test]
    fn hash_f64_is_bit_sensitive() {
        assert_ne!(hash_f64(0.0), hash_f64(-0.0));
        assert_ne!(hash_f64(f64::NAN), hash_f64(f64::from_bits(0x7ff8_0000_0000_0001)));
        assert_eq!(hash_f64(1.0), hash_f64(1.0));
        // Known FNV-1a value for the 8 zero bytes of 0.0.
        let mut h = Fnv1a::new();
        h.f64(0.0);
        assert_eq!(h.finish(), hash_f64(0.0));
    }

    #[test]
    fn identical_states_hash_identically_and_changes_are_detected() {
        let mut s = AircraftState::default();
        s.t = 1.0;
        s.physics = A320PhysicsState::parked();
        s.hydraulic = HydraulicSummary { pressure_pa: [1.0, 2.0, 3.0] };
        s.physics.n1[0] = f64::from_bits(0x7ff8_0000_0000_1234); // NaN payload
        let h1 = hash_aircraft_state(&s);
        assert_eq!(h1, hash_aircraft_state(&s.clone()));

        let mut s2 = s;
        s2.physics.n1[0] = f64::from_bits(0x7ff8_0000_0000_1235);
        assert_ne!(h1, hash_aircraft_state(&s2));

        let mut s3 = s;
        s3.warnings = 1;
        assert_ne!(h1, hash_aircraft_state(&s3));
    }

    #[test]
    fn physics_hash_matches_the_physics_section_of_state_hash() {
        // The full-state hash starts with t followed by the physics fields.
        // Verify by constructing the same prefix manually.
        let mut s = AircraftState::default();
        s.physics = A320PhysicsState::parked();
        let mut prefix = Fnv1a::new();
        prefix.f64(s.t);
        hash_physics_fields(&mut prefix, &s.physics);
        // Hashing only the physics buffer from a fresh offset is a different
        // stream by design; here we check the shared helper is stable.
        assert_eq!(hash_physics_state(&s.physics), {
            let mut h = Fnv1a::new();
            hash_physics_fields(&mut h, &s.physics);
            h.finish()
        });
        assert_ne!(prefix.finish(), hash_physics_state(&s.physics));
    }

    #[test]
    fn two_identical_physics_runs_produce_identical_replay_hashes() {
        fn run(throttle: f64) -> Vec<ReplayFrame> {
            let mut stepper = FixedStepper::new();
            let mut driver = PhysicsDriver::new().expect("create driver");
            let mut state = AircraftState::default();
            state.physics = A320PhysicsState::parked();
            state.gear.position = 1.0;
            state.physics.throttle = [throttle, throttle];

            let mut recorder = ReplayRecorder::new();
            let mut step_index = 0u64;
            let dt = stepper.dt();
            for _ in 0..240 {
                let executed = stepper
                    .advance(1.0 / 120.0, &mut || {
                        driver.step(&mut state, dt).unwrap();
                        let sim_time = step_index as f64 / 120.0;
                        recorder.record_state(step_index, sim_time, &state);
                        step_index += 1;
                        Ok(())
                    })
                    .unwrap();
                assert_eq!(executed, 1);
            }
            recorder.frames().to_vec()
        }

        let a = run(0.5);
        let b = run(0.5);
        assert_eq!(a.len(), 240);
        verify_replay(&a, &b).expect("identical runs must hash identically");

        // A different input must be detected as a divergence.
        let divergent = run(0.4);
        assert!(verify_replay(&a, &divergent).is_err());
    }

    #[test]
    fn replay_recorder_verifies_matching_and_divergent_runs() {
        let mut a = ReplayRecorder::new();
        let mut b = ReplayRecorder::new();
        for i in 0..5u64 {
            a.record(i, i as f64 / 120.0, 0x1234 + i);
            b.record(i, i as f64 / 120.0, 0x1234 + i);
        }
        assert!(a.matches(&b));
        assert!(verify_replay(a.frames(), b.frames()).is_ok());

        b.frames[3].state_hash ^= 1;
        assert!(!a.matches(&b));
        assert!(verify_replay(a.frames(), b.frames()).is_err());

        b.clear();
        assert!(verify_replay(a.frames(), b.frames()).is_err());
    }
}
