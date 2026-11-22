//! Bridge from Rust state to the C++ flight model.
//!
//! [`PhysicsDriver`] owns an `a320_ffi::FlightModel`. It prepares the
//! `A320PhysicsState` transfer buffer from Rust-owned inputs, calls `a320_step`
//! once per fixed step, and copies C++ outputs back into the buffer and into
//! the `AircraftState` summary fields (engines, gear).
//!
//! This module does **not** implement `Subsystem`: it is the step-9 operation
//! in the mandatory update order (INTERFACES.md §6) and must run after the
//! subsystems have written their inputs.

use a320_ffi::{FlightModel, Status};
use sim_types::state::{A320PhysicsState, AircraftState};
use sim_types::SimError;

use crate::events::EngineControl;

/// Largest `dt` accepted by the C++ ABI (INTERFACES.md §4).
const MAX_DT: f64 = 0.1;

/// Discrete engine controls held by the driver and mirrored into C++.
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct ControlBits {
    pub fuel_on: bool,
    pub starter: bool,
    pub igniter: bool,
}

fn map_status(status: Status, operation: &str) -> SimError {
    match status {
        Status::InvalidArgument => SimError::InvalidConfiguration(format!(
            "{}: C++ rejected an argument (invalid dt or engine index)",
            operation
        )),
        Status::NotInitialized => SimError::InvalidConfiguration(format!(
            "{}: C++ flight model is not initialized",
            operation
        )),
        Status::NullPointer => SimError::DependencyUnavailable("a320_ffi null pointer"),
        Status::Version => SimError::DependencyUnavailable("a320_ffi ABI version mismatch"),
        Status::Internal => SimError::NumericalFailure(format!(
            "{}: C++ flight model returned an internal error",
            operation
        )),
        Status::Ok => SimError::NumericalFailure(format!(
            "{}: unexpected Ok status in error path",
            operation
        )),
    }
}

/// Prepare the C++ transfer buffer from Rust-owned inputs.
///
/// `AircraftState::physics` is the canonical transfer buffer, so most inputs
/// are already present (position, velocity, attitude, mass, surfaces, throttle
/// and environment are written there by the orchestrator/subsystems, see
/// INTERFACES.md §4 and §6). This function makes the remaining Rust-owned
/// inputs explicit by overlaying the hydraulics-owned gear summary onto the
/// buffer. The `on_ground` seed is deliberately left at the C++-authoritative
/// value from the previous step.
pub fn build_physics_inputs(state: &AircraftState) -> A320PhysicsState {
    let mut p = state.physics;
    p.gear_position = state.gear.position;
    p.brake = state.gear.brakes;
    p.steering_rad = state.gear.steering_rad;
    p.parking_brake = i32::from(state.gear.parking_brake);
    p
}

/// True when all numeric outputs we rely on are finite.
///
/// Intended for health checks and tests; stepping does not automatically fail
/// on non-finite values so that a divergent run can still be inspected and
/// replayed.
pub fn physics_outputs_finite(p: &A320PhysicsState) -> bool {
    let arrays_finite = p.uvw.iter().chain(p.accel_body.iter())
        .chain(p.wheel_speed.iter())
        .chain(p.gear_compression.iter())
        .chain(p.n1.iter())
        .chain(p.n2.iter())
        .chain(p.egt_c.iter())
        .chain(p.fuel_flow_kg_s.iter())
        .chain(p.thrust_n.iter())
        .chain(p.oil_pressure_psi.iter())
        .chain(p.vibration.iter())
        .all(|v| v.is_finite());
    let position_finite = p.position_ned.iter().chain(p.velocity_ned.iter())
        .chain(p.quat.iter()).chain(p.pqr.iter())
        .all(|v| v.is_finite());
    let scalars_finite = p.qbar_pa.is_finite()
        && p.alpha_rad.is_finite()
        && p.beta_rad.is_finite()
        && p.tas_m_s.is_finite()
        && p.eas_m_s.is_finite()
        && p.mach.is_finite()
        && p.lift_n.is_finite()
        && p.drag_n.is_finite()
        && p.side_force_n.is_finite()
        && p.pitch_mom.is_finite()
        && p.roll_mom.is_finite()
        && p.yaw_mom.is_finite()
        && p.g_load.is_finite();
    arrays_finite && position_finite && scalars_finite
}

/// Owns the C++ flight model and performs one physics step at a time.
///
/// Not `Sync` (the underlying C++ model is not thread-safe); call from the
/// single simulation thread.
pub struct PhysicsDriver {
    model: FlightModel,
    controls: [ControlBits; 2],
    initialized: bool,
}

impl PhysicsDriver {
    /// Create a driver with the C++ library's documented default config.
    pub fn new() -> Result<Self, SimError> {
        let model = FlightModel::new().map_err(|s| map_status(s, "create flight model"))?;
        Ok(Self {
            model,
            controls: [ControlBits::default(); 2],
            initialized: false,
        })
    }

    /// Create a driver with an explicit C++ configuration.
    pub fn with_config(cfg: &a320_ffi::A320Config) -> Result<Self, SimError> {
        let model =
            FlightModel::with_config(cfg).map_err(|s| map_status(s, "create flight model"))?;
        Ok(Self {
            model,
            controls: [ControlBits::default(); 2],
            initialized: false,
        })
    }

    /// Read-only view of the current discrete engine controls.
    pub fn controls(&self) -> &[ControlBits; 2] {
        &self.controls
    }

    /// Whether the C++ integrator has been reset/initialized.
    pub fn is_initialized(&self) -> bool {
        self.initialized
    }

    /// Hard-reset C++ integrator state from the given aircraft state (e.g.
    /// after loading a saved flight). Current engine control bits are
    /// re-applied so the model and Rust stay in sync.
    pub fn reset(&mut self, state: &AircraftState) -> Result<(), SimError> {
        let p = build_physics_inputs(state);
        self.model.reset(&p).map_err(|s| map_status(s, "reset flight model"))?;
        for (i, bits) in self.controls.iter().enumerate() {
            self.model
                .set_engine_control(i, bits.fuel_on, bits.starter, bits.igniter)
                .map_err(|s| map_status(s, "restore engine control"))?;
        }
        self.initialized = true;
        Ok(())
    }

    /// Set fuel / starter / igniter for engine 0 or 1.
    pub fn set_engine_control(
        &mut self,
        engine: usize,
        fuel_on: bool,
        starter: bool,
        igniter: bool,
    ) -> Result<(), SimError> {
        if engine > 1 {
            return Err(SimError::InvalidConfiguration(format!(
                "engine index must be 0 or 1, got {}",
                engine
            )));
        }
        self.model
            .set_engine_control(engine, fuel_on, starter, igniter)
            .map_err(|s| map_status(s, "set engine control"))?;
        self.controls[engine] = ControlBits {
            fuel_on,
            starter,
            igniter,
        };
        Ok(())
    }

    /// Apply a discrete engine-control event (fuel/starter/igniter toggle).
    pub fn apply_event(&mut self, event: &EngineControl) -> Result<(), SimError> {
        event.validate()?;
        let engine = event.engine();
        let mut bits = self.controls[engine];
        match *event {
            EngineControl::Fuel { on, .. } => bits.fuel_on = on,
            EngineControl::Starter { on, .. } => bits.starter = on,
            EngineControl::Igniter { on, .. } => bits.igniter = on,
            EngineControl::All {
                fuel_on,
                starter,
                igniter,
                ..
            } => {
                bits = ControlBits {
                    fuel_on,
                    starter,
                    igniter,
                };
            }
        }
        self.set_engine_control(engine, bits.fuel_on, bits.starter, bits.igniter)
    }

    /// Advance the C++ model by one fixed step.
    ///
    /// Validation: `dt` must be finite and in `(0, 0.1]` (the C++ ABI limit).
    /// On the first call the C++ integrator is reset from the current state.
    pub fn step(&mut self, state: &mut AircraftState, dt: f64) -> Result<(), SimError> {
        if !dt.is_finite() || dt <= 0.0 || dt > MAX_DT {
            return Err(SimError::InvalidConfiguration(format!(
                "dt must be finite and in (0, {}], got {}",
                MAX_DT, dt
            )));
        }

        let mut physics = build_physics_inputs(state);

        if !self.initialized {
            self.model
                .reset(&physics)
                .map_err(|s| map_status(s, "reset flight model"))?;
            for (i, bits) in self.controls.iter().enumerate() {
                self.model
                    .set_engine_control(i, bits.fuel_on, bits.starter, bits.igniter)
                    .map_err(|s| map_status(s, "restore engine control"))?;
            }
            self.initialized = true;
        }

        self.model
            .step(&mut physics, dt)
            .map_err(|s| map_status(s, "step flight model"))?;

        // The C++ model wrote its OUTPUT block into `physics`.
        state.physics = physics;

        // Mirror engine outputs into the read-only summaries used by
        // instruments and other systems (INTERFACES.md §5).
        for i in 0..2 {
            let e = &mut state.engines[i];
            e.n1 = physics.n1[i];
            e.n2 = physics.n2[i];
            e.egt_c = physics.egt_c[i];
            e.fuel_flow_kg_s = physics.fuel_flow_kg_s[i];
            e.thrust_n = physics.thrust_n[i];
            e.running = physics.engine_running[i] != 0;
            // Control flags are Rust-owned; keep the summary in sync with the
            // values last sent to C++.
            e.fuel_on = self.controls[i].fuel_on;
            e.starter = self.controls[i].starter;
            e.igniter = self.controls[i].igniter;
        }

        // Gear geometry is hydraulics-owned input; echo it back from the C++
        // buffer (it is not modified by C++). Contact bits are a C++ output,
        // so mirror down-and-locked only when C++ actually reports contact.
        let g = &mut state.gear;
        g.position = physics.gear_position;
        g.brakes = physics.brake;
        g.parking_brake = physics.parking_brake != 0;
        g.steering_rad = physics.steering_rad;
        if physics.contact != 0 {
            g.down_and_locked[0] = physics.contact & 1 != 0;
            g.down_and_locked[1] = physics.contact & 2 != 0;
            g.down_and_locked[2] = physics.contact & 4 != 0;
        }

        Ok(())
    }

    /// Convenience health check for the engine outputs of `state`.
    pub fn engine_outputs_finite(&self, state: &AircraftState) -> bool {
        state.engines.iter().all(|e| {
            e.n1.is_finite()
                && e.n2.is_finite()
                && e.egt_c.is_finite()
                && e.fuel_flow_kg_s.is_finite()
                && e.thrust_n.is_finite()
        }) && physics_outputs_finite(&state.physics)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::events::EngineControl;
    use sim_types::state::A320PhysicsState;

    fn started_driver() -> (PhysicsDriver, AircraftState) {
        let mut driver = PhysicsDriver::new().expect("create driver");
        let mut state = AircraftState::default();
        state.physics = A320PhysicsState::parked();
        state.gear.position = 1.0;
        state.gear.down_and_locked = [true; 3];
        state.physics.throttle = [0.5, 0.5];
        driver.reset(&state).expect("reset model");
        driver
            .apply_event(&EngineControl::All {
                engine: 0,
                fuel_on: true,
                starter: true,
                igniter: true,
            })
            .unwrap();
        driver
            .apply_event(&EngineControl::All {
                engine: 1,
                fuel_on: true,
                starter: true,
                igniter: true,
            })
            .unwrap();
        (driver, state)
    }

    #[test]
    fn step_rejects_invalid_dt() {
        let (mut driver, mut state) = started_driver();
        for dt in [0.0, -1.0, 0.100_001, 10.0, f64::NAN, f64::INFINITY] {
            assert!(driver.step(&mut state, dt).is_err(), "accepted dt={}", dt);
        }
        assert!(driver.step(&mut state, 1.0 / 120.0).is_ok());
        assert!(driver.step(&mut state, 0.1).is_ok());
    }

    #[test]
    fn engine_outputs_are_finite_after_steps() {
        let (mut driver, mut state) = started_driver();
        // The C++ engine model currently needs ~8 s of starter+fuel+igniter
        // before light-off (estimated); 30 s covers light-off and spool-up.
        for _ in 0..3600 {
            driver.step(&mut state, 1.0 / 120.0).expect("physics step");
        }
        assert!(physics_outputs_finite(&state.physics));
        assert!(driver.engine_outputs_finite(&state));
        for e in &state.engines {
            assert!(e.n1.is_finite() && e.n2.is_finite());
            assert!(e.thrust_n.is_finite() && e.fuel_flow_kg_s.is_finite());
        }
        assert!(state.engines[0].running, "engine 0 should be running");
        assert!(state.engines[0].thrust_n > 0.0);
    }

    #[test]
    fn gear_inputs_are_copied_into_the_physics_buffer() {
        let (mut driver, mut state) = started_driver();
        state.gear.position = 0.75;
        state.gear.brakes = [0.3, 0.4];
        state.gear.steering_rad = 0.12;
        state.gear.parking_brake = true;
        driver.step(&mut state, 1.0 / 120.0).unwrap();
        assert_eq!(state.physics.gear_position, 0.75);
        assert_eq!(state.physics.brake, [0.3, 0.4]);
        assert_eq!(state.physics.steering_rad, 0.12);
        assert_eq!(state.physics.parking_brake, 1);
        assert_eq!(state.gear.brakes, [0.3, 0.4]);
        assert!(state.gear.parking_brake);
    }

    #[test]
    fn engine_control_events_update_bits_and_reject_bad_indices() {
        let mut driver = PhysicsDriver::new().unwrap();
        driver
            .apply_event(&EngineControl::Fuel { engine: 0, on: true })
            .unwrap();
        driver
            .apply_event(&EngineControl::Starter { engine: 0, on: true })
            .unwrap();
        driver
            .apply_event(&EngineControl::Igniter { engine: 1, on: true })
            .unwrap();
        assert_eq!(
            driver.controls()[0],
            ControlBits {
                fuel_on: true,
                starter: true,
                igniter: false
            }
        );
        assert!(driver.controls()[1].igniter);
        assert!(driver
            .apply_event(&EngineControl::Fuel { engine: 2, on: true })
            .is_err());
        assert!(driver.set_engine_control(7, true, true, true).is_err());
    }

    #[test]
    fn lazy_initialization_allows_stepping_without_explicit_reset() {
        let mut driver = PhysicsDriver::new().unwrap();
        let mut state = AircraftState::default();
        state.physics = A320PhysicsState::parked();
        state.gear.position = 1.0;
        assert!(!driver.is_initialized());
        driver.step(&mut state, 1.0 / 120.0).unwrap();
        assert!(driver.is_initialized());
        assert!(driver.engine_outputs_finite(&state));
    }
}
