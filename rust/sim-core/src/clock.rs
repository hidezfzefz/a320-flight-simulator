//! Small optional `Subsystem` that maintains a deterministic simulation clock.
//!
//! It never reads the wall clock: time advances solely by `env.dt` supplied by
//! the fixed-step engine. The orchestrator may use this subsystem to maintain
//! `AircraftState::t`, or track time itself; it should not do both.

use sim_types::{AircraftState, Environment, SimError, Subsystem};

/// Deterministic fixed-step clock.
#[derive(Clone, Copy, Debug, Default)]
pub struct ClockSubsystem {
    steps: u64,
    accumulated_s: f64,
}

impl ClockSubsystem {
    pub fn new() -> Self {
        Self::default()
    }

    /// Number of updates processed.
    pub fn steps(&self) -> u64 {
        self.steps
    }

    /// Accumulated simulation time in seconds.
    pub fn sim_time_s(&self) -> f64 {
        self.accumulated_s
    }

    pub fn reset(&mut self) {
        self.steps = 0;
        self.accumulated_s = 0.0;
    }
}

impl Subsystem for ClockSubsystem {
    fn name(&self) -> &'static str {
        "clock"
    }

    fn update(&mut self, state: &mut AircraftState, env: &Environment) -> Result<(), SimError> {
        if !env.dt.is_finite() || env.dt < 0.0 {
            return Err(SimError::InvalidConfiguration(format!(
                "clock: dt must be finite and >= 0, got {}",
                env.dt
            )));
        }
        self.accumulated_s += env.dt;
        self.steps += 1;
        state.t = self.accumulated_s;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn clock_accumulates_only_supplied_dt() {
        let mut clock = ClockSubsystem::new();
        let mut state = AircraftState::default();
        let env = Environment {
            dt: 1.0 / 120.0,
            time_of_day_s: 0.0,
            sea_level_pressure_pa: 101_325.0,
            sea_level_temperature_k: 288.15,
        };
        for _ in 0..120 {
            clock.update(&mut state, &env).unwrap();
        }
        assert_eq!(clock.steps(), 120);
        assert!((clock.sim_time_s() - 1.0).abs() < 1e-9);
        assert_eq!(state.t.to_bits(), clock.sim_time_s().to_bits());
        assert!(clock.update(&mut state, &Environment { dt: f64::NAN, ..env }).is_err());
    }
}
