//! Subsystem wrapper around the pure computation layer.

use crate::compute::compute_instruments;
use crate::data::InstrumentData;
use sim_types::state::{AircraftState, Environment};
use sim_types::traits::{SimError, Subsystem};

/// Read-only display subsystem.
///
/// `update` deliberately does not modify `AircraftState`. It caches a snapshot
/// so frame-rate readers (rendering, UI, CLI developer mode) do not have to
/// recompute the whole snapshot. The cache is derived entirely from the state
/// passed to the most recent `update`.
#[derive(Clone, Debug, Default)]
pub struct Instruments {
    cached: Option<InstrumentData>,
}

impl Instruments {
    pub fn new() -> Self {
        Self::default()
    }

    /// Last computed snapshot, if `update` has been called at least once.
    pub fn cached_snapshot(&self) -> Option<&InstrumentData> {
        self.cached.as_ref()
    }

    /// Explicitly refresh the cache from a state without mutating it.
    pub fn refresh(&mut self, state: &AircraftState) {
        self.cached = Some(compute_instruments(state));
    }
}

impl Subsystem for Instruments {
    fn name(&self) -> &'static str {
        crate::module_name()
    }

    fn update(
        &mut self,
        state: &mut AircraftState,
        _env: &Environment,
    ) -> Result<(), SimError> {
        self.cached = Some(compute_instruments(state));
        Ok(())
    }
}
