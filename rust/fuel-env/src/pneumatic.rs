//! Pneumatic bleed-air availability model.
//!
//! Cross-agent dependency (AGENT 09 / electrical): the APU bleed flag is not
//! available from `AircraftState`, so the electrical subsystem must push it
//! into this module through `FuelEnv::set_apu_bleed(bool)`. This module never
//! writes `state.electrical`; it only reads `state.electrical.apu_running` and
//! derives availability from the pushed flag. Engine bleed is derived from
//! `state.engines` (owned by sim-core / C++ engine model).

use sim_types::state::AircraftState;

use crate::types::{BLEED_PRESSURE_PSI, ENGINE_BLEED_MIN_N2, FAILURE_COUNT};

pub(crate) struct PneumaticSystem {
    /// Flag supplied by the electrical subsystem (APU bleed on / available).
    pub(crate) apu_bleed_requested: bool,
    /// Per-engine bleed switches set through `set_bleed`.
    pub(crate) bleed_switch: [bool; 2],
    /// Derived availability for the current step.
    pub(crate) apu_bleed_available: bool,
    pub(crate) engine_bleed_available: [bool; 2],
}

impl Default for PneumaticSystem {
    fn default() -> Self {
        Self {
            apu_bleed_requested: false,
            bleed_switch: [false; 2],
            apu_bleed_available: false,
            engine_bleed_available: [false; 2],
        }
    }
}

impl PneumaticSystem {
    pub fn new() -> Self { Self::default() }

    /// Advance pneumatic availability by one step. Purely derived state.
    pub fn update(
        &mut self,
        state: &AircraftState,
        _failures: &[bool; FAILURE_COUNT],
    ) {
        // The pushed flag is the electrical subsystem's APU bleed availability.
        // Requiring apu_running as well prevents bleed with a shut-down APU.
        self.apu_bleed_available = self.apu_bleed_requested && state.electrical.apu_running;

        for engine in 0..2 {
            let running = engine_running(state, engine);
            let n2 = engine_n2(state, engine);
            self.engine_bleed_available[engine] =
                self.bleed_switch[engine] && running && n2 >= ENGINE_BLEED_MIN_N2;
        }
    }

    /// True if any bleed source can feed the packs.
    pub fn any_bleed_available(&self) -> bool {
        self.apu_bleed_available || self.engine_bleed_available.iter().any(|&v| v)
    }

    /// Regulated bleed pressure (psi) when a source is available, else 0.
    pub fn bleed_pressure_psi(&self) -> f64 {
        if self.any_bleed_available() { BLEED_PRESSURE_PSI } else { 0.0 }
    }
}

/// `state.engines` is authoritative; physics outputs are a fallback for states
/// that have not yet been mirrored by sim-core.
fn engine_running(state: &AircraftState, engine: usize) -> bool {
    let from_summary = state
        .engines
        .get(engine)
        .map(|e| e.running)
        .unwrap_or(false);
    let from_physics = state
        .physics
        .engine_running
        .get(engine)
        .copied()
        .unwrap_or(0)
        != 0;
    from_summary || from_physics
}

fn engine_n2(state: &AircraftState, engine: usize) -> f64 {
    let from_summary = state.engines.get(engine).map(|e| e.n2).unwrap_or(0.0);
    if from_summary.is_finite() && from_summary > 0.0 {
        return from_summary;
    }
    state.physics.n2.get(engine).copied().unwrap_or(0.0).max(0.0)
}

#[cfg(test)]
mod tests {
    use super::*;
    use sim_types::state::A320PhysicsState;

    fn state() -> AircraftState {
        let mut s = AircraftState::default();
        s.physics = A320PhysicsState::parked();
        s
    }

    #[test]
    fn apu_bleed_needs_both_flag_and_running_apu() {
        let failures = [false; FAILURE_COUNT];
        let mut p = PneumaticSystem::new();
        let mut s = state();

        p.apu_bleed_requested = true;
        p.update(&s, &failures);
        assert!(!p.apu_bleed_available, "APU not running");

        s.electrical.apu_running = true;
        p.update(&s, &failures);
        assert!(p.apu_bleed_available);

        p.apu_bleed_requested = false;
        p.update(&s, &failures);
        assert!(!p.apu_bleed_available);
    }

    #[test]
    fn engine_bleed_needs_switch_running_and_n2() {
        let failures = [false; FAILURE_COUNT];
        let mut p = PneumaticSystem::new();
        let mut s = state();
        p.bleed_switch[0] = true;

        p.update(&s, &failures);
        assert!(!p.engine_bleed_available[0], "engine not running");

        s.engines[0].running = true;
        s.engines[0].n2 = 40.0;
        p.update(&s, &failures);
        assert!(!p.engine_bleed_available[0], "N2 too low");

        s.engines[0].n2 = 85.0;
        p.update(&s, &failures);
        assert!(p.engine_bleed_available[0]);
        assert!(!p.engine_bleed_available[1]);
        assert_eq!(p.bleed_pressure_psi(), BLEED_PRESSURE_PSI);
    }
}
