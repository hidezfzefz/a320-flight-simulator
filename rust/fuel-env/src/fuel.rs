//! Fuel tank, pump, transfer and consumption model.
//!
//! Writes only `state.fuel`. All mass/CG effects are exposed through a
//! recommendation accessor instead of touching `state.physics`.

use sim_types::state::AircraftState;

use crate::types::{
    CENTER, DEFAULT_DRY_MASS_KG, FailureKind, INNER_LEFT, INNER_RIGHT, MassCgRecommendation,
    NUM_TANKS, OUTER_LEFT, OUTER_RIGHT, TANK_ARM_M, TANK_CAPACITY_KG, TRANSFER_RATE_KG_S,
    TRANSFER_TRIGGER_KG,
};

/// Default initial fuel load (kg) — an illustrative partial load, not a
/// verified operational figure. Tests normally overwrite it with `set_fuel`.
const DEFAULT_FUEL_KG: [f64; NUM_TANKS] = [
    1_500.0, // outer left
    5_000.0, // inner left
    4_000.0, // center
    5_000.0, // inner right
    1_500.0, // outer right
];

/// Side index helpers: 0 = left, 1 = right.
const INNER_TANK_FOR_SIDE: [usize; 2] = [INNER_LEFT, INNER_RIGHT];
const OUTER_TANK_FOR_SIDE: [usize; 2] = [OUTER_LEFT, OUTER_RIGHT];
const PUMP_FAILURE_FOR_SIDE: [FailureKind; 2] = [FailureKind::PumpLeft, FailureKind::PumpRight];

pub(crate) struct FuelSystem {
    pub(crate) tanks_kg: [f64; NUM_TANKS],
    pub(crate) pumps_on: bool,
    pub(crate) crossfeed: bool,
    pub(crate) starvation: [bool; 2],
    /// Non-fuel mass. If `None`, inferred on first update from physics mass.
    dry_mass_kg: Option<f64>,
}

impl Default for FuelSystem {
    fn default() -> Self {
        Self {
            tanks_kg: DEFAULT_FUEL_KG,
            pumps_on: false,
            crossfeed: false,
            starvation: [false; 2],
            dry_mass_kg: None,
        }
    }
}

impl FuelSystem {
    pub fn new() -> Self { Self::default() }

    pub fn set_fuel(&mut self, tank: usize, kg: f64) {
        if tank >= NUM_TANKS {
            return;
        }
        self.tanks_kg[tank] = clamp_fuel(kg, TANK_CAPACITY_KG[tank]);
    }

    pub fn set_fuel_all(&mut self, kg: [f64; NUM_TANKS]) {
        for (i, &value) in kg.iter().enumerate() {
            self.tanks_kg[i] = clamp_fuel(value, TANK_CAPACITY_KG[i]);
        }
    }

    pub fn tank_kg(&self, tank: usize) -> f64 {
        self.tanks_kg.get(tank).copied().unwrap_or(0.0)
    }

    pub fn total_fuel_kg(&self) -> f64 {
        self.tanks_kg.iter().fold(0.0, |a, &b| a + b)
    }

    pub fn set_dry_mass_kg(&mut self, kg: f64) {
        if kg.is_finite() && kg >= 0.0 {
            self.dry_mass_kg = Some(kg);
        }
    }

    fn pump_available(&self, side: usize, failures: &[bool; crate::types::FAILURE_COUNT]) -> bool {
        self.pumps_on && !failures[PUMP_FAILURE_FOR_SIDE[side].index()]
    }

    fn center_pump_available(&self, failures: &[bool; crate::types::FAILURE_COUNT]) -> bool {
        self.pumps_on && !failures[FailureKind::CenterPump.index()]
    }

    /// Advance the fuel model by `dt` seconds.
    pub fn update(
        &mut self,
        state: &mut AircraftState,
        dt: f64,
        failures: &[bool; crate::types::FAILURE_COUNT],
    ) {
        // Infer the non-fuel mass once, from whatever mass sim-core supplied.
        if self.dry_mass_kg.is_none() {
            let fuel = self.total_fuel_kg();
            let candidate = state.physics.mass_kg - fuel;
            let baseline = if candidate.is_finite() && candidate > 0.0 {
                candidate
            } else {
                DEFAULT_DRY_MASS_KG
            };
            self.dry_mass_kg = Some(baseline);
        }

        self.transfer_outer_to_inner(dt, failures);
        self.feed_engines(state, dt, failures);

        // Write only the fields this module owns.
        let f = &mut state.fuel;
        f.outer_left_kg = self.tanks_kg[OUTER_LEFT];
        f.inner_left_kg = self.tanks_kg[INNER_LEFT];
        f.center_kg = self.tanks_kg[CENTER];
        f.inner_right_kg = self.tanks_kg[INNER_RIGHT];
        f.outer_right_kg = self.tanks_kg[OUTER_RIGHT];
        f.total_kg = self.total_fuel_kg();
        f.pumps_on = self.pumps_on;
    }

    /// Outer tanks gravity-feed into the corresponding inner tanks once the
    /// inner tank drops below the transfer trigger. Approximate, rate-limited.
    fn transfer_outer_to_inner(&mut self, dt: f64, failures: &[bool; crate::types::FAILURE_COUNT]) {
        if failures[FailureKind::OuterTransfer.index()] {
            return;
        }
        for side in 0..2 {
            let inner = INNER_TANK_FOR_SIDE[side];
            let outer = OUTER_TANK_FOR_SIDE[side];
            if self.tanks_kg[inner] >= TRANSFER_TRIGGER_KG || self.tanks_kg[outer] <= 0.0 {
                continue;
            }
            let room = (TANK_CAPACITY_KG[inner] - self.tanks_kg[inner]).max(0.0);
            let wanted = room.min(self.tanks_kg[outer]);
            let amount = wanted.min(TRANSFER_RATE_KG_S * dt);
            if amount > 0.0 {
                self.tanks_kg[outer] -= amount;
                self.tanks_kg[inner] += amount;
            }
        }
    }

    fn feed_engines(&mut self, state: &AircraftState, dt: f64, failures: &[bool; crate::types::FAILURE_COUNT]) {
        self.starvation = [false; 2];
        let center_has_pump = self.center_pump_available(failures);
        let crossfeed_ok = self.crossfeed && !failures[FailureKind::CrossfeedValve.index()];

        for engine in 0..2 {
            let mut remaining = engine_fuel_demand(state, engine) * dt;
            if remaining <= 0.0 {
                continue;
            }

            // Center tank has priority while it still contains fuel.
            if center_has_pump && self.tanks_kg[CENTER] > 0.0 {
                let take = remaining.min(self.tanks_kg[CENTER]);
                self.tanks_kg[CENTER] -= take;
                remaining -= take;
            }

            // Normal feed: this engine's own inner tank.
            let own = INNER_TANK_FOR_SIDE[engine];
            if remaining > 0.0 && self.pump_available(engine, failures) {
                let take = remaining.min(self.tanks_kg[own]);
                self.tanks_kg[own] -= take;
                remaining -= take;
            }

            // Crossfeed allows supply from the opposite inner tank.
            if remaining > 0.0 && crossfeed_ok {
                let other = 1 - engine;
                if self.pump_available(other, failures) {
                    let other_tank = INNER_TANK_FOR_SIDE[other];
                    let take = remaining.min(self.tanks_kg[other_tank]);
                    self.tanks_kg[other_tank] -= take;
                    remaining -= take;
                }
            }

            if remaining > 0.0 {
                self.starvation[engine] = true;
            }
        }
    }

    /// Mass/CG recommendation for the application to apply to `state.physics`.
    pub fn mass_cg_recommendation(&self) -> MassCgRecommendation {
        let dry = self.dry_mass_kg.unwrap_or(DEFAULT_DRY_MASS_KG);
        let fuel = self.total_fuel_kg();
        let total = dry + fuel;
        let mut cg = [0.0_f64; 3];
        if total > 0.0 {
            for (i, &mass) in self.tanks_kg.iter().enumerate() {
                for axis in 0..3 {
                    cg[axis] += mass * TANK_ARM_M[i][axis];
                }
            }
            for axis in 0..3 {
                cg[axis] /= total;
            }
        }
        MassCgRecommendation { mass_kg: total, cg_offset: cg }
    }
}

/// Fuel demand (kg/s) for one engine.
///
/// The C++ engine model writes `state.physics.fuel_flow_kg_s`; that is the
/// authoritative source. `state.engines[].fuel_flow_kg_s` is used only as a
/// fallback when the physics array has not been populated (e.g. in tests or
/// before sim-core's first step).
fn engine_fuel_demand(state: &AircraftState, engine: usize) -> f64 {
    let from_physics = state
        .physics
        .fuel_flow_kg_s
        .get(engine)
        .copied()
        .unwrap_or(0.0);
    if from_physics > 0.0 && from_physics.is_finite() {
        return from_physics;
    }
    state
        .engines
        .get(engine)
        .map(|e| if e.fuel_flow_kg_s.is_finite() { e.fuel_flow_kg_s.max(0.0) } else { 0.0 })
        .unwrap_or(0.0)
}

fn clamp_fuel(value: f64, capacity: f64) -> f64 {
    if !value.is_finite() {
        0.0
    } else {
        value.max(0.0).min(capacity)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use sim_types::state::A320PhysicsState;

    fn fresh_state() -> AircraftState {
        let mut s = AircraftState::default();
        s.physics = A320PhysicsState::parked();
        s
    }

    #[test]
    fn clamp_handles_bad_values() {
        assert_eq!(clamp_fuel(-5.0, 100.0), 0.0);
        assert_eq!(clamp_fuel(500.0, 100.0), 100.0);
        assert_eq!(clamp_fuel(f64::NAN, 100.0), 0.0);
    }

    #[test]
    fn demand_prefers_physics_and_falls_back() {
        let mut s = fresh_state();
        s.physics.fuel_flow_kg_s = [0.4, 0.0];
        s.engines[1].fuel_flow_kg_s = 0.7;
        assert_eq!(engine_fuel_demand(&s, 0), 0.4);
        assert_eq!(engine_fuel_demand(&s, 1), 0.7);
    }

    #[test]
    fn tank_capacity_is_respected() {
        let mut f = FuelSystem::new();
        f.set_fuel(OUTER_LEFT, 99_999.0);
        assert_eq!(f.tank_kg(OUTER_LEFT), TANK_CAPACITY_KG[OUTER_LEFT]);
        f.set_fuel(99, 10.0); // out of range: ignored
        assert_eq!(f.total_fuel_kg(), TANK_CAPACITY_KG[OUTER_LEFT] + DEFAULT_FUEL_KG.iter().skip(1).sum::<f64>());
    }
}

