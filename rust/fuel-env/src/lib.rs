//! `fuel-env` — fuel, pneumatic and environmental subsystem for the A320 sim.
//!
//! Owns `state.fuel` only. Mass/CG changes are published as a recommendation
//! for the application to apply to `state.physics` (sim-core owns physics).
//!
//! See `README.md` for fidelity notes and explicit approximations.
#![forbid(unsafe_code)]

mod environmental;
mod fuel;
mod pneumatic;
mod types;

pub use types::{
    FailureKind, MassCgRecommendation, CENTER, FAILURE_COUNT, INNER_LEFT, INNER_RIGHT, NUM_TANKS,
    OUTER_LEFT, OUTER_RIGHT, TANK_CAPACITY_KG,
};

use environmental::EnvironmentalSystem;
use fuel::FuelSystem;
use pneumatic::PneumaticSystem;
use sim_types::state::{AircraftState, Environment};
use sim_types::Subsystem;
use sim_types::SimError;

/// Stable module identifier used by the harness.
pub fn module_name() -> &'static str { "fuel-env" }

/// Fuel / pneumatic / environmental subsystem.
pub struct FuelEnv {
    fuel: FuelSystem,
    pneumatic: PneumaticSystem,
    environmental: EnvironmentalSystem,
    failures: [bool; FAILURE_COUNT],
}

impl Default for FuelEnv {
    fn default() -> Self {
        Self {
            fuel: FuelSystem::new(),
            pneumatic: PneumaticSystem::new(),
            environmental: EnvironmentalSystem::new(),
            failures: [false; FAILURE_COUNT],
        }
    }
}

impl FuelEnv {
    pub fn new() -> Self { Self::default() }

    // ---- Controls ---------------------------------------------------------

    /// Master fuel pumps on/off.
    pub fn set_pumps(&mut self, on: bool) { self.fuel.pumps_on = on; }

    /// Crossfeed valve open/closed.
    pub fn set_crossfeed(&mut self, open: bool) { self.fuel.crossfeed = open; }

    /// Engine bleed switch for engine 0 or 1.
    pub fn set_bleed(&mut self, engine: usize, on: bool) {
        if engine < 2 {
            self.pneumatic.bleed_switch[engine] = on;
        }
    }

    /// Pack selection, 0.0 (off) .. 1.0 (full), applied to both packs.
    pub fn set_pack(&mut self, setting: f64) { self.environmental.set_pack(setting); }

    /// Selected cabin temperature in degrees Celsius (clamped 16..32).
    pub fn set_cabin_temp(&mut self, celsius: f64) {
        self.environmental.set_cabin_temp(celsius);
    }

    /// Set fuel quantity (kg) in one tank; clamped to that tank's capacity.
    pub fn set_fuel(&mut self, tank: usize, kg: f64) { self.fuel.set_fuel(tank, kg); }

    /// Set all five tank quantities (kg) at once.
    pub fn set_fuel_all(&mut self, kg: [f64; NUM_TANKS]) { self.fuel.set_fuel_all(kg); }

    /// Inject or clear a failure mode.
    pub fn set_failure(&mut self, kind: FailureKind, active: bool) {
        self.failures[kind.index()] = active;
    }

    /// APU bleed availability flag supplied by the electrical subsystem.
    ///
    /// Cross-agent dependency: electrical (AGENT 09) owns the APU and must
    /// call this setter; it is not derivable from `AircraftState` alone.
    pub fn set_apu_bleed(&mut self, available: bool) {
        self.pneumatic.apu_bleed_requested = available;
    }

    /// Override the non-fuel mass baseline (kg). If unset, it is inferred
    /// from `state.physics.mass_kg` on the first update.
    pub fn set_dry_mass_kg(&mut self, kg: f64) { self.fuel.set_dry_mass_kg(kg); }

    // ---- Read-only accessors ---------------------------------------------

    pub fn fuel_kg(&self, tank: usize) -> f64 { self.fuel.tank_kg(tank) }
    pub fn total_fuel_kg(&self) -> f64 { self.fuel.total_fuel_kg() }
    pub fn pumps_on(&self) -> bool { self.fuel.pumps_on }
    pub fn crossfeed_open(&self) -> bool { self.fuel.crossfeed }
    /// True when an engine demanded fuel but no pump path could supply it.
    pub fn fuel_starvation(&self, engine: usize) -> bool {
        self.fuel.starvation.get(engine).copied().unwrap_or(false)
    }
    /// Recommended mass/CG for the application to write into `state.physics`.
    pub fn mass_cg_recommendation(&self) -> MassCgRecommendation {
        self.fuel.mass_cg_recommendation()
    }
    pub fn failure_active(&self, kind: FailureKind) -> bool { self.failures[kind.index()] }

    pub fn apu_bleed_available(&self) -> bool { self.pneumatic.apu_bleed_available }
    pub fn engine_bleed_available(&self, engine: usize) -> bool {
        self.pneumatic.engine_bleed_available.get(engine).copied().unwrap_or(false)
    }
    pub fn any_bleed_available(&self) -> bool { self.pneumatic.any_bleed_available() }
    pub fn bleed_pressure_psi(&self) -> f64 { self.pneumatic.bleed_pressure_psi() }

    /// Actual pack flow (kg/s) for packs 1 and 2.
    pub fn pack_flow_kg_s(&self) -> [f64; 2] { self.environmental.pack_flow_kg_s }
    pub fn cabin_altitude_m(&self) -> f64 { self.environmental.cabin_altitude_m }
    pub fn cabin_altitude_rate_m_s(&self) -> f64 { self.environmental.cabin_rate_m_s }
    pub fn cabin_temp_c(&self) -> f64 { self.environmental.cabin_temp_c }
    pub fn cabin_differential_pa(&self) -> f64 { self.environmental.cabin_differential_pa() }
    pub fn cabin_air_density_kg_m3(&self) -> f64 { self.environmental.cabin_air_density_kg_m3() }
    /// Small dimensionless density effect, exposed for other subsystems.
    pub fn air_density_impact(&self) -> f64 { self.environmental.air_density_impact() }
}

impl Subsystem for FuelEnv {
    fn name(&self) -> &'static str { module_name() }

    fn update(&mut self, state: &mut AircraftState, env: &Environment) -> Result<(), SimError> {
        if !env.dt.is_finite() || env.dt <= 0.0 {
            return Err(SimError::InvalidConfiguration(format!(
                "fuel-env: dt must be finite and positive, got {}",
                env.dt
            )));
        }

        self.fuel.update(state, env.dt, &self.failures);
        self.pneumatic.update(state, &self.failures);
        self.environmental.update(state, env, &self.pneumatic, &self.failures);
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use sim_types::state::A320PhysicsState;
    use types::{CABIN_CLIMB_RATE_M_S, MAX_CABIN_ALT_M, TRANSFER_RATE_KG_S};

    fn environment(dt: f64) -> Environment {
        Environment {
            dt,
            time_of_day_s: 0.0,
            sea_level_pressure_pa: 101_325.0,
            sea_level_temperature_k: 288.15,
        }
    }

    fn aircraft(altitude_m: f64) -> AircraftState {
        let mut s = AircraftState::default();
        s.physics = A320PhysicsState::parked();
        s.physics.position_ned[2] = -altitude_m;
        s.physics.mass_kg = 64_000.0;
        s
    }

    fn update(fuel_env: &mut FuelEnv, state: &mut AircraftState, dt: f64) {
        fuel_env.update(state, &environment(dt)).expect("update failed");
    }

    #[test]
    fn module_name_and_trait_name_are_stable() {
        let m = FuelEnv::new();
        assert_eq!(module_name(), "fuel-env");
        assert_eq!(<FuelEnv as Subsystem>::name(&m), "fuel-env");
    }

    #[test]
    fn invalid_dt_is_rejected() {
        let mut m = FuelEnv::new();
        let mut s = aircraft(0.0);
        assert!(m.update(&mut s, &environment(0.0)).is_err());
        assert!(m.update(&mut s, &environment(f64::NAN)).is_err());
    }

    #[test]
    fn fuel_burn_reduces_quantity_and_writes_only_state_fuel() {
        let mut m = FuelEnv::new();
        m.set_pumps(true);
        m.set_fuel_all([0.0, 1_000.0, 0.0, 1_000.0, 0.0]);
        let mut s = aircraft(0.0);
        s.physics.fuel_flow_kg_s = [0.5, 0.3];

        let before = m.total_fuel_kg();
        update(&mut m, &mut s, 1.0);
        let after = m.total_fuel_kg();

        assert!((before - after - 0.8).abs() < 1e-9, "burn = {}", before - after);
        assert!((s.fuel.total_kg - after).abs() < 1e-9);
        assert!((s.fuel.inner_left_kg - m.fuel_kg(INNER_LEFT)).abs() < 1e-9);
        assert!(s.fuel.pumps_on);
    }

    #[test]
    fn center_tank_is_depleted_before_inner_tanks() {
        let mut m = FuelEnv::new();
        m.set_pumps(true);
        m.set_fuel_all([0.0, 1_000.0, 10.0, 1_000.0, 0.0]);
        let mut s = aircraft(0.0);
        s.physics.fuel_flow_kg_s = [1.0, 0.0];

        for _ in 0..10 {
            update(&mut m, &mut s, 1.0);
            assert!((m.fuel_kg(INNER_LEFT) - 1_000.0).abs() < 1e-9,
                "inner tank used while center still has fuel");
        }
        assert!((m.fuel_kg(CENTER)).abs() < 1e-9, "center should be empty");

        update(&mut m, &mut s, 1.0);
        assert!((m.fuel_kg(INNER_LEFT) - 999.0).abs() < 1e-9,
            "inner tank should feed once center is empty");
    }

    #[test]
    fn outer_tank_transfers_into_inner_tank_in_sequence() {
        let mut m = FuelEnv::new();
        m.set_pumps(true);
        m.set_fuel_all([1_000.0, 1_000.0, 0.0, 0.0, 0.0]);
        let mut s = aircraft(0.0); // no engine fuel demand

        let mut previous_outer = m.fuel_kg(OUTER_LEFT);
        let mut previous_inner = m.fuel_kg(INNER_LEFT);
        for _ in 0..10 {
            update(&mut m, &mut s, 1.0);
            let outer = m.fuel_kg(OUTER_LEFT);
            let inner = m.fuel_kg(INNER_LEFT);
            assert!((outer - (previous_outer - TRANSFER_RATE_KG_S)).abs() < 1e-9);
            assert!((inner - (previous_inner + TRANSFER_RATE_KG_S)).abs() < 1e-9);
            previous_outer = outer;
            previous_inner = inner;
        }
        assert!(previous_outer < 1_000.0);
        assert!(previous_inner > 1_000.0);
    }

    #[test]
    fn pump_failure_stops_feed_and_reports_starvation() {
        let mut m = FuelEnv::new();
        m.set_pumps(true);
        m.set_fuel_all([0.0, 1_000.0, 0.0, 1_000.0, 0.0]);
        m.set_failure(FailureKind::PumpLeft, true);
        let mut s = aircraft(0.0);
        s.physics.fuel_flow_kg_s = [0.5, 0.0];

        update(&mut m, &mut s, 1.0);
        assert!((m.fuel_kg(INNER_LEFT) - 1_000.0).abs() < 1e-9,
            "failed pump must stop feed");
        assert!(m.fuel_starvation(0));
        assert!(!m.fuel_starvation(1));

        // Crossfeed restores supply from the opposite (healthy) inner tank.
        m.set_crossfeed(true);
        update(&mut m, &mut s, 1.0);
        assert!((m.fuel_kg(INNER_LEFT) - 1_000.0).abs() < 1e-9);
        assert!((m.fuel_kg(INNER_RIGHT) - 999.5).abs() < 1e-9);
        assert!(!m.fuel_starvation(0));
    }

    #[test]
    fn mass_recommendation_decreases_with_burn() {
        let mut m = FuelEnv::new();
        m.set_pumps(true);
        m.set_fuel_all([0.0, 2_000.0, 1_000.0, 2_000.0, 0.0]);
        let mut s = aircraft(0.0);
        s.physics.fuel_flow_kg_s = [0.4, 0.6];

        update(&mut m, &mut s, 1.0); // establishes the dry-mass baseline
        let before = m.mass_cg_recommendation();
        for _ in 0..10 {
            update(&mut m, &mut s, 1.0);
        }
        let after = m.mass_cg_recommendation();
        assert!((before.mass_kg - after.mass_kg - 10.0).abs() < 1e-9,
            "mass drop = {}", before.mass_kg - after.mass_kg);
        assert!(after.mass_kg < before.mass_kg);
        assert!(after.cg_offset.iter().all(|v| v.is_finite()));
        assert_eq!(m.mass_cg_recommendation(), after);
    }

    #[test]
    fn mass_recommendation_is_not_written_to_physics() {
        let mut m = FuelEnv::new();
        m.set_pumps(true);
        m.set_fuel_all([0.0, 1_000.0, 0.0, 1_000.0, 0.0]);
        let mut s = aircraft(0.0);
        let physics_before = s.physics;
        s.physics.fuel_flow_kg_s = [0.5, 0.5];
        let expected_demand = s.physics.fuel_flow_kg_s;
        update(&mut m, &mut s, 1.0);
        let mut expected = physics_before;
        expected.fuel_flow_kg_s = expected_demand; // only our test touched this
        assert_eq!(s.physics, expected);
    }

    #[test]
    fn pressurization_climbs_cabin_altitude_gradually() {
        let mut m = FuelEnv::new();
        let mut s = aircraft(10_000.0);
        let mut previous = m.cabin_altitude_m();

        for _ in 0..40 {
            update(&mut m, &mut s, 1.0);
            let current = m.cabin_altitude_m();
            assert!(current > previous, "cabin altitude must climb");
            let rise = current - previous;
            assert!(rise <= CABIN_CLIMB_RATE_M_S + 1e-9, "rise = {}", rise);
            assert!(current < MAX_CABIN_ALT_M + 1e-9);
            assert!(current < 10_000.0, "cabin must lag ambient");
            previous = current;
        }
    }

    #[test]
    fn pressurization_failure_follows_ambient() {
        let mut m = FuelEnv::new();
        m.set_failure(FailureKind::CabinPressure, true);
        let mut s = aircraft(3_000.0);
        update(&mut m, &mut s, 1.0);
        assert!(m.cabin_altitude_m() > 0.0);
        assert!(m.cabin_altitude_m() < 3_000.0); // still rate-limited
    }

    #[test]
    fn pneumatic_and_pack_controls_respond() {
        let mut m = FuelEnv::new();
        let mut s = aircraft(0.0);
        m.set_bleed(0, true);
        s.engines[0].running = true;
        s.engines[0].n2 = 85.0;
        s.electrical.apu_running = true;
        m.set_apu_bleed(true);
        update(&mut m, &mut s, 0.1);

        assert!(m.apu_bleed_available());
        assert!(m.engine_bleed_available(0));
        assert!(!m.engine_bleed_available(1));
        assert!(m.any_bleed_available());
        assert!(m.bleed_pressure_psi() > 0.0);
        assert!(m.pack_flow_kg_s()[0] > 0.0);
        assert!(m.pack_flow_kg_s()[1] > 0.0);

        m.set_failure(FailureKind::Pack1, true);
        update(&mut m, &mut s, 0.1);
        assert_eq!(m.pack_flow_kg_s()[0], 0.0);
    }

    /// Exercise a representative scenario and return every observable value.
    fn run_scenario() -> Vec<f64> {
        let mut m = FuelEnv::new();
        m.set_pumps(true);
        m.set_crossfeed(false);
        m.set_apu_bleed(true);
        m.set_bleed(0, true);
        m.set_pack(0.8);
        m.set_cabin_temp(23.0);
        m.set_fuel_all([1_000.0, 2_000.0, 500.0, 2_000.0, 1_000.0]);
        let mut s = aircraft(8_000.0);
        s.physics.fuel_flow_kg_s = [0.6, 0.4];
        s.electrical.apu_running = true;
        s.engines[0].running = true;
        s.engines[0].n2 = 90.0;

        for step in 0..12 {
            if step == 4 {
                m.set_failure(FailureKind::PumpLeft, true);
            }
            if step == 8 {
                m.set_crossfeed(true);
            }
            update(&mut m, &mut s, 0.5);
        }

        let rec = m.mass_cg_recommendation();
        let mut out = vec![
            rec.mass_kg,
            rec.cg_offset[0],
            rec.cg_offset[1],
            rec.cg_offset[2],
            m.total_fuel_kg(),
            s.fuel.total_kg,
            s.fuel.outer_left_kg,
            s.fuel.inner_left_kg,
            s.fuel.center_kg,
            s.fuel.inner_right_kg,
            s.fuel.outer_right_kg,
            m.cabin_altitude_m(),
            m.cabin_altitude_rate_m_s(),
            m.cabin_temp_c(),
            m.cabin_differential_pa(),
            m.air_density_impact(),
            m.bleed_pressure_psi(),
        ];
        out.extend_from_slice(&m.pack_flow_kg_s());
        out.extend_from_slice(&[
            m.fuel_starvation(0) as u8 as f64,
            m.fuel_starvation(1) as u8 as f64,
            m.apu_bleed_available() as u8 as f64,
            m.engine_bleed_available(0) as u8 as f64,
        ]);
        out
    }

    #[test]
    fn deterministic_repeat() {
        let a = run_scenario();
        let b = run_scenario();
        assert_eq!(a, b, "repeat run must produce bit-identical outputs");
        assert!(a.iter().all(|v| v.is_finite()));
    }
}
