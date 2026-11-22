//! Environmental control: pack flow, cabin pressurization schedule, cabin
//! temperature and a small air-density output exposed to other subsystems.
//!
//! The weather subsystem (AGENT 17) owns `state.weather.*`; this module never
//! writes it. It only reads the aircraft altitude from `state.physics` and
//! exposes its own derived values through public accessors on `FuelEnv`.

use sim_types::state::{AircraftState, Environment};
use sim_types::units::{isa_atmosphere, R_AIR, RHO0_KG_M3};

use crate::pneumatic::PneumaticSystem;
use crate::types::{
    CABIN_CLIMB_RATE_M_S, CABIN_DESCENT_RATE_M_S, CABIN_TEMP_TAU_S, DEFAULT_CABIN_TEMP_C,
    FAILURE_COUNT, FailureKind, MAX_CABIN_ALT_M, MAX_PACK_FLOW_KG_S,
};

/// Troposphere formula limit; above this we hold ISA values constant. This is
/// an explicit approximation (the real stratosphere has a different lapse).
const ISA_CLAMP_ALT_M: f64 = 11_000.0;

pub(crate) struct EnvironmentalSystem {
    /// Pack selection 0..=1 applied to both packs.
    pub(crate) pack_setting: f64,
    /// Selected cabin temperature (deg C).
    pub(crate) target_temp_c: f64,

    pub(crate) pack_flow_kg_s: [f64; 2],
    pub(crate) cabin_altitude_m: f64,
    pub(crate) cabin_rate_m_s: f64,
    pub(crate) cabin_temp_c: f64,
    /// Last observed outside altitude (m), stored for the differential accessor.
    pub(crate) ambient_altitude_m: f64,
}

impl Default for EnvironmentalSystem {
    fn default() -> Self {
        Self {
            pack_setting: 1.0,
            target_temp_c: DEFAULT_CABIN_TEMP_C,
            pack_flow_kg_s: [0.0; 2],
            cabin_altitude_m: 0.0,
            cabin_rate_m_s: 0.0,
            cabin_temp_c: DEFAULT_CABIN_TEMP_C,
            ambient_altitude_m: 0.0,
        }
    }
}

impl EnvironmentalSystem {
    pub fn new() -> Self { Self::default() }

    pub fn set_pack(&mut self, setting: f64) {
        self.pack_setting = if setting.is_finite() { setting.max(0.0).min(1.0) } else { 0.0 };
    }

    pub fn set_cabin_temp(&mut self, celsius: f64) {
        if celsius.is_finite() {
            self.target_temp_c = celsius.max(16.0).min(32.0);
        }
    }

    /// Advance the environmental model by `env.dt` seconds.
    pub fn update(
        &mut self,
        state: &AircraftState,
        env: &Environment,
        pneumatic: &PneumaticSystem,
        failures: &[bool; FAILURE_COUNT],
    ) {
        let dt = env.dt;

        // --- Pack flow: needs bleed air and a serviceable pack. -------------
        for pack in 0..2 {
            let pack_failure = if pack == 0 { FailureKind::Pack1 } else { FailureKind::Pack2 };
            let source_ok = pneumatic.apu_bleed_available || pneumatic.engine_bleed_available[pack];
            self.pack_flow_kg_s[pack] = if source_ok && !failures[pack_failure.index()] {
                self.pack_setting * MAX_PACK_FLOW_KG_S
            } else {
                0.0
            };
        }

        // --- Cabin pressure schedule. -------------------------------------
        let ambient_alt = state.physics.altitude_m().max(0.0);
        self.ambient_altitude_m = ambient_alt;
        let target_alt = if failures[FailureKind::CabinPressure.index()] {
            // Controller fault: cabin simply follows ambient.
            ambient_alt
        } else {
            // Approximate A320 schedule: cabin climbs toward at most ~8,000 ft,
            // never above the outside altitude. A rate limiter makes the
            // climb/descent gradual rather than instantaneous.
            ambient_alt.min(MAX_CABIN_ALT_M)
        };

        let delta = target_alt - self.cabin_altitude_m;
        let limit = if delta >= 0.0 { CABIN_CLIMB_RATE_M_S } else { CABIN_DESCENT_RATE_M_S };
        let step = delta.max(-limit * dt).min(limit * dt);
        self.cabin_altitude_m += step;
        if self.cabin_altitude_m < 0.0 {
            self.cabin_altitude_m = 0.0;
        }
        self.cabin_rate_m_s = if dt > 0.0 { step / dt } else { 0.0 };

        // --- Cabin temperature: first-order lag toward the selected value. -
        let outside_c = isa_atmosphere(ambient_alt.min(ISA_CLAMP_ALT_M)).0 - 273.15;
        let packs_running = self.pack_flow_kg_s.iter().any(|&f| f > 0.0);
        let target = if packs_running { self.target_temp_c } else { outside_c };
        let alpha = 1.0 - (-dt / CABIN_TEMP_TAU_S).exp();
        self.cabin_temp_c += (target - self.cabin_temp_c) * alpha;
        if !self.cabin_temp_c.is_finite() {
            self.cabin_temp_c = DEFAULT_CABIN_TEMP_C;
        }
    }

    /// Cabin minus ambient pressure (Pa). Uses ISA, clamped above 11 km.
    pub fn cabin_differential_pa(&self) -> f64 {
        let outside = isa_atmosphere(self.ambient_altitude_m.min(ISA_CLAMP_ALT_M)).1;
        let cabin = isa_atmosphere(self.cabin_altitude_m.min(ISA_CLAMP_ALT_M)).1;
        cabin - outside
    }

    /// Cabin air density (kg/m^3) from cabin pressure and temperature.
    pub fn cabin_air_density_kg_m3(&self) -> f64 {
        let pressure = isa_atmosphere(self.cabin_altitude_m.min(ISA_CLAMP_ALT_M)).1;
        let temp_k = self.cabin_temp_c + 273.15;
        if temp_k > 0.0 { pressure / (R_AIR * temp_k) } else { 0.0 }
    }

    /// Small dimensionless air-density impact factor (cabin density / sea
    /// level density). Exposed for instruments/other subsystems; the weather
    /// agent owns ambient weather fields, so nothing is written there.
    pub fn air_density_impact(&self) -> f64 {
        self.cabin_air_density_kg_m3() / RHO0_KG_M3
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use sim_types::state::A320PhysicsState;

    fn env(dt: f64) -> Environment {
        Environment {
            dt,
            time_of_day_s: 0.0,
            sea_level_pressure_pa: 101_325.0,
            sea_level_temperature_k: 288.15,
        }
    }

    #[test]
    fn pack_flow_zero_without_bleed() {
        let mut e = EnvironmentalSystem::new();
        let mut s = AircraftState::default();
        s.physics = A320PhysicsState::parked();
        let failures = [false; FAILURE_COUNT];
        let p = PneumaticSystem::new();
        e.update(&s, &env(1.0), &p, &failures);
        assert_eq!(e.pack_flow_kg_s, [0.0, 0.0]);
    }

    #[test]
    fn air_density_factor_is_small_and_positive() {
        let e = EnvironmentalSystem::new();
        let factor = e.air_density_impact();
        assert!(factor > 0.5 && factor < 1.2, "factor = {}", factor);
    }
}
