//! Public data types and model constants for the fuel / pneumatic /
//! environmental subsystem.
//!
//! Numerical constants below are **engineering approximations** chosen to
//! reproduce the qualitative behaviour of an A320 family aircraft. They are
//! not verified aircraft data; see `README.md`.

#[cfg(test)]
use sim_types::units::M_TO_FT;

/// Number of fuel tanks modelled. Order: outer L, inner L, center, inner R,
/// outer R (matches `FuelSummary` in `sim-types`).
pub const NUM_TANKS: usize = 5;
pub const OUTER_LEFT: usize = 0;
pub const INNER_LEFT: usize = 1;
pub const CENTER: usize = 2;
pub const INNER_RIGHT: usize = 3;
pub const OUTER_RIGHT: usize = 4;

/// Approximate usable fuel capacity per tank (kg).
pub const TANK_CAPACITY_KG: [f64; NUM_TANKS] = [
    2_200.0, // outer left  (estimated)
    6_700.0, // inner left  (estimated)
    6_400.0, // center      (estimated)
    6_700.0, // inner right (estimated)
    2_200.0, // outer right (estimated)
];

/// Approximate tank arm relative to the CG reference, in metres.
/// Axis order: [longitudinal (aft +), lateral (right +), vertical (up +)].
/// These arms are *estimated* and only drive a small CG recommendation.
pub const TANK_ARM_M: [[f64; 3]; NUM_TANKS] = [
    [-1.5, -15.0, 0.0], // outer left
    [0.0, -6.0, 0.0],   // inner left
    [-1.0, 0.0, 0.0],   // center
    [0.0, 6.0, 0.0],    // inner right
    [-1.5, 15.0, 0.0],  // outer right
];

/// Default non-fuel (operating empty + payload) mass used until a baseline is
/// inferred from `state.physics.mass_kg` on the first update. Approximate.
pub const DEFAULT_DRY_MASS_KG: f64 = 42_000.0;

/// Inner tank quantity at which outer-tank transfer valves open (~estimated
/// A320 logic, frequently quoted around 3,300 kg). Approximate.
pub const TRANSFER_TRIGGER_KG: f64 = 3_300.0;
/// Approximate outer-to-inner transfer rate (kg/s).
pub const TRANSFER_RATE_KG_S: f64 = 1.5;

/// A running engine must be above this N2 (%) for its bleed to be available.
/// Approximate.
pub const ENGINE_BLEED_MIN_N2: f64 = 50.0;
/// Regulated bleed pressure available to the packs (psi). Approximate.
pub const BLEED_PRESSURE_PSI: f64 = 40.0;

/// Maximum flow per conditioning pack (kg/s). Approximate.
pub const MAX_PACK_FLOW_KG_S: f64 = 1.2;
/// Maximum certified-ish cabin altitude (m, ~8,000 ft). Approximate.
pub const MAX_CABIN_ALT_M: f64 = 2_400.0;
/// Maximum cabin climb rate (m/s, ~500 ft/min). Approximate.
pub const CABIN_CLIMB_RATE_M_S: f64 = 2.54;
/// Maximum cabin descent rate (m/s, ~350 ft/min). Approximate.
pub const CABIN_DESCENT_RATE_M_S: f64 = 1.78;
/// Cabin temperature control time constant (s). Approximate.
pub const CABIN_TEMP_TAU_S: f64 = 60.0;
/// Default selected cabin temperature (deg C).
pub const DEFAULT_CABIN_TEMP_C: f64 = 22.0;

/// Number of distinct failure modes exposed through `set_failure`.
pub const FAILURE_COUNT: usize = 8;

/// Failure modes that can be injected into this subsystem.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum FailureKind {
    /// Left inner tank main pump inoperative.
    PumpLeft,
    /// Right inner tank main pump inoperative.
    PumpRight,
    /// Center tank pumps inoperative.
    CenterPump,
    /// Crossfeed valve stuck closed.
    CrossfeedValve,
    /// Outer-to-inner transfer valves stuck closed.
    OuterTransfer,
    /// Pack 1 inoperative.
    Pack1,
    /// Pack 2 inoperative.
    Pack2,
    /// Pressurization controller fault: cabin follows ambient altitude.
    CabinPressure,
}

impl FailureKind {
    /// Stable index into the internal failure flag array.
    pub fn index(self) -> usize {
        match self {
            FailureKind::PumpLeft => 0,
            FailureKind::PumpRight => 1,
            FailureKind::CenterPump => 2,
            FailureKind::CrossfeedValve => 3,
            FailureKind::OuterTransfer => 4,
            FailureKind::Pack1 => 5,
            FailureKind::Pack2 => 6,
            FailureKind::CabinPressure => 7,
        }
    }
}

/// Mass and CG values recommended to the application / sim-core.
///
/// This subsystem never writes `state.physics` directly; the application is
/// responsible for applying these numbers to the physics state.
#[derive(Copy, Clone, Debug, PartialEq)]
pub struct MassCgRecommendation {
    /// Recommended total aircraft mass (kg): dry baseline + fuel on board.
    pub mass_kg: f64,
    /// Recommended CG offset [x, y, z] in metres relative to the reference.
    pub cg_offset: [f64; 3],
}

/// Maximum cabin altitude expressed in feet (for telemetry convenience).
#[cfg(test)]
pub fn max_cabin_alt_ft() -> f64 { MAX_CABIN_ALT_M * M_TO_FT }

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn capacities_and_arms_have_expected_shape() {
        assert_eq!(TANK_CAPACITY_KG.len(), NUM_TANKS);
        assert_eq!(TANK_ARM_M.len(), NUM_TANKS);
        assert!(TANK_CAPACITY_KG.iter().all(|&v| v > 0.0));
        assert!(max_cabin_alt_ft() > 7_800.0 && max_cabin_alt_ft() < 8_200.0);
    }

    #[test]
    fn failure_indices_are_unique() {
        let all = [
            FailureKind::PumpLeft,
            FailureKind::PumpRight,
            FailureKind::CenterPump,
            FailureKind::CrossfeedValve,
            FailureKind::OuterTransfer,
            FailureKind::Pack1,
            FailureKind::Pack2,
            FailureKind::CabinPressure,
        ];
        for (i, kind) in all.iter().enumerate() {
            assert_eq!(kind.index(), i);
        }
    }
}
