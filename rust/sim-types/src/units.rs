//! Unit conversion helpers and constants. All simulation internals are SI.

/// Feet to metres.
pub const FT_TO_M: f64 = 0.3048;
/// Metres to feet.
pub const M_TO_FT: f64 = 1.0 / FT_TO_M;
/// Knots to metres per second.
pub const KT_TO_M_S: f64 = 1852.0 / 3600.0;
/// Metres per second to knots.
pub const M_S_TO_KT: f64 = 3600.0 / 1852.0;
/// Pounds (mass) to kilograms.
pub const LB_TO_KG: f64 = 0.45359237;
/// Kilograms to pounds (mass).
pub const KG_TO_LB: f64 = 1.0 / LB_TO_KG;
/// Pounds-force to newtons.
pub const LBF_TO_N: f64 = 4.4482216152605;
/// Inches of mercury to pascals.
pub const INHG_TO_PA: f64 = 3386.389;
/// Standard sea-level pressure (Pa, ISA).
pub const P0_PA: f64 = 101325.0;
/// Standard sea-level temperature (K, ISA).
pub const T0_K: f64 = 288.15;
/// Standard sea-level density (kg/m^3, ISA).
pub const RHO0_KG_M3: f64 = 1.225;
/// ISA lapse rate (K/m).
pub const LAPSE_K_PER_M: f64 = 0.0065;
/// Specific gas constant for dry air (J/(kg K)).
pub const R_AIR: f64 = 287.05287;
/// Gravity (m/s^2).
pub const G0: f64 = 9.80665;
/// Radians to degrees.
pub const RAD_TO_DEG: f64 = 180.0 / std::f64::consts::PI;
/// Degrees to radians.
pub const DEG_TO_RAD: f64 = std::f64::consts::PI / 180.0;

#[inline]
pub fn ft_to_m(v: f64) -> f64 { v * FT_TO_M }
#[inline]
pub fn m_to_ft(v: f64) -> f64 { v * M_TO_FT }
#[inline]
pub fn kt_to_m_s(v: f64) -> f64 { v * KT_TO_M_S }
#[inline]
pub fn m_s_to_kt(v: f64) -> f64 { v * M_S_TO_KT }
#[inline]
pub fn deg_to_rad(v: f64) -> f64 { v * DEG_TO_RAD }
#[inline]
pub fn rad_to_deg(v: f64) -> f64 { v * RAD_TO_DEG }

/// ISA pressure and density at geometric altitude `h` (metres), troposphere.
pub fn isa_atmosphere(h_m: f64) -> (f64, f64, f64) {
    let t = T0_K - LAPSE_K_PER_M * h_m;
    let p = P0_PA * (t / T0_K).powf(G0 / (R_AIR * LAPSE_K_PER_M));
    let rho = p / (R_AIR * t);
    (t, p, rho)
}
