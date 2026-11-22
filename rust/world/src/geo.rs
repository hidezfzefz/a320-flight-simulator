//! Flat-earth geodetic <-> local NED conversion.
//!
//! These are intentionally simple spherical approximations, NOT a geodesic
//! library. The origin is a runway threshold (or airport reference point);
//! NED axes are East (x), North (y), Down (z), matching `A320PhysicsState`.
//!
//! ## Documented error at range
//!
//! With mean Earth radius R = 6 371 008.8 m:
//!
//! * North/East scale uses a fixed cos(lat0), so relative horizontal error
//!   grows with (delta_lat)^2 / 2 -- about 0.01% at 10 km from the origin.
//! * Curvature makes the tangent plane depart the sphere vertically by
//!   roughly d^2 / (2R)  ~=  7.85e-8 * d^2 metres: ~0.8 m at 3 km,
//!   ~7.9 m at 10 km, ~31 m at 20 km, ~785 m at 100 km.
//!
//! Terrain and LOD are therefore valid near the airport (a few tens of km).
//! Do not use these helpers for long-range navigation.

use std::f64::consts::PI;

/// Mean Earth radius used by the local tangent-plane approximation, metres.
pub const EARTH_RADIUS_M: f64 = 6_371_008.8;

/// Radians per degree.
const D2R: f64 = PI / 180.0;

/// Wrap an arbitrary heading into [0, 360).
pub fn normalize_heading_deg(heading_deg: f64) -> f64 {
    if !heading_deg.is_finite() {
        return 0.0;
    }
    let h = heading_deg % 360.0;
    if h < 0.0 { h + 360.0 } else { h }
}

/// Geodetic reference origin for the local tangent plane.
#[derive(Copy, Clone, Debug, Default, PartialEq)]
pub struct GeoOrigin {
    pub latitude_deg: f64,
    pub longitude_deg: f64,
    /// Origin height above mean sea level, metres.
    pub elevation_m: f64,
}

#[inline]
pub fn meters_per_deg_lat() -> f64 {
    PI * EARTH_RADIUS_M / 180.0
}

#[inline]
pub fn meters_per_deg_lon(latitude_deg: f64) -> f64 {
    meters_per_deg_lat() * (latitude_deg * D2R).cos()
}

/// Geodetic position (degrees, metres MSL) -> local NED [east, north, down].
pub fn geodetic_to_ned(
    latitude_deg: f64,
    longitude_deg: f64,
    altitude_m: f64,
    origin: &GeoOrigin,
) -> [f64; 3] {
    [
        (longitude_deg - origin.longitude_deg) * meters_per_deg_lon(origin.latitude_deg),
        (latitude_deg - origin.latitude_deg) * meters_per_deg_lat(),
        origin.elevation_m - altitude_m,
    ]
}

/// Local NED [east, north, down] -> geodetic (degrees, metres MSL).
pub fn ned_to_geodetic(ned: [f64; 3], origin: &GeoOrigin) -> (f64, f64, f64) {
    (
        origin.latitude_deg + ned[1] / meters_per_deg_lat(),
        origin.longitude_deg + ned[0] / meters_per_deg_lon(origin.latitude_deg),
        origin.elevation_m - ned[2],
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn heading_wraps_into_range() {
        assert_eq!(normalize_heading_deg(0.0), 0.0);
        assert_eq!(normalize_heading_deg(359.9), 359.9);
        assert_eq!(normalize_heading_deg(360.0), 0.0);
        assert!((normalize_heading_deg(-12.0) - 348.0).abs() < 1e-12);
        assert!((normalize_heading_deg(722.5) - 2.5).abs() < 1e-12);
    }

    #[test]
    fn ned_round_trip() {
        let o = GeoOrigin { latitude_deg: 37.619806, longitude_deg: -122.374821, elevation_m: 3.9624 };
        let (lat, lon, alt) = ned_to_geodetic([1234.5, -987.6, -42.0], &o);
        let ned = geodetic_to_ned(lat, lon, alt, &o);
        assert!((ned[0] - 1234.5).abs() < 1e-6);
        assert!((ned[1] + 987.6).abs() < 1e-6);
        assert!((ned[2] + 42.0).abs() < 1e-9);
    }
}
