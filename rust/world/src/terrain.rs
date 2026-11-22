//! Deterministic terrain provider: a flat airport platform plus smooth,
//! procedural low hills outside a configurable radius.
//!
//! No wall clock, no RNG, no global state: elevation is a pure function of
//! (latitude, longitude) and the dataset's terrain configuration.

use std::f64::consts::PI;

use crate::geo::{geodetic_to_ned, GeoOrigin};
use crate::model::TerrainDatasetConfig;

#[derive(Copy, Clone, Debug, PartialEq)]
pub struct TerrainProvider {
    origin: GeoOrigin,
    config: TerrainDatasetConfig,
}

impl TerrainProvider {
    pub fn new(origin: GeoOrigin, config: TerrainDatasetConfig) -> Self {
        Self { origin, config }
    }

    pub fn config(&self) -> &TerrainDatasetConfig {
        &self.config
    }

    pub fn origin(&self) -> &GeoOrigin {
        &self.origin
    }

    /// Elevation (metres MSL) at a geodetic position.
    pub fn elevation_at(&self, latitude_deg: f64, longitude_deg: f64) -> f64 {
        let ned = geodetic_to_ned(latitude_deg, longitude_deg, self.origin.elevation_m, &self.origin);
        self.elevation_local(ned[0], ned[1])
    }

    /// Elevation (metres MSL) at a local NED east/north position.
    ///
    /// Inside `platform_radius_m` this is exactly the published field
    /// elevation. Outside, a C1 smoothstep ramps in a deterministic sum of
    /// sine/cosine waves, so the function and its first derivative are
    /// continuous at the platform boundary.
    pub fn elevation_local(&self, east_m: f64, north_m: f64) -> f64 {
        let r = east_m.hypot(north_m);
        let d = r - self.config.platform_radius_m;
        if d <= 0.0 {
            return self.origin.elevation_m;
        }
        let t = (d / self.config.blend_width_m.max(1.0)).clamp(0.0, 1.0);
        let blend = t * t * (3.0 - 2.0 * t); // smoothstep: C1 at both ends

        let k = 2.0 * PI / self.config.hill_wavelength_m.max(1.0);
        let s = self.config.seed as f64;
        let p1 = (s * 0.0001).sin() * 1.7;
        let p2 = (s * 0.00023).cos() * 2.3;
        let hills = self.config.hill_amplitude_m
            * (0.55 * (k * east_m + p1).sin() * (k * 0.80 * north_m + p2).cos()
               + 0.30 * (k * 0.43 * east_m - k * 0.31 * north_m + p2).sin()
               + 0.15 * (k * 0.19 * east_m + k * 0.27 * north_m - p1).cos());

        self.origin.elevation_m + blend * hills
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geo::ned_to_geodetic;

    fn provider() -> TerrainProvider {
        TerrainProvider::new(
            GeoOrigin { latitude_deg: 37.619806, longitude_deg: -122.374821, elevation_m: 3.9624 },
            TerrainDatasetConfig {
                platform_radius_m: 6000.0,
                blend_width_m: 1200.0,
                hill_amplitude_m: 55.0,
                hill_wavelength_m: 4200.0,
                seed: 20_240_115,
            },
        )
    }

    #[test]
    fn platform_is_flat_and_boundary_is_continuous() {
        let p = provider();
        for r in [0.0, 1000.0, 5999.9, 6000.0] {
            let (lat, lon, _) = ned_to_geodetic([r, 0.0, 0.0], p.origin());
            assert!((p.elevation_at(lat, lon) - 3.9624).abs() < 1e-9);
        }
        // Elevation and slope must be continuous across the platform edge.
        for bearing in [0.0_f64, 1.0, 2.0, 3.0, 4.0, 5.0] {
            let c = bearing.cos();
            let s = bearing.sin();
            let inside = p.elevation_local(5999.9 * c, 5999.9 * s);
            let edge = p.elevation_local(6000.0 * c, 6000.0 * s);
            let outside = p.elevation_local(6000.1 * c, 6000.1 * s);
            assert!((inside - edge).abs() < 1e-6, "inside/edge mismatch");
            assert!((outside - edge).abs() < 0.01, "edge/outside mismatch: {}", outside - edge);
        }
    }

    #[test]
    fn deterministic_and_bounded() {
        let p = provider();
        let a = p.elevation_local(9000.0, -4000.0);
        let b = p.elevation_local(9000.0, -4000.0);
        assert_eq!(a.to_bits(), b.to_bits());
        assert!(a.is_finite());
        assert!((a - 3.9624).abs() <= 55.0 + 1e-9);
    }
}
