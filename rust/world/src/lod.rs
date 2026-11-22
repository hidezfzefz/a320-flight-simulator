//! Level-of-detail patch selection (data only, no rendering).
//!
//! Patches are laid out on world-anchored grids (origin = airport reference)
//! in three concentric bands. Coarser cells are used farther from the camera,
//! so the returned list is stable as the camera moves within a band.

use std::f64::consts::SQRT_2;

use crate::model::TerrainPatch;
use crate::terrain::TerrainProvider;

/// (inner radius, outer radius, cell size, detail level). Ordered near -> far.
const LOD_BANDS: &[(f64, f64, f64, u8)] = &[
    (0.0, 500.0, 250.0, 3),
    (500.0, 2000.0, 500.0, 2),
    (2000.0, f64::INFINITY, 2000.0, 1),
];

/// Guard against pathological radii producing an unbounded patch list.
const MAX_CELLS_PER_AXIS: i64 = 32;

/// Select visible terrain patches for a camera at local NED
/// `[east_m, north_m, down_m]` with a visibility radius in metres.
pub fn visible_patches(
    terrain: &TerrainProvider,
    position_ned: &[f64; 3],
    radius_m: f64,
) -> Vec<TerrainPatch> {
    if !radius_m.is_finite() || radius_m <= 0.0 || position_ned.len() < 2 {
        return Vec::new();
    }
    let cam_e = position_ned[0];
    let cam_n = position_ned[1];
    let mut patches = Vec::new();

    for &(inner, outer, cell, level) in LOD_BANDS {
        let outer_eff = if outer.is_infinite() { radius_m + cell } else { outer.min(radius_m + cell) };
        let reach = outer_eff + cell;
        let mut i_min = ((cam_e - reach) / cell).floor() as i64;
        let mut i_max = ((cam_e + reach) / cell).floor() as i64;
        let mut j_min = ((cam_n - reach) / cell).floor() as i64;
        let mut j_max = ((cam_n + reach) / cell).floor() as i64;

        if i_max - i_min + 1 > MAX_CELLS_PER_AXIS {
            let centre = (cam_e / cell).floor() as i64;
            i_min = centre - MAX_CELLS_PER_AXIS / 2;
            i_max = centre + MAX_CELLS_PER_AXIS / 2;
        }
        if j_max - j_min + 1 > MAX_CELLS_PER_AXIS {
            let centre = (cam_n / cell).floor() as i64;
            j_min = centre - MAX_CELLS_PER_AXIS / 2;
            j_max = centre + MAX_CELLS_PER_AXIS / 2;
        }

        let half_diag = cell * 0.5 * SQRT_2;
        for i in i_min..=i_max {
            for j in j_min..=j_max {
                let east = (i as f64 + 0.5) * cell;
                let north = (j as f64 + 0.5) * cell;
                let d = (east - cam_e).hypot(north - cam_n);

                // Fully outside the camera sphere, or fully inside this band's
                // inner radius, or fully beyond a finite outer radius.
                if d - half_diag > radius_m { continue; }
                if d + half_diag <= inner { continue; }
                if outer.is_finite() && d - half_diag >= outer { continue; }

                patches.push(TerrainPatch {
                    id: format!("L{}_i{}_j{}", level, i, j),
                    center_east_m: east,
                    center_north_m: north,
                    half_size_m: cell * 0.5,
                    mean_elevation_m: terrain.elevation_local(east, north),
                    detail_level: level,
                });
            }
        }
    }

    patches.sort_by(|a, b| {
        a.detail_level.cmp(&b.detail_level)
            .then(a.center_north_m.partial_cmp(&b.center_north_m).unwrap_or(std::cmp::Ordering::Equal))
            .then(a.center_east_m.partial_cmp(&b.center_east_m).unwrap_or(std::cmp::Ordering::Equal))
    });
    patches
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geo::GeoOrigin;
    use crate::model::TerrainDatasetConfig;

    fn terrain() -> TerrainProvider {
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
    fn returns_banded_patches_and_is_deterministic() {
        let t = terrain();
        let a = visible_patches(&t, &[0.0, 0.0, 0.0], 3000.0);
        let b = visible_patches(&t, &[0.0, 0.0, 0.0], 3000.0);
        assert_eq!(a, b);
        assert!(!a.is_empty());
        assert!(a.iter().any(|p| p.detail_level == 3));
        assert!(a.iter().any(|p| p.detail_level == 2));
        assert!(a.iter().any(|p| p.detail_level == 1));
        for p in &a {
            let d = p.center_east_m.hypot(p.center_north_m);
            assert!(d <= 3000.0 + p.half_size_m * SQRT_2 + 1e-9, "patch outside radius");
        }
        assert!(visible_patches(&t, &[0.0, 0.0, 0.0], 0.0).is_empty());
    }
}
