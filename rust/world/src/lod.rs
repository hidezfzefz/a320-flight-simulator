//! Level-of-detail patch selection (data only, no rendering).
//!
//! Patches are laid out on world-anchored grids (origin = airport reference)
//! in three concentric bands. Coarser cells are used farther from the camera,
//! so the returned list is stable as the camera moves within a band.
//!
//! [`visible_patches`] is the original single-airport helper. [`AirportLodIndex`]
//! extends LOD selection to several airports: each airport keeps its own
//! geodetic reference and local tangent plane, and only airports near the
//! camera are considered. Patch identifiers are prefixed with the ICAO code so
//! selections from multiple airports can be merged without collisions.

use std::f64::consts::{PI, SQRT_2};

use crate::geo::{geodetic_to_ned, GeoOrigin, EARTH_RADIUS_M};
use crate::model::{Airport, TerrainPatch};
use crate::terrain::TerrainProvider;
use crate::visual::{AirportVisual, VisualTerrainPatch};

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

/// Maximum camera-to-airport separation for which local LOD is considered,
/// metres. The flat-earth tangent plane is only documented near an airport
/// (see `crate::geo`); this guard prevents using it across continents.
pub const MAX_LOCAL_LOD_RANGE_M: f64 = 100_000.0;

/// Great-circle distance between two geodetic positions, metres. Used only to
/// decide whether an airport is local to the camera; LOD geometry itself still
/// uses the local tangent plane.
fn great_circle_distance_m(lat_a_deg: f64, lon_a_deg: f64, lat_b_deg: f64, lon_b_deg: f64) -> f64 {
    let d_lat = (lat_b_deg - lat_a_deg) * PI / 180.0;
    let d_lon = (lon_b_deg - lon_a_deg) * PI / 180.0;
    let a = (d_lat * 0.5).sin().powi(2)
        + (lat_a_deg * PI / 180.0).cos()
            * (lat_b_deg * PI / 180.0).cos()
            * (d_lon * 0.5).sin().powi(2);
    2.0 * EARTH_RADIUS_M * a.sqrt().clamp(0.0, 1.0).asin()
}

/// One airport's LOD entry: its own reference frame, terrain provider and
/// optional visual terrain tiles.
#[derive(Clone, Debug, PartialEq)]
struct AirportLodEntry {
    icao: String,
    origin: GeoOrigin,
    terrain: TerrainProvider,
    visual: Option<AirportVisual>,
}

/// LOD patches for one airport near a camera. Patch coordinates are local NED
/// metres relative to `origin`; patch ids are prefixed with `icao` so that
/// selections from different airports can be concatenated safely.
#[derive(Clone, Debug, PartialEq)]
pub struct LodSelection {
    pub icao: String,
    pub origin: GeoOrigin,
    pub terrain_patches: Vec<TerrainPatch>,
    pub visual_terrain_patches: Vec<VisualTerrainPatch>,
}

/// Registry of airports for multi-airport LOD queries. Deterministic, data
/// only, and independent of `AircraftState`.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct AirportLodIndex {
    entries: Vec<AirportLodEntry>,
}

impl AirportLodIndex {
    pub fn new() -> Self {
        Self::default()
    }

    /// Build an index containing the four shipped airports (KSFO, EGLL, LFPG
    /// and KSEA) with their embedded base and visual datasets.
    pub fn from_builtin() -> Result<Self, String> {
        let mut index = Self::new();
        for icao in ["KSFO", "EGLL", "LFPG", "KSEA"] {
            let text = crate::embedded_airport_json(icao)?;
            let airport = crate::parse_airport_document(text).map_err(|e| format!("{e:?}"))?;
            let visual = AirportVisual::for_icao(icao)?;
            index.with_airport(&airport, Some(visual));
        }
        Ok(index)
    }

    /// Add or replace an airport (matching is case-insensitive on ICAO).
    pub fn with_airport(&mut self, airport: &Airport, visual: Option<AirportVisual>) -> &mut Self {
        let origin = GeoOrigin {
            latitude_deg: airport.reference.latitude_deg,
            longitude_deg: airport.reference.longitude_deg,
            elevation_m: airport.elevation_m,
        };
        let entry = AirportLodEntry {
            icao: airport.icao.to_ascii_uppercase(),
            origin,
            terrain: TerrainProvider::new(origin, airport.terrain),
            visual,
        };
        if let Some(existing) = self
            .entries
            .iter_mut()
            .find(|e| e.icao.eq_ignore_ascii_case(&entry.icao))
        {
            *existing = entry;
        } else {
            self.entries.push(entry);
        }
        self
    }

    /// ICAO identifiers in insertion order.
    pub fn icaos(&self) -> Vec<&str> {
        self.entries.iter().map(|e| e.icao.as_str()).collect()
    }

    /// Geodetic reference of one airport, if present.
    pub fn origin(&self, icao: &str) -> Option<GeoOrigin> {
        self.entries
            .iter()
            .find(|e| e.icao.eq_ignore_ascii_case(icao))
            .map(|e| e.origin)
    }

    /// Select terrain and visual-terrain patches near a geodetic camera.
    ///
    /// Airports farther than [`MAX_LOCAL_LOD_RANGE_M`] are skipped: this is a
    /// local LOD query, not a global scenery streamer. Within an airport,
    /// coordinates use that airport's own NED frame (see `LodSelection::origin`).
    /// Non-finite inputs or a non-positive radius produce an empty list.
    pub fn select(&self, latitude_deg: f64, longitude_deg: f64, radius_m: f64) -> Vec<LodSelection> {
        if !latitude_deg.is_finite()
            || !longitude_deg.is_finite()
            || !radius_m.is_finite()
            || radius_m <= 0.0
        {
            return Vec::new();
        }
        let mut out = Vec::new();
        for entry in &self.entries {
            let distance = great_circle_distance_m(
                latitude_deg,
                longitude_deg,
                entry.origin.latitude_deg,
                entry.origin.longitude_deg,
            );
            if !distance.is_finite() || distance > MAX_LOCAL_LOD_RANGE_M {
                continue;
            }
            let camera_ned = geodetic_to_ned(
                latitude_deg,
                longitude_deg,
                entry.origin.elevation_m,
                &entry.origin,
            );
            let terrain_patches = visible_patches(&entry.terrain, &camera_ned, radius_m)
                .into_iter()
                .map(|mut patch| {
                    patch.id = format!("{}/{}", entry.icao, patch.id);
                    patch
                })
                .collect();
            let visual_terrain_patches = entry
                .visual
                .as_ref()
                .map(|visual| {
                    visual
                        .visible_terrain_patches(&[camera_ned[0], camera_ned[1]], radius_m)
                        .into_iter()
                        .map(|mut patch| {
                            patch.id = format!("{}/{}", entry.icao, patch.id);
                            patch
                        })
                        .collect()
                })
                .unwrap_or_default();
            out.push(LodSelection {
                icao: entry.icao.clone(),
                origin: entry.origin,
                terrain_patches,
                visual_terrain_patches,
            });
        }
        out
    }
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

    #[test]
    fn nearby_airports_are_both_returned_with_unique_ids() {
        let mut index = AirportLodIndex::new();
        let a = crate::parse_airport_document(crate::default_dataset_json()).unwrap();
        let mut b = a.clone();
        b.icao = "KABC".to_owned();
        b.reference.latitude_deg += 0.02; // ~2.2 km north of KSFO
        index.with_airport(&a, None).with_airport(&b, None);
        assert_eq!(index.icaos(), vec!["KSFO", "KABC"]);

        let selections = index.select(a.reference.latitude_deg, a.reference.longitude_deg, 5_000.0);
        assert_eq!(selections.len(), 2);
        assert_eq!(selections[0].icao, "KSFO");
        assert_eq!(selections[1].icao, "KABC");
        let mut ids: Vec<String> = selections
            .iter()
            .flat_map(|s| s.terrain_patches.iter().map(|p| p.id.clone()))
            .collect();
        assert!(!ids.is_empty());
        assert!(ids.iter().any(|id| id.starts_with("KSFO/")));
        assert!(ids.iter().any(|id| id.starts_with("KABC/")));
        ids.sort();
        ids.dedup();
        let total: usize = selections.iter().map(|s| s.terrain_patches.len()).sum();
        assert_eq!(ids.len(), total, "patch ids must be unique across airports");
    }

    #[test]
    fn great_circle_guard_rejects_intercontinental_queries() {
        let ksfo = GeoOrigin { latitude_deg: 37.619806, longitude_deg: -122.374821, elevation_m: 0.0 };
        let egll = GeoOrigin { latitude_deg: 51.470748, longitude_deg: -0.459909, elevation_m: 0.0 };
        let distance = great_circle_distance_m(
            ksfo.latitude_deg, ksfo.longitude_deg, egll.latitude_deg, egll.longitude_deg);
        assert!(distance > 8_000_000.0 && distance < 10_000_000.0, "distance = {distance}");
        assert!(distance > MAX_LOCAL_LOD_RANGE_M);
    }
}
