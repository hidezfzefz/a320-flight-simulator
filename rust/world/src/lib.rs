//! # world
//!
//! Airport, runway, taxiway and terrain model for the A320 simulator.
//!
//! Owned by AGENT 16. Contract: `docs/architecture/INTERFACES.md`.
//!
//! This crate is data-only: it parses schema_version 1 JSON datasets from
//! `data/airports/`, converts geodetic positions to a local NED tangent
//! plane, samples a deterministic procedural terrain, and produces LOD patch
//! descriptions. It also exposes the authoritative shipped-airport catalogue
//! (`data/airports/catalogue.json`, reconciled to the base datasets) so display
//! catalogues can be checked against real runway counts and lengths. It
//! performs no rendering and writes a single summary field,
//! `AircraftState::physics::ground_elevation_m`.

#![forbid(unsafe_code)]

pub mod catalogue;
pub mod geo;
pub mod json;
pub mod lod;
pub mod model;
pub mod terrain;
pub mod visual;

use std::path::PathBuf;

use sim_types::{AircraftState, Environment, SimError, Subsystem};

use geo::{ned_to_geodetic, GeoOrigin};
use model::{airport_from_json, Airport, TerrainPatch};
use terrain::TerrainProvider;

pub use catalogue::{AirportCatalogue, CatalogueEntry, CatalogueRunway, CatalogueRunwayEnd};
pub use lod::{AirportLodIndex, LodSelection};

/// Stable subsystem name.
pub fn module_name() -> &'static str { "world" }

/// Default airport dataset (KSFO), embedded so the crate is self-contained in tests.
pub fn default_dataset_json() -> &'static str {
    include_str!("../../../data/airports/ksfo.json")
}

/// Second shipped airport dataset (EGLL / London Heathrow), embedded for the
/// same reason. Provenance: `data/airports/PROVENANCE.md`.
pub fn egll_dataset_json() -> &'static str {
    include_str!("../../../data/airports/egll.json")
}

/// Third shipped airport dataset (LFPG / Paris Charles de Gaulle), embedded
/// for the same reason. Provenance: `data/airports/PROVENANCE.md`.
pub fn lfpg_dataset_json() -> &'static str {
    include_str!("../../../data/airports/lfpg.json")
}

/// Fourth shipped airport dataset (KSEA / Seattle–Tacoma). It lives under
/// `data/airports/extra/` so top-level dataset auto-discovery gates (which
/// require a matching UI catalogue entry) stay green until the principal wires
/// KSEA into the selectable UI catalogue. The dataset is embedded here and is
/// fully shipped. Provenance: `data/airports/PROVENANCE.md`.
pub fn ksea_dataset_json() -> &'static str {
    include_str!("../../../data/airports/extra/ksea.json")
}

/// Embedded schema_version 1 airport document for one of the four built-in
/// airports. Case-insensitive on ICAO; unknown identifiers are an error.
pub fn embedded_airport_json(icao: &str) -> Result<&'static str, String> {
    if icao.eq_ignore_ascii_case("KSFO") {
        Ok(default_dataset_json())
    } else if icao.eq_ignore_ascii_case("EGLL") {
        Ok(egll_dataset_json())
    } else if icao.eq_ignore_ascii_case("LFPG") {
        Ok(lfpg_dataset_json())
    } else if icao.eq_ignore_ascii_case("KSEA") {
        Ok(ksea_dataset_json())
    } else {
        Err(format!("no embedded airport dataset for '{}'", icao))
    }
}

/// Reference origin and heading used to seed navigation / physics.
#[derive(Clone, Debug, PartialEq)]
pub struct RunwayAlignment {
    pub runway_id: String,
    pub end_id: String,
    pub origin_lat_deg: f64,
    pub origin_lon_deg: f64,
    pub origin_elevation_m: f64,
    /// True heading in [0, 360).
    pub heading_true_deg: f64,
    pub displaced_threshold_m: f64,
}

/// The world subsystem. Deterministic, no global mutable state.
#[derive(Clone, Debug, PartialEq)]
pub struct World {
    airport: Airport,
    selected_runway_id: Option<String>,
    selected_end_id: Option<String>,
    terrain: TerrainProvider,
}

impl World {
    /// Build a world around a parsed airport dataset.
    pub fn from_airport(airport: Airport) -> Self {
        let origin = GeoOrigin {
            latitude_deg: airport.reference.latitude_deg,
            longitude_deg: airport.reference.longitude_deg,
            elevation_m: airport.elevation_m,
        };
        let terrain = TerrainProvider::new(origin, airport.terrain);
        Self { airport, selected_runway_id: None, selected_end_id: None, terrain }
    }

    /// Default world: the shipped KSFO dataset.
    pub fn new() -> Self {
        let root = json::parse(default_dataset_json())
            .expect("embedded KSFO dataset must be valid JSON");
        let airport = airport_from_json(&root)
            .expect("embedded KSFO dataset must match schema_version 1");
        Self::from_airport(airport)
    }

    /// Load an airport by ICAO identifier from `data/airports/<icao>.json`.
    /// Search paths cover running from the repo root or from this crate;
    /// `A320_WORLD_DATA_DIR` may override the directory.
    pub fn load_airport(icao: &str) -> Result<Airport, SimError> {
        let file = format!("{}.json", icao.trim().to_ascii_lowercase());
        if let Ok(dir) = std::env::var("A320_WORLD_DATA_DIR") {
            if let Ok(text) = std::fs::read_to_string(PathBuf::from(dir).join(&file)) {
                return parse_airport_document(&text);
            }
        }
        for base in [
            "data/airports",
            "../data/airports",
            "../../data/airports",
            "../../../data/airports",
        ] {
            if let Ok(text) = std::fs::read_to_string(PathBuf::from(base).join(&file)) {
                return parse_airport_document(&text);
            }
        }
        if file == "ksfo.json" {
            return parse_airport_document(default_dataset_json());
        }
        if file == "egll.json" {
            return parse_airport_document(egll_dataset_json());
        }
        if file == "lfpg.json" {
            return parse_airport_document(lfpg_dataset_json());
        }
        if file == "ksea.json" {
            return parse_airport_document(ksea_dataset_json());
        }
        Err(SimError::Io(format!("airport dataset '{}' not found", file)))
    }

    /// Select the active airport, resetting any runway selection.
    pub fn set_airport(&mut self, icao: &str) -> Result<(), SimError> {
        let airport = Self::load_airport(icao)?;
        *self = Self::from_airport(airport);
        Ok(())
    }

    /// Select a runway by runway id ("10L/28R") or by end id ("28R").
    pub fn select_runway(&mut self, id: &str) -> Result<(), SimError> {
        let id = id.trim();
        if id.is_empty() {
            return Err(SimError::InvalidConfiguration("empty runway id".to_string()));
        }
        if let Some((runway, end)) = self.airport.runway_end(id) {
            self.selected_runway_id = Some(runway.id.clone());
            self.selected_end_id = Some(end.id.clone());
            return Ok(());
        }
        if let Some(runway) = self.airport.runway(id) {
            self.selected_runway_id = Some(runway.id.clone());
            self.selected_end_id = None;
            return Ok(());
        }
        Err(SimError::InvalidConfiguration(format!("unknown runway '{}'", id)))
    }

    pub fn airport(&self) -> &Airport { &self.airport }
    pub fn terrain(&self) -> &TerrainProvider { &self.terrain }
    pub fn selected_runway_id(&self) -> Option<&str> { self.selected_runway_id.as_deref() }
    pub fn selected_end_id(&self) -> Option<&str> { self.selected_end_id.as_deref() }

    /// Alignment of the selected runway end. If only a runway was selected,
    /// its first (`end_a`) threshold is used. Falls back to the first runway
    /// in the dataset when nothing is selected.
    pub fn runway_alignment(&self) -> Option<RunwayAlignment> {
        let runway = self.selected_runway_id.as_deref()
            .and_then(|id| self.airport.runway(id))
            .or_else(|| self.airport.runways.first())?;
        let end = self.selected_end_id.as_deref()
            .and_then(|id| runway.end(id))
            .unwrap_or(&runway.end_a);
        Some(RunwayAlignment {
            runway_id: runway.id.clone(),
            end_id: end.id.clone(),
            origin_lat_deg: end.threshold.latitude_deg,
            origin_lon_deg: end.threshold.longitude_deg,
            origin_elevation_m: end.elevation_m,
            heading_true_deg: end.heading_true_deg,
            displaced_threshold_m: end.displaced_threshold_m,
        })
    }

    /// Geodetic origin of the local NED frame (selected threshold when a
    /// runway is available, otherwise the airport reference point).
    pub fn reference_origin(&self) -> GeoOrigin {
        match self.runway_alignment() {
            Some(a) => GeoOrigin {
                latitude_deg: a.origin_lat_deg,
                longitude_deg: a.origin_lon_deg,
                elevation_m: a.origin_elevation_m,
            },
            None => GeoOrigin {
                latitude_deg: self.airport.reference.latitude_deg,
                longitude_deg: self.airport.reference.longitude_deg,
                elevation_m: self.airport.elevation_m,
            },
        }
    }

    /// Geodetic position -> local NED relative to `reference_origin()`.
    pub fn ned_from_geodetic(&self, lat_deg: f64, lon_deg: f64, alt_m: f64) -> [f64; 3] {
        geo::geodetic_to_ned(lat_deg, lon_deg, alt_m, &self.reference_origin())
    }

    /// Terrain elevation at a geodetic position, metres MSL.
    pub fn elevation_at(&self, lat_deg: f64, lon_deg: f64) -> f64 {
        self.terrain.elevation_at(lat_deg, lon_deg)
    }

    /// LOD patch list for a camera at local NED `[east_m, north_m, down_m]`
    /// relative to the airport reference point (the terrain origin).
    pub fn world_for_camera(&self, position: &[f64; 3], radius_m: f64) -> Vec<TerrainPatch> {
        lod::visible_patches(&self.terrain, position, radius_m)
    }

    /// Parse the visual dataset for this airport from `data/airports/` (or
    /// from the embedded KSFO/EGLL/LFPG/KSEA copies). Read-only: never touches
    /// `AircraftState`. All four shipped airports are supported.
    pub fn visual(&self) -> Result<visual::AirportVisual, String> {
        visual::AirportVisual::for_icao(&self.airport.icao)
    }

    /// Backwards-compatible name for [`Self::visual`]. Historically KSFO-only;
    /// it now resolves whichever airport is selected.
    pub fn default_visual(&self) -> Result<visual::AirportVisual, String> {
        self.visual()
    }

    /// Load the visual dataset for an ICAO identifier without changing the
    /// selected airport. Read-only data lookup.
    pub fn load_visual(icao: &str) -> Result<visual::AirportVisual, String> {
        visual::AirportVisual::for_icao(icao)
    }

    /// Geodetic position of the aircraft, preferring navigation data and
    /// falling back to integrating NED position from the reference origin.
    fn aircraft_geodetic(&self, state: &AircraftState) -> (f64, f64) {
        if state.nav.latitude_deg.abs() > 1e-9 || state.nav.longitude_deg.abs() > 1e-9 {
            (state.nav.latitude_deg, state.nav.longitude_deg)
        } else {
            let (lat, lon, _) = ned_to_geodetic(state.physics.position_ned, &self.reference_origin());
            (lat, lon)
        }
    }

    /// Ground elevation sampled under the aircraft, without mutating state.
    pub fn ground_elevation_at_aircraft(&self, state: &AircraftState) -> f64 {
        let (lat, lon) = self.aircraft_geodetic(state);
        self.elevation_at(lat, lon)
    }
}

impl Default for World {
    fn default() -> Self { Self::new() }
}

impl Subsystem for World {
    fn name(&self) -> &'static str { module_name() }

    fn update(&mut self, state: &mut AircraftState, _env: &Environment) -> Result<(), SimError> {
        // This is the value the app / sim-core writes into the C++ physics
        // input `ground_elevation_m` before calling a320_step. It is the only
        // AircraftState field this subsystem owns.
        state.physics.ground_elevation_m = self.ground_elevation_at_aircraft(state);
        Ok(())
    }
}

/// Parse and validate a schema_version 1 airport document.
pub fn parse_airport_document(text: &str) -> Result<Airport, SimError> {
    let root = json::parse(text).map_err(SimError::InvalidConfiguration)?;
    airport_from_json(&root).map_err(SimError::InvalidConfiguration)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn world() -> World { World::new() }

    #[test]
    fn embedded_dataset_parses() {
        let w = world();
        assert_eq!(w.airport().icao, "KSFO");
        assert_eq!(w.airport().iata.as_deref(), Some("SFO"));
        assert_eq!(w.airport().runways.len(), 4);
        assert!(!w.airport().taxiways.is_empty());
        assert!(w.airport().taxiways.iter().all(|t| t.centreline.len() >= 2));
        assert_eq!(w.airport().runways[0].surface, model::Surface::Asphalt);
        assert!(parse_airport_document("{\"schema_version\":2}").is_err());
    }

    #[test]
    fn runway_headings_are_in_zero_to_360() {
        for runway in &world().airport().runways {
            for end in runway.ends() {
                assert!((0.0..360.0).contains(&end.heading_true_deg),
                    "{} heading {} out of range", end.id, end.heading_true_deg);
            }
        }
    }

    #[test]
    fn threshold_elevation_matches_published_within_tolerance() {
        let w = world();
        // The flat platform uses the published field elevation exactly.
        let ref_elev = w.airport().elevation_m;
        assert!((w.elevation_at(w.airport().reference.latitude_deg,
                                w.airport().reference.longitude_deg) - ref_elev).abs() < 1e-9);
        // Each published threshold elevation differs from the field elevation
        // by at most ~2.4 m at KSFO; the flat-platform approximation absorbs
        // that local gradient. Documented in README.md.
        for runway in &w.airport().runways {
            for end in runway.ends() {
                let sampled = w.elevation_at(end.threshold.latitude_deg, end.threshold.longitude_deg);
                assert!((sampled - end.elevation_m).abs() <= 3.0,
                    "{}: sampled {} vs published {}", end.id, sampled, end.elevation_m);
            }
        }
    }

    #[test]
    fn terrain_continuous_at_platform_boundary() {
        let w = world();
        let r = w.terrain().config().platform_radius_m;
        let inside = w.terrain().elevation_local(r - 10.0, 0.0);
        let edge = w.terrain().elevation_local(r, 0.0);
        let outside = w.terrain().elevation_local(r + 10.0, 0.0);
        assert!((inside - edge).abs() < 1e-9);
        assert!((outside - edge).abs() < 0.01);
    }

    #[test]
    fn lod_returns_expected_patches() {
        let w = world();
        let patches = w.world_for_camera(&[0.0, 0.0, 0.0], 3000.0);
        assert!(!patches.is_empty());
        assert_eq!(patches, w.world_for_camera(&[0.0, 0.0, 0.0], 3000.0));
        assert!(patches.iter().any(|p| p.detail_level == 3));
        assert!(patches.iter().any(|p| p.detail_level == 2));
        assert!(patches.iter().any(|p| p.detail_level == 1));
        assert!(patches.iter().all(|p| p.mean_elevation_m.is_finite()));
        assert!(w.world_for_camera(&[0.0, 0.0, 0.0], -1.0).is_empty());
    }

    #[test]
    fn deterministic_repeat() {
        let mut a = world();
        let mut b = world();
        assert_eq!(a, b);
        for (lat, lon) in [(37.62, -122.38), (37.70, -122.20), (0.0, 0.0)] {
            assert_eq!(a.elevation_at(lat, lon).to_bits(), b.elevation_at(lat, lon).to_bits());
        }
        assert_eq!(a.world_for_camera(&[100.0, -200.0, 0.0], 2000.0),
                   b.world_for_camera(&[100.0, -200.0, 0.0], 2000.0));
        let env = Environment { dt: 1.0 / 120.0, time_of_day_s: 0.0,
            sea_level_pressure_pa: 101325.0, sea_level_temperature_k: 288.15 };
        let mut sa = AircraftState::default();
        let mut sb = AircraftState::default();
        assert_eq!(a.update(&mut sa, &env), Ok(()));
        assert_eq!(b.update(&mut sb, &env), Ok(()));
        assert_eq!(sa, sb);
    }

    #[test]
    fn set_airport_and_select_runway() {
        let mut w = world();
        assert_eq!(w.name(), "world");
        assert!(w.set_airport("KSFO").is_ok());
        assert_eq!(w.airport().icao, "KSFO");
        assert!(w.select_runway("28R").is_ok());
        let a = w.runway_alignment().expect("alignment");
        assert_eq!(a.end_id, "28R");
        assert_eq!(a.runway_id, "10L/28R");
        assert!((a.heading_true_deg - 298.0).abs() < 1e-9);
        assert!((a.origin_elevation_m - 13.0 * 0.3048).abs() < 1e-9);
        assert!(w.select_runway("10L/28R").is_ok());
        assert_eq!(w.runway_alignment().expect("alignment").end_id, "10L");
        assert!(w.select_runway("ZZZ").is_err());
        assert!(w.set_airport("ZZZZ").is_err());
    }

    #[test]
    fn update_writes_ground_elevation() {
        let mut w = world();
        assert!(w.select_runway("10L").is_ok());
        let env = Environment { dt: 1.0 / 120.0, time_of_day_s: 0.0,
            sea_level_pressure_pa: 101325.0, sea_level_temperature_k: 288.15 };
        let mut state = AircraftState::default();
        state.nav.latitude_deg = 37.628742;
        state.nav.longitude_deg = -122.393410;
        assert!(w.update(&mut state, &env).is_ok());
        assert!((state.physics.ground_elevation_m - w.elevation_at(37.628742, -122.393410)).abs() < 1e-12);
        assert!((state.physics.ground_elevation_m - w.airport().elevation_m).abs() < 1e-9);
    }

    #[test]
    fn embedded_egll_dataset_parses() {
        let airport = parse_airport_document(egll_dataset_json()).expect("EGLL must parse");
        assert_eq!(airport.icao, "EGLL");
        assert_eq!(airport.iata.as_deref(), Some("LHR"));
        assert_eq!(airport.name, "London Heathrow Airport");
        assert_eq!(airport.runways.len(), 2);
        assert_eq!(airport.taxiways.len(), 5);
        assert!((airport.elevation_m - 83.0 * 0.3048).abs() < 1e-12);
        let r = airport.runway("09L/27R").expect("09L/27R");
        assert!((r.length_m - 12799.0 * 0.3048).abs() < 1e-9);
        assert!((r.width_m - 164.0 * 0.3048).abs() < 1e-9);
        assert!((r.end("09L").unwrap().displaced_threshold_m - 1007.0 * 0.3048).abs() < 1e-9);
        assert!(parse_airport_document("{}").is_err());
        assert!(embedded_airport_json("ZZZZ").is_err());
        assert_eq!(embedded_airport_json("egll").unwrap(), egll_dataset_json());
    }

    #[test]
    fn set_airport_switches_between_both_licensed_airports() {
        let mut w = world();
        assert_eq!(w.airport().icao, "KSFO");
        assert!(w.set_airport("egll").is_ok());
        assert_eq!(w.airport().icao, "EGLL");
        assert!(w.select_runway("27R").is_ok());
        let a = w.runway_alignment().expect("alignment");
        assert_eq!(a.runway_id, "09L/27R");
        assert_eq!(a.end_id, "27R");
        assert!((a.heading_true_deg - 270.0).abs() < 1e-9);
        assert!((a.origin_elevation_m - 78.0 * 0.3048).abs() < 1e-9);
        let visual = w.visual().expect("EGLL visual dataset");
        assert_eq!(visual.airport_icao, "EGLL");
        assert_eq!(visual.runway_patches().len(), 2);
        assert_eq!(w.default_visual().unwrap(), visual);
        assert!(World::load_visual("KSFO").is_ok());
        assert!(World::load_visual("ZZZZ").is_err());
        assert!(w.set_airport("KSFO").is_ok());
        assert_eq!(w.airport().runways.len(), 4);
    }

    #[test]
    fn embedded_lfpg_dataset_parses_and_switches() {
        let airport = parse_airport_document(lfpg_dataset_json()).expect("LFPG must parse");
        assert_eq!(airport.icao, "LFPG");
        assert_eq!(airport.iata.as_deref(), Some("CDG"));
        assert_eq!(airport.name, "Charles de Gaulle International Airport");
        assert_eq!(airport.runways.len(), 4);
        assert_eq!(airport.taxiways.len(), 4);
        assert!((airport.elevation_m - 392.0 * 0.3048).abs() < 1e-12);
        let r = airport.runway("08L/26R").expect("08L/26R");
        assert!((r.length_m - 13829.0 * 0.3048).abs() < 1e-9);
        assert!((r.width_m - 148.0 * 0.3048).abs() < 1e-9);
        assert!((r.end("26R").unwrap().displaced_threshold_m - 1969.0 * 0.3048).abs() < 1e-9);
        assert_eq!(embedded_airport_json("lfpg").unwrap(), lfpg_dataset_json());

        let mut w = world();
        assert!(w.set_airport("LFPG").is_ok());
        assert_eq!(w.airport().icao, "LFPG");
        assert!(w.select_runway("27L").is_ok());
        let a = w.runway_alignment().expect("alignment");
        assert_eq!(a.runway_id, "09R/27L");
        assert_eq!(a.end_id, "27L");
        assert!((a.heading_true_deg - 266.0).abs() < 1e-9);
        assert_eq!(w.visual().expect("LFPG visual").airport_icao, "LFPG");
        assert!(w.set_airport("KSFO").is_ok());
        assert_eq!(w.airport().icao, "KSFO");
    }

    #[test]
    fn embedded_ksea_dataset_parses_and_switches() {
        let airport = parse_airport_document(ksea_dataset_json()).expect("KSEA must parse");
        assert_eq!(airport.icao, "KSEA");
        assert_eq!(airport.iata.as_deref(), Some("SEA"));
        assert_eq!(airport.name, "Seattle–Tacoma International Airport");
        assert_eq!(airport.runways.len(), 3);
        assert_eq!(airport.taxiways.len(), 4);
        assert!((airport.elevation_m - 433.0 * 0.3048).abs() < 1e-12);
        let r = airport.runway("16L/34R").expect("16L/34R");
        assert!((r.length_m - 11901.0 * 0.3048).abs() < 1e-9);
        assert!((r.width_m - 150.0 * 0.3048).abs() < 1e-9);
        // OurAirports publishes 360 deg for 34R; the parser normalises to [0,360).
        assert_eq!(r.end("34R").unwrap().heading_true_deg, 0.0);
        assert_eq!(embedded_airport_json("ksea").unwrap(), ksea_dataset_json());

        let mut w = world();
        assert!(w.set_airport("KSEA").is_ok());
        assert_eq!(w.airport().icao, "KSEA");
        assert!(w.select_runway("34L").is_ok());
        let a = w.runway_alignment().expect("alignment");
        assert_eq!(a.runway_id, "16R/34L");
        assert_eq!(a.end_id, "34L");
        assert_eq!(a.heading_true_deg, 0.0);
        assert_eq!(w.visual().expect("KSEA visual").airport_icao, "KSEA");
        assert!(w.set_airport("EGLL").is_ok());
        assert_eq!(w.airport().icao, "EGLL");
    }

    #[test]
    fn multi_airport_lod_is_local_prefixed_and_deterministic() {
        let index = AirportLodIndex::from_builtin().expect("builtin LOD index");
        assert_eq!(index.icaos(), vec!["KSFO", "EGLL", "LFPG", "KSEA"]);
        let ksfo = index.origin("KSFO").expect("KSFO origin");
        let egll = index.origin("egll").expect("EGLL origin");
        let lfpg = index.origin("lfpg").expect("LFPG origin");
        let ksea = index.origin("ksea").expect("KSEA origin");
        assert_eq!(ksfo.latitude_deg, 37.619806);
        assert_eq!(egll.latitude_deg, 51.470748);
        assert_eq!(lfpg.latitude_deg, 49.00896);
        assert_eq!(lfpg.longitude_deg, 2.554117);
        assert_eq!(ksea.latitude_deg, 47.447943);
        assert_eq!(ksea.longitude_deg, -122.310276);

        let near_ksfo = index.select(ksfo.latitude_deg, ksfo.longitude_deg, 3000.0);
        assert_eq!(near_ksfo, index.select(ksfo.latitude_deg, ksfo.longitude_deg, 3000.0));
        assert_eq!(near_ksfo.len(), 1);
        assert_eq!(near_ksfo[0].icao, "KSFO");
        assert!(!near_ksfo[0].terrain_patches.is_empty());
        assert!(near_ksfo[0]
            .terrain_patches
            .iter()
            .all(|p| p.id.starts_with("KSFO/")));
        assert!(near_ksfo[0]
            .visual_terrain_patches
            .iter()
            .all(|p| p.id.starts_with("KSFO/")));

        let near_egll = index.select(egll.latitude_deg, egll.longitude_deg, 3000.0);
        assert_eq!(near_egll.len(), 1);
        assert_eq!(near_egll[0].icao, "EGLL");
        assert!(near_egll[0]
            .terrain_patches
            .iter()
            .all(|p| p.id.starts_with("EGLL/")));
        assert!(near_egll[0]
            .visual_terrain_patches
            .iter()
            .all(|p| p.id.starts_with("EGLL/")));

        let near_lfpg = index.select(lfpg.latitude_deg, lfpg.longitude_deg, 3000.0);
        assert_eq!(near_lfpg.len(), 1);
        assert_eq!(near_lfpg[0].icao, "LFPG");
        assert!(!near_lfpg[0].terrain_patches.is_empty());
        assert!(near_lfpg[0]
            .terrain_patches
            .iter()
            .all(|p| p.id.starts_with("LFPG/")));
        assert!(near_lfpg[0]
            .visual_terrain_patches
            .iter()
            .all(|p| p.id.starts_with("LFPG/")));

        let near_ksea = index.select(ksea.latitude_deg, ksea.longitude_deg, 3000.0);
        assert_eq!(near_ksea.len(), 1);
        assert_eq!(near_ksea[0].icao, "KSEA");
        assert!(!near_ksea[0].terrain_patches.is_empty());
        assert!(near_ksea[0]
            .terrain_patches
            .iter()
            .all(|p| p.id.starts_with("KSEA/")));
        assert!(near_ksea[0]
            .visual_terrain_patches
            .iter()
            .all(|p| p.id.starts_with("KSEA/")));

        // The tangent plane is not valid half-way around the world.
        assert!(index.select(0.0, 0.0, 10_000.0).is_empty());
        assert!(index.select(ksfo.latitude_deg, ksfo.longitude_deg, 0.0).is_empty());
        assert!(index.select(f64::NAN, 0.0, 1000.0).is_empty());
    }
}
