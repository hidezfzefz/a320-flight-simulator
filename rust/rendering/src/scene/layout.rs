//! Typed, local-frame scene inputs parsed from the shipped JSON datasets.
//!
//! Coordinates are converted from geodetic degrees to the scene frame
//! `[east_m, north_m, up_m]` relative to the airport reference point. The
//! conversion is the same flat-earth tangent-plane approximation used by
//! `world::geo` (duplicate because this crate may not add a dependency from
//! this role — see `scene/README.md`). It is accurate to ~0.01 % at 10 km and
//! is NOT survey-grade; do not use it for navigation.
//!
//! Confidence labels follow INTERFACES.md §7:
//! - KSFO reference point, runway thresholds, lengths and widths: **verified**
//!   transcriptions of the public OurAirports rows (see `data/airports/PROVENANCE.md`).
//! - Taxiway centrelines: **estimated/derived** in the source dataset.
//! - Terrain and the fallback building/apron geometry: **placeholder**.

use std::f64::consts::PI;

use super::json::{parse, Json};
use super::SceneError;

/// Mean Earth radius (m), same constant as `world::geo::EARTH_RADIUS_M`.
pub const EARTH_RADIUS_M: f64 = 6_371_008.8;
const D2R: f64 = PI / 180.0;

/// Local tangent-plane origin in geodetic coordinates.
#[derive(Copy, Clone, Debug, Default, PartialEq)]
pub struct GeoOrigin {
    pub latitude_deg: f64,
    pub longitude_deg: f64,
    pub elevation_m: f64,
}

/// Geodetic -> scene frame `[east_m, north_m, up_m]`.
pub fn geodetic_to_scene(lat_deg: f64, lon_deg: f64, altitude_m: f64, origin: &GeoOrigin) -> [f64; 3] {
    let m_per_lat = PI * EARTH_RADIUS_M / 180.0;
    let m_per_lon = m_per_lat * (origin.latitude_deg * D2R).cos();
    [
        (lon_deg - origin.longitude_deg) * m_per_lon,
        (lat_deg - origin.latitude_deg) * m_per_lat,
        altitude_m - origin.elevation_m,
    ]
}

/// One threshold, with its position already converted to the scene frame.
#[derive(Clone, Debug, PartialEq)]
pub struct RunwayEndData {
    pub id: String,
    pub position: [f64; 3],
    pub elevation_m: f64,
    pub heading_true_deg: f64,
    pub displaced_threshold_m: f64,
}

#[derive(Clone, Debug, PartialEq)]
pub struct RunwayData {
    pub id: String,
    pub end_a: RunwayEndData,
    pub end_b: RunwayEndData,
    pub length_m: f64,
    pub width_m: f64,
    pub surface: String,
    pub lighted: bool,
    pub closed: bool,
}

#[derive(Clone, Debug, PartialEq)]
pub struct TaxiwayData {
    pub id: String,
    pub name: String,
    pub width_m: f64,
    pub centreline: Vec<[f64; 3]>,
}

/// Deterministic terrain knobs (identical role to `world::TerrainDatasetConfig`).
#[derive(Copy, Clone, Debug, PartialEq)]
pub struct TerrainConfig {
    pub platform_radius_m: f64,
    pub blend_width_m: f64,
    pub hill_amplitude_m: f64,
    pub hill_wavelength_m: f64,
    pub seed: u64,
}

/// Terrain elevation in metres **relative to the airport elevation**.
///
/// Mirrors `world::terrain::TerrainProvider::elevation_local` so the mesh and
/// the physics ground reference agree (flat platform + C1 smoothstep hills).
pub fn terrain_height(east_m: f64, north_m: f64, cfg: &TerrainConfig) -> f64 {
    let r = east_m.hypot(north_m);
    let d = r - cfg.platform_radius_m;
    if d <= 0.0 { return 0.0; }
    let t = (d / cfg.blend_width_m.max(1.0)).clamp(0.0, 1.0);
    let blend = t * t * (3.0 - 2.0 * t);
    let k = 2.0 * PI / cfg.hill_wavelength_m.max(1.0);
    let s = cfg.seed as f64;
    let p1 = (s * 0.0001).sin() * 1.7;
    let p2 = (s * 0.00023).cos() * 2.3;
    blend * cfg.hill_amplitude_m
        * (0.55 * (k * east_m + p1).sin() * (k * 0.80 * north_m + p2).cos()
           + 0.30 * (k * 0.43 * east_m - k * 0.31 * north_m + p2).sin()
           + 0.15 * (k * 0.19 * east_m + k * 0.27 * north_m - p1).cos())
}

/// Everything the scene builder needs from a schema_version 1 airport file.
#[derive(Clone, Debug, PartialEq)]
pub struct AirportData {
    pub icao: String,
    pub name: String,
    pub reference: GeoOrigin,
    pub runways: Vec<RunwayData>,
    pub taxiways: Vec<TaxiwayData>,
    pub terrain: TerrainConfig,
}

/// A building footprint (placeholder unless supplied by the visual dataset).
#[derive(Clone, Debug, PartialEq)]
pub struct BuildingData {
    pub id: String,
    /// Centroid in scene coordinates `[E,N,U]`, U = ground height.
    pub center: [f64; 3],
    /// `[east-west size, north-south size, height]` in metres.
    pub size: [f64; 3],
    pub heading_true_deg: f64,
    /// True when supplied by a visual dataset; false for procedural fallback.
    pub from_dataset: bool,
}

/// Semantic type of an aerodrome light, mirroring `world::visual::LightKind`
/// by string (this crate cannot depend on `world`).
#[derive(Copy, Clone, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum LightKind {
    RunwayEdge,
    Threshold,
    RunwayEnd,
    Approach,
    TaxiwayCenterline,
    Beacon,
    Obstruction,
    Other,
}

impl LightKind {
    /// Parse the `kind` field of a `light_runs` / `point_lights` entry.
    pub fn parse(s: &str) -> Self {
        match s.trim().to_ascii_lowercase().as_str() {
            "runway_edge" => Self::RunwayEdge,
            "threshold" => Self::Threshold,
            "runway_end" => Self::RunwayEnd,
            "approach" => Self::Approach,
            "taxiway_centerline" => Self::TaxiwayCenterline,
            "beacon" => Self::Beacon,
            "obstruction" => Self::Obstruction,
            _ => Self::Other,
        }
    }

    /// Stable lowercase name used in draw-command names.
    pub fn as_str(self) -> &'static str {
        match self {
            Self::RunwayEdge => "runway_edge",
            Self::Threshold => "threshold",
            Self::RunwayEnd => "runway_end",
            Self::Approach => "approach",
            Self::TaxiwayCenterline => "taxiway_centerline",
            Self::Beacon => "beacon",
            Self::Obstruction => "obstruction",
            Self::Other => "other",
        }
    }
}

/// One expanded light position from a visual dataset (scene frame `[E,N,U]`).
#[derive(Clone, Debug, PartialEq)]
pub struct LightData {
    pub position: [f64; 3],
    pub color: [f32; 3],
    /// Dataset colour name (`white`, `green`, `red`, `blue`, ...).
    pub color_name: String,
    /// Semantic type from the dataset `kind` field.
    pub kind: LightKind,
    /// Relative brightness (1.0 = nominal).
    pub intensity: f32,
}

/// One runway/taxiway marking from a visual dataset. Coordinates are already
/// converted to the scene frame; `lines` are centreline segments and `areas`
/// are filled convex polygons (both at a small positive height above the
/// pavement).
#[derive(Clone, Debug, PartialEq)]
pub struct MarkingData {
    pub id: String,
    pub color_name: String,
    pub color: [f32; 3],
    pub width_m: f32,
    pub lines: Vec<[[f32; 3]; 2]>,
    pub areas: Vec<Vec<[f32; 3]>>,
}

/// Optional visual overlay produced by the environment-visual role
/// (`data/airports/ksfo_visual.json`). When absent, the scene builder uses
/// clearly-labelled procedural fallbacks.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct VisualData {
    pub aprons: Vec<ApronData>,
    pub buildings: Vec<BuildingData>,
    pub lights: Vec<LightData>,
    /// Runway/taxiway paint from the dataset (lines + filled areas).
    pub markings: Vec<MarkingData>,
    pub source_label: String,
}

#[derive(Copy, Clone, Debug, PartialEq)]
pub struct ApronData {
    pub center: [f64; 3],
    pub size: [f64; 2],
    pub heading_true_deg: f64,
}

/// Convert a `[north_m, east_m, up_m]` array from `ksfo_visual.json` into the
/// scene frame `[east_m, north_m, up_m]`.
pub fn visual_ned_to_scene(v: &Json) -> Option<[f64; 3]> {
    let a = v.as_array()?;
    if a.len() < 2 { return None; }
    let n = a.first()?.as_f64()?;
    let e = a.get(1)?.as_f64()?;
    let u = a.get(2).and_then(Json::as_f64).unwrap_or(0.0);
    if !n.is_finite() || !e.is_finite() || !u.is_finite() { return None; }
    Some([e, n, u])
}

/// Named paint/light colour used by the visual dataset.
pub fn named_color(name: &str) -> [f32; 3] {
    match name.trim().to_ascii_lowercase().as_str() {
        "white" => [0.90, 0.91, 0.88],
        "yellow" => [0.92, 0.70, 0.10],
        "red" => [0.85, 0.12, 0.10],
        "green" => [0.12, 0.85, 0.25],
        "blue" => [0.18, 0.38, 0.90],
        "amber" => [1.0, 0.65, 0.10],
        _ => [0.85, 0.85, 0.85],
    }
}

// ---------------------------------------------------------------------------
// JSON -> typed data
// ---------------------------------------------------------------------------

fn req<'a>(v: &'a Json, key: &str, ctx: &str) -> Result<&'a Json, SceneError> {
    v.get(key).ok_or_else(|| SceneError::InvalidData(format!("{ctx}: missing '{key}'")))
}
fn req_str(v: &Json, key: &str, ctx: &str) -> Result<String, SceneError> {
    req(v, key, ctx)?
        .as_str()
        .map(str::to_owned)
        .ok_or_else(|| SceneError::InvalidData(format!("{ctx}: '{key}' must be a string")))
}
fn req_f64(v: &Json, key: &str, ctx: &str) -> Result<f64, SceneError> {
    let n = req(v, key, ctx)?
        .as_f64()
        .filter(|n| n.is_finite())
        .ok_or_else(|| SceneError::InvalidData(format!("{ctx}: '{key}' must be finite")))?;
    Ok(n)
}
fn opt_f64(v: &Json, keys: &[&str], default: f64) -> f64 {
    keys.iter()
        .find_map(|k| v.get(k).and_then(Json::as_f64).filter(|n| n.is_finite()))
        .unwrap_or(default)
}
fn req_bool(v: &Json, key: &str, ctx: &str) -> Result<bool, SceneError> {
    req(v, key, ctx)?
        .as_bool()
        .ok_or_else(|| SceneError::InvalidData(format!("{ctx}: '{key}' must be boolean")))
}
fn req_array<'a>(v: &'a Json, key: &str, ctx: &str) -> Result<&'a [Json], SceneError> {
    req(v, key, ctx)?
        .as_array()
        .ok_or_else(|| SceneError::InvalidData(format!("{ctx}: '{key}' must be an array")))
}
fn lat_lon(v: &Json, keys: &[&str], ctx: &str) -> Result<(f64, f64), SceneError> {
    let lat = keys.iter().find_map(|k| v.get(k).and_then(Json::as_f64)).filter(|n| n.is_finite())
        .ok_or_else(|| SceneError::InvalidData(format!("{ctx}: missing latitude")))?;
    let lon_keys = ["longitude_deg", "lon_deg", "long_deg", "lon"];
    let lon = lon_keys.iter().find_map(|k| v.get(k).and_then(Json::as_f64)).filter(|n| n.is_finite())
        .ok_or_else(|| SceneError::InvalidData(format!("{ctx}: missing longitude")))?;
    Ok((lat, lon))
}

fn parse_end(v: &Json, ctx: &str, origin: &GeoOrigin) -> Result<RunwayEndData, SceneError> {
    let (lat, lon) = lat_lon(v, &["latitude_deg", "lat_deg", "lat"], ctx)?;
    let elevation_m = opt_f64(v, &["elevation_m", "elev_m"], origin.elevation_m);
    let heading = opt_f64(v, &["heading_true_deg", "heading_deg"], 0.0).rem_euclid(360.0);
    Ok(RunwayEndData {
        id: req_str(v, "id", ctx)?,
        position: geodetic_to_scene(lat, lon, elevation_m, origin),
        elevation_m,
        heading_true_deg: heading,
        displaced_threshold_m: opt_f64(v, &["displaced_threshold_m"], 0.0).max(0.0),
    })
}

/// Parse a schema_version 1 airport document (e.g. `data/airports/ksfo.json`).
pub fn airport_from_json_text(text: &str) -> Result<AirportData, SceneError> {
    let root = parse(text).map_err(SceneError::Json)?;
    let version = req_f64(&root, "schema_version", "root")?;
    if (version - 1.0).abs() > f64::EPSILON {
        return Err(SceneError::InvalidData(format!("unsupported schema_version {version}")));
    }
    let a = req(&root, "airport", "root")?;
    let ref_v = req(a, "reference", "airport")?;
    let origin = GeoOrigin {
        latitude_deg: req_f64(ref_v, "latitude_deg", "airport.reference")?,
        longitude_deg: req_f64(ref_v, "longitude_deg", "airport.reference")?,
        elevation_m: req_f64(a, "elevation_m", "airport")?,
    };

    let mut runways = Vec::new();
    for (i, r) in req_array(a, "runways", "airport")?.iter().enumerate() {
        let ctx = format!("airport.runways[{i}]");
        let ends = req_array(r, "ends", &ctx)?;
        if ends.len() != 2 {
            return Err(SceneError::InvalidData(format!("{ctx}: expected exactly two ends")));
        }
        runways.push(RunwayData {
            id: req_str(r, "id", &ctx)?,
            end_a: parse_end(&ends[0], &format!("{ctx}.ends[0]"), &origin)?,
            end_b: parse_end(&ends[1], &format!("{ctx}.ends[1]"), &origin)?,
            length_m: req_f64(r, "length_m", &ctx)?.max(1.0),
            width_m: req_f64(r, "width_m", &ctx)?.max(1.0),
            surface: req_str(r, "surface", &ctx)?,
            lighted: req_bool(r, "lighted", &ctx)?,
            closed: req_bool(r, "closed", &ctx)?,
        });
    }
    let mut taxiways = Vec::new();
    for (i, t) in req_array(a, "taxiways", "airport")?.iter().enumerate() {
        let ctx = format!("airport.taxiways[{i}]");
        let pts = req_array(t, "centreline", &ctx)?;
        let mut centreline = Vec::with_capacity(pts.len());
        for (j, p) in pts.iter().enumerate() {
            let (lat, lon) = lat_lon(p, &["latitude_deg", "lat_deg", "lat"], &format!("{ctx}.centreline[{j}]"))?;
            centreline.push(geodetic_to_scene(lat, lon, 0.0, &origin));
        }
        taxiways.push(TaxiwayData {
            id: req_str(t, "id", &ctx)?,
            name: t.string_any(&["name"]).unwrap_or("").to_owned(),
            width_m: opt_f64(t, &["width_m"], 18.0).max(1.0),
            centreline,
        });
    }
    let tv = req(a, "terrain", "airport")?;
    let terrain = TerrainConfig {
        platform_radius_m: opt_f64(tv, &["platform_radius_m"], 6000.0).max(0.0),
        blend_width_m: opt_f64(tv, &["blend_width_m"], 1200.0).max(1.0),
        hill_amplitude_m: opt_f64(tv, &["hill_amplitude_m"], 55.0).max(0.0),
        hill_wavelength_m: opt_f64(tv, &["hill_wavelength_m"], 4200.0).max(1.0),
        seed: opt_f64(tv, &["seed"], 0.0).max(0.0) as u64,
    };
    Ok(AirportData {
        icao: req_str(a, "icao", "airport")?,
        name: a.string_any(&["name"]).unwrap_or("").to_owned(),
        reference: origin,
        runways,
        taxiways,
        terrain,
    })
}

fn color_from(v: &Json, default: &str) -> [f32; 3] {
    match v.get("color_rgb").and_then(Json::as_array) {
        Some(rgb) => [
            rgb.first().and_then(Json::as_f64).unwrap_or(1.0).clamp(0.0, 1.0) as f32,
            rgb.get(1).and_then(Json::as_f64).unwrap_or(1.0).clamp(0.0, 1.0) as f32,
            rgb.get(2).and_then(Json::as_f64).unwrap_or(1.0).clamp(0.0, 1.0) as f32,
        ],
        None => named_color(v.string_any(&["color", "colour", "color_name"]).unwrap_or(default)),
    }
}

/// Read an array of `[north, east]` (optionally `[north, east, up]`) pairs.
fn ned_points(v: &Json) -> Vec<[f64; 3]> {
    v.as_array().map(|a| a.iter().filter_map(visual_ned_to_scene).collect()).unwrap_or_default()
}

/// Axis-aligned bounding rectangle of a footprint polygon in scene coordinates.
fn polygon_bounds(points: &[[f64; 3]]) -> Option<([f64; 3], [f64; 2])> {
    if points.len() < 3 { return None; }
    let mut lo = [points[0][0], points[0][1]];
    let mut hi = lo;
    for p in &points[1..] {
        lo[0] = lo[0].min(p[0]); lo[1] = lo[1].min(p[1]);
        hi[0] = hi[0].max(p[0]); hi[1] = hi[1].max(p[1]);
    }
    if hi[0] - lo[0] < 1e-3 || hi[1] - lo[1] < 1e-3 { return None; }
    Some(([(lo[0] + hi[0]) * 0.5, (lo[1] + hi[1]) * 0.5, 0.0],
          [hi[0] - lo[0], hi[1] - lo[1]]))
}

/// Parse the `markings` array attached to a runway or taxiway.
fn parse_markings(parent: &Json, out: &mut Vec<MarkingData>) {
    let Some(markings) = parent.get("markings").and_then(Json::as_array) else { return; };
    for (i, m) in markings.iter().enumerate() {
        let color_name = m.string_any(&["color", "colour"]).unwrap_or("white").to_owned();
        let color = named_color(&color_name);
        let width = opt_f64(m, &["width_m"], 0.9).clamp(0.05, 20.0) as f32;
        let mut lines = Vec::new();
        for line in m.get("lines").and_then(Json::as_array).unwrap_or(&[]) {
            let pts = ned_points(line);
            for pair in pts.windows(2) {
                lines.push([[pair[0][0] as f32, pair[0][1] as f32, 0.04],
                            [pair[1][0] as f32, pair[1][1] as f32, 0.04]]);
            }
        }
        let mut areas = Vec::new();
        for area in m.get("areas").and_then(Json::as_array).unwrap_or(&[]) {
            let pts = ned_points(area);
            if pts.len() < 3 { continue; }
            areas.push(pts.iter().map(|p| [p[0] as f32, p[1] as f32, 0.041]).collect());
        }
        if lines.is_empty() && areas.is_empty() { continue; }
        out.push(MarkingData {
            id: m.string_any(&["id", "name"]).unwrap_or(&format!("marking-{i}")).to_owned(),
            color_name, color, width_m: width, lines, areas,
        });
    }
}

/// Parse the visual dataset produced by the environment-visual role.
///
/// Supports the shipped `ksfo_visual.json` schema (`visual_dataset` with
/// `aprons`, `buildings`, `point_lights`, `light_runs`, and per-runway/taxiway
/// `markings`) plus the older lat/lon-based `airport` schema. Unknown fields
/// are ignored and malformed optional entries are skipped, so a visual file
/// with extra data never breaks scene construction.
pub fn visual_from_json_text(text: &str, origin: &GeoOrigin) -> Result<VisualData, SceneError> {
    let root = parse(text).map_err(SceneError::Json)?;
    let v = root.get("visual_dataset").or_else(|| root.get("airport")).unwrap_or(&root);
    let mut out = VisualData {
        source_label: v.string_any(&["id", "source_label", "label"])
            .unwrap_or("visual dataset").to_owned(),
        ..VisualData::default()
    };

    // --- aprons ------------------------------------------------------------
    if let Some(list) = v.get("aprons").and_then(Json::as_array) {
        for (i, ap) in list.iter().enumerate() {
            if let Some((center, size)) = polygon_bounds(&ned_points(
                ap.get("polygon_ned").unwrap_or(&Json::Null))) {
                out.aprons.push(ApronData { center, size, heading_true_deg: 0.0 });
            } else if let Ok((lat, lon)) = lat_lon(ap, &["center_latitude_deg", "latitude_deg"], &format!("aprons[{i}]")) {
                out.aprons.push(ApronData {
                    center: geodetic_to_scene(lat, lon, 0.0, origin),
                    size: [opt_f64(ap, &["width_m"], 900.0).max(1.0), opt_f64(ap, &["depth_m"], 500.0).max(1.0)],
                    heading_true_deg: opt_f64(ap, &["heading_true_deg"], 0.0),
                });
            }
        }
    } else if let Some(ap) = v.get("apron") {
        if let Ok((lat, lon)) = lat_lon(ap, &["center_latitude_deg", "latitude_deg"], "apron") {
            out.aprons.push(ApronData {
                center: geodetic_to_scene(lat, lon, 0.0, origin),
                size: [opt_f64(ap, &["width_m"], 900.0).max(1.0), opt_f64(ap, &["depth_m"], 500.0).max(1.0)],
                heading_true_deg: opt_f64(ap, &["heading_true_deg"], 0.0),
            });
        }
    }

    // --- buildings ---------------------------------------------------------
    if let Some(buildings) = v.get("buildings").and_then(Json::as_array) {
        for (i, b) in buildings.iter().enumerate() {
            let id = b.string_any(&["id", "name"]).unwrap_or(&format!("building-{i}")).to_owned();
            let height = opt_f64(b, &["height_m"], 12.0).max(1.0);
            if let Some((mut center, size)) = polygon_bounds(&ned_points(
                b.get("footprint_ned").unwrap_or(&Json::Null))) {
                center[2] = 0.0;
                out.buildings.push(BuildingData { id, center, size: [size[0], size[1], height],
                    heading_true_deg: 0.0, from_dataset: true });
                continue;
            }
            if let Ok((lat, lon)) = lat_lon(b, &["center_latitude_deg", "latitude_deg"], &format!("buildings[{i}]")) {
                out.buildings.push(BuildingData {
                    id, center: geodetic_to_scene(lat, lon, 0.0, origin),
                    size: [opt_f64(b, &["width_m"], 40.0).max(1.0),
                           opt_f64(b, &["depth_m"], 30.0).max(1.0), height],
                    heading_true_deg: opt_f64(b, &["heading_true_deg"], 0.0), from_dataset: true,
                });
            }
        }
    }

    // --- point lights and light runs ---------------------------------------
    let point_lights = v.get("point_lights").or_else(|| v.get("lights"));
    for (i, l) in point_lights.and_then(Json::as_array).unwrap_or(&[]).iter().enumerate() {
        let color_name = l.string_any(&["color", "colour", "color_name"]).unwrap_or("white").to_owned();
        let kind = LightKind::parse(l.string_any(&["kind"]).unwrap_or("beacon"));
        let intensity = opt_f64(l, &["intensity"], 1.0).clamp(0.0, 10.0) as f32;
        if let Some(mut position) = visual_ned_to_scene(l.get("position_ned").unwrap_or(&Json::Null)) {
            let color = color_from(l, "white");
            if position[2] < 0.0 { position[2] = 0.0; }
            out.lights.push(LightData { position, color, color_name, kind, intensity });
        } else if let Ok((lat, lon)) = lat_lon(l, &["latitude_deg", "lat_deg"], &format!("point_lights[{i}]")) {
            let mut position = geodetic_to_scene(lat, lon, 0.0, origin);
            position[2] = opt_f64(l, &["height_m"], 12.0);
            out.lights.push(LightData { position, color: color_from(l, "white"), color_name, kind, intensity });
        }
    }
    for run in v.get("light_runs").and_then(Json::as_array).unwrap_or(&[]) {
        let Some(a) = visual_ned_to_scene(run.get("start_ned").unwrap_or(&Json::Null)) else { continue; };
        let Some(b) = visual_ned_to_scene(run.get("end_ned").unwrap_or(&Json::Null)) else { continue; };
        // Shipped LFPG/KSEA runs contain up to 119 bulbs; keep a generous
        // upper bound for malformed data without dropping real lights.
        let count = (opt_f64(run, &["count"], 0.0) as usize).clamp(0, 256);
        let up = opt_f64(run, &["up_m"], 0.1);
        let color = color_from(run, "white");
        let color_name = run.string_any(&["color", "colour", "color_name"]).unwrap_or("white").to_owned();
        let kind = LightKind::parse(run.string_any(&["kind"]).unwrap_or("runway_edge"));
        for k in 0..count {
            let t = if count > 1 { k as f64 / (count - 1) as f64 } else { 0.0 };
            out.lights.push(LightData {
                position: [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t, up],
                color, color_name: color_name.clone(), kind, intensity: 1.0,
            });
        }
    }

    // --- runway and taxiway paint ------------------------------------------
    for key in ["runways", "taxiways"] {
        for parent in v.get(key).and_then(Json::as_array).unwrap_or(&[]) {
            parse_markings(parent, &mut out.markings);
        }
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn origin() -> GeoOrigin {
        GeoOrigin { latitude_deg: 37.619806, longitude_deg: -122.374821, elevation_m: 3.9624 }
    }

    #[test]
    fn converts_geodetic_to_scene_frame() {
        let p = geodetic_to_scene(37.620806, -122.373821, 13.9624, &origin());
        assert!((p[0] - 87.76).abs() < 1.0, "east: {}", p[0]);
        assert!((p[1] - 111.19).abs() < 1.0, "north: {}", p[1]);
        assert!((p[2] - 10.0).abs() < 1e-9, "up: {}", p[2]);
    }

    #[test]
    fn embedded_ksfo_dataset_parses() {
        let data = airport_from_json_text(include_str!("../../../../data/airports/ksfo.json")).expect("KSFO");
        assert_eq!(data.icao, "KSFO");
        assert_eq!(data.runways.len(), 4);
        assert_eq!(data.taxiways.len(), 4);
        assert!(data.runways.iter().all(|r| r.length_m > 0.0 && r.width_m > 0.0));
        assert!(data.runways.iter().all(|r| r.end_a.position.iter().all(|x| x.is_finite())));
        assert!(data.terrain.platform_radius_m > 0.0);
        assert_eq!(data, airport_from_json_text(include_str!("../../../../data/airports/ksfo.json")).unwrap());
    }

    #[test]
    fn terrain_matches_flat_platform_and_is_deterministic() {
        let cfg = TerrainConfig {
            platform_radius_m: 6000.0, blend_width_m: 1200.0, hill_amplitude_m: 55.0,
            hill_wavelength_m: 4200.0, seed: 20_240_115,
        };
        assert_eq!(terrain_height(0.0, 0.0, &cfg), 0.0);
        assert_eq!(terrain_height(5999.0, 0.0, &cfg), 0.0);
        assert_eq!(terrain_height(9000.0, -4000.0, &cfg), terrain_height(9000.0, -4000.0, &cfg));
        assert!((terrain_height(-9000.0, 4000.0, &cfg)).abs() <= 55.0 + 1e-9);
    }

    #[test]
    fn tolerant_visual_reader() {
        let text = r#"{"schema_version":1,"airport":{"apron":{"latitude_deg":37.62,"longitude_deg":-122.37,"size_m":[1200,600]},"buildings":[{"id":"T1","latitude_deg":37.621,"longitude_deg":-122.371,"size_m":[90,60,24],"heading_true_deg":118},{"bad":1}],"lights":[{"latitude_deg":37.621,"longitude_deg":-122.371,"color":"red","height_m":24,"intensity":2}]}}"#;
        let v = visual_from_json_text(text, &origin()).unwrap();
        assert_eq!(v.aprons.len(), 1);
        assert_eq!(v.buildings.len(), 1);
        assert!(v.buildings[0].from_dataset);
        assert_eq!(v.lights.len(), 1);
        assert!(v.lights[0].color[0] > 0.8, "red light colour: {:?}", v.lights[0].color);
        assert!(parse("{bad json").is_err());
    }

    #[test]
    fn shipped_visual_dataset_is_consumed() {
        let text = include_str!("../../../../data/airports/ksfo_visual.json");
        let v = visual_from_json_text(text, &origin()).unwrap();
        assert_eq!(v.aprons.len(), 2, "two aprons in the shipped dataset");
        assert_eq!(v.buildings.len(), 5);
        assert!(!v.markings.is_empty(), "runway/taxiway markings must be parsed");
        assert!(!v.lights.is_empty(), "point lights + light runs must be parsed");
        assert!(v.markings.iter().any(|m| !m.lines.is_empty()));
        assert!(v.markings.iter().any(|m| !m.areas.is_empty()));
        assert!(v.buildings.iter().all(|b| b.size.iter().all(|x| *x > 0.0 && x.is_finite())));
        // `point_lights[0].position_ned = [1720, 540, 57]` -> scene [E, N, U].
        assert!(v.lights.iter().any(|l| (l.position[0] - 540.0).abs() < 1e-6
            && (l.position[1] - 1720.0).abs() < 1e-6));
    }

    #[test]
    fn all_shipped_visual_datasets_parse_aerodrome_light_kinds() {
        // (ICAO, dataset text, expanded light count, explicit point-light count)
        let datasets = [
            ("KSFO", include_str!("../../../../data/airports/ksfo_visual.json"), 856, 2),
            ("EGLL", include_str!("../../../../data/airports/egll_visual.json"), 621, 2),
            ("LFPG", include_str!("../../../../data/airports/lfpg_visual.json"), 1072, 2),
            ("KSEA", include_str!("../../../../data/airports/extra/ksea_visual.json"), 680, 2),
        ];
        for (icao, text, expected_lights, expected_points) in datasets {
            let v = visual_from_json_text(text, &origin()).unwrap_or_else(|e| panic!("{icao}: {e}"));
            assert_eq!(v, visual_from_json_text(text, &origin()).unwrap(), "{icao}: deterministic");
            assert_eq!(v.lights.len(), expected_lights, "{icao}: expanded light count");
            let kinds: std::collections::BTreeSet<LightKind> = v.lights.iter().map(|l| l.kind).collect();
            for kind in [LightKind::RunwayEdge, LightKind::Threshold, LightKind::Approach,
                         LightKind::TaxiwayCenterline, LightKind::RunwayEnd,
                         LightKind::Beacon, LightKind::Obstruction] {
                assert!(kinds.contains(&kind), "{icao}: missing {kind:?}");
            }
            let points = v.lights.iter().filter(|l| matches!(l.kind, LightKind::Beacon | LightKind::Obstruction)).count();
            assert_eq!(points, expected_points, "{icao}: point lights");
            assert!(v.lights.iter().all(|l| l.position.iter().all(|x| x.is_finite())));
            assert!(v.lights.iter().all(|l| !l.color_name.is_empty()));
        }
        assert_eq!(LightKind::parse("runway_edge"), LightKind::RunwayEdge);
        assert_eq!(LightKind::parse("unknown"), LightKind::Other);
        assert_eq!(LightKind::TaxiwayCenterline.as_str(), "taxiway_centerline");
    }

    #[test]
    fn rejects_unsupported_schema() {
        assert!(airport_from_json_text("{\"schema_version\":2,\"airport\":{}}").is_err());
    }
}
