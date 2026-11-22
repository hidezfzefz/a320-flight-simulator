//! Data model for airports, runways, taxiways and LOD terrain patches.
//!
//! Every numeric field carries its unit in the name (see INTERFACES.md §7).
//! All values originate from the schema_version 1 JSON datasets in
//! `data/airports/`; no survey-grade accuracy is implied.

use crate::geo::normalize_heading_deg;
use crate::json::Json;

/// WGS84-ish geodetic position in decimal degrees.
#[derive(Copy, Clone, Debug, Default, PartialEq)]
pub struct LatLon {
    pub latitude_deg: f64,
    pub longitude_deg: f64,
}

/// Runway surface from the OurAirports surface codes (plus a few aliases).
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Surface {
    Asphalt,
    Concrete,
    Grass,
    Gravel,
    Unpaved,
    Other(String),
}

impl Surface {
    pub fn from_code(code: &str) -> Self {
        match code.trim().to_ascii_uppercase().as_str() {
            "ASP" | "ASPHALT" => Surface::Asphalt,
            "CON" | "CONCRETE" => Surface::Concrete,
            "GRS" | "GRASS" | "TURF" => Surface::Grass,
            "GRVL" | "GRAVEL" => Surface::Gravel,
            "UNP" | "UNPAVED" | "DIRT" => Surface::Unpaved,
            _ => Surface::Other(code.to_owned()),
        }
    }
    pub fn code(&self) -> &str {
        match self {
            Surface::Asphalt => "ASP",
            Surface::Concrete => "CON",
            Surface::Grass => "GRS",
            Surface::Gravel => "GRVL",
            Surface::Unpaved => "UNP",
            Surface::Other(s) => s.as_str(),
        }
    }
}

/// One physical end of a runway (a threshold).
#[derive(Clone, Debug, PartialEq)]
pub struct RunwayEnd {
    /// Published identifier, e.g. "28R".
    pub id: String,
    pub threshold: LatLon,
    /// Published elevation of this threshold, metres.
    pub elevation_m: f64,
    /// True heading of the runway direction at this end, degrees [0, 360).
    pub heading_true_deg: f64,
    /// Displaced threshold distance, metres (0 when none published).
    pub displaced_threshold_m: f64,
}

/// One runway (two opposing ends).
#[derive(Clone, Debug, PartialEq)]
pub struct Runway {
    /// Identifier such as "10L/28R".
    pub id: String,
    pub end_a: RunwayEnd,
    pub end_b: RunwayEnd,
    pub length_m: f64,
    pub width_m: f64,
    pub surface: Surface,
    pub lighted: bool,
    pub closed: bool,
}

impl Runway {
    /// Find an end by its published identifier (case-insensitive).
    pub fn end(&self, id: &str) -> Option<&RunwayEnd> {
        if self.end_a.id.eq_ignore_ascii_case(id) { Some(&self.end_a) }
        else if self.end_b.id.eq_ignore_ascii_case(id) { Some(&self.end_b) }
        else { None }
    }
    pub fn ends(&self) -> [&RunwayEnd; 2] {
        [&self.end_a, &self.end_b]
    }
}

/// A taxiway centreline. For the shipped sample airport this geometry is
/// DERIVED / ESTIMATED (OurAirports publishes no taxiway centrelines).
#[derive(Clone, Debug, PartialEq)]
pub struct Taxiway {
    pub id: String,
    pub name: String,
    pub width_m: f64,
    pub surface: Surface,
    pub centreline: Vec<LatLon>,
}

/// Terrain knobs stored in the dataset. The generator itself is in
/// `crate::terrain`; these are its deterministic inputs.
#[derive(Copy, Clone, Debug, PartialEq)]
pub struct TerrainDatasetConfig {
    /// Radius of the perfectly flat airport platform, metres.
    pub platform_radius_m: f64,
    /// Smoothstep width outside the platform before hills reach full height.
    pub blend_width_m: f64,
    /// Amplitude of the procedural low hills, metres.
    pub hill_amplitude_m: f64,
    /// Dominant wavelength of the procedural hills, metres.
    pub hill_wavelength_m: f64,
    /// Deterministic phase seed (no RNG, no wall clock).
    pub seed: u64,
}

/// A fully parsed airport dataset.
#[derive(Clone, Debug, PartialEq)]
pub struct Airport {
    pub icao: String,
    pub iata: Option<String>,
    pub name: String,
    /// Published airport reference point.
    pub reference: LatLon,
    /// Published airport field elevation, metres.
    pub elevation_m: f64,
    pub runways: Vec<Runway>,
    pub taxiways: Vec<Taxiway>,
    pub terrain: TerrainDatasetConfig,
}

impl Airport {
    pub fn runway(&self, id: &str) -> Option<&Runway> {
        self.runways.iter().find(|r| r.id.eq_ignore_ascii_case(id))
    }
    /// Locate a runway end by its identifier, returning the parent runway.
    pub fn runway_end(&self, end_id: &str) -> Option<(&Runway, &RunwayEnd)> {
        self.runways.iter().find_map(|r| r.end(end_id).map(|e| (r, e)))
    }
}

/// One level-of-detail terrain tile. Data only; no rendering is performed.
#[derive(Clone, Debug, PartialEq)]
pub struct TerrainPatch {
    pub id: String,
    /// Centre in local NED east / north coordinates, metres.
    pub center_east_m: f64,
    pub center_north_m: f64,
    pub half_size_m: f64,
    /// Sampled from the terrain provider at the tile centre.
    pub mean_elevation_m: f64,
    /// 3 = finest, 2 = medium, 1 = coarse.
    pub detail_level: u8,
}

// ---------------------------------------------------------------------------
// JSON -> typed model
// ---------------------------------------------------------------------------

fn req<'a>(v: &'a Json, key: &str, ctx: &str) -> Result<&'a Json, String> {
    v.get(key).ok_or_else(|| format!("{}: missing field '{}'", ctx, key))
}
fn req_str(v: &Json, key: &str, ctx: &str) -> Result<String, String> {
    req(v, key, ctx)?
        .as_str()
        .map(str::to_owned)
        .ok_or_else(|| format!("{}: field '{}' must be a string", ctx, key))
}
fn opt_str(v: &Json, key: &str, _ctx: &str) -> Option<String> {
    v.get(key).and_then(Json::as_str).map(str::to_owned).filter(|s| !s.is_empty())
}
fn req_f64(v: &Json, key: &str, ctx: &str) -> Result<f64, String> {
    let n = req(v, key, ctx)?
        .as_f64()
        .ok_or_else(|| format!("{}: field '{}' must be a number", ctx, key))?;
    if !n.is_finite() {
        return Err(format!("{}: field '{}' is not finite", ctx, key));
    }
    Ok(n)
}
fn opt_f64(v: &Json, key: &str, default: f64) -> f64 {
    v.get(key).and_then(Json::as_f64).filter(|n| n.is_finite()).unwrap_or(default)
}
fn req_bool(v: &Json, key: &str, ctx: &str) -> Result<bool, String> {
    req(v, key, ctx)?
        .as_bool()
        .ok_or_else(|| format!("{}: field '{}' must be a boolean", ctx, key))
}
fn req_array<'a>(v: &'a Json, key: &str, ctx: &str) -> Result<&'a [Json], String> {
    req(v, key, ctx)?
        .as_array()
        .ok_or_else(|| format!("{}: field '{}' must be an array", ctx, key))
}
fn latlon(v: &Json, ctx: &str) -> Result<LatLon, String> {
    Ok(LatLon {
        latitude_deg: req_f64(v, "latitude_deg", ctx)?,
        longitude_deg: req_f64(v, "longitude_deg", ctx)?,
    })
}

fn parse_end(v: &Json, ctx: &str) -> Result<RunwayEnd, String> {
    let heading = normalize_heading_deg(req_f64(v, "heading_true_deg", ctx)?);
    Ok(RunwayEnd {
        id: req_str(v, "id", ctx)?,
        threshold: latlon(v, ctx)?,
        elevation_m: req_f64(v, "elevation_m", ctx)?,
        heading_true_deg: heading,
        displaced_threshold_m: opt_f64(v, "displaced_threshold_m", 0.0),
    })
}

fn parse_runway(v: &Json, ctx: &str) -> Result<Runway, String> {
    let ends = req_array(v, "ends", ctx)?;
    if ends.len() != 2 {
        return Err(format!("{}: a runway must have exactly two ends", ctx));
    }
    let surface = Surface::from_code(&req_str(v, "surface", ctx)?);
    Ok(Runway {
        id: req_str(v, "id", ctx)?,
        end_a: parse_end(&ends[0], &format!("{}.ends[0]", ctx))?,
        end_b: parse_end(&ends[1], &format!("{}.ends[1]", ctx))?,
        length_m: req_f64(v, "length_m", ctx)?,
        width_m: req_f64(v, "width_m", ctx)?,
        surface,
        lighted: req_bool(v, "lighted", ctx)?,
        closed: req_bool(v, "closed", ctx)?,
    })
}

fn parse_taxiway(v: &Json, ctx: &str) -> Result<Taxiway, String> {
    let pts = req_array(v, "centreline", ctx)?;
    let mut centreline = Vec::with_capacity(pts.len());
    for (i, p) in pts.iter().enumerate() {
        centreline.push(latlon(p, &format!("{}.centreline[{}]", ctx, i))?);
    }
    Ok(Taxiway {
        id: req_str(v, "id", ctx)?,
        name: req_str(v, "name", ctx)?,
        width_m: req_f64(v, "width_m", ctx)?,
        surface: Surface::from_code(&req_str(v, "surface", ctx)?),
        centreline,
    })
}

fn parse_terrain(v: &Json, ctx: &str) -> Result<TerrainDatasetConfig, String> {
    Ok(TerrainDatasetConfig {
        platform_radius_m: req_f64(v, "platform_radius_m", ctx)?,
        blend_width_m: req_f64(v, "blend_width_m", ctx)?,
        hill_amplitude_m: req_f64(v, "hill_amplitude_m", ctx)?,
        hill_wavelength_m: req_f64(v, "hill_wavelength_m", ctx)?,
        seed: opt_f64(v, "seed", 0.0) as u64,
    })
}

/// Parse a full schema_version 1 airport document.
pub fn airport_from_json(root: &Json) -> Result<Airport, String> {
    let version = req_f64(root, "schema_version", "root")?;
    if (version - 1.0).abs() > f64::EPSILON {
        return Err(format!("unsupported schema_version {} (expected 1)", version));
    }
    let a = req(root, "airport", "root")?;
    let ctx = "airport";
    let mut runways = Vec::new();
    for (i, r) in req_array(a, "runways", ctx)?.iter().enumerate() {
        runways.push(parse_runway(r, &format!("{}.runways[{}]", ctx, i))?);
    }
    let mut taxiways = Vec::new();
    for (i, t) in req_array(a, "taxiways", ctx)?.iter().enumerate() {
        taxiways.push(parse_taxiway(t, &format!("{}.taxiways[{}]", ctx, i))?);
    }
    Ok(Airport {
        icao: req_str(a, "icao", ctx)?,
        iata: opt_str(a, "iata", ctx),
        name: req_str(a, "name", ctx)?,
        reference: latlon(req(a, "reference", ctx)?, &format!("{}.reference", ctx))?,
        elevation_m: req_f64(a, "elevation_m", ctx)?,
        runways,
        taxiways,
        terrain: parse_terrain(req(a, "terrain", ctx)?, &format!("{}.terrain", ctx))?,
    })
}
