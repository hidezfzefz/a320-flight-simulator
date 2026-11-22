//! Navigation data model and `schema_version: 1` JSON loading.
//!
//! Types here are plain data: no navigation, no global state. All numeric
//! field names carry units (`_deg`, `_m`, `_khz`, ...) as required by
//! `docs/architecture/INTERFACES.md` §7.
//!
//! The bundled sample database is **demonstration-only** — see
//! `data/navigation/PROVENANCE.md`. It is not current, not verified, and must
//! never be used for real navigation.

use std::path::Path;

use sim_types::SimError;

use crate::json::{parse_json, JsonValue};

/// Only this schema version is accepted by the loader.
pub const SCHEMA_VERSION: i64 = 1;

/// Embedded demonstration dataset (compiled into the crate; no runtime file
/// dependency). Source and licence are documented in `PROVENANCE.md`.
pub const SAMPLE_DATABASE_JSON: &str =
    include_str!("../../../data/navigation/sample_navigation_database.json");

/// Kind of a navaid. OurAirports type strings are mapped as follows:
/// `VOR|VOR-DME|VORTAC` -> `Vor`, `NDB|NDB-DME` -> `Ndb`,
/// `ILS|LOC|ILS/DME` -> `Ils`, `DME` -> `Dme`, `TACAN` -> `Tacan`.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum NavaidKind {
    Vor,
    Ndb,
    Ils,
    Dme,
    Tacan,
    Other,
}

impl NavaidKind {
    pub fn as_str(self) -> &'static str {
        match self {
            NavaidKind::Vor => "VOR",
            NavaidKind::Ndb => "NDB",
            NavaidKind::Ils => "ILS",
            NavaidKind::Dme => "DME",
            NavaidKind::Tacan => "TACAN",
            NavaidKind::Other => "OTHER",
        }
    }

    fn from_source(text: &str) -> Self {
        match text.trim().to_ascii_uppercase().as_str() {
            "VOR" | "VOR-DME" | "VORTAC" => NavaidKind::Vor,
            "NDB" | "NDB-DME" => NavaidKind::Ndb,
            "ILS" | "LOC" | "ILS/DME" | "ILS-DME" => NavaidKind::Ils,
            "DME" => NavaidKind::Dme,
            "TACAN" => NavaidKind::Tacan,
            _ => NavaidKind::Other,
        }
    }
}

/// Encode an identifier into the 8-byte field of `NavState::active_waypoint`.
/// Non-ASCII characters become `?`; the result is NUL-padded. Identifiers are
/// validated to be at most 8 ASCII characters by [`Waypoint::validate`].
pub fn ident_to_nav_bytes(ident: &str) -> [u8; 8] {
    let mut out = [0u8; 8];
    for (slot, ch) in out.iter_mut().zip(ident.chars().take(8)) {
        *slot = if ch.is_ascii() { ch as u8 } else { b'?' };
    }
    out
}

/// A named point used by route management.
#[derive(Clone, Debug, PartialEq)]
pub struct Waypoint {
    /// Short identifier (max 8 ASCII characters; typically <= 5).
    pub ident: String,
    pub name: String,
    pub latitude_deg: f64,
    pub longitude_deg: f64,
    /// Height above the WGS84 ellipsoid (metres). Zero when unspecified.
    pub altitude_m: f64,
    /// Human-readable provenance note (see PROVENANCE.md).
    pub source: String,
}

impl Waypoint {
    pub fn new(ident: impl Into<String>, latitude_deg: f64, longitude_deg: f64) -> Self {
        Self {
            ident: ident.into(),
            name: String::new(),
            latitude_deg,
            longitude_deg,
            altitude_m: 0.0,
            source: String::new(),
        }
    }

    pub fn with_altitude_m(mut self, altitude_m: f64) -> Self {
        self.altitude_m = altitude_m;
        self
    }

    pub fn validate(&self) -> Result<(), SimError> {
        validate_ident(&self.ident, "waypoint")?;
        validate_position(self.latitude_deg, self.longitude_deg, "waypoint")?;
        if !self.altitude_m.is_finite() {
            return Err(SimError::InvalidConfiguration(
                "waypoint altitude_m must be finite".to_string(),
            ));
        }
        Ok(())
    }
}

/// One end of a runway.
#[derive(Clone, Debug, PartialEq)]
pub struct RunwayEnd {
    pub ident: String,
    pub latitude_deg: f64,
    pub longitude_deg: f64,
    /// Threshold elevation above the WGS84 ellipsoid (metres).
    pub elevation_m: f64,
    /// True heading of the runway at this end (degrees).
    pub heading_true_deg: f64,
    /// Displaced threshold distance (metres), 0 if none.
    pub displaced_threshold_m: f64,
}

/// A runway with both ends. The "low" end is the lexically/numerically first
/// designator from the source dataset (e.g. `08L`), the "high" end its
/// reciprocal (`26R`).
#[derive(Clone, Debug, PartialEq)]
pub struct Runway {
    pub ident: String,
    pub length_m: f64,
    pub width_m: f64,
    pub surface: String,
    pub low_end: RunwayEnd,
    pub high_end: RunwayEnd,
}

/// An airport reference point with its runways.
#[derive(Clone, Debug, PartialEq)]
pub struct Airport {
    pub ident: String,
    pub icao_code: String,
    pub name: String,
    pub latitude_deg: f64,
    pub longitude_deg: f64,
    /// Reference elevation above the WGS84 ellipsoid (metres).
    pub elevation_m: f64,
    pub runways: Vec<Runway>,
}

/// A VOR / NDB / ILS (or other) navigation aid.
///
/// `frequency_khz` is in kilohertz for every kind: an ILS localizer at
/// 110.30 MHz is recorded as 110300 kHz. `magnetic_variation_deg` is stored
/// as supplied by the source; it is informational only — this crate works
/// exclusively in **true** bearings.
#[derive(Clone, Debug, PartialEq)]
pub struct Navaid {
    pub ident: String,
    pub name: String,
    pub kind: NavaidKind,
    pub frequency_khz: f64,
    pub latitude_deg: f64,
    pub longitude_deg: f64,
    pub elevation_m: f64,
    pub magnetic_variation_deg: f64,
    pub has_dme: bool,
    pub associated_airport: String,
    /// Source/datum description; demonstration data is marked as such.
    pub source: String,
}

/// A loaded, validated navigation dataset.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct NavigationDatabase {
    pub dataset_id: String,
    /// e.g. `demonstration-only`, `verified`, `estimated`.
    pub classification: String,
    pub source_name: String,
    pub source_url: String,
    pub source_license: String,
    pub airports: Vec<Airport>,
    pub waypoints: Vec<Waypoint>,
    pub navaids: Vec<Navaid>,
}

impl NavigationDatabase {
    /// Parse and validate a `schema_version: 1` JSON document.
    pub fn from_json_str(text: &str) -> Result<Self, SimError> {
        let root = parse_json(text)?;
        let _top = root.as_object().ok_or_else(|| {
            SimError::InvalidConfiguration("database root must be a JSON object".to_string())
        })?;
        let version = integer_field(&root, "schema_version", "database")?;
        if version != SCHEMA_VERSION {
            return Err(SimError::InvalidConfiguration(format!(
                "unsupported schema_version {} (expected {})",
                version, SCHEMA_VERSION
            )));
        }

        let mut db = NavigationDatabase {
            dataset_id: string_field(&root, "dataset_id", "database").unwrap_or_default(),
            classification: string_field(&root, "classification", "database")
                .unwrap_or_else(|_| "unknown".to_string()),
            source_name: string_field(&root, "source_name", "database").unwrap_or_default(),
            source_url: string_field(&root, "source_url", "database").unwrap_or_default(),
            source_license: string_field(&root, "source_license", "database").unwrap_or_default(),
            ..Default::default()
        };

        for value in array_field(&root, "airports", "database").unwrap_or(&[]) {
            db.airports.push(parse_airport(value)?);
        }
        for value in array_field(&root, "waypoints", "database").unwrap_or(&[]) {
            db.waypoints.push(parse_waypoint(value)?);
        }
        for value in array_field(&root, "navaids", "database").unwrap_or(&[]) {
            db.navaids.push(parse_navaid(value)?);
        }
        db.validate()?;
        Ok(db)
    }

    /// Read and parse a JSON file from disk.
    pub fn from_file(path: impl AsRef<Path>) -> Result<Self, SimError> {
        let text = std::fs::read_to_string(path.as_ref()).map_err(|e| {
            SimError::Io(format!(
                "cannot read navigation database {:?}: {}",
                path.as_ref(),
                e
            ))
        })?;
        Self::from_json_str(&text)
    }

    /// Parse the bundled, demonstration-only sample dataset.
    pub fn sample() -> Result<Self, SimError> {
        Self::from_json_str(SAMPLE_DATABASE_JSON)
    }

    /// Validate every record after loading or manual construction.
    pub fn validate(&self) -> Result<(), SimError> {
        for airport in &self.airports {
            validate_ident(&airport.ident, "airport")?;
            validate_position(airport.latitude_deg, airport.longitude_deg, "airport")?;
            finite(airport.elevation_m, "airport elevation_m")?;
            for runway in &airport.runways {
                validate_ident(&runway.ident, "runway")?;
                finite(runway.length_m, "runway length_m")?;
                finite(runway.width_m, "runway width_m")?;
                validate_runway_end(&runway.low_end)?;
                validate_runway_end(&runway.high_end)?;
            }
        }
        for waypoint in &self.waypoints {
            waypoint.validate()?;
        }
        for navaid in &self.navaids {
            validate_ident(&navaid.ident, "navaid")?;
            validate_position(navaid.latitude_deg, navaid.longitude_deg, "navaid")?;
            finite(navaid.frequency_khz, "navaid frequency_khz")?;
            finite(navaid.elevation_m, "navaid elevation_m")?;
            finite(
                navaid.magnetic_variation_deg,
                "navaid magnetic_variation_deg",
            )?;
        }
        Ok(())
    }

    pub fn find_airport(&self, ident: &str) -> Option<&Airport> {
        self.airports.iter().find(|a| a.ident == ident)
    }

    pub fn find_waypoint(&self, ident: &str) -> Option<&Waypoint> {
        self.waypoints.iter().find(|w| w.ident == ident)
    }

    /// Identifiers are not globally unique (e.g. several NDBs share "TN"),
    /// so all matches are returned.
    pub fn find_navaids(&self, ident: &str) -> Vec<&Navaid> {
        self.navaids.iter().filter(|n| n.ident == ident).collect()
    }
}

fn parse_waypoint(value: &JsonValue) -> Result<Waypoint, SimError> {
    let ctx = "waypoint";
    let wp = Waypoint {
        ident: string_field(value, "ident", ctx)?,
        name: string_field(value, "name", ctx).unwrap_or_default(),
        latitude_deg: number_field(value, "latitude_deg", ctx)?,
        longitude_deg: number_field(value, "longitude_deg", ctx)?,
        altitude_m: number_field(value, "altitude_m", ctx).unwrap_or(0.0),
        source: string_field(value, "source", ctx).unwrap_or_default(),
    };
    wp.validate()?;
    Ok(wp)
}

fn parse_airport(value: &JsonValue) -> Result<Airport, SimError> {
    let ctx = "airport";
    let ident = string_field(value, "ident", ctx)?;
    let mut airport = Airport {
        icao_code: string_field(value, "icao_code", ctx).unwrap_or_else(|_| ident.clone()),
        ident,
        name: string_field(value, "name", ctx).unwrap_or_default(),
        latitude_deg: number_field(value, "latitude_deg", ctx)?,
        longitude_deg: number_field(value, "longitude_deg", ctx)?,
        elevation_m: number_field(value, "elevation_m", ctx).unwrap_or(0.0),
        runways: Vec::new(),
    };
    validate_position(airport.latitude_deg, airport.longitude_deg, ctx)?;
    finite(airport.elevation_m, "airport elevation_m")?;
    for r in array_field(value, "runways", ctx).unwrap_or(&[]) {
        airport.runways.push(parse_runway(r)?);
    }
    Ok(airport)
}

fn parse_runway(value: &JsonValue) -> Result<Runway, SimError> {
    let ctx = "runway";
    Ok(Runway {
        ident: string_field(value, "ident", ctx)?,
        length_m: number_field(value, "length_m", ctx)?,
        width_m: number_field(value, "width_m", ctx)?,
        surface: string_field(value, "surface", ctx).unwrap_or_default(),
        low_end: parse_runway_end(value, "low_end")?,
        high_end: parse_runway_end(value, "high_end")?,
    })
}

fn parse_runway_end(value: &JsonValue, key: &str) -> Result<RunwayEnd, SimError> {
    let end = value.get(key).ok_or_else(|| {
        SimError::InvalidConfiguration(format!("runway: missing '{}' object", key))
    })?;
    let ctx = "runway end";
    let end = RunwayEnd {
        ident: string_field(end, "ident", ctx)?,
        latitude_deg: number_field(end, "latitude_deg", ctx)?,
        longitude_deg: number_field(end, "longitude_deg", ctx)?,
        elevation_m: number_field(end, "elevation_m", ctx).unwrap_or(0.0),
        heading_true_deg: number_field(end, "heading_true_deg", ctx).unwrap_or(0.0),
        displaced_threshold_m: number_field(end, "displaced_threshold_m", ctx).unwrap_or(0.0),
    };
    validate_runway_end(&end)?;
    Ok(end)
}

fn validate_runway_end(end: &RunwayEnd) -> Result<(), SimError> {
    validate_ident(&end.ident, "runway end")?;
    validate_position(end.latitude_deg, end.longitude_deg, "runway end")?;
    finite(end.elevation_m, "runway end elevation_m")?;
    finite(end.heading_true_deg, "runway end heading_true_deg")?;
    finite(
        end.displaced_threshold_m,
        "runway end displaced_threshold_m",
    )?;
    Ok(())
}

fn parse_navaid(value: &JsonValue) -> Result<Navaid, SimError> {
    let ctx = "navaid";
    let type_text = string_field(value, "type", ctx).unwrap_or_default();
    let kind = NavaidKind::from_source(&type_text);
    let has_dme = bool_field(value, "has_dme", ctx).unwrap_or_else(|| {
        let t = type_text.to_ascii_uppercase();
        t.contains("DME") || t.contains("TACAN") || t.contains("VORTAC")
    });
    Ok(Navaid {
        ident: string_field(value, "ident", ctx)?,
        name: string_field(value, "name", ctx).unwrap_or_default(),
        kind,
        frequency_khz: number_field(value, "frequency_khz", ctx)?,
        latitude_deg: number_field(value, "latitude_deg", ctx)?,
        longitude_deg: number_field(value, "longitude_deg", ctx)?,
        elevation_m: number_field(value, "elevation_m", ctx).unwrap_or(0.0),
        magnetic_variation_deg: number_field(value, "magnetic_variation_deg", ctx).unwrap_or(0.0),
        has_dme,
        associated_airport: string_field(value, "associated_airport", ctx).unwrap_or_default(),
        source: string_field(value, "source", ctx).unwrap_or_default(),
    })
}

fn validate_ident(ident: &str, ctx: &str) -> Result<(), SimError> {
    if ident.is_empty() || ident.chars().count() > 8 || !ident.is_ascii() {
        return Err(SimError::InvalidConfiguration(format!(
            "{} identifier must be 1-8 ASCII characters: {:?}",
            ctx, ident
        )));
    }
    Ok(())
}

fn validate_position(lat: f64, lon: f64, ctx: &str) -> Result<(), SimError> {
    if !lat.is_finite() || !(-90.0..=90.0).contains(&lat) {
        return Err(SimError::InvalidConfiguration(format!(
            "{} latitude_deg out of range: {}",
            ctx, lat
        )));
    }
    if !lon.is_finite() || !(-180.0..=180.0).contains(&lon) {
        return Err(SimError::InvalidConfiguration(format!(
            "{} longitude_deg out of range: {}",
            ctx, lon
        )));
    }
    Ok(())
}

fn finite(value: f64, name: &str) -> Result<(), SimError> {
    if value.is_finite() {
        Ok(())
    } else {
        Err(SimError::InvalidConfiguration(format!(
            "{} must be finite",
            name
        )))
    }
}

fn string_field(value: &JsonValue, key: &str, ctx: &str) -> Result<String, SimError> {
    value
        .get(key)
        .and_then(JsonValue::as_str)
        .map(str::to_string)
        .ok_or_else(|| {
            SimError::InvalidConfiguration(format!("{}: missing or non-string '{}'", ctx, key))
        })
}

fn number_field(value: &JsonValue, key: &str, ctx: &str) -> Result<f64, SimError> {
    let n = value.get(key).and_then(JsonValue::as_f64).ok_or_else(|| {
        SimError::InvalidConfiguration(format!("{}: missing or non-numeric '{}'", ctx, key))
    })?;
    finite(n, &format!("{}.{}", ctx, key))?;
    Ok(n)
}

fn integer_field(value: &JsonValue, key: &str, ctx: &str) -> Result<i64, SimError> {
    value.get(key).and_then(JsonValue::as_i64).ok_or_else(|| {
        SimError::InvalidConfiguration(format!("{}: missing or non-integer '{}'", ctx, key))
    })
}

fn bool_field(value: &JsonValue, key: &str, _ctx: &str) -> Option<bool> {
    value.get(key).and_then(JsonValue::as_bool)
}

fn array_field<'a>(
    value: &'a JsonValue,
    key: &str,
    ctx: &str,
) -> Result<&'a [JsonValue], SimError> {
    value.get(key).and_then(JsonValue::as_array).ok_or_else(|| {
        SimError::InvalidConfiguration(format!("{}: missing or non-array '{}'", ctx, key))
    })
}
