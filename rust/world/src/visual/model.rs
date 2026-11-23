//! Rendering-agnostic data model for the KSFO visual dataset.
//!
//! Every type here is plain data: no draw calls, no GPU handles, no camera
//! logic. The renderer owns all decisions about how to turn these primitives
//! into triangles or lines. Numeric units are part of the type documentation
//! (INTERFACES.md §7).
//!
//! Geometry is expressed in the airport-local frame documented by
//! `coordinate_frame` in the JSON: horizontal `east_m` / `north_m` relative to
//! the published airport reference point, and `up_m` (metres above the
//! reference elevation, positive upward) for 3-D point positions.

use crate::model::Surface;

/// A horizontal point `[east_m, north_m]` in the airport-local frame.
pub type Point2M = [f64; 2];
/// A point `[east_m, north_m, up_m]`; the third component is height above the
/// reference elevation in metres, positive **up** (not NED down).
pub type Point3M = [f64; 3];

/// Provenance classification carried by every geometry entity in the dataset.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum Provenance {
    /// Computed exactly from verified published source fields.
    VerifiedSourceDerived,
    /// Hand-approximated layout; illustrative, not survey data.
    Estimated,
    /// Deterministic rules applied to other geometry; no external source.
    Procedural,
    /// Reserved for future render-only stand-ins (unused in v1).
    Placeholder,
}

impl Provenance {
    pub const ALL: [Provenance; 4] = [
        Provenance::VerifiedSourceDerived,
        Provenance::Estimated,
        Provenance::Procedural,
        Provenance::Placeholder,
    ];

    pub fn as_str(self) -> &'static str {
        match self {
            Provenance::VerifiedSourceDerived => "verified_source_derived",
            Provenance::Estimated => "estimated",
            Provenance::Procedural => "procedural",
            Provenance::Placeholder => "placeholder",
        }
    }

    pub fn parse(s: &str) -> Result<Self, String> {
        match s {
            "verified_source_derived" => Ok(Provenance::VerifiedSourceDerived),
            "estimated" => Ok(Provenance::Estimated),
            "procedural" => Ok(Provenance::Procedural),
            "placeholder" => Ok(Provenance::Placeholder),
            other => Err(format!("unknown provenance label '{other}'")),
        }
    }
}

/// One entry of the dataset's provenance legend.
#[derive(Clone, Debug, PartialEq)]
pub struct ProvenanceEntry {
    pub label: Provenance,
    pub description: String,
}

/// Geodetic reference point to which all local coordinates are relative.
#[derive(Copy, Clone, Debug, PartialEq)]
pub struct VisualReference {
    pub latitude_deg: f64,
    pub longitude_deg: f64,
    pub elevation_m: f64,
}

/// The published identifier and local position of one runway threshold.
#[derive(Clone, Debug, PartialEq)]
pub struct VisualRunwayEnd {
    pub id: String,
    pub threshold_ned: Point2M,
    pub elevation_m: f64,
    /// True heading in [0, 360).
    pub heading_true_deg: f64,
    pub displaced_threshold_m: f64,
    pub provenance: Provenance,
}

/// Semantic type of a runway/taxiway marking.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum MarkingKind {
    Centerline,
    Threshold,
    AimingPoint,
    TouchdownZone,
    Edge,
    Designator,
    TaxiwayCenterline,
    Other(String),
}

impl MarkingKind {
    pub fn parse(s: &str) -> Self {
        match s {
            "centerline" => MarkingKind::Centerline,
            "threshold" => MarkingKind::Threshold,
            "aiming_point" => MarkingKind::AimingPoint,
            "touchdown_zone" => MarkingKind::TouchdownZone,
            "edge" => MarkingKind::Edge,
            "designator" => MarkingKind::Designator,
            "taxiway_centerline" => MarkingKind::TaxiwayCenterline,
            other => MarkingKind::Other(other.to_owned()),
        }
    }
    pub fn as_str(&self) -> &str {
        match self {
            MarkingKind::Centerline => "centerline",
            MarkingKind::Threshold => "threshold",
            MarkingKind::AimingPoint => "aiming_point",
            MarkingKind::TouchdownZone => "touchdown_zone",
            MarkingKind::Edge => "edge",
            MarkingKind::Designator => "designator",
            MarkingKind::TaxiwayCenterline => "taxiway_centerline",
            MarkingKind::Other(s) => s.as_str(),
        }
    }
}

/// A set of marking primitives sharing one style (colour, line width).
#[derive(Clone, Debug, PartialEq)]
pub struct VisualMarking {
    pub id: String,
    pub kind: MarkingKind,
    /// Renderer hint: plain colour name, not a texture.
    pub color: String,
    pub width_m: f64,
    /// Stroke paths; each path has at least two points.
    pub lines: Vec<Vec<Point2M>>,
    /// Filled polygons; each has at least three points.
    pub areas: Vec<Vec<Point2M>>,
    /// Text for a runway designator; the renderer owns glyph geometry.
    pub label: Option<String>,
    pub provenance: Provenance,
}

/// A runway: verified centreline plus procedural markings.
#[derive(Clone, Debug, PartialEq)]
pub struct VisualRunway {
    pub id: String,
    pub surface: Surface,
    pub width_m: f64,
    /// `[threshold A, threshold B]` in local coordinates.
    pub centerline_ned: [Point2M; 2],
    pub ends: [VisualRunwayEnd; 2],
    pub markings: Vec<VisualMarking>,
    pub provenance: Provenance,
}

/// A taxiway centreline (estimated geometry from the base dataset).
#[derive(Clone, Debug, PartialEq)]
pub struct VisualTaxiway {
    pub id: String,
    pub name: String,
    pub surface: Surface,
    pub width_m: f64,
    pub centerline_ned: Vec<Point2M>,
    pub markings: Vec<VisualMarking>,
    pub provenance: Provenance,
}

/// A paved apron polygon (estimated layout).
#[derive(Clone, Debug, PartialEq)]
pub struct VisualApron {
    pub id: String,
    pub name: String,
    pub surface: Surface,
    pub polygon_ned: Vec<Point2M>,
    pub provenance: Provenance,
}

/// Semantic type of a building footprint.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum BuildingKind {
    Terminal,
    Cargo,
    Tower,
    Service,
    Other(String),
}

impl BuildingKind {
    pub fn parse(s: &str) -> Self {
        match s {
            "terminal" => BuildingKind::Terminal,
            "cargo" => BuildingKind::Cargo,
            "tower" => BuildingKind::Tower,
            "service" => BuildingKind::Service,
            other => BuildingKind::Other(other.to_owned()),
        }
    }
    pub fn as_str(&self) -> &str {
        match self {
            BuildingKind::Terminal => "terminal",
            BuildingKind::Cargo => "cargo",
            BuildingKind::Tower => "tower",
            BuildingKind::Service => "service",
            BuildingKind::Other(s) => s.as_str(),
        }
    }
}

/// A simple extruded building footprint (estimated layout / height).
#[derive(Clone, Debug, PartialEq)]
pub struct VisualBuilding {
    pub id: String,
    pub name: String,
    pub kind: BuildingKind,
    pub footprint_ned: Vec<Point2M>,
    pub height_m: f64,
    /// Renderer colour hint (`#rrggbb`); not a material or texture.
    pub color_hint: String,
    pub provenance: Provenance,
}

/// Semantic type of a light.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum LightKind {
    RunwayEdge,
    Threshold,
    RunwayEnd,
    Approach,
    TaxiwayCenterline,
    Beacon,
    Obstruction,
    Other(String),
}

impl LightKind {
    pub fn parse(s: &str) -> Self {
        match s {
            "runway_edge" => LightKind::RunwayEdge,
            "threshold" => LightKind::Threshold,
            "runway_end" => LightKind::RunwayEnd,
            "approach" => LightKind::Approach,
            "taxiway_centerline" => LightKind::TaxiwayCenterline,
            "beacon" => LightKind::Beacon,
            "obstruction" => LightKind::Obstruction,
            other => LightKind::Other(other.to_owned()),
        }
    }
    pub fn as_str(&self) -> &str {
        match self {
            LightKind::RunwayEdge => "runway_edge",
            LightKind::Threshold => "threshold",
            LightKind::RunwayEnd => "runway_end",
            LightKind::Approach => "approach",
            LightKind::TaxiwayCenterline => "taxiway_centerline",
            LightKind::Beacon => "beacon",
            LightKind::Obstruction => "obstruction",
            LightKind::Other(s) => s.as_str(),
        }
    }
}

/// A compact, parameterised run of lights along a straight segment. Expanded
/// into explicit [`LightPosition`] values by
/// [`crate::visual::AirportVisual::light_positions`].
#[derive(Clone, Debug, PartialEq)]
pub struct LightRun {
    pub id: String,
    pub kind: LightKind,
    pub color: String,
    pub start_ned: Point2M,
    pub end_ned: Point2M,
    /// Nominal spacing; the exact pitch is `|end-start| / (count-1)`.
    pub spacing_m: f64,
    pub count: usize,
    pub up_m: f64,
    pub provenance: Provenance,
}

/// A single, explicitly positioned light.
#[derive(Clone, Debug, PartialEq)]
pub struct PointLight {
    pub id: String,
    pub kind: LightKind,
    pub color: String,
    pub position_ned: Point3M,
    pub provenance: Provenance,
}

/// One expanded light position, ready for a renderer to place a point light.
#[derive(Clone, Debug, PartialEq)]
pub struct LightPosition {
    pub id: String,
    pub kind: LightKind,
    pub color: String,
    pub position_ned: Point3M,
    pub provenance: Provenance,
}

/// An illustrative terrain tile. Data only; no mesh is generated here.
#[derive(Clone, Debug, PartialEq)]
pub struct VisualTerrainPatch {
    pub id: String,
    pub center_ned: Point2M,
    pub half_size_m: f64,
    pub mean_elevation_m: f64,
    pub surface: Surface,
    /// 3 = finest, 2 = medium, 1 = coarse (matches `TerrainPatch`).
    pub detail_level: u8,
    pub provenance: Provenance,
}

/// The complete parsed visual dataset for one airport.
#[derive(Clone, Debug, PartialEq)]
pub struct AirportVisual {
    pub id: String,
    pub airport_icao: String,
    pub source_dataset: String,
    pub coordinate_frame: String,
    pub reference: VisualReference,
    pub licence: String,
    pub provenance_legend: Vec<ProvenanceEntry>,
    pub runways: Vec<VisualRunway>,
    pub taxiways: Vec<VisualTaxiway>,
    pub aprons: Vec<VisualApron>,
    pub buildings: Vec<VisualBuilding>,
    pub light_runs: Vec<LightRun>,
    pub point_lights: Vec<PointLight>,
    pub terrain_patches: Vec<VisualTerrainPatch>,
}
