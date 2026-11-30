//! # world::visual — render-ready KSFO visual data (D2)
//!
//! This module parses `data/airports/ksfo_visual.json` into plain data types
//! and performs **no rendering**. It exposes runway geometry and markings,
//! taxiway centrelines, aprons, building footprints, lighting positions and
//! terrain patches. The renderer decides how to turn those primitives into a
//! picture.
//!
//! Every entity carries an explicit [`Provenance`] label. Runway centrelines
//! and thresholds are derived exactly from the verified OurAirports source;
//! taxiways/aprons/buildings are estimated; markings, lighting and terrain
//! are procedural. See `data/airports/PROVENANCE_VISUAL.md` for the licence
//! and the full classification, and `README.md` in this directory for
//! fidelity and ownership notes.

pub mod model;
pub mod parse;

use std::fmt::Write as _;

pub use model::{
    AirportVisual, BuildingKind, LightKind, LightPosition, LightRun, MarkingKind, Point2M, Point3M,
    PointLight, Provenance, ProvenanceEntry, VisualApron, VisualBuilding, VisualMarking,
    VisualReference, VisualRunway, VisualRunwayEnd, VisualTaxiway, VisualTerrainPatch,
};

use crate::json;

/// The first visual dataset shipped with the simulator (KSFO), embedded so the
/// parser is self-contained in tests and in release binaries.
pub fn default_visual_json() -> &'static str {
    include_str!("../../../../data/airports/ksfo_visual.json")
}

/// The second embedded visual dataset (EGLL / London Heathrow).
pub fn egll_visual_json() -> &'static str {
    include_str!("../../../../data/airports/egll_visual.json")
}

/// The third embedded visual dataset (LFPG / Paris Charles de Gaulle).
pub fn lfpg_visual_json() -> &'static str {
    include_str!("../../../../data/airports/lfpg_visual.json")
}

/// The fourth embedded visual dataset (KSEA / Seattle–Tacoma). Shipped under
/// `data/airports/extra/`; see [`crate::ksea_dataset_json`] for the reason.
pub fn ksea_visual_json() -> &'static str {
    include_str!("../../../../data/airports/extra/ksea_visual.json")
}

/// Load `<icao>_visual.json` from `data/airports/`, then fall back to the four
/// embedded datasets. `A320_WORLD_DATA_DIR` may override the directory.
/// This is a read-only data lookup; no `AircraftState` field is touched.
pub fn visual_json_for_icao(icao: &str) -> Result<String, String> {
    let icao = icao.trim();
    if icao.is_empty() {
        return Err("empty airport ICAO identifier".to_owned());
    }
    let file = format!("{}_visual.json", icao.to_ascii_lowercase());
    if let Ok(dir) = std::env::var("A320_WORLD_DATA_DIR") {
        if let Ok(text) = std::fs::read_to_string(std::path::PathBuf::from(dir).join(&file)) {
            return Ok(text);
        }
    }
    for base in [
        "data/airports",
        "../data/airports",
        "../../data/airports",
        "../../../data/airports",
        "../../../../data/airports",
    ] {
        if let Ok(text) = std::fs::read_to_string(std::path::PathBuf::from(base).join(&file)) {
            return Ok(text);
        }
    }
    if icao.eq_ignore_ascii_case("KSFO") {
        return Ok(default_visual_json().to_owned());
    }
    if icao.eq_ignore_ascii_case("EGLL") {
        return Ok(egll_visual_json().to_owned());
    }
    if icao.eq_ignore_ascii_case("LFPG") {
        return Ok(lfpg_visual_json().to_owned());
    }
    if icao.eq_ignore_ascii_case("KSEA") {
        return Ok(ksea_visual_json().to_owned());
    }
    Err(format!("visual dataset for '{}' not found", icao))
}

impl AirportVisual {
    /// Parse and validate a schema_version 1 visual dataset.
    pub fn from_json(text: &str) -> Result<Self, String> {
        let root = json::parse(text)?;
        let visual = parse::parse_visual(&root)?;
        visual.validate()?;
        Ok(visual)
    }

    /// Parse the shipped KSFO visual dataset.
    pub fn ksfo() -> Result<Self, String> {
        Self::from_json(default_visual_json())
    }

    /// Parse the shipped EGLL visual dataset (second licensed airport).
    pub fn egll() -> Result<Self, String> {
        Self::from_json(egll_visual_json())
    }

    /// Parse the shipped LFPG visual dataset (third licensed airport).
    pub fn lfpg() -> Result<Self, String> {
        Self::from_json(lfpg_visual_json())
    }

    /// Parse the shipped KSEA visual dataset (fourth licensed airport).
    pub fn ksea() -> Result<Self, String> {
        Self::from_json(ksea_visual_json())
    }

    /// Parse the visual dataset for an ICAO identifier, from disk or from the
    /// four embedded datasets. Returns an error for an unknown airport.
    pub fn for_icao(icao: &str) -> Result<Self, String> {
        Self::from_json(&visual_json_for_icao(icao)?)
    }

    /// Minimum visual terrain detail level to draw at a visibility radius.
    /// Coarse (level 1) tiles are only useful at long range; finer (2/3) tiles
    /// are kept for close views. Deterministic, no camera-facing state.
    pub fn min_visual_detail_for_radius(radius_m: f64) -> u8 {
        if radius_m.is_finite() && radius_m > 2_000.0 { 1 } else { 2 }
    }

    /// Select visual terrain tiles near a camera at local `[east_m, north_m]`.
    /// Tiles are retained when their bounding square intersects the visibility
    /// sphere and their detail level is enabled at this radius. Data only.
    pub fn visible_terrain_patches(
        &self,
        position_ned: &[f64; 2],
        radius_m: f64,
    ) -> Vec<VisualTerrainPatch> {
        if !radius_m.is_finite() || radius_m <= 0.0 {
            return Vec::new();
        }
        let min_detail = Self::min_visual_detail_for_radius(radius_m);
        let mut out: Vec<VisualTerrainPatch> = self
            .terrain_patches
            .iter()
            .filter(|p| p.detail_level >= min_detail)
            .filter(|p| {
                let distance = (p.center_ned[0] - position_ned[0])
                    .hypot(p.center_ned[1] - position_ned[1]);
                let half_diag = p.half_size_m * std::f64::consts::SQRT_2;
                distance - half_diag <= radius_m
            })
            .cloned()
            .collect();
        out.sort_by(|a, b| {
            a.detail_level.cmp(&b.detail_level)
                .then(a.id.cmp(&b.id))
        });
        out
    }

    /// Runway geometry and markings (contract entry point).
    pub fn runway_patches(&self) -> &[VisualRunway] {
        &self.runways
    }

    /// Building footprints and heights (contract entry point).
    pub fn building_patches(&self) -> &[VisualBuilding] {
        &self.buildings
    }

    pub fn taxiway_patches(&self) -> &[VisualTaxiway] {
        &self.taxiways
    }
    pub fn apron_patches(&self) -> &[VisualApron] {
        &self.aprons
    }
    pub fn terrain_patches(&self) -> &[VisualTerrainPatch] {
        &self.terrain_patches
    }
    pub fn light_runs(&self) -> &[LightRun] {
        &self.light_runs
    }
    pub fn point_lights(&self) -> &[PointLight] {
        &self.point_lights
    }
    pub fn provenance_legend(&self) -> &[ProvenanceEntry] {
        &self.provenance_legend
    }

    /// Every marking in runways and taxiways, in dataset order.
    pub fn markings(&self) -> Vec<&VisualMarking> {
        self.runways
            .iter()
            .flat_map(|r| r.markings.iter())
            .chain(self.taxiways.iter().flat_map(|t| t.markings.iter()))
            .collect()
    }

    /// Expand the compact light runs into explicit, deterministic
    /// [`LightPosition`] values and append the explicitly positioned lights.
    /// The result is ordered by run, then by index along the run.
    pub fn light_positions(&self) -> Vec<LightPosition> {
        let mut out = Vec::new();
        for run in &self.light_runs {
            let kind = &run.kind;
            let color = &run.color;
            let provenance = run.provenance;
            if run.count == 1 {
                out.push(LightPosition {
                    id: run.id.clone(),
                    kind: kind.clone(),
                    color: color.clone(),
                    position_ned: [run.start_ned[0], run.start_ned[1], run.up_m],
                    provenance,
                });
                continue;
            }
            let denom = (run.count - 1) as f64;
            for i in 0..run.count {
                let t = i as f64 / denom;
                out.push(LightPosition {
                    id: format!("{}[{i}]", run.id),
                    kind: kind.clone(),
                    color: color.clone(),
                    position_ned: [
                        run.start_ned[0] + t * (run.end_ned[0] - run.start_ned[0]),
                        run.start_ned[1] + t * (run.end_ned[1] - run.start_ned[1]),
                        run.up_m,
                    ],
                    provenance,
                });
            }
        }
        for light in &self.point_lights {
            out.push(LightPosition {
                id: light.id.clone(),
                kind: light.kind.clone(),
                color: light.color.clone(),
                position_ned: light.position_ned,
                provenance: light.provenance,
            });
        }
        out
    }

    /// Structural validation of the parsed data. Called by [`Self::from_json`]
    /// and kept public so callers can re-check a cloned dataset cheaply.
    pub fn validate(&self) -> Result<(), String> {
        let legend: Vec<Provenance> = self.provenance_legend.iter().map(|e| e.label).collect();
        for p in &legend {
            if legend.iter().filter(|q| *q == p).count() != 1 {
                return Err(format!(
                    "duplicate provenance legend entry '{}'",
                    p.as_str()
                ));
            }
        }
        let mut ids: Vec<String> = Vec::new();
        let mut claim = |id: &str| -> Result<(), String> {
            if id.is_empty() {
                return Err("empty entity id".to_owned());
            }
            if ids.iter().any(|s| s == id) {
                return Err(format!("duplicate entity id '{id}'"));
            }
            ids.push(id.to_owned());
            Ok(())
        };
        let check_prov = |p: Provenance| -> Result<(), String> {
            if legend.contains(&p) {
                Ok(())
            } else {
                Err(format!("provenance '{}' missing from legend", p.as_str()))
            }
        };

        for r in &self.runways {
            claim(&r.id)?;
            check_prov(r.provenance)?;
            if r.width_m <= 0.0 || !r.width_m.is_finite() {
                return Err(format!("runway '{}': invalid width", r.id));
            }
            let [a, b] = r.centerline_ned;
            if dist2(a, b) <= 0.0 {
                return Err(format!("runway '{}': zero-length centreline", r.id));
            }
            if r.ends[0].threshold_ned != a || r.ends[1].threshold_ned != b {
                return Err(format!(
                    "runway '{}': centreline does not match thresholds",
                    r.id
                ));
            }
            for end in &r.ends {
                check_prov(end.provenance)?;
                if !(0.0..360.0).contains(&end.heading_true_deg) {
                    return Err(format!(
                        "runway '{}': end '{}' heading out of range",
                        r.id, end.id
                    ));
                }
                if end.displaced_threshold_m < 0.0 {
                    return Err(format!("runway '{}': negative displaced threshold", r.id));
                }
            }
            for m in &r.markings {
                check_marking(m, &mut claim, &check_prov)?;
            }
        }
        for t in &self.taxiways {
            claim(&t.id)?;
            check_prov(t.provenance)?;
            if t.width_m <= 0.0 || t.centerline_ned.len() < 2 {
                return Err(format!("taxiway '{}': invalid centreline or width", t.id));
            }
            for m in &t.markings {
                check_marking(m, &mut claim, &check_prov)?;
            }
        }
        for a in &self.aprons {
            claim(&a.id)?;
            check_prov(a.provenance)?;
            if polygon_area(&a.polygon_ned) <= 1.0 {
                return Err(format!("apron '{}': degenerate polygon", a.id));
            }
        }
        for b in &self.buildings {
            claim(&b.id)?;
            check_prov(b.provenance)?;
            if b.height_m <= 0.0 || polygon_area(&b.footprint_ned) <= 1.0 {
                return Err(format!("building '{}': invalid footprint or height", b.id));
            }
        }
        for run in &self.light_runs {
            claim(&run.id)?;
            check_prov(run.provenance)?;
            if run.spacing_m <= 0.0 || run.count < 1 {
                return Err(format!("light run '{}': invalid spacing or count", run.id));
            }
            if run.count > 1 && dist2(run.start_ned, run.end_ned) <= 0.0 {
                return Err(format!("light run '{}': zero-length segment", run.id));
            }
            // The nominal spacing must agree with the exact pitch used by
            // `light_positions` (the generator derives count from spacing).
            if run.count > 1 {
                let pitch = dist2(run.start_ned, run.end_ned) / (run.count - 1) as f64;
                if (pitch - run.spacing_m).abs() > run.spacing_m * 0.02 + 0.01 {
                    return Err(format!("light run '{}': nominal spacing mismatch", run.id));
                }
            }
        }
        for light in &self.point_lights {
            claim(&light.id)?;
            check_prov(light.provenance)?;
        }
        for p in &self.terrain_patches {
            claim(&p.id)?;
            check_prov(p.provenance)?;
            if p.half_size_m <= 0.0 || !(1..=3).contains(&p.detail_level) {
                return Err(format!(
                    "terrain patch '{}': invalid extent or detail",
                    p.id
                ));
            }
        }
        Ok(())
    }

    /// Stable 64-bit fingerprint (hex) of every value in the dataset, for
    /// deterministic-output checks. No hashing of pointer addresses or map
    /// iteration order; float fields are formatted to the dataset's millimetre
    /// resolution before hashing.
    pub fn canonical_fingerprint(&self) -> String {
        let text = self.canonical_text();
        let mut h = 0xcbf2_9ce4_8422_2325_u64; // FNV-1a 64-bit offset basis
        for b in text.as_bytes() {
            h ^= *b as u64;
            h = h.wrapping_mul(0x0100_0000_01b3);
        }
        format!("{h:016x}")
    }

    fn canonical_text(&self) -> String {
        let mut s = String::new();
        let _ = writeln!(
            s,
            "v1|{}|{}|{}|{:.6}|{:.6}|{:.6}|{}",
            self.id,
            self.airport_icao,
            self.source_dataset,
            self.reference.latitude_deg,
            self.reference.longitude_deg,
            self.reference.elevation_m,
            self.licence
        );
        let _ = writeln!(s, "FRAME|{}", self.coordinate_frame);
        for e in &self.provenance_legend {
            let _ = writeln!(s, "LEG|{}|{}", e.label.as_str(), e.description);
        }
        for r in &self.runways {
            let _ = writeln!(
                s,
                "RWY|{}|{}|{}|{:.3}",
                r.id,
                r.provenance.as_str(),
                r.surface.code(),
                r.width_m
            );
            write_pt2(&mut s, r.centerline_ned[0]);
            write_pt2(&mut s, r.centerline_ned[1]);
            for e in &r.ends {
                let _ = writeln!(
                    s,
                    "END|{}|{}|{:.3}|{:.3}|{:.3}",
                    e.id,
                    e.provenance.as_str(),
                    e.elevation_m,
                    e.heading_true_deg,
                    e.displaced_threshold_m
                );
                write_pt2(&mut s, e.threshold_ned);
            }
            write_marking(&mut s, &r.markings);
        }
        for t in &self.taxiways {
            let _ = writeln!(
                s,
                "TWY|{}|{}|{}|{:.3}|{}",
                t.id,
                t.provenance.as_str(),
                t.surface.code(),
                t.width_m,
                t.name
            );
            for p in &t.centerline_ned {
                write_pt2(&mut s, *p);
            }
            write_marking(&mut s, &t.markings);
        }
        for a in &self.aprons {
            let _ = writeln!(
                s,
                "APR|{}|{}|{}|{}",
                a.id,
                a.provenance.as_str(),
                a.surface.code(),
                a.name
            );
            for p in &a.polygon_ned {
                write_pt2(&mut s, *p);
            }
        }
        for b in &self.buildings {
            let _ = writeln!(
                s,
                "BLD|{}|{}|{}|{}|{:.3}|{}",
                b.id,
                b.provenance.as_str(),
                b.kind.as_str(),
                b.name,
                b.height_m,
                b.color_hint
            );
            for p in &b.footprint_ned {
                write_pt2(&mut s, *p);
            }
        }
        for r in &self.light_runs {
            let _ = writeln!(
                s,
                "LRN|{}|{}|{}|{}|{:.3}|{:.3}|{}",
                r.id,
                r.provenance.as_str(),
                r.kind.as_str(),
                r.color,
                r.spacing_m,
                r.up_m,
                r.count
            );
            write_pt2(&mut s, r.start_ned);
            write_pt2(&mut s, r.end_ned);
        }
        for l in &self.point_lights {
            let _ = writeln!(
                s,
                "LPT|{}|{}|{}|{}",
                l.id,
                l.provenance.as_str(),
                l.kind.as_str(),
                l.color
            );
            write_pt3(&mut s, l.position_ned);
        }
        for p in &self.terrain_patches {
            let _ = writeln!(
                s,
                "TRN|{}|{}|{}|{:.3}|{:.3}|{}",
                p.id,
                p.provenance.as_str(),
                p.surface.code(),
                p.half_size_m,
                p.mean_elevation_m,
                p.detail_level
            );
            write_pt2(&mut s, p.center_ned);
        }
        s
    }
}

fn dist2(a: Point2M, b: Point2M) -> f64 {
    (a[0] - b[0]).hypot(a[1] - b[1])
}

fn polygon_area(poly: &[Point2M]) -> f64 {
    if poly.len() < 3 {
        return 0.0;
    }
    let mut twice = 0.0;
    for i in 0..poly.len() {
        let a = poly[i];
        let b = poly[(i + 1) % poly.len()];
        twice += a[0] * b[1] - b[0] * a[1];
    }
    twice.abs() * 0.5
}

fn check_marking<F, G>(m: &VisualMarking, mut claim: F, check_prov: &G) -> Result<(), String>
where
    F: FnMut(&str) -> Result<(), String>,
    G: Fn(Provenance) -> Result<(), String>,
{
    claim(&m.id)?;
    check_prov(m.provenance)?;
    for line in &m.lines {
        if line.len() < 2 {
            return Err(format!("marking '{}': degenerate line", m.id));
        }
    }
    for area in &m.areas {
        if area.len() < 3 {
            return Err(format!("marking '{}': degenerate area", m.id));
        }
    }
    Ok(())
}

fn write_pt2(s: &mut String, p: Point2M) {
    let _ = writeln!(s, "P2|{:.3}|{:.3}", p[0], p[1]);
}
fn write_pt3(s: &mut String, p: Point3M) {
    let _ = writeln!(s, "P3|{:.3}|{:.3}|{:.3}", p[0], p[1], p[2]);
}
fn write_marking(s: &mut String, marks: &[VisualMarking]) {
    for m in marks {
        let _ = writeln!(
            s,
            "MK|{}|{}|{}|{}|{:.3}|{}|{}",
            m.id,
            m.provenance.as_str(),
            m.kind.as_str(),
            m.color,
            m.width_m,
            m.label.as_deref().unwrap_or("-"),
            m.lines.len()
        );
        for line in &m.lines {
            let _ = write!(s, "LN|");
            for p in line {
                let _ = write!(s, "{:.3},{:.3};", p[0], p[1]);
            }
            let _ = writeln!(s);
        }
        for area in &m.areas {
            let _ = write!(s, "AR|");
            for p in area {
                let _ = write!(s, "{:.3},{:.3};", p[0], p[1]);
            }
            let _ = writeln!(s);
        }
    }
}

#[cfg(test)]
mod tests;
