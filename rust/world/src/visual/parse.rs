//! Strict JSON -> [`AirportVisual`] conversion for schema_version 1.
//!
//! This module only produces data. It reuses the crate's dependency-free JSON
//! reader and rejects malformed geometry (non-finite numbers, degenerate
//! polylines/polygons, bad provenance labels) so the renderer never has to
//! defend against broken data.

use crate::json::Json;
use crate::model::Surface;

use super::model::{
    AirportVisual, BuildingKind, LightKind, LightRun, MarkingKind, Point2M, Point3M, PointLight,
    Provenance, ProvenanceEntry, VisualApron, VisualBuilding, VisualMarking, VisualReference,
    VisualRunway, VisualRunwayEnd, VisualTaxiway, VisualTerrainPatch,
};

fn req<'a>(v: &'a Json, key: &str, ctx: &str) -> Result<&'a Json, String> {
    v.get(key)
        .ok_or_else(|| format!("{ctx}: missing field '{key}'"))
}
fn req_str(v: &Json, key: &str, ctx: &str) -> Result<String, String> {
    req(v, key, ctx)?
        .as_str()
        .map(str::to_owned)
        .ok_or_else(|| format!("{ctx}: field '{key}' must be a string"))
}
fn opt_str(v: &Json, key: &str) -> Option<String> {
    v.get(key)
        .and_then(Json::as_str)
        .map(str::to_owned)
        .filter(|s| !s.is_empty())
}
fn req_f64(v: &Json, key: &str, ctx: &str) -> Result<f64, String> {
    let n = req(v, key, ctx)?
        .as_f64()
        .ok_or_else(|| format!("{ctx}: field '{key}' must be a number"))?;
    if !n.is_finite() {
        return Err(format!("{ctx}: field '{key}' is not finite"));
    }
    Ok(n)
}
fn opt_f64(v: &Json, key: &str, default: f64) -> f64 {
    v.get(key)
        .and_then(Json::as_f64)
        .filter(|n| n.is_finite())
        .unwrap_or(default)
}
fn req_usize(v: &Json, key: &str, ctx: &str) -> Result<usize, String> {
    let n = req_f64(v, key, ctx)?;
    if n < 1.0 || n.fract() != 0.0 || n > usize::MAX as f64 {
        return Err(format!("{ctx}: field '{key}' must be a positive integer"));
    }
    Ok(n as usize)
}
fn req_array<'a>(v: &'a Json, key: &str, ctx: &str) -> Result<&'a [Json], String> {
    req(v, key, ctx)?
        .as_array()
        .ok_or_else(|| format!("{ctx}: field '{key}' must be an array"))
}

fn point2(v: &Json, ctx: &str) -> Result<Point2M, String> {
    let a = v
        .as_array()
        .ok_or_else(|| format!("{ctx}: expected [east_m, north_m]"))?;
    if a.len() != 2 {
        return Err(format!("{ctx}: expected 2 coordinates, got {}", a.len()));
    }
    let e = a[0]
        .as_f64()
        .filter(|n| n.is_finite())
        .ok_or_else(|| format!("{ctx}: east_m is not a finite number"))?;
    let n = a[1]
        .as_f64()
        .filter(|n| n.is_finite())
        .ok_or_else(|| format!("{ctx}: north_m is not a finite number"))?;
    Ok([e, n])
}
fn point3(v: &Json, ctx: &str) -> Result<Point3M, String> {
    let a = v
        .as_array()
        .ok_or_else(|| format!("{ctx}: expected [east_m, north_m, up_m]"))?;
    if a.len() != 3 {
        return Err(format!("{ctx}: expected 3 coordinates, got {}", a.len()));
    }
    let e = a[0]
        .as_f64()
        .filter(|n| n.is_finite())
        .ok_or_else(|| format!("{ctx}: east_m is not a finite number"))?;
    let n = a[1]
        .as_f64()
        .filter(|n| n.is_finite())
        .ok_or_else(|| format!("{ctx}: north_m is not a finite number"))?;
    let u = a[2]
        .as_f64()
        .filter(|n| n.is_finite())
        .ok_or_else(|| format!("{ctx}: up_m is not a finite number"))?;
    Ok([e, n, u])
}
fn point2_array(items: &[Json], ctx: &str) -> Result<Vec<Point2M>, String> {
    items
        .iter()
        .enumerate()
        .map(|(i, p)| point2(p, &format!("{ctx}[{i}]")))
        .collect()
}
fn provenance(v: &Json, ctx: &str) -> Result<Provenance, String> {
    Provenance::parse(&req_str(v, "provenance", ctx)?)
}
fn surface(v: &Json, key: &str, ctx: &str) -> Result<Surface, String> {
    Ok(Surface::from_code(&req_str(v, key, ctx)?))
}

fn parse_marking(v: &Json, ctx: &str) -> Result<VisualMarking, String> {
    let lines_raw = req_array(v, "lines", ctx)?;
    let mut lines = Vec::with_capacity(lines_raw.len());
    for (i, line) in lines_raw.iter().enumerate() {
        let pts = point2_array(
            line.as_array()
                .ok_or_else(|| format!("{ctx}.lines[{i}]: expected array"))?,
            &format!("{ctx}.lines[{i}]"),
        )?;
        if pts.len() < 2 {
            return Err(format!(
                "{ctx}.lines[{i}]: a stroke needs at least 2 points"
            ));
        }
        lines.push(pts);
    }
    let areas_raw = req_array(v, "areas", ctx)?;
    let mut areas = Vec::with_capacity(areas_raw.len());
    for (i, area) in areas_raw.iter().enumerate() {
        let pts = point2_array(
            area.as_array()
                .ok_or_else(|| format!("{ctx}.areas[{i}]: expected array"))?,
            &format!("{ctx}.areas[{i}]"),
        )?;
        if pts.len() < 3 {
            return Err(format!(
                "{ctx}.areas[{i}]: a polygon needs at least 3 points"
            ));
        }
        areas.push(pts);
    }
    Ok(VisualMarking {
        id: req_str(v, "id", ctx)?,
        kind: MarkingKind::parse(&req_str(v, "kind", ctx)?),
        color: req_str(v, "color", ctx)?,
        width_m: req_f64(v, "width_m", ctx)?,
        lines,
        areas,
        label: opt_str(v, "label"),
        provenance: provenance(v, ctx)?,
    })
}

fn parse_markings(v: &Json, ctx: &str) -> Result<Vec<VisualMarking>, String> {
    req_array(v, "markings", ctx)?
        .iter()
        .enumerate()
        .map(|(i, m)| parse_marking(m, &format!("{ctx}.markings[{i}]")))
        .collect()
}

fn parse_end(v: &Json, ctx: &str) -> Result<VisualRunwayEnd, String> {
    Ok(VisualRunwayEnd {
        id: req_str(v, "id", ctx)?,
        threshold_ned: point2(
            req(v, "threshold_ned", ctx)?,
            &format!("{ctx}.threshold_ned"),
        )?,
        elevation_m: req_f64(v, "elevation_m", ctx)?,
        heading_true_deg: req_f64(v, "heading_true_deg", ctx)?,
        displaced_threshold_m: opt_f64(v, "displaced_threshold_m", 0.0),
        provenance: provenance(v, ctx)?,
    })
}

fn parse_runway(v: &Json, ctx: &str) -> Result<VisualRunway, String> {
    let ends = req_array(v, "ends", ctx)?;
    if ends.len() != 2 {
        return Err(format!("{ctx}: a runway must have exactly two ends"));
    }
    let cl = req_array(v, "centerline_ned", ctx)?;
    if cl.len() != 2 {
        return Err(format!(
            "{ctx}: centerline_ned must have exactly two points"
        ));
    }
    Ok(VisualRunway {
        id: req_str(v, "id", ctx)?,
        surface: surface(v, "surface", ctx)?,
        width_m: req_f64(v, "width_m", ctx)?,
        centerline_ned: [
            point2(&cl[0], &format!("{ctx}.centerline_ned[0]"))?,
            point2(&cl[1], &format!("{ctx}.centerline_ned[1]"))?,
        ],
        ends: [
            parse_end(&ends[0], &format!("{ctx}.ends[0]"))?,
            parse_end(&ends[1], &format!("{ctx}.ends[1]"))?,
        ],
        markings: parse_markings(v, ctx)?,
        provenance: provenance(v, ctx)?,
    })
}

fn parse_taxiway(v: &Json, ctx: &str) -> Result<VisualTaxiway, String> {
    let line = point2_array(
        req_array(v, "centerline_ned", ctx)?,
        &format!("{ctx}.centerline_ned"),
    )?;
    if line.len() < 2 {
        return Err(format!(
            "{ctx}: a taxiway centreline needs at least 2 points"
        ));
    }
    Ok(VisualTaxiway {
        id: req_str(v, "id", ctx)?,
        name: req_str(v, "name", ctx)?,
        surface: surface(v, "surface", ctx)?,
        width_m: req_f64(v, "width_m", ctx)?,
        centerline_ned: line,
        markings: parse_markings(v, ctx)?,
        provenance: provenance(v, ctx)?,
    })
}

fn parse_apron(v: &Json, ctx: &str) -> Result<VisualApron, String> {
    let poly = point2_array(
        req_array(v, "polygon_ned", ctx)?,
        &format!("{ctx}.polygon_ned"),
    )?;
    if poly.len() < 3 {
        return Err(format!("{ctx}: an apron polygon needs at least 3 points"));
    }
    Ok(VisualApron {
        id: req_str(v, "id", ctx)?,
        name: req_str(v, "name", ctx)?,
        surface: surface(v, "surface", ctx)?,
        polygon_ned: poly,
        provenance: provenance(v, ctx)?,
    })
}

fn parse_building(v: &Json, ctx: &str) -> Result<VisualBuilding, String> {
    let poly = point2_array(
        req_array(v, "footprint_ned", ctx)?,
        &format!("{ctx}.footprint_ned"),
    )?;
    if poly.len() < 3 {
        return Err(format!(
            "{ctx}: a building footprint needs at least 3 points"
        ));
    }
    Ok(VisualBuilding {
        id: req_str(v, "id", ctx)?,
        name: req_str(v, "name", ctx)?,
        kind: BuildingKind::parse(&req_str(v, "kind", ctx)?),
        footprint_ned: poly,
        height_m: req_f64(v, "height_m", ctx)?,
        color_hint: req_str(v, "color_hint", ctx)?,
        provenance: provenance(v, ctx)?,
    })
}

fn parse_light_run(v: &Json, ctx: &str) -> Result<LightRun, String> {
    Ok(LightRun {
        id: req_str(v, "id", ctx)?,
        kind: LightKind::parse(&req_str(v, "kind", ctx)?),
        color: req_str(v, "color", ctx)?,
        start_ned: point2(req(v, "start_ned", ctx)?, &format!("{ctx}.start_ned"))?,
        end_ned: point2(req(v, "end_ned", ctx)?, &format!("{ctx}.end_ned"))?,
        spacing_m: req_f64(v, "spacing_m", ctx)?,
        count: req_usize(v, "count", ctx)?,
        up_m: req_f64(v, "up_m", ctx)?,
        provenance: provenance(v, ctx)?,
    })
}

fn parse_point_light(v: &Json, ctx: &str) -> Result<PointLight, String> {
    Ok(PointLight {
        id: req_str(v, "id", ctx)?,
        kind: LightKind::parse(&req_str(v, "kind", ctx)?),
        color: req_str(v, "color", ctx)?,
        position_ned: point3(req(v, "position_ned", ctx)?, &format!("{ctx}.position_ned"))?,
        provenance: provenance(v, ctx)?,
    })
}

fn parse_terrain_patch(v: &Json, ctx: &str) -> Result<VisualTerrainPatch, String> {
    let level = req_f64(v, "detail_level", ctx)?;
    if level < 1.0 || level > 3.0 || level.fract() != 0.0 {
        return Err(format!("{ctx}: detail_level must be 1, 2 or 3"));
    }
    Ok(VisualTerrainPatch {
        id: req_str(v, "id", ctx)?,
        center_ned: point2(req(v, "center_ned", ctx)?, &format!("{ctx}.center_ned"))?,
        half_size_m: req_f64(v, "half_size_m", ctx)?,
        mean_elevation_m: req_f64(v, "mean_elevation_m", ctx)?,
        surface: surface(v, "surface", ctx)?,
        detail_level: level as u8,
        provenance: provenance(v, ctx)?,
    })
}

fn parse_legend(v: &Json, ctx: &str) -> Result<Vec<ProvenanceEntry>, String> {
    let Json::Object(obj) = v else {
        return Err(format!("{ctx}: expected object"));
    };
    obj.iter()
        .map(|(label, desc)| {
            Ok(ProvenanceEntry {
                label: Provenance::parse(label).map_err(|e| format!("{ctx}: {e}"))?,
                description: desc
                    .as_str()
                    .ok_or_else(|| format!("{ctx}.{label}: expected string"))?
                    .to_owned(),
            })
        })
        .collect()
}

/// Parse a schema_version 1 visual dataset root into the typed model.
pub fn parse_visual(root: &Json) -> Result<AirportVisual, String> {
    let version = req_f64(root, "schema_version", "root")?;
    if (version - 1.0).abs() > f64::EPSILON {
        return Err(format!("unsupported schema_version {version} (expected 1)"));
    }
    let v = req(root, "visual_dataset", "root")?;
    let ctx = "visual_dataset";
    let reference = req(v, "reference", ctx)?;
    let ref_ctx = format!("{ctx}.reference");
    Ok(AirportVisual {
        id: req_str(v, "id", ctx)?,
        airport_icao: req_str(v, "airport_icao", ctx)?,
        source_dataset: req_str(v, "source_dataset", ctx)?,
        coordinate_frame: req_str(v, "coordinate_frame", ctx)?,
        reference: VisualReference {
            latitude_deg: req_f64(reference, "latitude_deg", &ref_ctx)?,
            longitude_deg: req_f64(reference, "longitude_deg", &ref_ctx)?,
            elevation_m: req_f64(reference, "elevation_m", &ref_ctx)?,
        },
        licence: req_str(v, "licence", ctx)?,
        provenance_legend: parse_legend(
            req(v, "provenance_legend", ctx)?,
            &format!("{ctx}.provenance_legend"),
        )?,
        runways: req_array(v, "runways", ctx)?
            .iter()
            .enumerate()
            .map(|(i, r)| parse_runway(r, &format!("{ctx}.runways[{i}]")))
            .collect::<Result<_, _>>()?,
        taxiways: req_array(v, "taxiways", ctx)?
            .iter()
            .enumerate()
            .map(|(i, t)| parse_taxiway(t, &format!("{ctx}.taxiways[{i}]")))
            .collect::<Result<_, _>>()?,
        aprons: req_array(v, "aprons", ctx)?
            .iter()
            .enumerate()
            .map(|(i, a)| parse_apron(a, &format!("{ctx}.aprons[{i}]")))
            .collect::<Result<_, _>>()?,
        buildings: req_array(v, "buildings", ctx)?
            .iter()
            .enumerate()
            .map(|(i, b)| parse_building(b, &format!("{ctx}.buildings[{i}]")))
            .collect::<Result<_, _>>()?,
        light_runs: req_array(v, "light_runs", ctx)?
            .iter()
            .enumerate()
            .map(|(i, l)| parse_light_run(l, &format!("{ctx}.light_runs[{i}]")))
            .collect::<Result<_, _>>()?,
        point_lights: req_array(v, "point_lights", ctx)?
            .iter()
            .enumerate()
            .map(|(i, l)| parse_point_light(l, &format!("{ctx}.point_lights[{i}]")))
            .collect::<Result<_, _>>()?,
        terrain_patches: req_array(v, "terrain_patches", ctx)?
            .iter()
            .enumerate()
            .map(|(i, p)| parse_terrain_patch(p, &format!("{ctx}.terrain_patches[{i}]")))
            .collect::<Result<_, _>>()?,
    })
}
