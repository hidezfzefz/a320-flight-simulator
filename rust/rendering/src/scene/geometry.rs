//! Procedural geometry for every scene element.
//!
//! All functions are pure: given the same typed data / state they produce
//! bit-identical meshes. Dimensions are public-reference figures where noted
//! and explicitly approximated elsewhere (see `scene/README.md`).
//!
//! Units: metres. Scene frame: `[east, north, up]`. Aircraft parts are built
//! in body axes `[forward, right, down]` and share a transform computed from
//! the state quaternion.

use sim_types::state::AircraftState;

use std::f64::consts::PI;

use crate::camera::rotate_body_to_ned;
use crate::mesh::primitives::{
    box_into, cylinder_into, oriented_box_into, quad_oriented,
    ribbon_into, triangle_oriented, Axis,
};
use crate::mesh::{Mesh, Transform, Vertex};

use super::layout::{terrain_height, AirportData, ApronData, BuildingData, LightData, LightKind, RunwayData, TaxiwayData, TerrainConfig, VisualData};
use super::lighting::Lighting;
use super::{materials, Material, Part};

const WHITE: [f32; 4] = [1.0, 1.0, 1.0, 1.0];

fn unit2(x: f64, y: f64) -> (f64, f64) {
    let len = (x * x + y * y).sqrt();
    if len > 1e-12 { (x / len, y / len) } else { (0.0, 1.0) }
}

fn f32v(v: [f64; 3]) -> [f32; 3] { [v[0] as f32, v[1] as f32, v[2] as f32] }

// ---------------------------------------------------------------------------
// Sky
// ---------------------------------------------------------------------------

/// Inverted-looking UV hemisphere with a baked day/night colour gradient.
///
/// Radius 20 km; a backend should translate it with the camera. Sky is unlit
/// and double-sided, so winding is not significant (triangles are still
/// non-degenerate).
pub fn sky_dome(lighting: &Lighting) -> Part {
    let radius = 20_000.0_f32;
    let segments = 48u32;
    let rings = 16u32;
    let mut mesh = Mesh::new("sky/dome");
    let point = |theta: f64, phi: f64| -> [f32; 3] {
        [
            radius * theta.sin() as f32 * phi.cos() as f32,
            radius * theta.sin() as f32 * phi.sin() as f32,
            radius * theta.cos() as f32,
        ]
    };
    let color_at = |p: [f32; 3]| -> [f32; 4] {
        let t = (p[2] / radius).clamp(0.0, 1.0);
        let smooth = t * t * (3.0 - 2.0 * t);
        [
            lighting.sky_horizon[0] + (lighting.sky_zenith[0] - lighting.sky_horizon[0]) * smooth,
            lighting.sky_horizon[1] + (lighting.sky_zenith[1] - lighting.sky_horizon[1]) * smooth,
            lighting.sky_horizon[2] + (lighting.sky_zenith[2] - lighting.sky_horizon[2]) * smooth,
            1.0,
        ]
    };
    let mut ring_points: Vec<Vec<[f32; 3]>> = Vec::new();
    for r in 1..=rings {
        let theta = (PI * 0.5) * r as f64 / rings as f64;
        let mut positions = Vec::with_capacity(segments as usize);
        for s in 0..segments {
            let phi = 2.0 * PI * s as f64 / segments as f64;
            let p = point(theta, phi);
            let n = [-p[0] / radius, -p[1] / radius, -p[2] / radius]; // inward
            positions.push(p);
            mesh.vertex(Vertex::colored(p, n, [s as f32 / segments as f32, r as f32 / rings as f32], color_at(p)));
        }
        ring_points.push(positions);
    }
    for s in 0..segments as usize {
        let t = (s + 1) % segments as usize;
        triangle_oriented(&mut mesh, [0.0, 0.0, radius], ring_points[0][s],
            ring_points[0][t], [0.0, 0.0, 1.0], color_at([0.0, 0.0, radius]));
    }
    for i in 0..ring_points.len() - 1 {
        for s in 0..segments as usize {
            let t = (s + 1) % segments as usize;
            let p0 = ring_points[i][s];
            let c = color_at(p0);
            quad_oriented(&mut mesh, p0, ring_points[i][t],
                ring_points[i + 1][t], ring_points[i + 1][s],
                [p0[0], p0[1], p0[2]], [1.0, 1.0], c);
        }
    }
    Part::new("sky/dome", mesh, materials::sky()).no_shadow()
}

// ---------------------------------------------------------------------------
// Terrain
// ---------------------------------------------------------------------------

/// Height-field grid centred on the airport reference point.
///
/// Geometry heights come from the same deterministic procedural function the
/// `world` crate uses for ground elevation (flat platform + smoothstep hills),
/// copied here because of the crate-dependency boundary.
pub fn terrain_grid(airport: &AirportData, extent_m: f64, step_m: f64) -> Part {
    let step = step_m.max(1.0);
    let extent = extent_m.max(step);
    let cells = ((2.0 * extent / step).floor() as usize).clamp(2, 160);
    let half = cells as f64 * step * 0.5;
    let cfg: &TerrainConfig = &airport.terrain;
    let mut mesh = Mesh::new("terrain/grid");
    let mut heights = Vec::with_capacity((cells + 1) * (cells + 1));
    for j in 0..=cells {
        let north = -half + j as f64 * step;
        for i in 0..=cells {
            let east = -half + i as f64 * step;
            heights.push(terrain_height(east, north, cfg));
        }
    }
    let h_at = |i: usize, j: usize| -> f32 {
        if i > cells || j > cells { 0.0 } else { heights[j * (cells + 1) + i] as f32 }
    };
    for j in 0..=cells {
        let north = -half + j as f64 * step;
        for i in 0..=cells {
            let east = -half + i as f64 * step;
            let dh_e = (h_at((i + 1).min(cells), j) - h_at(i.saturating_sub(1), j))
                / (step * if i == 0 || i == cells { 1.0 } else { 2.0 }) as f32;
            let dh_n = (h_at(i, (j + 1).min(cells)) - h_at(i, j.saturating_sub(1)))
                / (step * if j == 0 || j == cells { 1.0 } else { 2.0 }) as f32;
            let n = {
                let l = (dh_e * dh_e + dh_n * dh_n + 1.0).sqrt();
                [-dh_e / l, -dh_n / l, 1.0 / l]
            };
            mesh.vertex(Vertex::new(
                [east as f32, north as f32, h_at(i, j)],
                n,
                [(east / 100.0) as f32, (north / 100.0) as f32],
            ));
        }
    }
    for j in 0..cells {
        for i in 0..cells {
            let a = (j * (cells + 1) + i) as u32;
            let b = a + 1;
            let c = a + (cells + 1) as u32 + 1;
            let d = a + (cells + 1) as u32;
            let n = [0.0_f32, 0.0, 1.0];
            let p0 = mesh.vertices[a as usize].position;
            let p1 = mesh.vertices[b as usize].position;
            let p2 = mesh.vertices[c as usize].position;
            let cross = [
                (p1[1] - p0[1]) * (p2[2] - p0[2]) - (p1[2] - p0[2]) * (p2[1] - p0[1]),
                (p1[2] - p0[2]) * (p2[0] - p0[0]) - (p1[0] - p0[0]) * (p2[2] - p0[2]),
                (p1[0] - p0[0]) * (p2[1] - p0[1]) - (p1[1] - p0[1]) * (p2[0] - p0[0]),
            ];
            if cross[2] >= 0.0 { mesh.quad(a, b, c, d); } else { mesh.quad(d, c, b, a); }
            let _ = n;
        }
    }
    Part::new("terrain/grid", mesh, materials::terrain())
}

// ---------------------------------------------------------------------------
// Airport: runways, markings, taxiways, apron
// ---------------------------------------------------------------------------

/// Geometry helper for placing points along a runway axis.
struct RunwayFrame {
    start: [f64; 3],
    dir: (f64, f64),
    side: (f64, f64),
    width: f64,
}

impl RunwayFrame {
    fn new(r: &RunwayData) -> Self {
        let dx = r.end_b.position[0] - r.end_a.position[0];
        let dy = r.end_b.position[1] - r.end_a.position[1];
        let (dir_x, dir_y) = unit2(dx, dy);
        Self {
            start: r.end_a.position,
            dir: (dir_x, dir_y),
            side: (-dir_y, dir_x),
            width: r.width_m,
        }
    }
    fn at(&self, along: f64, lateral: f64, height: f64) -> [f64; 3] {
        [
            self.start[0] + self.dir.0 * along + self.side.0 * lateral,
            self.start[1] + self.dir.1 * along + self.side.1 * lateral,
            height,
        ]
    }
    fn quad(&self, mesh: &mut Mesh, a: f64, b: f64, l0: f64, l1: f64, height: f64, color: [f32; 4]) {
        quad_oriented(mesh,
            f32v(self.at(a, l0, height)), f32v(self.at(b, l0, height)),
            f32v(self.at(b, l1, height)), f32v(self.at(a, l1, height)),
            [0.0, 0.0, 1.0], [(b - a).abs() as f32, (l1 - l0).abs() as f32], color);
    }
}

/// Runway surface, centreline, threshold bars, aiming points and edge lights.
///
/// `with_markings=false` suppresses the procedural paint when a visual
/// dataset supplies its own (verified source-derived) markings.
pub fn runway(r: &RunwayData, with_lights: bool, with_markings: bool) -> Vec<Part> {
    let frame = RunwayFrame::new(r);
    let length = (r.end_b.position[0] - r.end_a.position[0]).hypot(r.end_b.position[1] - r.end_a.position[1]);
    let len = length.max(1.0);
    let mut surface = Mesh::new(format!("airport/runway/{}/surface", r.id));
    frame.quad(&mut surface, 0.0, len, -frame.width * 0.5, frame.width * 0.5, 0.0, WHITE);

    let mut white = Mesh::new(format!("airport/runway/{}/markings-white", r.id));
    let mut red = Mesh::new(format!("airport/runway/{}/markings-red", r.id));
    // Centreline dashes: 30 m paint / 20 m gap (approximate ICAO proportions).
    let mut along = 160.0_f64;
    while along + 30.0 < len - 150.0 {
        frame.quad(&mut white, along, along + 30.0, -0.45, 0.45, 0.02, WHITE);
        along += 50.0;
    }
    // Threshold piano keys, both ends.
    for (origin, sign) in [(0.0_f64, 1.0_f64), (len, -1.0)] {
        for k in -3..=3 {
            let l = k as f64 * 5.25;
            frame.quad(&mut white, origin + sign * 8.0, origin + sign * 36.0,
                l - 1.75, l + 1.75, 0.021, WHITE);
        }
        // Aiming point rectangles.
        frame.quad(&mut white, origin + sign * 300.0, origin + sign * 345.0, -11.0, -1.5, 0.022, WHITE);
        frame.quad(&mut white, origin + sign * 300.0, origin + sign * 345.0, 1.5, 11.0, 0.022, WHITE);
    }
    // Displaced threshold: red bars across the usable width.
    for (end, sign) in [(&r.end_a, 1.0_f64), (&r.end_b, -1.0_f64)] {
        let d = end.displaced_threshold_m;
        if d > 1.0 {
            let origin = if sign > 0.0 { d } else { len - d };
            for k in -4..=4 {
                let l = k as f64 * (frame.width / 9.0);
                frame.quad(&mut red, origin, origin + sign * 6.0,
                    l - 1.0, l + 1.0, 0.023, WHITE);
            }
        }
    }

    let mut parts = vec![
        Part::new(format!("airport/runway/{}/surface", r.id), surface, materials::runway()),
    ];
    if with_markings {
        if !white.indices.is_empty() {
            parts.push(Part::new(format!("airport/runway/{}/markings-white", r.id), white,
                materials::paint_white()).no_shadow());
        }
        if !red.indices.is_empty() {
            parts.push(Part::new(format!("airport/runway/{}/markings-red", r.id), red,
                materials::paint_red()).no_shadow());
        }
    }
    if with_lights && r.lighted && !r.closed {
        let mut lights = Mesh::new(format!("airport/runway/{}/edge-lights", r.id));
        let spacing = 100.0_f64;
        let mut along = spacing * 0.5;
        while along < len {
            for side in [-1.0_f64, 1.0] {
                let p = f32v(frame.at(along, side * (frame.width * 0.5 + 1.0), 0.18));
                box_into(&mut lights, p, [0.28, 0.28, 0.36], WHITE);
            }
            along += spacing;
        }
        parts.push(Part::new(format!("airport/runway/{}/edge-lights", r.id), lights,
            materials::light_white()).no_shadow());
    }
    parts
}

/// Taxiway pavement plus its yellow centreline.
pub fn taxiway(t: &TaxiwayData, with_centreline: bool) -> Vec<Part> {
    if t.centreline.len() < 2 {
        return Vec::new();
    }
    let path: Vec<[f32; 3]> = t.centreline.iter().map(|p| {
        [p[0] as f32, p[1] as f32, 0.004]
    }).collect();
    let line: Vec<[f32; 3]> = t.centreline.iter().map(|p| {
        [p[0] as f32, p[1] as f32, 0.03]
    }).collect();
    let mut surface = Mesh::new(format!("airport/taxiway/{}/surface", t.id));
    ribbon_into(&mut surface, &path, t.width_m as f32, [0.0, 0.0, 1.0], WHITE);
    let mut centerline = Mesh::new(format!("airport/taxiway/{}/centreline", t.id));
    ribbon_into(&mut centerline, &line, 0.35, [0.0, 0.0, 1.0], WHITE);
    let mut parts = vec![Part::new(format!("airport/taxiway/{}/surface", t.id), surface, materials::taxiway())];
    if with_centreline && !centerline.indices.is_empty() {
        parts.push(Part::new(format!("airport/taxiway/{}/centreline", t.id), centerline,
            materials::paint_yellow()).no_shadow());
    }
    parts
}

fn apron_rect(id: &str, a: ApronData) -> Part {
    let yaw = Transform::from_yaw_rad(a.heading_true_deg.to_radians());
    let ex = yaw.apply_direction([1.0, 0.0, 0.0]);
    let ey = yaw.apply_direction([0.0, 1.0, 0.0]);
    let c = f32v(a.center);
    let hw = a.size[0] as f32 * 0.5;
    let hh = a.size[1] as f32 * 0.5;
    let corner = |sx: f32, sy: f32| -> [f32; 3] {
        [c[0] + ex[0] * sx * hw + ey[0] * sy * hh,
         c[1] + ex[1] * sx * hw + ey[1] * sy * hh,
         0.006]
    };
    let mut mesh = Mesh::new(format!("airport/apron/{id}"));
    quad_oriented(&mut mesh, corner(-1.0, -1.0), corner(1.0, -1.0),
        corner(1.0, 1.0), corner(-1.0, 1.0), [0.0, 0.0, 1.0], [a.size[0] as f32, a.size[1] as f32], WHITE);
    Part::new(format!("airport/apron/{id}"), mesh, materials::concrete())
}

/// Aprons from the visual dataset when present, otherwise one clearly-labelled
/// placeholder rectangle beside the terminal area.
pub fn aprons(airport: &AirportData, visual: Option<&VisualData>) -> Vec<Part> {
    if let Some(v) = visual.filter(|v| !v.aprons.is_empty()) {
        return v.aprons.iter().enumerate()
            .map(|(i, a)| apron_rect(&format!("visual-{i}"), *a)).collect();
    }
    // PLACEHOLDER: KSFO terminal is east of the runways; these offsets are
    // illustrative, not from a survey or the OurAirports dataset.
    let heading = airport.runways.first()
        .map(|r| (r.end_a.heading_true_deg + r.end_b.heading_true_deg) * 0.5)
        .unwrap_or(0.0);
    vec![apron_rect("fallback", ApronData {
        center: [950.0, -150.0, 0.0], size: [1_400.0, 700.0], heading_true_deg: heading,
    })]
}

/// Paint from the visual dataset: one mesh per colour, built from line strips
/// and filled convex polygons. This is the geometry actually supplied by
/// `data/airports/ksfo_visual.json` (source-derived markings).
pub fn visual_markings(visual: &VisualData) -> Vec<Part> {
    use std::collections::BTreeMap;
    let mut by_color: BTreeMap<String, Mesh> = BTreeMap::new();
    for m in &visual.markings {
        let mesh = by_color.entry(m.color_name.clone())
            .or_insert_with(|| Mesh::new(format!("airport/markings/{}", m.color_name)));
        for pair in &m.lines {
            let half = m.width_m * 0.5;
            let dir = [pair[1][0] - pair[0][0], pair[1][1] - pair[0][1], 0.0];
            let len = (dir[0] * dir[0] + dir[1] * dir[1]).sqrt();
            if len < 1e-4 { continue; }
            let side = [-dir[1] / len * half, dir[0] / len * half, 0.0];
            quad_oriented(mesh,
                [pair[0][0] - side[0], pair[0][1] - side[1], pair[0][2]],
                [pair[1][0] - side[0], pair[1][1] - side[1], pair[1][2]],
                [pair[1][0] + side[0], pair[1][1] + side[1], pair[1][2]],
                [pair[0][0] + side[0], pair[0][1] + side[1], pair[0][2]],
                [0.0, 0.0, 1.0], [len, m.width_m], WHITE);
        }
        for poly in &m.areas {
            for i in 1..poly.len() - 1 {
                triangle_oriented(mesh, poly[0], poly[i], poly[i + 1], [0.0, 0.0, 1.0], WHITE);
            }
        }
    }
    by_color.into_iter().filter(|(_, m)| !m.indices.is_empty())
        .map(|(color, mesh)| {
            let base = super::named_color(&color);
            let mat = Material::lit(&format!("paint-{color}"), [base[0], base[1], base[2], 1.0], 0.8);
            Part::new(format!("airport/markings/{color}"), mesh, mat).no_shadow()
        }).collect()
}

// ---------------------------------------------------------------------------
// Airport: buildings and their lights
// ---------------------------------------------------------------------------

/// PLACEHOLDER buildings, placed relative to the airport reference point.
/// None of these footprints is published in the airport dataset.
pub fn fallback_buildings(airport: &AirportData) -> Vec<BuildingData> {
    let heading = airport.runways.first()
        .map(|r| (r.end_a.heading_true_deg + r.end_b.heading_true_deg) * 0.5)
        .unwrap_or(0.0);
    [
        ("terminal-1", 1_250.0, -120.0, 260.0, 90.0, 28.0),
        ("terminal-2", 1_250.0, 220.0, 220.0, 80.0, 22.0),
        ("cargo", 1_650.0, -520.0, 150.0, 70.0, 14.0),
        ("hangar-a", -1_450.0, 300.0, 110.0, 70.0, 16.0),
        ("hangar-b", -1_500.0, 520.0, 100.0, 65.0, 14.0),
        ("control-tower", 1_050.0, 60.0, 28.0, 28.0, 46.0),
    ].iter().map(|(id, e, n, w, d, h)| BuildingData {
        id: (*id).to_owned(),
        center: [*e, *n, 0.0],
        size: [*w, *d, *h],
        heading_true_deg: heading,
        from_dataset: false,
    }).collect()
}

/// One rectangular building, optionally from a visual dataset.
pub fn building(b: &BuildingData, index: usize) -> Part {
    let mut mesh = Mesh::new(format!("airport/building/{}", b.id));
    let top = b.center[2] + b.size[2] as f64 * 0.5;
    oriented_box_into(&mut mesh,
        [b.center[0] as f32, b.center[1] as f32, top as f32],
        [b.size[0] as f32, b.size[1] as f32, b.size[2] as f32],
        b.heading_true_deg.to_radians(), WHITE);
    let _ = index;
    Part::new(format!("airport/building/{}", b.id), mesh, materials::building())
}

/// Nominal emissive strength of an aerodrome light colour.
/// Presentation approximation, not photometric/certified intensity.
fn light_base_gain(color_name: &str) -> f32 {
    match color_name.trim().to_ascii_lowercase().as_str() {
        "white" => 3.0,
        "green" => 2.6,
        "red" => 2.8,
        "blue" => 2.4,
        "amber" | "yellow" => 2.7,
        _ => 2.2,
    }
}

/// Bulb size (metres) by semantic type. Visual approximation only.
fn light_bulb_size(kind: LightKind) -> [f32; 3] {
    match kind {
        LightKind::Approach => [0.22, 0.22, 0.16],
        LightKind::Threshold | LightKind::RunwayEnd => [0.20, 0.20, 0.16],
        LightKind::RunwayEdge => [0.28, 0.28, 0.24],
        LightKind::TaxiwayCenterline => [0.18, 0.18, 0.12],
        LightKind::Beacon | LightKind::Obstruction => [0.60, 0.60, 0.60],
        LightKind::Other => [0.30, 0.30, 0.24],
    }
}

/// Emissive aerodrome lights expanded from a visual dataset.
///
/// Runway edge / threshold / runway-end / approach and taxiway-centreline
/// lights are grouped into one mesh per `(kind, colour)` so a whole airport
/// costs a handful of draw calls instead of one call per bulb. `night_factor`
/// (see [`super::aerodrome_light_intensity`]) scales only the emissive term:
/// positions and meshes are bit-identical at every time of day.
pub fn aerodrome_lights(
    buildings: &[BuildingData], visual_lights: &[LightData], night_factor: f32,
) -> Vec<Part> {
    use std::collections::BTreeMap;
    let gain = night_factor.clamp(0.0, 1.0);
    let mut groups: BTreeMap<(LightKind, String), ([f32; 3], Mesh, f32)> = BTreeMap::new();
    for l in visual_lights {
        let key = (l.kind, l.color_name.clone());
        let name = format!("airport/lights/{}/{}", l.kind.as_str(), l.color_name);
        let entry = groups.entry(key).or_insert_with(|| (l.color, Mesh::new(name), l.intensity));
        box_into(&mut entry.1, f32v(l.position), light_bulb_size(l.kind), WHITE);
    }
    if !groups.is_empty() {
        return groups.into_iter().map(|((kind, color_name), (color, mesh, intensity))| {
            let name = format!("airport/lights/{}/{}", kind.as_str(), color_name);
            let material = Material::glow(
                &format!("{}-{}", color_name, kind.as_str()), color,
                light_base_gain(&color_name) * intensity * gain,
            );
            Part::new(name, mesh, material).no_shadow()
        }).collect();
    }

    // Dataset absent: four roof-corner lights per procedural building.
    let mut out = Vec::new();
    for b in buildings {
        let mut m = Mesh::new(format!("airport/building/{}/lights", b.id));
        let yaw = Transform::from_yaw_rad(b.heading_true_deg.to_radians());
        let ex = yaw.apply_direction([1.0, 0.0, 0.0]);
        let ey = yaw.apply_direction([0.0, 1.0, 0.0]);
        let z = (b.center[2] + b.size[2] + 0.4) as f32;
        let (w, d) = (b.size[0] as f32, b.size[1] as f32);
        for sx in [-1.0_f32, 1.0] {
            for sy in [-1.0_f32, 1.0] {
                let p = [
                    b.center[0] as f32 + ex[0] * sx * w * 0.45 + ey[0] * sy * d * 0.45,
                    b.center[1] as f32 + ex[1] * sx * w * 0.45 + ey[1] * sy * d * 0.45,
                    z,
                ];
                box_into(&mut m, p, [0.6, 0.6, 0.6], WHITE);
            }
        }
        let mut material = materials::light_white();
        for e in &mut material.emissive { *e *= gain; }
        out.push(Part::new(format!("airport/building/{}/lights", b.id), m, material).no_shadow());
    }
    out
}

/// Backwards-compatible entry point (nominal daytime-bright emissive value).
pub fn point_lights(buildings: &[BuildingData], visual_lights: &[LightData]) -> Vec<Part> {
    aerodrome_lights(buildings, visual_lights, 1.0)
}

// ---------------------------------------------------------------------------
// A320 exterior
// ---------------------------------------------------------------------------

/// Lathe a fuselage-like body around the body X axis from station radii.
fn lathe_x(mesh: &mut Mesh, stations: &[(f32, f32)], segments: u32, color: [f32; 4]) {
    let ring = |x: f32, r: f32, m: &mut Mesh, slope: f32| -> Vec<u32> {
        if r <= 0.0 { return Vec::new(); }
        let mut ids = Vec::with_capacity(segments as usize);
        for s in 0..segments {
            let phi = 2.0 * PI * s as f64 / segments as f64;
            let c = phi.cos() as f32;
            let sn = phi.sin() as f32;
            let len = (slope * slope + 1.0).sqrt();
            let id = m.vertex(Vertex::colored([x, r * c, r * sn],
                [slope / len, c / len, sn / len],
                [s as f32 / segments as f32, x], color));
            ids.push(id);
        }
        ids
    };
    for (i, pair) in stations.windows(2).enumerate() {
        let (x0, r0) = pair[0];
        let (x1, r1) = pair[1];
        if (x1 - x0).abs() < 1e-6 { continue; }
        let slope = (r0 - r1) / (x1 - x0);
        let a = ring(x0, r0, mesh, slope);
        let b = ring(x1, r1, mesh, slope);
        for s in 0..segments as usize {
            let t = (s + 1) % segments as usize;
            let radial = [0.0_f32, (2.0 * PI * (s as f64 + 0.5) / segments as f64).cos() as f32,
                (2.0 * PI * (s as f64 + 0.5) / segments as f64).sin() as f32];
            match (a.is_empty(), b.is_empty()) {
                (false, false) => {
                    let p0 = mesh.vertices[a[s] as usize].position;
                    let p1 = mesh.vertices[a[t] as usize].position;
                    let p2 = mesh.vertices[b[t] as usize].position;
                    let cross = [
                        (p1[1] - p0[1]) * (p2[2] - p0[2]) - (p1[2] - p0[2]) * (p2[1] - p0[1]),
                        (p1[2] - p0[2]) * (p2[0] - p0[0]) - (p1[0] - p0[0]) * (p2[2] - p0[2]),
                        (p1[0] - p0[0]) * (p2[1] - p0[1]) - (p1[1] - p0[1]) * (p2[0] - p0[0]),
                    ];
                    if cross[1] * radial[1] + cross[2] * radial[2] >= 0.0 {
                        mesh.quad(a[s], a[t], b[t], b[s]);
                    } else {
                        mesh.quad(b[s], b[t], a[t], a[s]);
                    }
                }
                (true, false) => {
                    let phi0 = 2.0 * PI * s as f64 / segments as f64;
                    let phi1 = 2.0 * PI * t as f64 / segments as f64;
                    let tip = [x0, 0.0, 0.0];
                    let p1 = [x1, r1 * phi0.cos() as f32, r1 * phi0.sin() as f32];
                    let p2 = [x1, r1 * phi1.cos() as f32, r1 * phi1.sin() as f32];
                    triangle_oriented(mesh, tip, p1, p2, radial, color);
                }
                (false, true) => {
                    let phi0 = 2.0 * PI * s as f64 / segments as f64;
                    let phi1 = 2.0 * PI * t as f64 / segments as f64;
                    let tip = [x1, 0.0, 0.0];
                    let p0 = [x0, r0 * phi0.cos() as f32, r0 * phi0.sin() as f32];
                    let p1 = [x0, r0 * phi1.cos() as f32, r0 * phi1.sin() as f32];
                    triangle_oriented(mesh, p0, p1, tip, radial, color);
                }
                (true, true) => {}
            }
            let _ = i;
        }
    }
}

/// Tapered, swept half-wing / stabiliser (body axes). `side = +1` = right.
fn wing(mesh: &mut Mesh, side: f32, root_y: f32, tip_y: f32, x_le_root: f32, x_le_tip: f32,
        chord_root: f32, chord_tip: f32, thick_root: f32, thick_tip: f32, z: f32, color: [f32; 4]) {
    let ys = [root_y, (root_y + tip_y) * 0.5, tip_y];
    let chords = [chord_root, (chord_root + chord_tip) * 0.5, chord_tip];
    let les = [x_le_root, (x_le_root + x_le_tip) * 0.5, x_le_tip];
    let thicks = [thick_root, (thick_root + thick_tip) * 0.5, thick_tip];
    for i in 0..2 {
        let y0 = ys[i] * side;
        let y1 = ys[i + 1] * side;
        let (le0, le1) = (les[i], les[i + 1]);
        let (ch0, ch1) = (chords[i], chords[i + 1]);
        let (t0, t1) = (thicks[i], thicks[i + 1]);
        let top = [0.0_f32, 0.0, -1.0];
        let bottom = [0.0_f32, 0.0, 1.0];
        // Panels: leading edge -> trailing edge, upper and lower surfaces.
        quad_oriented(mesh,
            [le0, y0, z - t0 * 0.5], [le1, y1, z - t1 * 0.5],
            [le1 + ch1, y1, z - t1 * 0.5], [le0 + ch0, y0, z - t0 * 0.5], top, [1.0, 1.0], color);
        quad_oriented(mesh,
            [le0, y0, z + t0 * 0.5], [le1, y1, z + t1 * 0.5],
            [le1 + ch1, y1, z + t1 * 0.5], [le0 + ch0, y0, z + t0 * 0.5], bottom, [1.0, 1.0], color);
        quad_oriented(mesh,
            [le0, y0, z - t0 * 0.5], [le1, y1, z - t1 * 0.5],
            [le1, y1, z + t1 * 0.5], [le0, y0, z + t0 * 0.5],
            [side, 0.0, 0.0], [1.0, 1.0], color);
        quad_oriented(mesh,
            [le0 + ch0, y0, z - t0 * 0.5], [le1 + ch1, y1, z - t1 * 0.5],
            [le1 + ch1, y1, z + t1 * 0.5], [le0 + ch0, y0, z + t0 * 0.5],
            [-side, 0.0, 0.0], [1.0, 1.0], color);
    }
    // Tip cap (non-degenerate only when the tip chord/thickness are positive).
    let yt = tip_y * side;
    quad_oriented(mesh,
        [les[2], yt, z - thicks[2] * 0.5], [les[2] + chords[2], yt, z - thicks[2] * 0.5],
        [les[2] + chords[2], yt, z + thicks[2] * 0.5], [les[2], yt, z + thicks[2] * 0.5],
        [side, 0.0, 0.0], [1.0, 1.0], color);
}

/// Vertical fin: trapezoid in the body X/Z plane, thickness along Y.
fn vertical_fin(mesh: &mut Mesh, color: [f32; 4]) {
    let z0 = -1.3_f32; // top of fuselage
    let z1 = -9.0_f32; // fin tip
    let x_le0 = -9.8_f32;
    let x_tr0 = -17.4_f32;
    let x_le1 = -14.6_f32;
    let x_tr1 = -17.2_f32;
    for (y, n) in [(-0.18_f32, -1.0_f32), (0.18_f32, 1.0_f32)] {
        quad_oriented(mesh,
            [x_le0, y, z0], [x_tr0, y, z0], [x_tr1, y, z1], [x_le1, y, z1],
            [0.0, n, 0.0], [1.0, 1.0], color);
    }
    quad_oriented(mesh,
        [x_le0, -0.18, z0], [x_le1, -0.18, z1], [x_le1, 0.18, z1], [x_le0, 0.18, z0],
        [0.0, 0.0, -1.0], [1.0, 1.0], color);
}

/// Body-to-scene transform from the state quaternion and NED position.
///
/// Assumes the physics NED origin coincides with the airport reference point;
/// `SceneBuilder::with_aircraft_position_offset` can correct a different
/// origin. Body axes are `[forward, right, down]`; scene axes `[E, N, U]`.
pub fn aircraft_transform(state: &AircraftState, position_offset: [f64; 3]) -> Transform {
    let q = state.physics.quat;
    let to_scene = |ned: [f64; 3]| -> [f32; 3] {
        [ned[1] as f32, ned[0] as f32, (-ned[2]) as f32]
    };
    let col_x = to_scene(rotate_body_to_ned(q, [1.0, 0.0, 0.0]));
    let col_y = to_scene(rotate_body_to_ned(q, [0.0, 1.0, 0.0]));
    let col_z = to_scene(rotate_body_to_ned(q, [0.0, 0.0, 1.0]));
    let p = state.physics.position_ned;
    Transform::from_columns(col_x, col_y, col_z).with_translation([
        (p[1] + position_offset[0]) as f32,
        (p[0] + position_offset[1]) as f32,
        (-p[2] + position_offset[2]) as f32,
    ])
}

/// A320-200 exterior (clean configuration).
///
/// Verified public reference figures used: wing span 34.1 m, wheelbase 12.64 m,
/// main-gear track 7.59 m (`data/aircraft/a320/aircraft.json`). Fuselage length
/// ~37.6 m, station radii, wing chords/sweep, fin and engine proportions are
/// **estimated** visual approximations, not Airbus geometry. Gear-down is
/// assumed; `state.gear.position` is read only for the nav-light intensity
/// placeholder (no articulated gear animation).
pub fn aircraft(state: &AircraftState, position_offset: [f64; 3]) -> Vec<Part> {
    let t = aircraft_transform(state, position_offset);
    let mut body = Mesh::new("aircraft/exterior");
    // Nose (+X) to tail (-X); radius profile [x, r] in metres.
    let stations: [(f32, f32); 8] = [
        (-18.8, 0.05), (-17.0, 0.85), (-13.0, 1.68), (-9.0, 1.78),
        (8.0, 1.78), (14.0, 1.70), (17.5, 1.05), (18.8, 0.05),
    ];
    lathe_x(&mut body, &stations, 24, WHITE);
    // Wingtip fences are a separate part so they can address the winglet
    // atlas cell instead of the fuselage livery cell.
    let mut winglets = Mesh::new("aircraft/winglet-fences");
    for side in [1.0_f32, -1.0] {
        wing(&mut body, side, 1.65, 17.05, 3.2, -4.2, 6.0, 1.55, 0.62, 0.16, 0.55, WHITE);
        box_into(&mut winglets, [-3.6, side * 16.9, -0.15], [1.4, 0.12, 1.5], WHITE);
    }
    for side in [1.0_f32, -1.0] {
        wing(&mut body, side, 0.8, 6.2, -13.2, -16.3, 3.4, 1.1, 0.28, 0.12, -0.35, WHITE);
    }
    vertical_fin(&mut body, WHITE);

    let mut glass = Mesh::new("aircraft/windows");
    for side in [-1.0_f32, 1.0] {
        quad_oriented(&mut glass,
            [14.6, side * 0.30, -1.48], [16.2, side * 0.35, -1.12],
            [15.0, side * 0.62, -0.92], [13.8, side * 0.60, -1.20],
            [0.0, 0.0, -1.0], [1.0, 1.0], WHITE);
        quad_oriented(&mut glass,
            [13.5, side * 0.62, -1.18], [14.6, side * 0.30, -1.48],
            [13.8, side * 0.60, -1.20], [12.9, side * 0.70, -1.32],
            [0.0, 0.0, -1.0], [1.0, 1.0], WHITE);
    }

    let mut engines = Mesh::new("aircraft/engines");
    for side in [-1.0_f32, 1.0] {
        let y = side * 5.55;
        cylinder_into(&mut engines, [0.0, y, 1.55], Axis::X, 4.6, 1.06, 0.78, 20, WHITE);
        cylinder_into(&mut engines, [2.34, y, 1.55], Axis::X, 0.12, 0.92, 0.92, 20, WHITE);
        box_into(&mut engines, [0.2, side * 3.7, 0.95], [3.0, 2.8, 0.45], WHITE);
    }

    let mut gear = Mesh::new("aircraft/gear");
    // Nose gear at +8.0, main gear at -4.64 => 12.64 m wheelbase.
    // Main wheels at y = +/-3.795 => 7.59 m track.
    for x in [8.0_f32, -4.64] {
        let ys: &[f32] = if x > 0.0 { &[0.0] } else { &[-3.795, 3.795] };
        for &y in ys {
            cylinder_into(&mut gear, [x, y, 1.85], Axis::Z, 1.7, 0.10, 0.10, 10, WHITE);
            let wheels = if x > 0.0 { [-0.22_f32, 0.22] } else { [-0.24_f32, 0.24] };
            for dy in wheels {
                cylinder_into(&mut gear, [x - 0.15, y + dy, 2.45], Axis::Y, 0.32, 0.56, 0.56, 14, WHITE);
            }
        }
    }

    let mut nav = Mesh::new("aircraft/nav-lights");
    box_into(&mut nav, [-4.0, -17.0, 0.55], [0.5, 0.3, 0.3], WHITE);
    let mut nav_green = Mesh::new("aircraft/nav-lights-green");
    box_into(&mut nav_green, [-4.0, 17.0, 0.55], [0.5, 0.3, 0.3], WHITE);

    vec![
        Part::new("aircraft/exterior", body, materials::fuselage()).with_transform(t),
        Part::new("aircraft/winglet-fences", winglets, materials::winglet()).with_transform(t),
        Part::new("aircraft/windows", glass, materials::glass()).with_transform(t),
        Part::new("aircraft/engines", engines, materials::nacelle()).with_transform(t),
        Part::new("aircraft/gear", gear, materials::tyre()).with_transform(t),
        Part::new("aircraft/nav-lights-red", nav, materials::nav_red()).with_transform(t).no_shadow(),
        Part::new("aircraft/nav-lights-green", nav_green, materials::nav_green()).with_transform(t).no_shadow(),
    ]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mesh::validate::validate_mesh;

    #[test]
    fn aircraft_transform_respects_heading_and_position() {
        let mut s = AircraftState::default();
        s.physics.quat = crate::camera::yaw_quat(std::f64::consts::FRAC_PI_2);
        s.physics.position_ned = [100.0, 200.0, -1000.0];
        let t = aircraft_transform(&s, [0.0; 3]);
        let nose = t.apply_position([10.0, 0.0, 0.0]);
        // NED [north=100, east=200, down=-1000] -> scene [E=200, N=100, U=1000].
        // Heading 90 deg adds 10 m of east: scene x becomes 210.
        assert!((nose[0] - 210.0).abs() < 1e-3, "{nose:?}");
        assert!((nose[1] - 100.0).abs() < 1e-3, "{nose:?}");
        assert!((nose[2] - 1000.0).abs() < 1e-3, "{nose:?}");
        let offset = aircraft_transform(&s, [5.0, -5.0, 5.0]);
        assert_eq!(offset.translation, [205.0, 95.0, 1005.0]);
    }

    #[test]
    fn every_geometry_builder_produces_valid_meshes() {
        let data = super::super::layout::airport_from_json_text(super::super::default_airport_json()).unwrap();
        let lighting = super::super::lighting_from_state(&AircraftState::default(), Some(43_200.0), None, 172);
        let mut parts = vec![sky_dome(&lighting)];
        parts.push(terrain_grid(&data, 3000.0, 500.0));
        for r in &data.runways { parts.extend(runway(r, true, true)); }
        for t in &data.taxiways { parts.extend(taxiway(t, true)); }
        parts.extend(aprons(&data, None));
        for (i, b) in fallback_buildings(&data).iter().enumerate() { parts.push(building(b, i)); }
        let buildings = fallback_buildings(&data);
        parts.extend(point_lights(&buildings, &[]));
        parts.extend(aircraft(&AircraftState::default(), [0.0; 3]));
        assert!(parts.len() > 30);
        for p in &parts {
            let report = validate_mesh(&p.mesh, 1e-3);
            assert!(report.is_valid(), "{}: {:?}", p.name, report.issues);
        }
    }

    #[test]
    fn textured_parts_bind_exact_atlas_cells_and_uvs_stay_inside() {
        use super::super::texture::{
            CELL_LIVERY_WHITE, CELL_NACELLE, CELL_RUNWAY, CELL_TAXIWAY, CELL_WINGLET, ATLAS_ID,
        };
        use std::collections::BTreeSet;

        let data = super::super::layout::airport_from_json_text(super::super::default_airport_json()).unwrap();
        let mut parts = Vec::new();
        for r in &data.runways { parts.extend(runway(r, false, true)); }
        for t in &data.taxiways { parts.extend(taxiway(t, false)); }
        parts.extend(aircraft(&AircraftState::default(), [0.0; 3]));

        let mut used = BTreeSet::new();
        for p in &parts {
            let Some(binding) = p.material.texture.as_ref() else { continue; };
            assert_eq!(binding.atlas, ATLAS_ID, "{}", p.name);
            assert_eq!(binding.uv_rect, super::super::uv_rect(binding.cell).unwrap(), "{}", p.name);
            let [u0, v0, u1, v1] = binding.uv_rect;
            assert!(u0 < u1 && v0 < v1 && (0.0..=1.0).contains(&u1) && (0.0..=1.0).contains(&v1));
            for v in &p.mesh.vertices {
                assert!(v.uv[0] >= u0 - 1e-6 && v.uv[0] <= u1 + 1e-6,
                    "{}: u {} outside {:?}", p.name, v.uv[0], binding.uv_rect);
                assert!(v.uv[1] >= v0 - 1e-6 && v.uv[1] <= v1 + 1e-6,
                    "{}: v {} outside {:?}", p.name, v.uv[1], binding.uv_rect);
            }
            used.insert(binding.cell);
        }
        for cell in [CELL_RUNWAY, CELL_TAXIWAY, CELL_LIVERY_WHITE, CELL_NACELLE, CELL_WINGLET] {
            assert!(used.contains(cell), "no part binds atlas cell {cell}");
        }
        assert!(parts.iter().any(|p| p.name == "aircraft/winglet-fences"));
        let lighting = super::super::lighting_from_state(&AircraftState::default(), Some(43_200.0), None, 172);
        assert!(sky_dome(&lighting).material.texture.is_none(), "sky stays baked-colour");
    }

    #[test]
    fn aircraft_atlas_uvs_are_deterministic_and_actually_remapped() {
        let state = AircraftState::default();
        let a = aircraft(&state, [0.0; 3]);
        let b = aircraft(&state, [0.0; 3]);
        assert_eq!(a.len(), b.len());
        for (pa, pb) in a.iter().zip(&b) {
            assert_eq!(pa.material, pb.material, "{}", pa.name);
            let uvs = |p: &Part| p.mesh.vertices.iter().map(|v| v.uv).collect::<Vec<_>>();
            assert_eq!(uvs(pa), uvs(pb), "{}", pa.name);
        }
        let winglet = a.iter().find(|p| p.name == "aircraft/winglet-fences").unwrap();
        let rect = winglet.material.texture.as_ref().unwrap().uv_rect;
        assert!(rect[0] > 0.0, "winglet cell must not start at u=0");
        assert!(winglet.mesh.vertices.iter().all(|v| v.uv[0] >= rect[0] - 1e-6));
        assert!(winglet.mesh.vertices.iter().any(|v| v.uv[0] > rect[0] + 1e-6),
            "UVs must span the cell, not collapse to one corner");
    }

    #[test]
    fn aerodrome_lights_are_data_driven_emissive_and_time_stable() {
        use super::super::layout::{airport_from_json_text, visual_from_json_text};
        use super::super::DrawLayer;
        use std::collections::BTreeSet;

        let datasets = [
            ("KSFO", include_str!("../../../../data/airports/ksfo.json"),
                include_str!("../../../../data/airports/ksfo_visual.json")),
            ("EGLL", include_str!("../../../../data/airports/egll.json"),
                include_str!("../../../../data/airports/egll_visual.json")),
            ("LFPG", include_str!("../../../../data/airports/lfpg.json"),
                include_str!("../../../../data/airports/lfpg_visual.json")),
            ("KSEA", include_str!("../../../../data/airports/extra/ksea.json"),
                include_str!("../../../../data/airports/extra/ksea_visual.json")),
        ];
        for (icao, airport_text, visual_text) in datasets {
            let airport = airport_from_json_text(airport_text).unwrap();
            let visual = visual_from_json_text(visual_text, &airport.reference).unwrap();
            let day = aerodrome_lights(&[], &visual.lights, 0.06);
            let night = aerodrome_lights(&[], &visual.lights, 1.0);
            assert_eq!(day.len(), night.len(), "{icao}: light-part count must be stable");
            assert!(day.len() >= 7, "{icao}: only {} light groups", day.len());

            let mut kinds = BTreeSet::new();
            for (a, b) in day.iter().zip(&night) {
                assert_eq!(a.name, b.name, "{icao}");
                assert_eq!(a.material.layer, DrawLayer::Emissive, "{}", a.name);
                assert!(!a.casts_shadow && !a.receives_shadow, "{}", a.name);
                assert_eq!(a.mesh.vertices, b.mesh.vertices, "{icao}: geometry must not change at night");
                assert_eq!(a.mesh.index_data(), b.mesh.index_data());
                let peak = |m: &super::Material| m.emissive.iter().cloned().fold(0.0_f32, f32::max);
                assert!(peak(&a.material) < peak(&b.material), "{}: night must be brighter", a.name);
                assert_eq!(a.mesh.vertex_count() % 24, 0, "{}: one box per bulb", a.name);
                kinds.insert(a.name.split('/').nth(2).unwrap());
            }
            for kind in ["runway_edge", "threshold", "approach", "taxiway_centerline",
                         "runway_end", "beacon", "obstruction"] {
                assert!(kinds.contains(kind), "{icao}: missing {kind} lights");
            }
            let boxes = day.iter().map(|p| p.mesh.vertex_count() / 24).sum::<usize>();
            assert_eq!(boxes, visual.lights.len(), "{icao}: one bulb per expanded dataset light");
            assert_eq!(night, aerodrome_lights(&[], &visual.lights, 1.0), "{icao}: deterministic");
        }

        // With no visual dataset, roof-corner fallback lights still respond to
        // the day/night factor and remain deterministic.
        let airport = airport_from_json_text(super::super::default_airport_json()).unwrap();
        let buildings = fallback_buildings(&airport);
        let dim = aerodrome_lights(&buildings, &[], 0.06);
        let bright = aerodrome_lights(&buildings, &[], 1.0);
        assert_eq!(dim.len(), buildings.len());
        for (a, b) in dim.iter().zip(&bright) {
            assert_eq!(a.mesh.vertices, b.mesh.vertices);
            assert!(a.material.emissive[0] < b.material.emissive[0], "{}", a.name);
        }
        assert_eq!(bright, aerodrome_lights(&buildings, &[], 1.0));
    }

    #[test]
    fn sky_gradient_changes_with_time_of_day() {
        let day = super::super::lighting_from_state(&AircraftState::default(), Some(43_200.0), None, 172);
        let night = super::super::lighting_from_state(&AircraftState::default(), Some(0.0), None, 172);
        assert_ne!(sky_dome(&day).mesh.vertices, sky_dome(&night).mesh.vertices);
    }
}
