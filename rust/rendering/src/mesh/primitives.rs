//! Small procedural primitives used by the scene builders.
//!
//! Every function appends to a caller-owned [`Mesh`] (or returns one) so a
//! whole aircraft/airport can be batched into a handful of draw calls. All
//! maths is deterministic `f32` and all triangles are built with an explicit
//! orientation check against the requested normal.

use std::f64::consts::TAU;

use super::{Mesh, Transform, Vertex};

/// Principal axis of a cylinder / cone in local mesh coordinates.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum Axis { X, Y, Z }

fn cross(a: [f32; 3], b: [f32; 3]) -> [f32; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

fn sub(a: [f32; 3], b: [f32; 3]) -> [f32; 3] { [a[0] - b[0], a[1] - b[1], a[2] - b[2]] }

fn add(a: [f32; 3], b: [f32; 3]) -> [f32; 3] { [a[0] + b[0], a[1] + b[1], a[2] + b[2]] }

fn dot(a: [f32; 3], b: [f32; 3]) -> f32 { a[0] * b[0] + a[1] * b[1] + a[2] * b[2] }

fn unit(v: [f32; 3]) -> [f32; 3] {
    let len = (dot(v, v)).sqrt();
    if len > 1e-12 { [v[0] / len, v[1] / len, v[2] / len] } else { [0.0, 0.0, 1.0] }
}

/// Push a quad whose winding is flipped if needed so its face normal agrees
/// with `expected`. UVs are `[0,0] [1,0] [1,1] [0,1]` scaled by `uv_scale`.
pub fn quad_oriented(
    mesh: &mut Mesh,
    a: [f32; 3], b: [f32; 3], c: [f32; 3], d: [f32; 3],
    expected: [f32; 3],
    uv_scale: [f32; 2],
    color: [f32; 4],
) {
    let n = cross(sub(b, a), sub(c, a));
    let (p0, p1, p2, p3, uvs) = if dot(n, expected) >= 0.0 {
        (a, b, c, d, [[0.0, 0.0], [uv_scale[0], 0.0], [uv_scale[0], uv_scale[1]], [0.0, uv_scale[1]]])
    } else {
        (d, c, b, a, [[0.0, uv_scale[1]], [uv_scale[0], uv_scale[1]], [uv_scale[0], 0.0], [0.0, 0.0]])
    };
    let face_normal = unit(cross(sub(p1, p0), sub(p2, p0)));
    let i0 = mesh.vertex(Vertex::colored(p0, face_normal, uvs[0], color));
    let i1 = mesh.vertex(Vertex::colored(p1, face_normal, uvs[1], color));
    let i2 = mesh.vertex(Vertex::colored(p2, face_normal, uvs[2], color));
    let i3 = mesh.vertex(Vertex::colored(p3, face_normal, uvs[3], color));
    mesh.quad(i0, i1, i2, i3);
}

/// Append a flat panel with an explicit UV rectangle.
///
/// `center` is the panel centre; `half_right` / `half_up` are the in-plane
/// half-extent vectors (not necessarily unit length). `uv_rect` is
/// `[u0, v0, u1, v1]` in texture space, so a panel can address a sub-rectangle
/// of an atlas or a whole screen texture. Winding is flipped when needed so
/// the emitted face normal agrees with `expected`.
///
/// This is the primitive used for cockpit screen quads, panel labels and
/// windshield panes; it produces 4 vertices / 2 non-degenerate triangles.
pub fn panel_into(
    mesh: &mut Mesh,
    center: [f32; 3],
    half_right: [f32; 3],
    half_up: [f32; 3],
    expected: [f32; 3],
    uv_rect: [f32; 4],
    color: [f32; 4],
) {
    let p0 = sub(sub(center, half_right), half_up);
    let p1 = sub(add(center, half_right), half_up);
    let p2 = add(add(center, half_right), half_up);
    let p3 = add(sub(center, half_right), half_up);
    let [u0, v0, u1, v1] = uv_rect;
    let n = cross(sub(p1, p0), sub(p2, p0));
    let (a, b, c, d, uvs) = if dot(n, expected) >= 0.0 {
        (p0, p1, p2, p3, [[u0, v0], [u1, v0], [u1, v1], [u0, v1]])
    } else {
        (p3, p2, p1, p0, [[u0, v1], [u1, v1], [u1, v0], [u0, v0]])
    };
    let face_normal = unit(cross(sub(b, a), sub(c, a)));
    let i0 = mesh.vertex(Vertex::colored(a, face_normal, uvs[0], color));
    let i1 = mesh.vertex(Vertex::colored(b, face_normal, uvs[1], color));
    let i2 = mesh.vertex(Vertex::colored(c, face_normal, uvs[2], color));
    let i3 = mesh.vertex(Vertex::colored(d, face_normal, uvs[3], color));
    mesh.quad(i0, i1, i2, i3);
}

/// Standalone one-panel mesh (see [`panel_into`]).
pub fn panel_mesh(
    name: impl Into<String>,
    center: [f32; 3],
    half_right: [f32; 3],
    half_up: [f32; 3],
    expected: [f32; 3],
    uv_rect: [f32; 4],
    color: [f32; 4],
) -> Mesh {
    let mut m = Mesh::new(name);
    panel_into(&mut m, center, half_right, half_up, expected, uv_rect, color);
    m
}

/// Push a triangle whose winding is flipped if needed to face `expected`.
pub fn triangle_oriented(
    mesh: &mut Mesh,
    a: [f32; 3], b: [f32; 3], c: [f32; 3],
    expected: [f32; 3],
    color: [f32; 4],
) {
    let n = cross(sub(b, a), sub(c, a));
    let (p0, p1, p2) = if dot(n, expected) >= 0.0 { (a, b, c) } else { (c, b, a) };
    let normal = unit(cross(sub(p1, p0), sub(p2, p0)));
    let i0 = mesh.vertex(Vertex::colored(p0, normal, [0.0, 0.0], color));
    let i1 = mesh.vertex(Vertex::colored(p1, normal, [1.0, 0.0], color));
    let i2 = mesh.vertex(Vertex::colored(p2, normal, [0.5, 1.0], color));
    mesh.triangle(i0, i1, i2);
}

/// Append an axis-aligned box (24 vertices, 12 triangles).
pub fn box_into(mesh: &mut Mesh, center: [f32; 3], size: [f32; 3], color: [f32; 4]) {
    let [cx, cy, cz] = center;
    let [sx, sy, sz] = [size[0] * 0.5, size[1] * 0.5, size[2] * 0.5];
    let (x0, x1) = (cx - sx, cx + sx);
    let (y0, y1) = (cy - sy, cy + sy);
    let (z0, z1) = (cz - sz, cz + sz);
    let faces: [([[f32; 3]; 4], [f32; 3]); 6] = [
        ([[x1, y0, z0], [x1, y1, z0], [x1, y1, z1], [x1, y0, z1]], [1.0, 0.0, 0.0]),
        ([[x0, y0, z1], [x0, y1, z1], [x0, y1, z0], [x0, y0, z0]], [-1.0, 0.0, 0.0]),
        ([[x1, y1, z0], [x0, y1, z0], [x0, y1, z1], [x1, y1, z1]], [0.0, 1.0, 0.0]),
        ([[x0, y0, z0], [x1, y0, z0], [x1, y0, z1], [x0, y0, z1]], [0.0, -1.0, 0.0]),
        ([[x0, y0, z1], [x1, y0, z1], [x1, y1, z1], [x0, y1, z1]], [0.0, 0.0, 1.0]),
        ([[x0, y1, z0], [x1, y1, z0], [x1, y0, z0], [x0, y0, z0]], [0.0, 0.0, -1.0]),
    ];
    for (corners, normal) in faces {
        quad_oriented(mesh, corners[0], corners[1], corners[2], corners[3], normal, [1.0, 1.0], color);
    }
}

/// Return a standalone box mesh.
pub fn box_mesh(name: impl Into<String>, center: [f32; 3], size: [f32; 3], color: [f32; 4]) -> Mesh {
    let mut m = Mesh::new(name);
    box_into(&mut m, center, size, color);
    m
}

/// Append a cylinder/cone along `axis`, centred on `center`.
///
/// `radius_start` is at `-length/2`, `radius_end` at `+length/2`. A zero
/// radius collapses that end to a pointed tip (no degenerate triangles are
/// emitted). Smooth radial normals are used on the side, flat normals on caps.
pub fn cylinder_into(
    mesh: &mut Mesh,
    center: [f32; 3],
    axis: Axis,
    length: f32,
    radius_start: f32,
    radius_end: f32,
    segments: u32,
    color: [f32; 4],
) {
    let segments = segments.max(3);
    let radial = |theta: f64| -> [f32; 3] {
        let (c, s) = (theta.cos() as f32, theta.sin() as f32);
        match axis { Axis::X => [0.0, c, s], Axis::Y => [c, 0.0, s], Axis::Z => [c, s, 0.0] }
    };
    let point = |along: f32, r: f32, theta: f64| -> [f32; 3] {
        let rv = radial(theta);
        let base = match axis { Axis::X => [along, 0.0, 0.0], Axis::Y => [0.0, along, 0.0], Axis::Z => [0.0, 0.0, along] };
        [
            center[0] + base[0] + rv[0] * r,
            center[1] + base[1] + rv[1] * r,
            center[2] + base[2] + rv[2] * r,
        ]
    };
    let axial = |sign: f32| -> [f32; 3] {
        match axis { Axis::X => [sign, 0.0, 0.0], Axis::Y => [0.0, sign, 0.0], Axis::Z => [0.0, 0.0, sign] }
    };
    let half = length * 0.5;
    let slope = (radius_start - radius_end) / length.max(1e-6);
    let side_normal = |theta: f64| -> [f32; 3] {
        let rv = radial(theta);
        let av = axial(1.0);
        unit([rv[0] + av[0] * slope, rv[1] + av[1] * slope, rv[2] + av[2] * slope])
    };

    let make_ring = |along: f32, r: f32, m: &mut Mesh| -> Vec<u32> {
        if r <= 0.0 { return Vec::new(); }
        let mut ids = Vec::with_capacity(segments as usize);
        for i in 0..segments {
            let theta = TAU * i as f64 / segments as f64;
            let v = Vertex::colored(point(along, r, theta), side_normal(theta),
                [i as f32 / segments as f32, if along < 0.0 { 0.0 } else { 1.0 }], color);
            ids.push(m.vertex(v));
        }
        ids
    };

    let ring0 = make_ring(-half, radius_start, mesh);
    let ring1 = make_ring(half, radius_end, mesh);
    for i in 0..segments as usize {
        let j = (i + 1) % segments as usize;
        match (ring0.is_empty(), ring1.is_empty()) {
            (false, false) => {
                // Side normals are smooth; use the radial direction only to pick winding.
                let rv = radial(TAU * (i as f64 + 0.5) / segments as f64);
                let a = point(-half, radius_start, TAU * i as f64 / segments as f64);
                let b = point(-half, radius_start, TAU * j as f64 / segments as f64);
                let c = point(half, radius_end, TAU * j as f64 / segments as f64);
                let n = cross(sub(b, a), sub(c, a));
                if dot(n, rv) >= 0.0 { mesh.quad(ring0[i], ring0[j], ring1[j], ring1[i]); }
                else { mesh.quad(ring1[i], ring1[j], ring0[j], ring0[i]); }
            }
            (true, false) => {
                let tip = point(-half, 0.0, 0.0);
                let a = point(half, radius_end, TAU * i as f64 / segments as f64);
                let b = point(half, radius_end, TAU * j as f64 / segments as f64);
                triangle_oriented(mesh, tip, a, b, axial(1.0), color);
            }
            (false, true) => {
                let tip = point(half, 0.0, 0.0);
                let a = point(-half, radius_start, TAU * i as f64 / segments as f64);
                let b = point(-half, radius_start, TAU * j as f64 / segments as f64);
                triangle_oriented(mesh, a, b, tip, axial(1.0), color);
            }
            (true, true) => {} // zero-length line: nothing to draw
        }
    }
    // Flat caps (only at non-pointed ends).
    for (along, r, sign) in [(-half, radius_start, -1.0), (half, radius_end, 1.0)] {
        if r <= 0.0 { continue; }
        let center_id = mesh.vertex(Vertex::colored(point(along, 0.0, 0.0), axial(sign), [0.5, 0.5], color));
        let cap_ring = make_ring(along, r, mesh);
        let an = axial(sign);
        for i in 0..segments as usize {
            let j = (i + 1) % segments as usize;
            let a = point(along, r, TAU * i as f64 / segments as f64);
            let b = point(along, r, TAU * j as f64 / segments as f64);
            let n = cross(sub(a, point(along, 0.0, 0.0)), sub(b, point(along, 0.0, 0.0)));
            if dot(n, an) >= 0.0 { mesh.triangle(center_id, cap_ring[i], cap_ring[j]); }
            else { mesh.triangle(center_id, cap_ring[j], cap_ring[i]); }
        }
    }
}

pub fn cylinder(
    name: impl Into<String>, center: [f32; 3], axis: Axis, length: f32,
    radius_start: f32, radius_end: f32, segments: u32, color: [f32; 4],
) -> Mesh {
    let mut m = Mesh::new(name);
    cylinder_into(&mut m, center, axis, length, radius_start, radius_end, segments, color);
    m
}

/// Append a UV sphere. Poles are single vertices; no degenerate triangles.
pub fn sphere_into(mesh: &mut Mesh, center: [f32; 3], radius: f32, segments: u32, rings: u32, color: [f32; 4]) {
    let (segments, rings) = (segments.max(3), rings.max(2));
    let sphere_point = |theta: f64, phi: f64| -> [f32; 3] {
        [
            center[0] + radius * theta.sin() as f32 * phi.cos() as f32,
            center[1] + radius * theta.sin() as f32 * phi.sin() as f32,
            center[2] + radius * theta.cos() as f32,
        ]
    };
    let normal_at = |p: [f32; 3]| unit(sub(p, center));
    let north = mesh.vertex(Vertex::colored(sphere_point(0.0, 0.0), [0.0, 0.0, 1.0], [0.5, 1.0], color));
    let south = mesh.vertex(Vertex::colored(sphere_point(std::f64::consts::PI, 0.0), [0.0, 0.0, -1.0], [0.5, 0.0], color));
    let north_p = mesh.vertices[north as usize].position;
    let south_p = mesh.vertices[south as usize].position;
    let mut bands = Vec::with_capacity(rings as usize - 1);
    for r in 1..rings {
        let theta = std::f64::consts::PI * r as f64 / rings as f64;
        let mut ring = Vec::with_capacity(segments as usize);
        for s in 0..segments {
            let phi = TAU * s as f64 / segments as f64;
            let p = sphere_point(theta, phi);
            let uv = [s as f32 / segments as f32, 1.0 - r as f32 / rings as f32];
            ring.push(mesh.vertex(Vertex::colored(p, normal_at(p), uv, color)));
        }
        bands.push(ring);
    }
    for s in 0..segments as usize {
        let t = (s + 1) % segments as usize;
        if let Some(first) = bands.first() {
            let a = mesh.vertices[first[s] as usize].position;
            let b = mesh.vertices[first[t] as usize].position;
            let n = cross(sub(a, north_p), sub(b, north_p));
            if dot(n, [0.0, 0.0, 1.0]) >= 0.0 { mesh.triangle(north, first[s], first[t]); }
            else { mesh.triangle(north, first[t], first[s]); }
        }
    }
    for (i, band) in bands.iter().enumerate() {
        let next = if i + 1 < bands.len() { Some(&bands[i + 1]) } else { None };
        for s in 0..segments as usize {
            let t = (s + 1) % segments as usize;
            match next {
                Some(nb) => {
                    let p0 = mesh.vertices[band[s] as usize].position;
                    let p1 = mesh.vertices[band[t] as usize].position;
                    let p2 = mesh.vertices[nb[t] as usize].position;
                    let expected = normal_at(p0);
                    let n = cross(sub(p1, p0), sub(p2, p0));
                    if dot(n, expected) >= 0.0 { mesh.quad(band[s], band[t], nb[t], nb[s]); }
                    else { mesh.quad(nb[s], nb[t], band[t], band[s]); }
                }
                None => {
                    let p0 = mesh.vertices[band[s] as usize].position;
                    let p1 = mesh.vertices[band[t] as usize].position;
                    let n = cross(sub(p1, p0), sub(south_p, p0));
                    if dot(n, [0.0, 0.0, -1.0]) >= 0.0 { mesh.triangle(band[s], band[t], south); }
                    else { mesh.triangle(band[t], band[s], south); }
                }
            }
        }
    }
}

/// Append a flat ribbon of constant width around a polyline.
///
/// The side offset is `normalize(cross(up, segment_direction))`. Segments are
/// emitted independently (no miter), so adjacent quads may overlap slightly
/// at corners — acceptable for flat pavement strips and centreline paint.
pub fn ribbon_into(
    mesh: &mut Mesh,
    points: &[[f32; 3]],
    width_m: f32,
    up: [f32; 3],
    color: [f32; 4],
) {
    if points.len() < 2 || width_m <= 0.0 { return; }
    for pair in points.windows(2) {
        let dir = unit(sub(pair[1], pair[0]));
        let side = unit(cross(up, dir));
        let half = width_m * 0.5;
        let a = [pair[0][0] - side[0] * half, pair[0][1] - side[1] * half, pair[0][2] - side[2] * half];
        let b = [pair[1][0] - side[0] * half, pair[1][1] - side[1] * half, pair[1][2] - side[2] * half];
        let c = [pair[1][0] + side[0] * half, pair[1][1] + side[1] * half, pair[1][2] + side[2] * half];
        let d = [pair[0][0] + side[0] * half, pair[0][1] + side[1] * half, pair[0][2] + side[2] * half];
        quad_oriented(mesh, a, b, c, d, up, [width_m, 1.0], color);
    }
}

/// Append a rotated box: local box built around the origin, then transformed.
pub fn oriented_box_into(
    mesh: &mut Mesh, center: [f32; 3], size: [f32; 3], yaw_rad: f64, color: [f32; 4],
) {
    let mut local = Mesh::new("tmp");
    box_into(&mut local, [0.0, 0.0, 0.0], size, color);
    local.transform(&Transform::from_yaw_rad(yaw_rad));
    for v in &local.vertices {
        let mut v2 = *v;
        v2.position[0] += center[0];
        v2.position[1] += center[1];
        v2.position[2] += center[2];
        mesh.vertices.push(v2);
    }
    let base = mesh.vertices.len() as u32 - local.vertices.len() as u32;
    mesh.indices.extend(local.indices.iter().map(|i| i + base));
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mesh::validate::validate_mesh;

    #[test]
    fn box_has_12_non_degenerate_triangles() {
        let m = box_mesh("b", [0.0, 0.0, 0.0], [1.0, 2.0, 3.0], [1.0; 4]);
        assert_eq!(m.vertex_count(), 24);
        assert_eq!(m.triangle_count(), 12);
        let report = validate_mesh(&m, 1e-4);
        assert!(report.issues.is_empty(), "{:?}", report.issues);
    }

    #[test]
    fn cylinder_and_cone_are_valid() {
        for (r0, r1) in [(2.0, 2.0), (2.0, 0.0), (0.0, 2.0)] {
            let m = cylinder("c", [0.0, 0.0, 0.0], Axis::X, 4.0, r0, r1, 12, [1.0; 4]);
            let report = validate_mesh(&m, 1e-4);
            assert!(report.issues.is_empty(), "r0={r0} r1={r1}: {:?}", report.issues);
        }
    }

    #[test]
    fn panel_into_honours_face_direction_uv_rect_and_winding() {
        // Panel facing -X (toward a pilot sitting at smaller x).
        let m = panel_mesh("screen", [1.0, 0.0, 0.0], [0.0, 0.25, 0.0],
            [0.0, 0.0, -0.2], [-1.0, 0.0, 0.0], [0.25, 0.5, 0.75, 1.0], [1.0; 4]);
        let report = validate_mesh(&m, 1e-4);
        assert!(report.is_valid(), "{:?}", report.issues);
        assert_eq!((report.vertices, report.triangles), (4, 2));
        assert!(m.vertices.iter().all(|v| v.normal[0] <= -0.999));
        let u_min = m.vertices.iter().map(|v| v.uv[0]).fold(f32::INFINITY, f32::min);
        let u_max = m.vertices.iter().map(|v| v.uv[0]).fold(f32::NEG_INFINITY, f32::max);
        let v_min = m.vertices.iter().map(|v| v.uv[1]).fold(f32::INFINITY, f32::min);
        let v_max = m.vertices.iter().map(|v| v.uv[1]).fold(f32::NEG_INFINITY, f32::max);
        assert!((u_min - 0.25).abs() < 1e-6 && (u_max - 0.75).abs() < 1e-6);
        assert!((v_min - 0.5).abs() < 1e-6 && (v_max - 1.0).abs() < 1e-6);
        // Requesting the opposite facing direction must flip the winding, not
        // change the geometry or the UV rectangle.
        let flipped = panel_mesh("screen", [1.0, 0.0, 0.0], [0.0, 0.25, 0.0],
            [0.0, 0.0, -0.2], [1.0, 0.0, 0.0], [0.25, 0.5, 0.75, 1.0], [1.0; 4]);
        assert!(flipped.vertices.iter().all(|v| v.normal[0] >= 0.999));
        assert!(validate_mesh(&flipped, 1e-4).is_valid());
        assert_eq!(flipped.indices, vec![0, 1, 2, 0, 2, 3]);
        assert_eq!(flipped.vertices[0].position, m.vertices[3].position);
        assert_eq!(flipped.vertices[0].uv, [0.25, 1.0]);
    }

    #[test]
    fn sphere_and_ribbon_are_valid_and_deterministic() {
        let mut s = Mesh::new("s");
        sphere_into(&mut s, [0.0, 0.0, 0.0], 3.0, 16, 8, [1.0; 4]);
        let mut s2 = Mesh::new("s");
        sphere_into(&mut s2, [0.0, 0.0, 0.0], 3.0, 16, 8, [1.0; 4]);
        assert_eq!(s, s2);
        assert!(validate_mesh(&s, 1e-4).issues.is_empty());
        let mut r = Mesh::new("r");
        ribbon_into(&mut r, &[[0.0, 0.0, 0.0], [10.0, 0.0, 0.0], [10.0, 10.0, 0.0]], 2.0, [0.0, 0.0, 1.0], [1.0; 4]);
        assert_eq!(r.triangle_count(), 4);
        assert!(validate_mesh(&r, 1e-4).issues.is_empty());
    }
}
