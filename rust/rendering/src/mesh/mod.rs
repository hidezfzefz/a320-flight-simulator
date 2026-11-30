//! GPU-ready procedural mesh data: vertices, indices, transforms and checks.
//!
//! This module is **data only**. It never talks to a GPU API and never reads
//! simulation state. A backend (e.g. `rendering::backend`) uploads
//! [`Mesh::vertex_floats`] / [`Mesh::index_data`] as-is and uses
//! [`Transform::model_matrix`] as the model uniform.
//!
//! # Conventions
//!
//! - Vertex layout is interleaved, 12 floats / 48 bytes:
//!   `position[3], normal[3], uv[2], color[4]` (all `f32`, `repr(C)`).
//! - Geometry produced by [`crate::scene`] uses **scene coordinates**
//!   `[east_m, north_m, up_m]` (right-handed, Z up), metres, relative to the
//!   airport reference point. See `scene/README.md` for why.
//! - Triangles are counter-clockwise when seen from the side the normal
//!   points to. Winding is explicit; back-face culling is the backend's job.
//! - No `unsafe`, no global state, no wall clock, no RNG: identical inputs
//!   produce bit-identical buffers.

pub mod primitives;
pub mod validate;

pub use primitives::Axis;
pub use validate::{validate_mesh, GeometryReport, MeshIssue};

/// Number of `f32` values in one interleaved vertex.
pub const VERTEX_FLOATS: usize = 12;
/// Byte size of one interleaved vertex (`VERTEX_FLOATS * size_of::<f32>()`).
pub const VERTEX_STRIDE_BYTES: usize = VERTEX_FLOATS * std::mem::size_of::<f32>();

/// One GPU vertex: position, unit normal, texture coordinates, linear colour.
#[repr(C)]
#[derive(Copy, Clone, Debug, Default, PartialEq)]
pub struct Vertex {
    pub position: [f32; 3],
    pub normal: [f32; 3],
    pub uv: [f32; 2],
    /// Linear RGBA; `[1,1,1,1]` when the shader should use the material colour.
    pub color: [f32; 4],
}

impl Vertex {
    /// Construct a white (un-tinted) vertex.
    pub fn new(position: [f32; 3], normal: [f32; 3], uv: [f32; 2]) -> Self {
        Self { position, normal, uv, color: [1.0, 1.0, 1.0, 1.0] }
    }

    /// Construct a vertex carrying a colour multiplier (used by the sky dome).
    pub fn colored(position: [f32; 3], normal: [f32; 3], uv: [f32; 2], color: [f32; 4]) -> Self {
        Self { position, normal, uv, color }
    }

    /// Flatten into the documented interleaved layout.
    pub fn floats(self) -> [f32; VERTEX_FLOATS] {
        [
            self.position[0], self.position[1], self.position[2],
            self.normal[0], self.normal[1], self.normal[2],
            self.uv[0], self.uv[1],
            self.color[0], self.color[1], self.color[2], self.color[3],
        ]
    }
}

/// A triangle-list mesh with `u32` indices.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Mesh {
    pub name: String,
    pub vertices: Vec<Vertex>,
    pub indices: Vec<u32>,
}

impl Mesh {
    pub fn new(name: impl Into<String>) -> Self {
        Self { name: name.into(), vertices: Vec::new(), indices: Vec::new() }
    }

    pub fn vertex_count(&self) -> usize { self.vertices.len() }
    pub fn triangle_count(&self) -> usize { self.indices.len() / 3 }

    /// Append a vertex, returning its index (fits in `u32` for our meshes).
    pub fn vertex(&mut self, v: Vertex) -> u32 {
        debug_assert!(self.vertices.len() < u32::MAX as usize);
        let i = self.vertices.len() as u32;
        self.vertices.push(v);
        i
    }

    pub fn triangle(&mut self, a: u32, b: u32, c: u32) {
        self.indices.extend_from_slice(&[a, b, c]);
    }

    /// Two triangles `(a,b,c)` and `(a,c,d)`.
    pub fn quad(&mut self, a: u32, b: u32, c: u32, d: u32) {
        self.triangle(a, b, c);
        self.triangle(a, c, d);
    }

    /// Interleaved vertex floats, ready for `queue.write_buffer`.
    pub fn vertex_floats(&self) -> Vec<f32> {
        let mut out = Vec::with_capacity(self.vertices.len() * VERTEX_FLOATS);
        for v in &self.vertices {
            out.extend_from_slice(&v.floats());
        }
        out
    }

    pub fn index_data(&self) -> &[u32] { &self.indices }

    /// Map every UV into an atlas sub-rectangle `[u0, v0, u1, v1]`.
    ///
    /// Source UVs are tiled with `fract` semantics (exact integers map to 1,
    /// not 0, so a full `[0,1]` quad still covers the whole cell). Metric UVs
    /// in metres therefore repeat the cell, which is why atlas cells use
    /// small, tileable patterns. Pure and deterministic.
    pub fn remap_uv(&mut self, rect: [f32; 4]) {
        fn tile(u: f32) -> f32 {
            if !u.is_finite() { return 0.0; }
            let w = u - u.floor();
            if w == 0.0 && u > 0.0 { 1.0 } else { w }
        }
        let [u0, v0, u1, v1] = rect;
        for v in &mut self.vertices {
            let (u, t) = (tile(v.uv[0]), tile(v.uv[1]));
            v.uv = [u0 + u * (u1 - u0), v0 + t * (v1 - v0)];
        }
    }

    /// Axis-aligned bounds of the (already transformed) vertices.
    pub fn bounds(&self) -> ([f32; 3], [f32; 3]) {
        if self.vertices.is_empty() {
            return ([0.0; 3], [0.0; 3]);
        }
        let mut lo = self.vertices[0].position;
        let mut hi = lo;
        for v in &self.vertices[1..] {
            for k in 0..3 {
                lo[k] = lo[k].min(v.position[k]);
                hi[k] = hi[k].max(v.position[k]);
            }
        }
        (lo, hi)
    }

    /// Transform every position and normal in place. Normals are renormalised
    /// after the linear part so non-uniform scales stay unit length.
    pub fn transform(&mut self, t: &Transform) {
        for v in &mut self.vertices {
            v.position = t.apply_position(v.position);
            let n = t.apply_direction(v.normal);
            let len = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt();
            v.normal = if len > 1e-12 { [n[0] / len, n[1] / len, n[2] / len] } else { [0.0, 0.0, 1.0] };
        }
    }

    /// Append a transformed copy of `other` (index offsets adjusted).
    pub fn merge(&mut self, other: &Mesh, t: &Transform) {
        let base = self.vertices.len() as u32;
        for v in &other.vertices {
            let mut v2 = *v;
            v2.position = t.apply_position(v.position);
            let n = t.apply_direction(v.normal);
            let len = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt();
            v2.normal = if len > 1e-12 { [n[0] / len, n[1] / len, n[2] / len] } else { [0.0, 0.0, 1.0] };
            self.vertices.push(v2);
        }
        self.indices.extend(other.indices.iter().map(|i| i + base));
    }
}

/// Affine transform. `linear` is **row-major** 3x3; `translation` in metres.
///
/// `model_matrix()` returns a column-major 4x4 array (wgpu / OpenGL uniform
/// friendly) with the standard "column vectors" convention:
/// `world = linear * local + translation`.
#[repr(C)]
#[derive(Copy, Clone, Debug, PartialEq)]
pub struct Transform {
    pub linear: [f32; 9],
    pub translation: [f32; 3],
}

impl Default for Transform {
    fn default() -> Self { Self::IDENTITY }
}

impl Transform {
    pub const IDENTITY: Self = Self {
        linear: [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
        translation: [0.0, 0.0, 0.0],
    };

    /// Build from three **columns** (images of local X, Y, Z basis vectors).
    pub fn from_columns(x: [f32; 3], y: [f32; 3], z: [f32; 3]) -> Self {
        Self {
            linear: [x[0], y[0], z[0], x[1], y[1], z[1], x[2], y[2], z[2]],
            translation: [0.0; 3],
        }
    }

    pub fn with_translation(mut self, t: [f32; 3]) -> Self {
        self.translation = t;
        self
    }

    /// Yaw about scene +Z (up). `rad` is a compass heading: 0 = north (+Y),
    /// positive turns toward east (+X). Local +Y maps to the heading vector.
    pub fn from_yaw_rad(rad: f64) -> Self {
        let c = rad.cos() as f32;
        let s = rad.sin() as f32;
        Self {
            // Local +Y (north) -> (sin? ) see doc: heading 90 => local north -> east.
            linear: [c, s, 0.0, -s, c, 0.0, 0.0, 0.0, 1.0],
            translation: [0.0; 3],
        }
    }

    pub fn apply_position(&self, p: [f32; 3]) -> [f32; 3] {
        let l = &self.linear;
        [
            l[0] * p[0] + l[1] * p[1] + l[2] * p[2] + self.translation[0],
            l[3] * p[0] + l[4] * p[1] + l[5] * p[2] + self.translation[1],
            l[6] * p[0] + l[7] * p[1] + l[8] * p[2] + self.translation[2],
        ]
    }

    pub fn apply_direction(&self, p: [f32; 3]) -> [f32; 3] {
        let l = &self.linear;
        [
            l[0] * p[0] + l[1] * p[1] + l[2] * p[2],
            l[3] * p[0] + l[4] * p[1] + l[5] * p[2],
            l[6] * p[0] + l[7] * p[1] + l[8] * p[2],
        ]
    }

    /// Column-major 4x4 model matrix (wgpu-friendly).
    pub fn model_matrix(&self) -> [f32; 16] {
        let l = &self.linear;
        [
            l[0], l[3], l[6], 0.0,
            l[1], l[4], l[7], 0.0,
            l[2], l[5], l[8], 0.0,
            self.translation[0], self.translation[1], self.translation[2], 1.0,
        ]
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn vertex_layout_is_12_floats_and_48_bytes() {
        assert_eq!(VERTEX_FLOATS, 12);
        assert_eq!(VERTEX_STRIDE_BYTES, 48);
        assert_eq!(std::mem::size_of::<Vertex>(), 48);
        let v = Vertex::new([1.0, 2.0, 3.0], [0.0, 0.0, 1.0], [0.25, 0.5]);
        assert_eq!(v.floats(), [1.0, 2.0, 3.0, 0.0, 0.0, 1.0, 0.25, 0.5, 1.0, 1.0, 1.0, 1.0]);
    }

    #[test]
    fn transform_yaw_maps_north_to_heading() {
        let t = Transform::from_yaw_rad(std::f64::consts::FRAC_PI_2);
        let north = t.apply_direction([0.0, 1.0, 0.0]);
        assert!((north[0] - 1.0).abs() < 1e-6, "{north:?}");
        assert!((north[1]).abs() < 1e-6, "{north:?}");
        let east = t.apply_direction([1.0, 0.0, 0.0]);
        assert!((east[1] + 1.0).abs() < 1e-6, "{east:?}");
        assert_eq!(Transform::IDENTITY.model_matrix()[..4], [1.0, 0.0, 0.0, 0.0]);
    }

    #[test]
    fn remap_uv_tiles_metric_coordinates_into_an_atlas_cell() {
        let mut m = Mesh::new("uv-test");
        for (u, v) in [(0.0, 0.0), (1.0, 1.0), (2.25, -0.5), (0.5, 0.25)] {
            m.vertex(Vertex::new([0.0, 0.0, 0.0], [0.0, 0.0, 1.0], [u, v]));
        }
        m.remap_uv([0.25, 0.5, 0.5, 0.75]);
        let uvs = m.vertices.iter().map(|v| v.uv).collect::<Vec<_>>();
        assert_eq!(uvs[0], [0.25, 0.5]);
        assert_eq!(uvs[1], [0.5, 0.75], "exact 1.0 must reach the cell's far edge");
        assert!((uvs[2][0] - (0.25 + 0.25 * 0.25)).abs() < 1e-6, "{:?}", uvs[2]);
        assert!((uvs[2][1] - (0.5 + 0.5 * 0.25)).abs() < 1e-6, "{:?}", uvs[2]);
        assert!((uvs[3][0] - 0.375).abs() < 1e-6 && (uvs[3][1] - 0.5625).abs() < 1e-6);
        assert!(uvs.iter().all(|uv| uv.iter().all(|u| (0.0..=1.0).contains(u))));
    }

    #[test]
    fn merge_adjusts_indices_and_transforms_positions() {
        let mut a = Mesh::new("a");
        let mut b = Mesh::new("b");
        b.vertex(Vertex::new([0.0, 0.0, 0.0], [0.0, 0.0, 1.0], [0.0, 0.0]));
        b.vertex(Vertex::new([1.0, 0.0, 0.0], [0.0, 0.0, 1.0], [1.0, 0.0]));
        b.vertex(Vertex::new([0.0, 1.0, 0.0], [0.0, 0.0, 1.0], [0.0, 1.0]));
        b.triangle(0, 1, 2);
        a.merge(&b, &Transform::IDENTITY.with_translation([10.0, 20.0, 30.0]));
        assert_eq!(a.triangle_count(), 1);
        assert_eq!(a.indices, vec![0, 1, 2]);
        assert_eq!(a.vertices[1].position, [11.0, 20.0, 30.0]);
    }
}
