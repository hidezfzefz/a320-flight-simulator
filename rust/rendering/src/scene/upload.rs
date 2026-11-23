//! Convert a [`Scene`] into flat GPU buffers a backend can upload as-is.
//!
//! This is a **CPU data transform**, feature-independent and headless-testable.
//! It applies each draw call's transform, converts scene coordinates
//! `[east, north, up]` to the right-handed render world used by the wgpu
//! backend (`[east, up, -north]`, see `crate::camera::ned_to_render`), and
//! bakes material colours plus a simple sun/ambient term into vertex colours.
//!
//! The resulting vertex layout is 6 floats / 24 bytes:
//! `position[3], color[3]`. The backend shader needs only those two attributes
//! and one view-projection uniform. No texture, normal buffer or index format
//! beyond `u32` is required.
//!
//! Baked lighting is deliberately simple: a Lambert term from the scene's
//! directional light plus the hemisphere ambient. It is **not** a PBR pass and
//! it does not implement the shadow map descriptor. See `scene/README.md`.

use super::{DrawCommand, Scene, MAT_ADDITIVE, MAT_UNLIT};

/// Floats per uploaded vertex (`position[3] + color[3]`).
pub const UPLOAD_VERTEX_FLOATS: usize = 6;
/// Bytes per uploaded vertex.
pub const UPLOAD_STRIDE_BYTES: usize = UPLOAD_VERTEX_FLOATS * std::mem::size_of::<f32>();

/// One contiguous `draw_indexed(first_index, index_count)` range.
#[derive(Clone, Debug, PartialEq)]
pub struct DrawRange {
    pub name: String,
    pub first_index: u32,
    pub index_count: u32,
    pub material: String,
}

/// Flat vertex/index buffers and per-draw ranges for one scene snapshot.
#[derive(Clone, Debug, PartialEq)]
pub struct SceneUpload {
    pub vertices: Vec<f32>,
    pub indices: Vec<u32>,
    pub ranges: Vec<DrawRange>,
}

impl SceneUpload {
    pub fn vertex_count(&self) -> u32 {
        (self.vertices.len() / UPLOAD_VERTEX_FLOATS) as u32
    }
    pub fn triangle_count(&self) -> usize { self.indices.len() / 3 }
}

/// Scene -> render-world upload buffers.
pub fn upload_scene(scene: &Scene) -> SceneUpload {
    let mut vertices = Vec::new();
    let mut indices = Vec::new();
    let mut ranges = Vec::with_capacity(scene.draw_commands().len());
    let light = &scene.lighting();
    let sun = light.sun.direction;
    let ambient = light.ambient.intensity.clamp(0.0, 1.5);

    for cmd in scene.draw_commands() {
        if !visible(cmd) { continue; }
        let Some(mesh) = scene.mesh(cmd.mesh) else { continue; };
        if mesh.indices.is_empty() || mesh.vertices.is_empty() { continue; }
        let first_vertex = vertices.len() / UPLOAD_VERTEX_FLOATS;
        let first_index = indices.len() as u32;
        let material_color = cmd.material.base_color;
        let emissive = cmd.material.emissive;
        let unlit = cmd.material.flags & MAT_UNLIT != 0 || cmd.material.flags & MAT_ADDITIVE != 0;

        for v in &mesh.vertices {
            let world = cmd.transform.apply_position(v.position);
            // Scene [E,N,U] -> render [E,U,-N].
            vertices.extend_from_slice(&[world[0], world[2], -world[1]]);
            let base = [
                material_color[0] * v.color[0],
                material_color[1] * v.color[1],
                material_color[2] * v.color[2],
            ];
            let rgb = if unlit {
                [
                    base[0] + emissive[0],
                    base[1] + emissive[1],
                    base[2] + emissive[2],
                ]
            } else {
                let n = cmd.transform.apply_direction(v.normal);
                let nlen = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt();
                let n = if nlen > 1e-9 { [n[0] / nlen, n[1] / nlen, n[2] / nlen] } else { [0.0, 0.0, 1.0] };
                let ndotl = (n[0] * sun[0] + n[1] * sun[1] + n[2] * sun[2]).max(0.0);
                let diffuse = 0.18 * ambient + 0.82 * light.sun.intensity * ndotl;
                [
                    (base[0] * diffuse + emissive[0] + 0.02 * ambient * light.ambient.sky_color[0]).max(0.0),
                    (base[1] * diffuse + emissive[1] + 0.02 * ambient * light.ambient.sky_color[1]).max(0.0),
                    (base[2] * diffuse + emissive[2] + 0.02 * ambient * light.ambient.sky_color[2]).max(0.0),
                ]
            };
            vertices.extend_from_slice(&rgb);
        }
        for i in &mesh.indices {
            indices.push(i + first_vertex as u32);
        }
        ranges.push(DrawRange {
            name: cmd.name.clone(),
            first_index,
            index_count: mesh.indices.len() as u32,
            material: cmd.material.name.clone(),
        });
    }
    SceneUpload { vertices, indices, ranges }
}

fn visible(_cmd: &DrawCommand) -> bool { true }

#[cfg(test)]
mod tests {
    use super::*;
    use sim_types::state::AircraftState;

    #[test]
    fn upload_is_finite_strided_and_deterministic() {
        let scene = super::super::SceneBuilder::new().build(&AircraftState::default()).unwrap();
        let a = upload_scene(&scene);
        let b = upload_scene(&scene);
        assert_eq!(a, b);
        assert_eq!(a.vertices.len() % UPLOAD_VERTEX_FLOATS, 0);
        assert_eq!(UPLOAD_STRIDE_BYTES, 24);
        assert!(a.vertices.iter().all(|f| f.is_finite()));
        // Colour components (floats 3..6 of each vertex) are non-negative.
        assert!(a.vertices.iter().skip(3).step_by(UPLOAD_VERTEX_FLOATS)
            .all(|f| *f >= 0.0 && f.is_finite()));
        assert!(!a.indices.is_empty() && a.indices.len() % 3 == 0);
    }

    #[test]
    fn draw_ranges_cover_all_indices_without_overlap() {
        let scene = super::super::SceneBuilder::new().build(&AircraftState::default()).unwrap();
        let up = upload_scene(&scene);
        assert!(!up.ranges.is_empty());
        let mut next = 0u32;
        for r in &up.ranges {
            assert_eq!(r.first_index, next);
            assert!(r.index_count > 0, "{}", r.name);
            next += r.index_count;
        }
        assert_eq!(next as usize, up.indices.len());
        assert!(up.indices.iter().all(|&i| (i as usize) < up.vertex_count() as usize));
    }

    #[test]
    fn night_sky_is_darker_than_day_sky() {
        let day = super::super::SceneBuilder::new().with_time_of_day_s(43_200.0)
            .build(&AircraftState::default()).unwrap();
        let night = super::super::SceneBuilder::new().with_time_of_day_s(0.0)
            .build(&AircraftState::default()).unwrap();
        let bright = |s: &Scene| {
            let up = upload_scene(s);
            up.vertices.iter().take(UPLOAD_VERTEX_FLOATS * 100).skip(3).step_by(UPLOAD_VERTEX_FLOATS).sum::<f32>()
        };
        assert!(bright(&day) > bright(&night), "daylight should brighten the sky dome");
    }
}
