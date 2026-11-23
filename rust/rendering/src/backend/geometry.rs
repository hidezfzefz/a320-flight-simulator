//! Vertex data for the built-in "clear depth-tested scene".
//!
//! This is intentionally tiny: a ground quad, an aircraft marker and a fin.
//! It exists to prove the wgpu pipeline, depth buffer and MSAA attachments are
//! wired correctly. Role 2's `scene/**` module supplies the real A320 mesh.

/// Floats per vertex: position(3), colour(3), origin-follow kind(1).
pub const VERTEX_FLOATS: usize = 7;
/// Byte stride of a vertex in the GPU vertex buffer.
pub const VERTEX_STRIDE: u64 = (VERTEX_FLOATS * std::mem::size_of::<f32>()) as u64;

fn push(v: &mut Vec<f32>, pos: [f32; 3], color: [f32; 3], kind: f32) {
    v.extend_from_slice(&pos);
    v.extend_from_slice(&color);
    v.push(kind);
}

/// Deterministic interleaved vertex buffer for the clear scene.
///
/// `kind` tells the vertex shader how to apply `scene_origin`:
/// `0` = absolute render world, `1` = follow aircraft X/Z (ground),
/// `2` = follow aircraft fully (aircraft marker).
pub fn clear_scene_vertices() -> Vec<f32> {
    let mut v = Vec::with_capacity(12 * VERTEX_FLOATS);
    let ground = [0.07_f32, 0.13_f32, 0.10_f32];
    let ext = 1500.0_f32;
    let corners = [
        [-ext, 0.0, -ext],
        [ext, 0.0, -ext],
        [ext, 0.0, ext],
        [-ext, 0.0, ext],
    ];
    for i in [0_usize, 1, 2, 0, 2, 3] {
        push(&mut v, corners[i], ground, 1.0);
    }

    let wing = [0.95_f32, 0.72_f32, 0.16_f32];
    for p in [
        [-16.0, 7.0, -18.0],
        [16.0, 7.0, -18.0],
        [0.0, 7.0, 26.0],
    ] {
        push(&mut v, p, wing, 2.0);
    }

    let fin = [0.83_f32, 0.31_f32, 0.20_f32];
    for p in [
        [-2.0, 7.0, -16.0],
        [2.0, 7.0, -16.0],
        [0.0, 30.0, -22.0],
    ] {
        push(&mut v, p, fin, 2.0);
    }
    v
}

/// Number of vertices in [`clear_scene_vertices`].
pub fn clear_scene_vertex_count() -> u32 {
    (clear_scene_vertices().len() / VERTEX_FLOATS) as u32
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn vertices_are_finite_well_formed_and_multiple_of_stride() {
        let v = clear_scene_vertices();
        assert!(!v.is_empty());
        assert_eq!(v.len() % VERTEX_FLOATS, 0);
        assert_eq!(VERTEX_STRIDE, 28);
        assert!(v.iter().all(|f| f.is_finite()));
        assert_eq!(clear_scene_vertex_count(), 12);
    }

    #[test]
    fn triangle_areas_are_non_degenerate() {
        let v = clear_scene_vertices();
        for tri in v.chunks(VERTEX_FLOATS * 3) {
            let p = |i: usize| {
                let o = i * VERTEX_FLOATS;
                [tri[o], tri[o + 1], tri[o + 2]]
            };
            let (a, b, c) = (p(0), p(1), p(2));
            let u = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
            let w = [c[0] - a[0], c[1] - a[1], c[2] - a[2]];
            let cross = [
                u[1] * w[2] - u[2] * w[1],
                u[2] * w[0] - u[0] * w[2],
                u[0] * w[1] - u[1] * w[0],
            ];
            let area2 = (cross[0] * cross[0] + cross[1] * cross[1] + cross[2] * cross[2]).sqrt();
            assert!(area2 > 1e-3, "degenerate triangle: {a:?} {b:?} {c:?}");
        }
    }

    #[test]
    fn output_is_deterministic() {
        assert_eq!(clear_scene_vertices(), clear_scene_vertices());
    }
}
