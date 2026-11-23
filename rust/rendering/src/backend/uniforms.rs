//! Camera uniform buffer layout — GPU data structure, headless-testable.
//!
//! The struct mirrors the WGSL `Uniforms` block in `shader.wgsl`:
//!
//! ```wgsl
//! struct Uniforms {
//!     view_proj:    mat4x4<f32>, // 64 bytes
//!     camera_pos:   vec4<f32>,   // 16 bytes (xyz camera, w = time)
//!     scene_origin: vec4<f32>,   // 16 bytes (render-space aircraft origin)
//!     params:       vec4<f32>,   // 16 bytes (time, aspect, flags, fov)
//! };
//! ```
//!
//! Total 112 bytes, 16-byte aligned. We serialize explicitly with
//! `f32::to_le_bytes` instead of `unsafe` transmutes, so the crate keeps
//! `#![forbid(unsafe_code)]` and the layout can be checked without a GPU.

use crate::camera::Mat4;

/// Byte size of the WGSL uniform block.
pub const CAMERA_UNIFORM_BYTES: usize = 112;

/// CPU mirror of the per-frame camera uniform consumed by the wgpu pipeline.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CameraUniform {
    /// Projection * view matrix (column-major, WebGPU zero-to-one depth).
    pub view_proj: Mat4,
    /// Camera eye in render-space; `.w` carries elapsed seconds.
    pub camera_pos: [f32; 4],
    /// Aircraft origin in render-space (used to anchor the ground grid).
    pub scene_origin: [f32; 4],
    /// `x` time (s), `y` aspect, `z` flags (bit0 = debug overlay), `w` fov (rad).
    pub params: [f32; 4],
}

impl Default for CameraUniform {
    fn default() -> Self {
        Self {
            view_proj: [
                [1.0, 0.0, 0.0, 0.0],
                [0.0, 1.0, 0.0, 0.0],
                [0.0, 0.0, 1.0, 0.0],
                [0.0, 0.0, 0.0, 1.0],
            ],
            camera_pos: [0.0; 4],
            scene_origin: [0.0; 4],
            params: [0.0; 4],
        }
    }
}

impl CameraUniform {
    /// Serialize to the exact little-endian byte buffer `queue.write_buffer`
    /// expects. Safe and allocation-free.
    pub fn to_le_bytes(&self) -> [u8; CAMERA_UNIFORM_BYTES] {
        let mut out = [0_u8; CAMERA_UNIFORM_BYTES];
        let mut off = 0;
        for col in self.view_proj {
            for value in col {
                out[off..off + 4].copy_from_slice(&value.to_le_bytes());
                off += 4;
            }
        }
        for value in self
            .camera_pos
            .iter()
            .chain(self.scene_origin.iter())
            .chain(self.params.iter())
        {
            out[off..off + 4].copy_from_slice(&value.to_le_bytes());
            off += 4;
        }
        debug_assert_eq!(off, CAMERA_UNIFORM_BYTES);
        out
    }

    /// Set the debug-overlay flag bit without disturbing other parameters.
    pub fn set_debug_flag(&mut self, enabled: bool) {
        self.params[2] = if enabled { 1.0 } else { 0.0 };
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn uniform_block_is_16_byte_aligned() {
        assert_eq!(CAMERA_UNIFORM_BYTES, 112);
        assert_eq!(CAMERA_UNIFORM_BYTES % 16, 0);
    }

    #[test]
    fn default_uniform_serializes_deterministically() {
        let u = CameraUniform::default();
        let a = u.to_le_bytes();
        let b = u.to_le_bytes();
        assert_eq!(a, b);
        assert_eq!(a.len(), 112);
        // Identity matrix first column: 1.0, 0.0, 0.0, 0.0 in little endian.
        assert_eq!(&a[0..4], &1.0_f32.to_le_bytes());
        assert_eq!(&a[4..8], &0.0_f32.to_le_bytes());
    }

    #[test]
    fn debug_flag_only_touches_params_z() {
        let mut u = CameraUniform::default();
        u.params = [12.5, 1.777, 0.0, 1.1];
        u.set_debug_flag(true);
        assert_eq!(u.params, [12.5, 1.777, 1.0, 1.1]);
        u.set_debug_flag(false);
        assert_eq!(u.params, [12.5, 1.777, 0.0, 1.1]);
    }

    #[test]
    fn finite_matrix_survives_serialization_round_trip() {
        let u = CameraUniform {
            view_proj: crate::camera::perspective_webgpu(65.0, 1.6, 0.5, 12_000.0),
            camera_pos: [1.0, 2.0, 3.0, 4.0],
            scene_origin: [5.0, 6.0, 7.0, 0.0],
            params: [8.0, 9.0, 10.0, 11.0],
        };
        let bytes = u.to_le_bytes();
        let f = |i: usize| f32::from_le_bytes(bytes[i * 4..i * 4 + 4].try_into().unwrap());
        assert_eq!(f(16), 1.0);
        assert_eq!(f(19), 4.0);
        assert_eq!(f(20), 5.0);
        assert_eq!(f(27), 11.0);
        assert!(u.view_proj.iter().flatten().all(|v| v.is_finite()));
    }
}
