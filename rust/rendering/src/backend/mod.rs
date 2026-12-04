//! Real wgpu-30 + winit-0.30 interactive backend (feature `gpu`).
//!
//! This module owns the windowed application: device/surface creation,
//! MSAA + depth swap-chain targets, the camera uniform buffer, a depth-tested
//! clear-scene pipeline, a winit `ApplicationHandler` event loop and a scene
//! hook for role 2 (`rust/rendering/src/scene/**`) to add draw calls.
//! [`scene_hook`] routes A2's scene parts by camera mode (cockpit interior
//! shell vs aircraft/scenery outside), and the optional [`timer`] module
//! (`gpu-timer-query` feature) exposes render-pass GPU timings. With `gpu`,
//! [`cockpit_textures`] uploads B1's per-frame screen textures and exposes the
//! textured pipeline bound to those cockpit scene slots.
//!
//! Fidelity: the built-in scene renders **only** a flat ground quad and a
//! simple aircraft marker (see [`geometry`]). It is an honest first pass;
//! A320 geometry, lighting and HUD text are supplied by later roles through
//! [`SceneHook`]. See `backend/README.md`.
//!
//! Everything in [`uniforms`] and [`geometry`] is feature-independent and can
//! be unit-tested headlessly (no GPU, no window) — that is the self-test
//! requested by the rendering-core task.

pub mod geometry;
pub mod uniforms;

#[cfg(feature = "gpu")]
pub mod cockpit_textures;
#[cfg(feature = "gpu")]
pub mod device;
#[cfg(feature = "gpu")]
pub mod emissive;
#[cfg(feature = "gpu")]
pub mod event_loop;
#[cfg(feature = "gpu")]
pub mod renderer_impl;
#[cfg(feature = "gpu")]
pub mod scene_hook;
#[cfg(feature = "gpu")]
pub mod scene_textures;
#[cfg(feature = "gpu")]
pub mod shadow;
#[cfg(feature = "gpu-timer-query")]
pub mod timer;

#[cfg(feature = "gpu")]
pub use cockpit_textures::{
    rasterize_screen_upload, CockpitScreenSlot, CockpitTextures, ScreenUpload,
    COCKPIT_SCREEN_FORMAT, COCKPIT_SCREEN_TEXTURE_SIZE,
};
#[cfg(feature = "gpu")]
pub use device::GpuContext;
#[cfg(feature = "gpu")]
pub use emissive::{
    ambient_scale, emissive_tint, is_emissive, AMBIENT_SCALE_MAX, AMBIENT_SCALE_MIN,
};
#[cfg(feature = "gpu")]
pub use renderer_impl::{SceneContext, SceneHook, WgpuRenderer};
#[cfg(feature = "gpu")]
pub use scene_hook::{
    layer_for_mode, MaterialData, MaterialRange, ModeSceneHook, SceneDrawHook, SceneLayer,
    SceneParts, MATERIAL_VERTEX_FLOATS,
};
#[cfg(feature = "gpu")]
pub use scene_textures::{padded_atlas_bytes, SceneTextures, ATLAS_FORMAT};
#[cfg(feature = "gpu")]
pub use shadow::{
    light_view_projection, shadow_resolution, LightUniform, ShadowMap, LIGHT_UNIFORM_BYTES,
    MAX_SHADOW_RESOLUTION, MIN_SHADOW_RESOLUTION, SHADOW_DEPTH_FORMAT,
};

/// Alias emphasising that this is the real GPU renderer. The legacy
/// `crate::gpu_backend::GpuRenderer` stub is kept for the dependency-free
/// default build and its contract test.
#[cfg(feature = "gpu")]
pub type GpuRenderer = WgpuRenderer;

/// Depth format shared by the pipeline and the depth attachment.
#[cfg(feature = "gpu")]
pub const DEPTH_FORMAT: wgpu::TextureFormat = wgpu::TextureFormat::Depth24Plus;

/// GPU-independent description of the renderer's attachments and buffer
/// sizes. Constructing it requires neither a device nor a window, which makes
/// the setup contract directly testable in a headless unit test.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct RendererSetup {
    pub width: u32,
    pub height: u32,
    /// MSAA sample count for both colour and depth attachments.
    pub sample_count: u32,
    /// Byte length of the camera uniform block.
    pub uniform_bytes: usize,
    /// Vertices in the built-in clear scene.
    pub clear_vertex_count: u32,
    pub depth_format: &'static str,
}

impl RendererSetup {
    pub fn new(width: u32, height: u32) -> Self {
        Self {
            width: width.max(1),
            height: height.max(1),
            sample_count: 4,
            uniform_bytes: uniforms::CAMERA_UNIFORM_BYTES,
            clear_vertex_count: geometry::clear_scene_vertex_count(),
            depth_format: "Depth24Plus",
        }
    }

    /// Aspect ratio used for the WebGPU perspective matrix.
    pub fn aspect(&self) -> f64 {
        self.width as f64 / self.height as f64
    }
}

/// Difference of two GPU timestamp counters in nanoseconds, saturating at zero
/// for out-of-order/identical values. Feature-independent and headless-testable;
/// the optional [`timer`] module uses it when reading query results.
pub fn timestamp_delta_ns(start_ns: u64, end_ns: u64) -> u64 {
    end_ns.saturating_sub(start_ns)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn headless_renderer_setup_needs_no_gpu() {
        let setup = RendererSetup::new(1280, 720);
        assert_eq!(setup.width, 1280);
        assert_eq!(setup.height, 720);
        assert_eq!(setup.sample_count, 4);
        assert_eq!(setup.uniform_bytes, 112);
        assert_eq!(setup.clear_vertex_count, 12);
        assert_eq!(setup.depth_format, "Depth24Plus");
        assert!((setup.aspect() - 16.0 / 9.0).abs() < 1e-12);
        assert_eq!(RendererSetup::new(0, 0), RendererSetup::new(1, 1));
    }

    #[test]
    fn timestamp_delta_is_headless_and_saturating() {
        assert_eq!(timestamp_delta_ns(100, 250), 150);
        assert_eq!(timestamp_delta_ns(250, 100), 0);
        assert_eq!(timestamp_delta_ns(7, 7), 0);
    }
}
