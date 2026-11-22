//! Future GPU backend: wgpu + winit integration plan, and a compileable stub.
//!
//! # Fidelity / status
//!
//! This module intentionally does **not** link `wgpu` or `winit` today. The
//! default workspace build must stay dependency-free (Bevy/wgpu are not in the
//! local crate cache for the default toolchain). `GpuRenderer` is an honest
//! stub: its `present` always returns [`SimError::NotImplemented`]. It is
//! compiled unconditionally so its contract is testable under
//! `cargo test -p rendering`; the `gpu` Cargo feature is reserved for the day
//! the real dependencies are wired in.
//!
//! # Integration plan (future work, not implemented here)
//!
//! 1. Add optional dependencies to `rust/rendering/Cargo.toml` under the `gpu`
//!    feature: `wgpu = "30"`, `winit = "0.30"`, plus `gltf`/`image` for assets
//!    (all in the local cache). Default build remains std-only.
//! 2. `winit::event_loop::EventLoop` owns the OS window; translate
//!    `WindowEvent::Resized` to `Renderer::resize(w, h)` and feed keyboard /
//!    mouse input into the input-audio crate's event queue (rendering never
//!    mutates `AircraftState` per INTERFACES.md §6).
//! 3. Create a `wgpu::Instance` -> `Adapter` -> `Device`/`Queue` and a
//!    `Surface` configured to the window. Hold these inside `GpuRenderer`.
//! 4. Map [`crate::Camera`] (eye in NED metres) to a view matrix. Note the
//!    NED-to-render conversion (render Z up / Y up depending on engine) and
//!    use `Camera::fov_deg` for the perspective projection.
//! 5. Build pipelines: unlit/lit mesh pipeline, HUD overlay pipeline, and a
//!    text/UI pass consuming `FrameData::hud`. Draw the scene, then composite
//!    the HUD/debug overlay.
//! 6. Load glTF A320 mesh + airport scenery from `assets/` with a documented
//!    provenance classification; convert NED positions to world coordinates.
//! 7. Replace the stub `present` with real command-encoding + `queue.submit`;
//!    keep determinism by driving all animation from `FrameData::state.t`.

use sim_types::SimError;

use crate::camera::Camera;
use crate::renderer::{FrameData, Renderer};

/// Placeholder GPU renderer. Present is explicitly unimplemented so callers
/// can detect the missing backend instead of silently seeing a blank window.
#[derive(Clone, Debug)]
pub struct GpuRenderer {
    width: u32,
    height: u32,
    camera: Camera,
}

impl Default for GpuRenderer {
    fn default() -> Self {
        Self::new()
    }
}

impl GpuRenderer {
    pub fn new() -> Self {
        GpuRenderer {
            width: 1280,
            height: 720,
            camera: Camera::default(),
        }
    }

    pub fn backend_name(&self) -> &'static str {
        "gpu-wgpu-stub"
    }

    /// Dimensions most recently supplied via [`Renderer::resize`].
    pub fn dimensions(&self) -> (u32, u32) {
        (self.width, self.height)
    }

    /// Camera most recently supplied via [`Renderer::camera`].
    pub fn camera(&self) -> &Camera {
        &self.camera
    }
}

impl Renderer for GpuRenderer {
    fn present(&mut self, _frame: &FrameData<'_>) -> Result<(), SimError> {
        Err(SimError::NotImplemented(
            "GpuRenderer: wgpu/winit 3D backend is not implemented (see gpu_backend.rs)",
        ))
    }

    fn resize(&mut self, w: u32, h: u32) {
        self.width = w;
        self.height = h;
    }

    fn camera(&mut self, cam: Camera) {
        self.camera = cam;
    }
}
