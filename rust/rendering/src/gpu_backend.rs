//! Dependency-free stub retained for the default build (see note below).
//!
//! # Fidelity / status
//!
//! The real wgpu-30 + winit-0.30 backend now lives in [`crate::backend`] and
//! is enabled by the `gpu` Cargo feature: `backend::WgpuRenderer` (aliased
//! `backend::GpuRenderer`) owns a real window surface, swap chain, depth,
//! MSAA, camera uniform and render pass. The application entry point is
//! [`crate::app::run_gui`].
//!
//! This module deliberately remains a compileable stub so the default
//! `cargo build --workspace` / `cargo test -p rendering` stay dependency-free
//! and the historical `gpu_stub_returns_not_implemented` contract test keeps
//! passing. Its `present` always returns [`SimError::NotImplemented`]. Callers
//! that want a real GPU must use the `gpu` feature and the `backend` API.
//!
//! # Division of work
//!
//! 1. [`crate::backend::device`] creates `Instance` -> `Adapter` ->
//!    `Device`/`Queue` and configures the `Surface` swap chain.
//! 2. [`crate::backend::event_loop`] owns the winit window, translates resizes
//!    to `Renderer::resize`, paces redraws by wall clock and routes keys to
//!    camera modes only (real input mapping belongs to `input-audio`).
//! 3. [`crate::camera`] maps the NED camera eye to a right-handed render world
//!    and produces a WebGPU zero-to-one-depth perspective matrix.
//! 4. [`crate::backend::renderer_impl`] owns the depth/MSAA attachments,
//!    camera uniform buffer and clear-scene pipeline, and offers a
//!    [`crate::backend::SceneHook`] for role 2's mesh/HUD draw calls.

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
