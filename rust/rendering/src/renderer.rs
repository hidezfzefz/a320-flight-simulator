//! The frame-rate renderer contract and its read-only input snapshot.
//!
//! Rendering never mutates [`AircraftState`] (INTERFACES.md §6). It receives a
//! fully-built [`FrameData`] snapshot once per displayed frame.

use sim_types::state::AircraftState;
use sim_types::SimError;

use crate::camera::{Camera, CameraMode};

/// Read-only snapshot passed to a renderer for one displayed frame.
///
/// `hud` is a preformatted instrument string supplied by the instrument
/// subsystem. Accepting `&str` keeps this crate independent of the instruments
/// crate (no type coupling / build churn) — rendering only displays the text.
#[derive(Clone, Debug)]
pub struct FrameData<'a> {
    pub camera_mode: CameraMode,
    /// Copy of the simulation state at this frame (rendering is read-only).
    pub state: AircraftState,
    /// Preformatted instrument/HUD text from the instruments subsystem.
    pub hud: &'a str,
    /// When true the renderer adds a developer diagnostics block.
    pub debug_overlay: bool,
}

/// Minimal renderer interface implemented by every backend.
pub trait Renderer {
    /// Draw/present one frame. Returns an error if the backend cannot present.
    fn present(&mut self, frame: &FrameData) -> Result<(), SimError>;
    /// Resize the drawable area (pixels for GPU backends, text columns/rows for
    /// the software renderer).
    fn resize(&mut self, w: u32, h: u32);
    /// Update camera parameters (typically from a [`crate::CameraRig`]).
    fn camera(&mut self, cam: Camera);
}
