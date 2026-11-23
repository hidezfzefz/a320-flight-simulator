//! Application runner API for the interactive GUI.
//!
//! The principal integration calls [`run_gui`] (or [`run_gui_with`] to feed a
//! real simulation and a role-2 scene hook) from `a320-sim --gui`. The default
//! build has no GPU dependencies: the same call compiles and returns a clear
//! [`SimError::NotImplemented`] telling the user to enable the `gpu` feature.
//!
//! Rendering is strictly read-only with respect to simulation state
//! (INTERFACES.md §6): [`FrameSource`] hands over an owned snapshot, which the
//! renderer converts into a borrowed [`FrameData`] for one displayed frame.
//!
//! # Integration in `a320-sim --gui` (principal/AGENT 01)
//!
//! `rust/app/src/main.rs` is frozen to this role, so the principal adds the
//! `--gui` branch. This crate's Cargo feature must be forwarded:
//!
//! ```ignore
//! // rust/app/src/main.rs (principal-owned)
//! "gui" => {
//!     if let Err(e) = rendering::run_gui(rendering::GuiConfig::default()
//!         .with_title("A320 Simulator")) {
//!         eprintln!("GUI failed: {e}");
//!         std::process::exit(1);
//!     }
//! }
//! ```
//!
//! `run_gui` uses the built-in demonstrator source. To render a live simulation,
//! implement [`FrameSource`] over an owned snapshot adapter and call
//! [`run_gui_with`] with an optional role-2 scene hook.

use sim_types::state::{A320PhysicsState, AircraftState};
use sim_types::SimError;

use crate::camera::CameraMode;
use crate::renderer::FrameData;

/// Default window title.
pub const DEFAULT_TITLE: &str = "A320 Simulator — GPU preview";
/// Default window width in physical pixels.
pub const DEFAULT_WIDTH: u32 = 1280;
/// Default window height in physical pixels.
pub const DEFAULT_HEIGHT: u32 = 720;
/// Default redraw rate for frame-rate-independent presentation.
pub const DEFAULT_TARGET_FPS: f64 = 60.0;

/// An owned per-frame snapshot. The GUI owns it; rendering only borrows it.
#[derive(Clone, Debug)]
pub struct OwnedFrame {
    pub camera_mode: CameraMode,
    pub state: AircraftState,
    pub hud: String,
    pub debug_overlay: bool,
}

impl OwnedFrame {
    /// Borrow this snapshot as the renderer's read-only [`FrameData`].
    pub fn as_frame_data(&self) -> FrameData<'_> {
        FrameData {
            camera_mode: self.camera_mode,
            state: self.state,
            hud: &self.hud,
            debug_overlay: self.debug_overlay,
        }
    }
}

/// Supplies one owned snapshot per displayed frame.
///
/// The integration layer implements this by copying the current
/// `AircraftState` and formatting the HUD from `instruments` products. A
/// demonstrator implementation is provided for the clear-scene preview.
// `Send` is deliberately NOT required: the winit event loop is single-threaded
// and the C++ FlightModel handle is pointer-based and intentionally not Send.
// Removing the bound lets the real `Simulator` be the frame source instead of
// a static demonstrator. (Principal integration change, Phase 4.)
pub trait FrameSource: 'static {
    /// Produce a snapshot for the frame at `elapsed_seconds` (wall clock).
    fn next_frame(&mut self, elapsed_seconds: f64) -> OwnedFrame;
}

/// Simple demonstrator source: a parked aircraft and a telemetry string
/// derived directly from the copied state. **Not a flight model** and not a
/// substitute for the `instruments` subsystem.
#[derive(Clone, Debug)]
pub struct DemoFrameSource {
    state: AircraftState,
    camera_mode: CameraMode,
    debug_overlay: bool,
    frames: u64,
}

impl Default for DemoFrameSource {
    fn default() -> Self {
        Self::new()
    }
}

impl DemoFrameSource {
    pub fn new() -> Self {
        let mut state = AircraftState::default();
        state.physics = A320PhysicsState::parked();
        Self { state, camera_mode: CameraMode::External, debug_overlay: false, frames: 0 }
    }

    /// Seed the demonstrator with a real snapshot (still copied, never shared).
    pub fn with_state(state: AircraftState) -> Self {
        Self { state, ..Self::new() }
    }

    /// Mutable access for a caller that wants to advance its own copy. The
    /// real simulator should instead implement [`FrameSource`] directly.
    pub fn state_mut(&mut self) -> &mut AircraftState {
        &mut self.state
    }

    pub fn set_camera_mode(&mut self, mode: CameraMode) {
        self.camera_mode = mode;
    }

    pub fn set_debug_overlay(&mut self, enabled: bool) {
        self.debug_overlay = enabled;
    }

    pub fn frames(&self) -> u64 {
        self.frames
    }
}

impl FrameSource for DemoFrameSource {
    fn next_frame(&mut self, elapsed_seconds: f64) -> OwnedFrame {
        self.frames += 1;
        let p = &self.state.physics;
        let hud = format!(
            "t={elapsed_seconds:7.2}s  ALT={:7.1}m  IAS={:6.1}kt  HDG={:6.1}  mode={}",
            p.altitude_m(),
            p.eas_m_s * 1.943_844_492,
            self.state.nav.heading_true_deg,
            self.camera_mode.label(),
        );
        OwnedFrame {
            camera_mode: self.camera_mode,
            state: self.state,
            hud,
            debug_overlay: self.debug_overlay,
        }
    }
}

/// Window and pacing configuration for [`run_gui`].
#[derive(Clone, Debug)]
pub struct GuiConfig {
    pub title: String,
    pub width: u32,
    pub height: u32,
    /// Target redraw rate. Actual redraws are driven by wall-clock deltas, not
    /// by simulation steps, so the scene is frame-rate independent.
    pub target_fps: f64,
    pub camera_mode: CameraMode,
    pub debug_overlay: bool,
}

impl Default for GuiConfig {
    fn default() -> Self {
        Self {
            title: DEFAULT_TITLE.to_string(),
            width: DEFAULT_WIDTH,
            height: DEFAULT_HEIGHT,
            target_fps: DEFAULT_TARGET_FPS,
            camera_mode: CameraMode::External,
            debug_overlay: false,
        }
    }
}

impl GuiConfig {
    pub fn with_title(mut self, title: impl Into<String>) -> Self {
        self.title = title.into();
        self
    }

    pub fn with_size(mut self, width: u32, height: u32) -> Self {
        self.width = width.max(1);
        self.height = height.max(1);
        self
    }

    pub fn with_target_fps(mut self, fps: f64) -> Self {
        self.target_fps = fps;
        self
    }

    pub fn with_camera_mode(mut self, mode: CameraMode) -> Self {
        self.camera_mode = mode;
        self
    }

    /// Sanitised redraw rate used by the event loop.
    pub fn effective_fps(&self) -> f64 {
        if self.target_fps.is_finite() && self.target_fps > 0.0 {
            self.target_fps.clamp(1.0, 240.0)
        } else {
            DEFAULT_TARGET_FPS
        }
    }
}

/// Opaque scene-hook handle. With `gpu` this is a role-2 draw-call provider;
/// without it the same call site still compiles.
#[cfg(feature = "gpu")]
pub type SceneHandle = Option<std::sync::Arc<dyn crate::backend::SceneHook>>;
#[cfg(not(feature = "gpu"))]
pub type SceneHandle = Option<()>;

/// True when this build contains the real wgpu/winit backend.
pub fn gui_available() -> bool {
    cfg!(feature = "gpu")
}

/// Run the interactive GUI with the built-in demonstrator frame source and no
/// scene hook. Call this from `a320-sim --gui`.
pub fn run_gui(config: GuiConfig) -> Result<(), SimError> {
    run_gui_with(config, Box::new(DemoFrameSource::new()), None)
}

/// Event-sink handle. With `gpu` this forwards real winit events to the app's
/// input subsystem; without it the same call site still compiles.
#[cfg(feature = "gpu")]
pub type InputHandle = Option<Box<dyn crate::backend::event_loop::WindowEventSink>>;
#[cfg(not(feature = "gpu"))]
pub type InputHandle = Option<()>;

/// Run the GUI with a real simulation frame source, scene hook and input sink.
/// This is the entry point used by `a320-sim --gui` for interactive flight.
pub fn run_gui_with_input(
    config: GuiConfig,
    source: Box<dyn FrameSource>,
    scene: SceneHandle,
    input: InputHandle,
) -> Result<(), SimError> {
    #[cfg(feature = "gpu")]
    {
        crate::backend::event_loop::run_window_with_input(config, source, scene, input)
    }
    #[cfg(not(feature = "gpu"))]
    {
        let _ = (config, source, scene, input);
        Err(SimError::NotImplemented(
            "interactive GUI requires the `gpu` feature: cargo run -p a320-sim --features gpu -- --gui",
        ))
    }
}

/// Run the GUI with a custom simulation adapter and optional scene hook.
pub fn run_gui_with(
    config: GuiConfig,
    source: Box<dyn FrameSource>,
    scene: SceneHandle,
) -> Result<(), SimError> {
    #[cfg(feature = "gpu")]
    {
        crate::backend::event_loop::run_window(config, source, scene)
    }
    #[cfg(not(feature = "gpu"))]
    {
        let _ = (config, source, scene);
        Err(SimError::NotImplemented(
            "interactive GUI requires the `gpu` feature: cargo run -p a320-sim --features rendering/gpu -- --gui",
        ))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn frame_fields() -> OwnedFrame {
        let mut f = DemoFrameSource::new().next_frame(1.5);
        f.camera_mode = CameraMode::Chase;
        f.debug_overlay = true;
        f
    }

    #[test]
    fn owned_frame_borrows_into_frame_data() {
        let owned = frame_fields();
        let fd = owned.as_frame_data();
        assert_eq!(fd.camera_mode, CameraMode::Chase);
        assert!(fd.debug_overlay);
        assert!(fd.hud.contains("ALT="));
        assert_eq!(fd.state.physics.position_ned, owned.state.physics.position_ned);
    }

    #[test]
    fn demo_source_is_deterministic_and_counts_frames() {
        let mut a = DemoFrameSource::new();
        let mut b = DemoFrameSource::new();
        let fa = a.next_frame(2.0);
        let fb = b.next_frame(2.0);
        assert_eq!(fa.hud, fb.hud);
        assert_eq!(a.frames(), 1);
        let _ = a.next_frame(2.0);
        assert_eq!(a.frames(), 2);
    }

    #[test]
    fn gui_config_sanitises_fps_and_size() {
        let cfg = GuiConfig::default().with_size(0, 0).with_target_fps(-5.0);
        assert_eq!((cfg.width, cfg.height), (1, 1));
        assert_eq!(cfg.effective_fps(), DEFAULT_TARGET_FPS);
        assert_eq!(GuiConfig::default().with_target_fps(1000.0).effective_fps(), 240.0);
    }

    #[test]
    fn gui_availability_matches_feature_flag() {
        assert_eq!(gui_available(), cfg!(feature = "gpu"));
    }

    #[cfg(not(feature = "gpu"))]
    #[test]
    fn headless_run_gui_reports_feature_requirement() {
        // Never open a real window in a unit test: with `gpu` enabled this
        // path belongs to the interactive binary, not to `cargo test`.
        let result = run_gui(GuiConfig::default());
        assert!(matches!(result, Err(SimError::NotImplemented(_))), "{result:?}");
    }
}
