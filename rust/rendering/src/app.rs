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
//! [`run_gui_with`] with an optional role-2 scene hook, or
//! [`run_gui_with_parts`] with A2's CPU-side [`SceneParts`] (cockpit interior
//! shell vs aircraft/scenery). The backend builds the GPU hook once its device
//! exists, so callers never need a wgpu device of their own.
//!
//! With the `gpu` feature, the renderer uploads B1's `cockpit::raster` PFD/ND/
//! ECAM textures from each cockpit [`FrameData::state`] and binds them to the
//! matching A2 screen-quad slots. No separate call is needed: supplying a
//! cockpit scene through [`SceneParts::with_cockpit`] is enough.

use std::time::Duration;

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

// --- Bounded GPU window self-test ------------------------------------------
//
// The interactive `run_gui` loop is deliberately unbounded (it runs until the
// user closes the window), so it cannot prove anything inside `cargo test`.
// `run_window_test` below opens a *real* winit window with the real wgpu
// renderer, presents a small, caller-requested number of frames and exits. It
// is the only entry point Gate D may use as window evidence. The historical
// `GpuRenderer` is a documented `NotImplemented` stub and is never used here.

/// Default number of frames requested by a bounded window self-test.
pub const DEFAULT_WINDOW_TEST_FRAMES: u32 = 4;
/// Default upper bound on the whole self-test (including GPU/window setup).
pub const DEFAULT_WINDOW_TEST_TIMEOUT: Duration = Duration::from_secs(20);
/// Hard cap on frames so a misuse cannot turn the "bounded" test into a hang.
pub const MAX_WINDOW_TEST_FRAMES: u32 = 120;
/// Hard cap on the self-test duration.
pub const MAX_WINDOW_TEST_TIMEOUT: Duration = Duration::from_secs(60);

/// Configuration for [`run_window_test`] / [`run_window_test_with_source`].
///
/// All limits are sanitised before the window is opened, so the test always
/// terminates after at most `frames` drawn frames or `timeout`, whichever
/// comes first.
#[derive(Clone, Debug)]
pub struct WindowTestConfig {
    pub frames: u32,
    pub width: u32,
    pub height: u32,
    pub target_fps: f64,
    pub title: String,
    pub camera_mode: CameraMode,
    pub timeout: Duration,
}

impl Default for WindowTestConfig {
    fn default() -> Self {
        Self {
            frames: DEFAULT_WINDOW_TEST_FRAMES,
            width: 320,
            height: 240,
            target_fps: 20.0,
            title: "A320 GPU window self-test".to_string(),
            camera_mode: CameraMode::External,
            timeout: DEFAULT_WINDOW_TEST_TIMEOUT,
        }
    }
}

impl WindowTestConfig {
    pub fn with_frames(mut self, frames: u32) -> Self {
        self.frames = frames;
        self
    }

    pub fn with_size(mut self, width: u32, height: u32) -> Self {
        self.width = width;
        self.height = height;
        self
    }

    pub fn with_target_fps(mut self, fps: f64) -> Self {
        self.target_fps = fps;
        self
    }

    /// Camera mode driven by the test's `CameraRig`. This, not the
    /// [`FrameSource`]'s own mode, decides which A2 scene layer is drawn and
    /// whether the cockpit screen textures are uploaded.
    pub fn with_camera_mode(mut self, mode: CameraMode) -> Self {
        self.camera_mode = mode;
        self
    }

    pub fn with_timeout(mut self, timeout: Duration) -> Self {
        self.timeout = timeout;
        self
    }

    /// Sanitised frame count (1..=MAX_WINDOW_TEST_FRAMES).
    pub fn effective_frames(&self) -> u32 {
        self.frames.clamp(1, MAX_WINDOW_TEST_FRAMES)
    }

    /// Sanitised wall-clock deadline for the whole self-test.
    pub fn effective_timeout(&self) -> Duration {
        if self.timeout > MAX_WINDOW_TEST_TIMEOUT {
            MAX_WINDOW_TEST_TIMEOUT
        } else if self.timeout.is_zero() {
            DEFAULT_WINDOW_TEST_TIMEOUT
        } else {
            self.timeout
        }
    }
}

/// Evidence returned only by a completed bounded window self-test.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct WindowTestReport {
    /// Frames for which a render pass was really submitted to the swap chain.
    pub frames_presented: u64,
    pub frames_requested: u32,
    pub width: u32,
    pub height: u32,
    /// Label of the real renderer (never the legacy stub's label).
    pub backend: String,
    /// Human-readable wgpu adapter description, for the acceptance artifact.
    pub adapter: String,
    /// Individual B1 cockpit screen textures uploaded during the self-test
    /// (three per cockpit frame). Zero when the source never uses cockpit
    /// mode; this is evidence, not an extra pass condition.
    pub cockpit_texture_uploads: u64,
    /// Depth-only sun shadow passes submitted during the self-test.
    pub shadow_passes: u64,
}

impl WindowTestReport {
    /// True only when the requested number of real frames was presented.
    pub fn satisfied(&self) -> bool {
        self.frames_presented >= self.frames_requested as u64 && !self.backend.contains("stub")
    }
}

/// Open a real winit window, present a bounded number of frames with the real
/// wgpu backend, then exit. Without the `gpu` feature this fails loudly with a
/// feature-requirement error; it never falls back to the ASCII or stub backend.
pub fn run_window_test(config: WindowTestConfig) -> Result<WindowTestReport, SimError> {
    run_window_test_with_source(config, Box::new(DemoFrameSource::new()))
}

/// Same as [`run_window_test`], but presents frames from a caller-owned
/// [`FrameSource`] (e.g. a snapshot of the real simulator).
pub fn run_window_test_with_source(
    config: WindowTestConfig,
    source: Box<dyn FrameSource>,
) -> Result<WindowTestReport, SimError> {
    run_window_test_with_parts(config, source, None)
}

/// A2's scene parts, grouped by camera mode. With `gpu` this is a collection of
/// CPU-side `Scene` snapshots; without it the same call site still compiles.
#[cfg(feature = "gpu")]
pub type ScenePartsHandle = Option<crate::backend::SceneParts>;
#[cfg(not(feature = "gpu"))]
pub type ScenePartsHandle = Option<()>;

#[cfg(feature = "gpu")]
pub use crate::backend::SceneParts;

/// Bounded window self-test that also installs A2's mode-aware scene layers.
///
/// The event loop's `CameraRig` follows `WindowTestConfig::camera_mode`, which
/// selects the cockpit interior shell or the aircraft + scenery layer (and
/// therefore whether cockpit screen textures are uploaded). The same bounds
/// and honesty rules as [`run_window_test`] apply (no stub, no ASCII fallback,
/// no false pass).
pub fn run_window_test_with_parts(
    config: WindowTestConfig,
    source: Box<dyn FrameSource>,
    parts: ScenePartsHandle,
) -> Result<WindowTestReport, SimError> {
    #[cfg(feature = "gpu")]
    {
        crate::backend::event_loop::run_bounded_window_with_parts(config, source, parts)
    }
    #[cfg(not(feature = "gpu"))]
    {
        let _ = (config, source, parts);
        Err(SimError::NotImplemented(
            "bounded GPU window self-test requires the `gpu` feature: cargo test -p a320-sim --features gpu --test gates_d_renderer",
        ))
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

/// Run the GUI with A2's scene parts: a cockpit interior shell for cockpit
/// mode and an aircraft + scenery scene for external/chase/free modes.
pub fn run_gui_with_parts(
    config: GuiConfig,
    source: Box<dyn FrameSource>,
    parts: ScenePartsHandle,
) -> Result<(), SimError> {
    run_gui_with_parts_and_input(config, source, parts, None)
}

/// Same as [`run_gui_with_parts`], with a raw window-event sink for the app's
/// input subsystem.
pub fn run_gui_with_parts_and_input(
    config: GuiConfig,
    source: Box<dyn FrameSource>,
    parts: ScenePartsHandle,
    input: InputHandle,
) -> Result<(), SimError> {
    #[cfg(feature = "gpu")]
    {
        crate::backend::event_loop::run_window_with_parts(config, source, None, input, parts)
    }
    #[cfg(not(feature = "gpu"))]
    {
        let _ = (config, source, parts, input);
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

    #[cfg(not(feature = "gpu"))]
    #[test]
    fn headless_scene_parts_entry_points_report_feature_requirement() {
        let result = run_window_test_with_parts(
            WindowTestConfig::default().with_frames(1),
            Box::new(DemoFrameSource::new()),
            None,
        );
        assert!(matches!(result, Err(SimError::NotImplemented(_))), "{result:?}");
        assert!(matches!(
            run_gui_with_parts(GuiConfig::default(), Box::new(DemoFrameSource::new()), None),
            Err(SimError::NotImplemented(_))
        ));
    }

    // Real-window proof of the A2 cockpit interior wiring. Ignored by default
    // because it needs an interactive display; run explicitly with
    // `cargo test -p rendering --features gpu --lib -- --ignored`. Only one
    // event loop may exist per process, so this is the sole window test here;
    // exterior/external mode routing is covered headlessly by `scene_hook` and
    // the active gate D bounded window test.
    #[cfg(feature = "gpu")]
    fn a2_scene_parts() -> SceneParts {
        use sim_types::state::A320PhysicsState;

        let mut state = sim_types::state::AircraftState::default();
        state.physics = A320PhysicsState::parked();
        // Noon so A2's sun descriptor has positive intensity and the depth
        // pass is actually exercised by this window test.
        state.t = 43_200.0;
        SceneParts::new()
            .with_cockpit(crate::scene::Scene::from_cockpit(&state))
            .with_exterior(
                crate::scene::SceneBuilder::new()
                    .build(&state)
                    .expect("A2 exterior scene"),
            )
    }

    #[cfg(feature = "gpu")]
    fn parts_window_config() -> WindowTestConfig {
        WindowTestConfig::default()
            .with_frames(3)
            .with_size(320, 240)
            .with_camera_mode(CameraMode::Cockpit)
            .with_timeout(std::time::Duration::from_secs(30))
    }

    #[cfg(feature = "gpu")]
    #[test]
    #[ignore = "requires an interactive display; use the active gate D bounded window test in normal runs"]
    fn cockpit_scene_part_renders_real_frames() {
        let mut source = DemoFrameSource::new();
        source.set_camera_mode(CameraMode::Cockpit);
        // The renderer now derives the sun shadow volume from each frame's
        // state, so the demonstrator must use the same noon snapshot as the
        // scene parts; otherwise its t=0 default means solar midnight and the
        // expected depth pass is (correctly) skipped.
        source.state_mut().t = 43_200.0;
        let report = run_window_test_with_parts(parts_window_config(), Box::new(source), Some(a2_scene_parts()))
            .expect("cockpit interior scene must present real frames");
        assert!(report.satisfied(), "{report:?}");
        assert!(
            report.cockpit_texture_uploads >= 3 * report.frames_presented,
            "B1 screen textures were not uploaded for every cockpit frame: {report:?}"
        );
        assert!(
            report.shadow_passes >= report.frames_presented,
            "A2 sun shadow depth pass was not submitted for every frame: {report:?}"
        );
    }

}
