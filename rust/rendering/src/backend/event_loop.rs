//! winit-0.30 windowed event loop driving the wgpu renderer.
//!
//! `ApplicationHandler` creates the window on `resumed`, acquires the GPU on
//! first resume, handles resize/close/keyboard input and presents on a
//! wall-clock-paced `RedrawRequested` schedule. Simulation state is only ever
//! read through [`FrameSource`]; rendering never mutates it.

use std::sync::Arc;
use std::time::{Duration, Instant};

use sim_types::SimError;
use winit::application::ApplicationHandler;
use winit::dpi::PhysicalSize;
use winit::event::{ElementState, KeyEvent, StartCause, WindowEvent};
use winit::event_loop::{ActiveEventLoop, ControlFlow, EventLoop};
use winit::keyboard::{Key, NamedKey};
use winit::window::{Window, WindowAttributes};
#[cfg(target_os = "linux")]
use winit::platform::x11::EventLoopBuilderExtX11;

use crate::app::{FrameSource, GuiConfig, WindowTestConfig, WindowTestReport};
use crate::backend::renderer_impl::{WgpuRenderer, DEFAULT_SAMPLE_COUNT};
use crate::backend::scene_hook::SceneParts;
use crate::backend::GpuContext;
use crate::camera::CameraRig;
use crate::renderer::Renderer;

struct Live {
    window: Arc<Window>,
    renderer: WgpuRenderer,
}

/// Optional sink for raw window events, used by the app to feed real keyboard
/// and mouse input into the existing input subsystem. The event loop runs on
/// one thread, so no `Send` bound is needed.
pub trait WindowEventSink {
    fn on_window_event(&mut self, event: &WindowEvent);
}

/// The winit application. Kept private; constructed by [`run_window`].
struct WindowApp {
    config: GuiConfig,
    source: Box<dyn FrameSource>,
    scene: Option<Arc<dyn crate::backend::SceneHook>>,
    /// A2's CPU-side scene parts; converted into a mode-aware GPU hook once
    /// the device exists (callers cannot build wgpu pipelines before `resumed`).
    scene_parts: Option<SceneParts>,
    input: Option<Box<dyn WindowEventSink>>,
    live: Option<Live>,
    rig: CameraRig,
    interval: Duration,
    next_redraw: Instant,
    last_draw: Instant,
    elapsed_seconds: f64,
    error: Option<String>,
    // Bounded self-test state. `frame_limit` is None for the interactive GUI.
    frame_limit: Option<u32>,
    deadline: Option<Instant>,
    frames_drawn: u64,
    adapter_summary: String,
    backend_name: String,
    report: Option<WindowTestReport>,
}

impl WindowApp {
    fn new(config: GuiConfig, source: Box<dyn FrameSource>,
           scene: Option<Arc<dyn crate::backend::SceneHook>>,
           input: Option<Box<dyn WindowEventSink>>,
           scene_parts: Option<SceneParts>,
           frame_limit: Option<u32>, deadline: Option<Instant>) -> Self {
        let interval = Duration::from_secs_f64(1.0 / config.effective_fps());
        let now = Instant::now();
        let mut rig = CameraRig::new();
        rig.set_mode(config.camera_mode);
        Self {
            config,
            source,
            scene,
            scene_parts,
            input,
            live: None,
            rig,
            interval,
            next_redraw: now,
            last_draw: now,
            elapsed_seconds: 0.0,
            error: None,
            frame_limit,
            deadline,
            frames_drawn: 0,
            adapter_summary: String::new(),
            backend_name: String::new(),
            report: None,
        }
    }

    fn create_gpu(&mut self, event_loop: &ActiveEventLoop) {
        let attrs = WindowAttributes::default()
            .with_title(self.config.title.as_str())
            .with_inner_size(PhysicalSize::new(self.config.width, self.config.height))
            .with_resizable(true);
        let window = match event_loop.create_window(attrs) {
            Ok(window) => Arc::new(window),
            Err(e) => {
                self.error = Some(format!("window creation failed: {e}"));
                event_loop.exit();
                return;
            }
        };

        let gpu = match pollster::block_on(GpuContext::new()) {
            Ok(gpu) => gpu,
            Err(e) => {
                self.error = Some(format!("GPU init failed: {e}"));
                event_loop.exit();
                return;
            }
        };
        let size = window.inner_size();
        let surface = match gpu.instance.create_surface(Arc::clone(&window)) {
            Ok(surface) => surface,
            Err(e) => {
                self.error = Some(format!("surface creation failed: {e}"));
                event_loop.exit();
                return;
            }
        };
        let adapter_summary = gpu.adapter_summary();
        let renderer = match WgpuRenderer::new(
            gpu.device,
            gpu.queue,
            &gpu.adapter,
            surface,
            size.width,
            size.height,
            DEFAULT_SAMPLE_COUNT,
        ) {
            Ok(renderer) => renderer,
            Err(e) => {
                self.error = Some(format!("renderer init failed: {e}"));
                event_loop.exit();
                return;
            }
        };
        eprintln!("[rendering] GPU: {adapter_summary}");
        self.adapter_summary = adapter_summary;
        self.backend_name = renderer.backend_name().to_string();

        // A pre-built hook wins; otherwise build A2's mode-aware hook now that
        // a device/layout/format are available. Scenes themselves need no GPU
        // and can be prepared by A2 before the event loop starts.
        let parts_hook = if self.scene.is_none() {
            self.scene_parts.as_ref().and_then(|parts| {
                parts.build_hook(
                    renderer.device(),
                    renderer.camera_bind_group_layout(),
                    renderer.shadow(),
                    renderer.scene_textures().layout(),
                    renderer.surface_format(),
                    renderer.sample_count(),
                )
            })
        } else {
            None
        };
        let mut live = Live { window, renderer };
        if let Some(scene) = &self.scene {
            live.renderer.set_scene_hook(Some(Arc::clone(scene)));
        } else if let Some(hook) = parts_hook {
            live.renderer.set_scene_hook(Some(Arc::new(hook)));
        }
        self.live = Some(live);
        self.next_redraw = Instant::now();
        self.live.as_ref().unwrap().window.request_redraw();
    }

    fn draw(&mut self, event_loop: &ActiveEventLoop) {
        let Some(live) = self.live.as_mut() else { return; };
        // Frame-rate independent: wall-clock delta, clamped to avoid a huge
        // jump after a long pause or an occluded window.
        let dt = self.last_draw.elapsed().as_secs_f64().clamp(0.0, 0.25);
        self.last_draw = Instant::now();
        self.elapsed_seconds += dt;

        let mut owned = self.source.next_frame(self.elapsed_seconds);
        owned.camera_mode = self.rig.mode();
        owned.debug_overlay |= self.config.debug_overlay;

        // CameraRig is frame-rate friendly: it smooths toward the state's eye
        // using a fixed alpha (not a wall-clock constant), keeping it
        // deterministic with respect to the number of frames presented.
        let camera = self.rig.tick(&owned.state);
        live.renderer.camera(camera);
        live.renderer.set_simulation_time(self.elapsed_seconds);

        let frame = owned.as_frame_data();
        if let Err(e) = Renderer::present(&mut live.renderer, &frame) {
            self.error = Some(format!("frame presentation failed: {e}"));
        }
        // Only a submitted render pass counts. A compositor timeout/occlusion
        // returns Ok without drawing and must not satisfy the bounded test.
        self.frames_drawn = live.renderer.frames_drawn();
        self.maybe_finish(event_loop);
    }

    /// Complete a bounded run once the requested number of real frames has
    /// been drawn. Interactive runs (no frame limit) are unaffected.
    fn maybe_finish(&mut self, event_loop: &ActiveEventLoop) {
        let Some(limit) = self.frame_limit else { return; };
        if self.report.is_some() || self.error.is_some() || self.frames_drawn < limit as u64 {
            return;
        }
        let Some(live) = self.live.as_ref() else { return; };
        let size = live.window.inner_size();
        self.report = Some(WindowTestReport {
            frames_presented: self.frames_drawn,
            frames_requested: limit,
            width: size.width.max(1),
            height: size.height.max(1),
            backend: self.backend_name.clone(),
            adapter: self.adapter_summary.clone(),
            cockpit_texture_uploads: live.renderer.cockpit_textures().texture_uploads(),
            shadow_passes: live.renderer.shadow_passes(),
        });
        event_loop.exit();
    }

    fn handle_key(&mut self, key: &Key, event_loop: &ActiveEventLoop) {
        match key {
            Key::Named(NamedKey::Escape) => event_loop.exit(),
            Key::Character(c) if c == "1" => self.set_mode(crate::camera::CameraMode::Cockpit),
            Key::Character(c) if c == "2" => self.set_mode(crate::camera::CameraMode::External),
            Key::Character(c) if c == "3" => self.set_mode(crate::camera::CameraMode::Chase),
            Key::Character(c) if c == "4" => self.set_mode(crate::camera::CameraMode::Free),
            Key::Character(c) if c.eq_ignore_ascii_case("d") => {
                self.config.debug_overlay = !self.config.debug_overlay;
            }
            _ => {}
        }
    }

    fn set_mode(&mut self, mode: crate::camera::CameraMode) {
        self.rig.set_mode(mode);
        self.rig.reset_smoothing();
    }
}

impl ApplicationHandler for WindowApp {
    fn resumed(&mut self, event_loop: &ActiveEventLoop) {
        if self.live.is_none() && self.error.is_none() {
            self.create_gpu(event_loop);
        }
    }

    fn new_events(&mut self, _event_loop: &ActiveEventLoop, cause: StartCause) {
        if matches!(cause, StartCause::ResumeTimeReached { .. }) {
            if let Some(live) = &self.live {
                live.window.request_redraw();
            }
        }
    }

    fn window_event(&mut self, event_loop: &ActiveEventLoop, window_id: winit::window::WindowId, event: WindowEvent) {
        if self.live.as_ref().map(|l| l.window.id()) != Some(window_id) {
            return;
        }
        if let Some(sink) = self.input.as_mut() {
            sink.on_window_event(&event);
        }
        match event {
            WindowEvent::Resized(size) => {
                if let Some(live) = self.live.as_mut() {
                    live.renderer.resize(size.width.max(1), size.height.max(1));
                    live.window.request_redraw();
                }
            }
            WindowEvent::CloseRequested => event_loop.exit(),
            WindowEvent::KeyboardInput {
                event: KeyEvent { state: ElementState::Pressed, logical_key, .. },
                ..
            } => self.handle_key(&logical_key, event_loop),
            WindowEvent::RedrawRequested => {
                self.draw(event_loop);
                self.next_redraw = Instant::now() + self.interval;
            }
            _ => {}
        }
    }

    fn about_to_wait(&mut self, event_loop: &ActiveEventLoop) {
        if self.error.is_some() || event_loop.exiting() {
            return;
        }
        // A bounded test must never hang on a headless or compositor-blocked
        // host: fail with a truthful reason instead of reporting a pass.
        if let (Some(deadline), Some(limit)) = (self.deadline, self.frame_limit) {
            if Instant::now() >= deadline && self.report.is_none() {
                self.error = Some(format!(
                    "bounded GPU window self-test deadline reached: {}/{} frames drawn; an interactive display and a usable GPU adapter are required",
                    self.frames_drawn, limit
                ));
                event_loop.exit();
                return;
            }
        }
        if let Some(live) = &self.live {
            live.window.request_redraw();
        }
        event_loop.set_control_flow(ControlFlow::WaitUntil(self.next_redraw));
    }
}

/// Run the windowed event loop until the user closes the window.
///
/// Called by `app::run_gui` when the `gpu` feature is enabled.
pub fn run_window(
    config: GuiConfig,
    source: Box<dyn FrameSource>,
    scene: Option<Arc<dyn crate::backend::SceneHook>>,
) -> Result<(), SimError> {
    run_window_with_parts(config, source, scene, None, None)
}

/// Same as [`run_window`], but forwards raw winit events to `input` so the
/// application can drive real keyboard/mouse controls through InputHub.
pub fn run_window_with_input(
    config: GuiConfig,
    source: Box<dyn FrameSource>,
    scene: Option<Arc<dyn crate::backend::SceneHook>>,
    input: Option<Box<dyn WindowEventSink>>,
) -> Result<(), SimError> {
    run_window_with_parts(config, source, scene, input, None)
}

/// Run the interactive GUI with A2's CPU-side scene parts and an optional
/// input sink. `scene` (a pre-built hook) takes precedence over `parts`.
pub fn run_window_with_parts(
    config: GuiConfig,
    source: Box<dyn FrameSource>,
    scene: Option<Arc<dyn crate::backend::SceneHook>>,
    input: Option<Box<dyn WindowEventSink>>,
    parts: Option<SceneParts>,
) -> Result<(), SimError> {
    let event_loop = build_event_loop(false)?;
    let mut app = WindowApp::new(config, source, scene, input, parts, None, None);
    event_loop
        .run_app(&mut app)
        .map_err(|e| SimError::InvalidConfiguration(format!("winit run: {e}")))?;
    match app.error {
        Some(e) => Err(SimError::InvalidConfiguration(e)),
        None => Ok(()),
    }
}

/// True only when `DISPLAY` names a real display. Kept pure so the selection
/// rule can be tested headlessly without mutating process environment.
fn x11_display_present(display: Option<String>) -> bool {
    display.map(|v| !v.trim().is_empty()).unwrap_or(false)
}

/// Finish a winit builder, converting a missing display or a listener probe
/// failure into an honest `Err` instead of an abort. A missing display can
/// make winit panic inside `build()`, so the panic is caught here too.
fn finish_event_loop(
    mut builder: winit::event_loop::EventLoopBuilder<()>,
) -> Result<EventLoop<()>, SimError> {
    std::panic::catch_unwind(std::panic::AssertUnwindSafe(move || builder.build()))
        .map_err(|_| SimError::InvalidConfiguration(
            "winit event loop panicked: no interactive display is reachable".to_string(),
        ))?
        .map_err(|e| SimError::InvalidConfiguration(format!("winit event loop: {e}")))
}

/// Build the winit event loop used by both the interactive GUI and the bounded
/// window self-test.
///
/// `any_thread` is set only by the bounded test: `cargo test` runs tests off
/// the main thread and winit/X11 rejects that by default. The interactive GUI
/// leaves it unset.
///
/// On Linux, an explicitly advertised `DISPLAY` wins over Wayland. Many hosts
/// set both (`XDG_SESSION_TYPE=wayland` plus `DISPLAY=:0`) while their Vulkan
/// driver only implements `VK_KHR_xcb_surface`: winit then opens a Wayland
/// window and `wgpu::Instance::create_surface` fails with
/// "Vulkan driver does not support VK_KHR_wayland_surface". Forcing the X11
/// backend makes winit open an XCB window, which the same adapter can present
/// to. If that fails for any reason, fall back to winit's normal backend
/// selection rather than refusing to start.
fn build_event_loop(any_thread: bool) -> Result<EventLoop<()>, SimError> {
    #[cfg(target_os = "linux")]
    {
        if x11_display_present(std::env::var("DISPLAY").ok()) {
            let mut builder = EventLoop::builder();
            EventLoopBuilderExtX11::with_x11(&mut builder);
            if any_thread {
                EventLoopBuilderExtX11::with_any_thread(&mut builder, true);
            }
            match finish_event_loop(builder) {
                Ok(event_loop) => return Ok(event_loop),
                Err(e) => eprintln!("[rendering] X11 event loop unavailable ({e}); retrying default backend"),
            }
        }
    }
    #[cfg(not(target_os = "linux"))]
    let _ = any_thread;

    let mut builder = EventLoop::builder();
    #[cfg(target_os = "linux")]
    if any_thread {
        EventLoopBuilderExtX11::with_any_thread(&mut builder, true);
    }
    finish_event_loop(builder)
}

/// Event loop for the bounded self-test (allowed on a test harness thread).
fn bounded_event_loop() -> Result<EventLoop<()>, SimError> {
    build_event_loop(true)
}

/// Run a **bounded** window self-test: create a real window and wgpu surface,
/// draw exactly `config.effective_frames()` frames and exit. Unlike
/// [`run_window`], this always terminates, so it can be asserted inside a test.
///
/// The report is returned only when the renderer actually submitted all
/// requested frames. No ASCII fallback and no `NotImplemented` stub is ever
/// involved. A missing display/GPU, a renderer error or a deadline expiry is
/// reported as `Err`, never as a pass.
pub fn run_bounded_window(
    config: WindowTestConfig,
    source: Box<dyn FrameSource>,
) -> Result<WindowTestReport, SimError> {
    run_bounded_window_with_parts(config, source, None)
}

/// Same as [`run_bounded_window`], but installs A2's mode-aware scene parts in
/// the renderer before drawing, so a bounded window test can prove the
/// cockpit/exterior scene path as well as the placeholder path.
pub fn run_bounded_window_with_parts(
    config: WindowTestConfig,
    source: Box<dyn FrameSource>,
    parts: Option<SceneParts>,
) -> Result<WindowTestReport, SimError> {
    let frames = config.effective_frames();
    let timeout = config.effective_timeout();
    let event_loop = bounded_event_loop()?;

    let gui = GuiConfig::default()
        .with_title(config.title.clone())
        .with_size(config.width, config.height)
        .with_target_fps(config.target_fps)
        .with_camera_mode(config.camera_mode);
    let deadline = Instant::now() + timeout;
    let mut app = WindowApp::new(gui, source, None, None, parts, Some(frames), Some(deadline));
    event_loop
        .run_app(&mut app)
        .map_err(|e| SimError::InvalidConfiguration(format!("winit run: {e}")))?;

    if let Some(e) = app.error {
        return Err(SimError::InvalidConfiguration(e));
    }
    let report = app.report.ok_or_else(|| SimError::InvalidConfiguration(
        "bounded window self-test ended without the requested frames being drawn".to_string(),
    ))?;
    if !report.satisfied() {
        return Err(SimError::InvalidConfiguration(format!(
            "bounded window self-test is not satisfied by backend '{}'", report.backend
        )));
    }
    Ok(report)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn x11_is_preferred_only_when_display_is_set() {
        assert!(x11_display_present(Some(":0".to_string())));
        assert!(x11_display_present(Some("host:10.0".to_string())));
        assert!(!x11_display_present(Some("   ".to_string())));
        assert!(!x11_display_present(None));
    }

    #[test]
    fn window_test_limits_are_bounded() {
        let cfg = WindowTestConfig::default().with_frames(0).with_timeout(Duration::ZERO);
        assert_eq!(cfg.effective_frames(), 1);
        assert_eq!(cfg.effective_timeout(), crate::app::DEFAULT_WINDOW_TEST_TIMEOUT);
        let big = WindowTestConfig::default()
            .with_frames(u32::MAX)
            .with_timeout(Duration::from_secs(9999));
        assert_eq!(big.effective_frames(), crate::app::MAX_WINDOW_TEST_FRAMES);
        assert_eq!(big.effective_timeout(), crate::app::MAX_WINDOW_TEST_TIMEOUT);
    }
}
