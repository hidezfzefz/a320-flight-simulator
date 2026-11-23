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

use crate::app::{FrameSource, GuiConfig};
use crate::backend::renderer_impl::{WgpuRenderer, DEFAULT_SAMPLE_COUNT};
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
    input: Option<Box<dyn WindowEventSink>>,
    live: Option<Live>,
    rig: CameraRig,
    interval: Duration,
    next_redraw: Instant,
    last_draw: Instant,
    elapsed_seconds: f64,
    error: Option<String>,
}

impl WindowApp {
    fn new(config: GuiConfig, source: Box<dyn FrameSource>,
           scene: Option<Arc<dyn crate::backend::SceneHook>>,
           input: Option<Box<dyn WindowEventSink>>) -> Self {
        let interval = Duration::from_secs_f64(1.0 / config.effective_fps());
        let now = Instant::now();
        let mut rig = CameraRig::new();
        rig.set_mode(config.camera_mode);
        Self {
            config,
            source,
            scene,
            input,
            live: None,
            rig,
            interval,
            next_redraw: now,
            last_draw: now,
            elapsed_seconds: 0.0,
            error: None,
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

        let mut live = Live { window, renderer };
        if let Some(scene) = &self.scene {
            live.renderer.set_scene_hook(Some(Arc::clone(scene)));
        }
        self.live = Some(live);
        self.next_redraw = Instant::now();
        self.live.as_ref().unwrap().window.request_redraw();
    }

    fn draw(&mut self) {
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
                self.draw();
                self.next_redraw = Instant::now() + self.interval;
            }
            _ => {}
        }
    }

    fn about_to_wait(&mut self, event_loop: &ActiveEventLoop) {
        if self.error.is_some() || event_loop.exiting() {
            return;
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
    let event_loop = EventLoop::new()
        .map_err(|e| SimError::InvalidConfiguration(format!("winit event loop: {e}")))?;
    let mut app = WindowApp::new(config, source, scene, None);
    event_loop
        .run_app(&mut app)
        .map_err(|e| SimError::InvalidConfiguration(format!("winit run: {e}")))?;
    match app.error {
        Some(e) => Err(SimError::InvalidConfiguration(e)),
        None => Ok(()),
    }
}

/// Same as [`run_window`], but forwards raw winit events to `input` so the
/// application can drive real keyboard/mouse controls through InputHub.
pub fn run_window_with_input(
    config: GuiConfig,
    source: Box<dyn FrameSource>,
    scene: Option<Arc<dyn crate::backend::SceneHook>>,
    input: Option<Box<dyn WindowEventSink>>,
) -> Result<(), SimError> {
    let event_loop = EventLoop::new()
        .map_err(|e| SimError::InvalidConfiguration(format!("winit event loop: {e}")))?;
    let mut app = WindowApp::new(config, source, scene, input);
    event_loop
        .run_app(&mut app)
        .map_err(|e| SimError::InvalidConfiguration(format!("winit run: {e}")))?;
    match app.error {
        Some(e) => Err(SimError::InvalidConfiguration(e)),
        None => Ok(()),
    }
}
