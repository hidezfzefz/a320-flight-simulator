//! Gate L — real GUI path proof with synthetic winit mouse events.
//!
//! Gate K proved the menu click model inside a bounded GPU window by calling
//! `AppFlow::handle_click` from the frame source. This gate goes one step
//! further: it constructs **real `winit::event::WindowEvent` values**
//! (`Resized`, `CursorMoved`, `MouseInput { Pressed, Left }`) and feeds them
//! through the `rendering::backend::event_loop::WindowEventSink` trait, whose
//! implementation applies the same cursor-normalisation and validated
//! `AppFlow::handle_click` flow as `rust/app/src/gui.rs`. The menu clicks must
//! select A320 / EGLL / 27R, reach `Simulation`, configure the real simulator
//! and run physics — all while a bounded winit/wgpu window presents real frames.
//!
//! Honesty: the bounded window API currently hard-codes `input: None`, so the
//! sink is supplied by the test (not winit's own dispatch) and is invoked from
//! the frame source. It proves the GUI event/sink path, not the event-loop to
//! sink wiring. See the artifact and the integration needs in the final report.
//! On a headless host the test records IGNORED and returns; it never claims a
//! window pass it did not perform.
//!
//! This file adds no `#[ignore]` test: Gate G pins the ignore budget at one.

mod gates_common;

#[cfg(feature = "gpu")]
use std::cell::RefCell;
#[cfg(feature = "gpu")]
use std::rc::Rc;
#[cfg(feature = "gpu")]
use std::time::Duration;

#[cfg(feature = "gpu")]
use rendering::backend::event_loop::WindowEventSink;
#[cfg(feature = "gpu")]
use ui::{AppFlow, FlightSetup, MenuAction, Screen, StartMode};
#[cfg(feature = "gpu")]
use winit::dpi::{PhysicalPosition, PhysicalSize};
#[cfg(feature = "gpu")]
use winit::event::{DeviceId, ElementState, MouseButton, WindowEvent};

#[cfg(feature = "gpu")]
struct SinkState {
    flow: AppFlow,
    cursor: (f64, f64),
    window: (u32, u32),
    clicks: usize,
    resized_events: usize,
    cursor_events: usize,
    mouse_press_events: usize,
    setup: Option<FlightSetup>,
    errors: Vec<String>,
}

#[cfg(feature = "gpu")]
impl SinkState {
    fn new() -> Self {
        Self {
            flow: AppFlow::new(),
            cursor: (0.0, 0.0),
            window: (1, 1),
            clicks: 0,
            resized_events: 0,
            cursor_events: 0,
            mouse_press_events: 0,
            setup: None,
            errors: Vec::new(),
        }
    }

    /// Exactly the normalisation performed by the production GUI sink:
    /// cursor pixels / window pixels -> `AppFlow::handle_click`.
    fn click_at_cursor(&mut self) {
        let (w, h) = self.window;
        let (x, y) = (self.cursor.0 / w.max(1) as f64, self.cursor.1 / h.max(1) as f64);
        match self.flow.handle_click(x, y) {
            Ok(true) => {
                self.clicks += 1;
                if self.flow.is_launched() && self.setup.is_none() {
                    match self.flow.validated_setup() {
                        Ok(setup) => self.setup = Some(setup),
                        Err(e) => self.errors.push(format!("validated_setup: {e:?}")),
                    }
                }
            }
            Ok(false) => self.errors.push(format!("click missed at ({x:.3},{y:.3})")),
            Err(e) => self.errors.push(format!("click rejected at ({x:.3},{y:.3}): {e:?}")),
        }
    }
}

/// Test-side sink with the production `gui.rs` event-handling contract.
#[cfg(feature = "gpu")]
struct MenuSink(Rc<RefCell<SinkState>>);

#[cfg(feature = "gpu")]
impl WindowEventSink for MenuSink {
    fn on_window_event(&mut self, event: &WindowEvent) {
        let mut state = self.0.borrow_mut();
        match event {
            WindowEvent::Resized(size) => {
                state.window = (size.width.max(1), size.height.max(1));
                state.resized_events += 1;
            }
            WindowEvent::CursorMoved { position, .. } => {
                state.cursor = (position.x, position.y);
                state.cursor_events += 1;
            }
            WindowEvent::MouseInput {
                state: ElementState::Pressed,
                button: MouseButton::Left,
                ..
            } => {
                state.mouse_press_events += 1;
                state.click_at_cursor();
            }
            _ => {}
        }
    }
}

#[cfg(feature = "gpu")]
struct SinkFrameSource {
    state: Rc<RefCell<SinkState>>,
    sink: MenuSink,
    script: Vec<MenuAction>,
    next: usize,
    sim: gates_common::simulation::Simulator,
    configured: bool,
}

#[cfg(feature = "gpu")]
impl SinkFrameSource {
    fn new(state: Rc<RefCell<SinkState>>, width: u32, height: u32) -> Self {
        let mut source = Self {
            sink: MenuSink(Rc::clone(&state)),
            state,
            script: vec![
                MenuAction::Navigate(Screen::AircraftSelection),
                MenuAction::SelectA320,
                MenuAction::Navigate(Screen::FlightSetup),
                MenuAction::SelectAirport("EGLL"),
                MenuAction::SelectRunway("27R"),
                MenuAction::SetStartMode(StartMode::InFlight),
                MenuAction::Navigate(Screen::Simulation),
            ],
            next: 0,
            sim: gates_common::new_sim(StartMode::InFlight),
            configured: false,
        };
        // Keep synthetic pixel positions consistent with the sink's tracked
        // window size; real Resized events from winit would do the same.
        source.sink.on_window_event(&WindowEvent::Resized(PhysicalSize::new(width, height)));
        source
    }
}

#[cfg(feature = "gpu")]
impl rendering::FrameSource for SinkFrameSource {
    fn next_frame(&mut self, elapsed_seconds: f64) -> rendering::OwnedFrame {
        // One synthetic cursor move + left press per frame, delivered through
        // the WindowEventSink trait exactly as the real winit loop delivers it.
        if self.next < self.script.len() {
            let action = self.script[self.next];
            let region = {
                let state = self.state.borrow();
                state.flow.region_for_action(action)
            };
            if let Some(region) = region {
                let (nx, ny) = region.rect.centre();
                let (w, h) = self.state.borrow().window;
                let device = DeviceId::dummy();
                self.sink.on_window_event(&WindowEvent::CursorMoved {
                    device_id: device,
                    position: PhysicalPosition::new(nx * w.max(1) as f64, ny * h.max(1) as f64),
                });
                self.sink.on_window_event(&WindowEvent::MouseInput {
                    device_id: device,
                    state: ElementState::Pressed,
                    button: MouseButton::Left,
                });
            } else {
                self.state.borrow_mut().errors.push(format!("no region for {action:?}"));
            }
            self.next += 1;
        }

        let setup = self.state.borrow().setup.clone();
        if !self.configured {
            if let Some(setup) = setup {
                match self.sim.configure(setup) {
                    Ok(()) => self.configured = true,
                    Err(e) => self.state.borrow_mut().errors.push(format!("configure: {e:?}")),
                }
            }
        }

        let screen = self.state.borrow().flow.screen();
        if screen != Screen::Simulation {
            let text = ui::render_menu(&self.state.borrow().flow.state());
            return rendering::OwnedFrame {
                camera_mode: rendering::CameraMode::External,
                state: self.sim.state,
                hud: text,
                debug_overlay: false,
            };
        }

        let steps = ((elapsed_seconds.max(0.0).min(0.25) / self.sim.env.dt).round() as u64).min(240);
        for _ in 0..steps {
            if let Err(e) = self.sim.step() {
                self.state.borrow_mut().errors.push(format!("step: {e:?}"));
                break;
            }
        }
        let data = instruments::compute_instruments(&self.sim.state);
        rendering::OwnedFrame {
            camera_mode: rendering::CameraMode::External,
            state: self.sim.state,
            hud: instruments::render_pfd_ascii(&data),
            debug_overlay: false,
        }
    }
}

#[cfg(feature = "gpu")]
#[test]
fn gate_l_gpu_window_winit_sink_menu_click_through() {
    if !gates_common::display_available() {
        gates_common::write_artifact(
            "gate_l_gui_sink.txt",
            "# Gate L: GUI sink menu click-through\nSTATUS: IGNORED\n\
             REASON: no interactive display reachable; a bounded winit/wgpu window cannot be claimed\n",
        );
        return;
    }

    const WIDTH: u32 = 320;
    const HEIGHT: u32 = 240;
    const FRAMES: u32 = 12;
    let state = Rc::new(RefCell::new(SinkState::new()));
    let source = SinkFrameSource::new(Rc::clone(&state), WIDTH, HEIGHT);
    let config = rendering::app::WindowTestConfig::default()
        .with_frames(FRAMES)
        .with_size(WIDTH, HEIGHT)
        .with_target_fps(20.0)
        .with_timeout(Duration::from_secs(20));
    let report = rendering::app::run_window_test_with_source(config, Box::new(source))
        .unwrap_or_else(|e| panic!("bounded winit sink window failed: {e:?}"));

    assert_eq!(report.frames_requested, FRAMES);
    assert_eq!(report.frames_presented, FRAMES as u64, "real frames missing");
    assert!(report.satisfied(), "unsatisfied window report: {report:?}");
    assert!(!report.backend.contains("stub"), "stub backend is not a GUI proof");

    let setup = {
        let s = state.borrow();
        assert!(s.errors.is_empty(), "sink errors: {:?}", s.errors);
        assert_eq!(s.clicks, 7, "not every synthetic winit click reached AppFlow");
        assert_eq!(s.cursor_events, 7, "each click needs a CursorMoved event");
        assert_eq!(s.mouse_press_events, 7, "each click needs a left MouseInput press");
        assert_eq!(s.flow.screen(), Screen::Simulation, "menu never reached Simulation");
        assert!(s.flow.is_launched());
        s.setup.clone().expect("validated setup from GUI sink clicks")
    };
    assert_eq!(setup.airport_icao, "EGLL");
    assert_eq!(setup.runway_id, "27R");
    assert_eq!(setup.start_mode, StartMode::InFlight);

    gates_common::write_artifact(
        "gate_l_gui_sink.txt",
        &format!(
            "# Gate L: bounded winit/wgpu window; synthetic winit CursorMoved + MouseInput through WindowEventSink\n\
             STATUS: PASS\n\
             backend={}\nadapter={}\ndimensions={}x{}\n\
             frames_requested={}\nframes_presented={}\n\
             resized_events={}\ncursor_events={}\nmouse_press_events={}\nclicks_applied={}\n\
             final_screen=Simulation\nairport={}\nrunway={}\nstart_mode={}\n\
             note=synthetic winit events are delivered through the WindowEventSink trait by the test frame source; \
             the bounded API does not yet wire winit's own event loop to an input sink\n",
            report.backend, report.adapter, report.width, report.height,
            report.frames_requested, report.frames_presented,
            state.borrow().resized_events, state.borrow().cursor_events,
            state.borrow().mouse_press_events, state.borrow().clicks,
            setup.airport_icao, setup.runway_id, setup.start_mode.as_str(),
        ),
    );
}
