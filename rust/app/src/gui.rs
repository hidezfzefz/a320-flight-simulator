//! Interactive GUI integration (principal architect).
//!
//! Drives the existing `Simulator` from the real wgpu/winit renderer. The
//! renderer only receives owned `FrameData` snapshots; it never mutates
//! simulation state. Keyboard/mouse events are forwarded to `InputHub`, whose
//! actions are applied through the documented cockpit-control channel.

use std::cell::RefCell;
use std::rc::Rc;

use rendering::{CameraMode, FrameSource, GuiConfig, OwnedFrame};
use sim_types::SimError;

use crate::simulation::Simulator;

/// Bridges raw window events into the existing input subsystem.
#[cfg(feature = "gpu")]
struct WinitInputSink {
    hub: Rc<RefCell<input_audio::InputHub>>,
}

#[cfg(feature = "gpu")]
impl rendering::backend::event_loop::WindowEventSink for WinitInputSink {
    fn on_window_event(&mut self, event: &winit::event::WindowEvent) {
        self.hub.borrow_mut().handle_winit_window_event(event);
    }
}

/// Supplies one real simulation frame to the renderer.
struct LiveFrameSource {
    sim: Simulator,
    hub: Rc<RefCell<input_audio::InputHub>>,
    debug_overlay: bool,
    last_elapsed: f64,
    errors: Vec<String>,
}

impl FrameSource for LiveFrameSource {
    fn next_frame(&mut self, elapsed_seconds: f64) -> OwnedFrame {
        let real_dt = (elapsed_seconds - self.last_elapsed).clamp(0.0, 0.25);
        self.last_elapsed = elapsed_seconds;

        // Real user input -> cockpit actions -> FBW/systems (never direct state).
        {
            let mut hub = self.hub.borrow_mut();
            for action in hub.poll_with_dt(real_dt) {
                if let Err(e) = self.sim.apply_action(action) {
                    self.errors.push(format!("action: {e}"));
                }
            }
            match hub.camera_id() {
                cockpit::CameraId::Exterior => self.sim.camera.set_mode(CameraMode::External),
                _ => self.sim.camera.set_mode(CameraMode::Cockpit),
            }
        }

        // Fixed-step physics, decoupled from display rate.
        let steps = ((real_dt / self.sim.env.dt).round() as u64).min(240);
        for _ in 0..steps {
            if let Err(e) = self.sim.step() {
                self.errors.push(format!("step: {e}"));
                break;
            }
        }

        let data = instruments::compute_instruments(&self.sim.state);
        OwnedFrame {
            camera_mode: self.sim.camera.mode(),
            state: self.sim.state,
            hud: instruments::render_pfd_ascii(&data),
            debug_overlay: self.debug_overlay,
        }
    }
}

/// Launch the interactive simulator window.
pub fn run(setup: ui::FlightSetup) -> Result<(), SimError> {
    if !rendering::gui_available() {
        return Err(SimError::NotImplemented(
            "interactive GUI requires: cargo run -p a320-sim --features gpu -- --gui".into(),
        ));
    }

    let mut sim = Simulator::new()?;
    sim.configure(setup)?;
    // A2's procedural scene layers: cockpit interior for the cockpit camera,
    // aircraft + KSFO scenery for external views. Built from the same shared
    // state snapshot the renderer receives (read-only).
    #[cfg(feature = "gpu")]
    let parts: rendering::ScenePartsHandle = Some({
        const KSFO: &str = include_str!("../../../data/airports/ksfo.json");
        let cockpit = rendering::scene::Scene::from_cockpit(&sim.state);
        let exterior = rendering::scene::Scene::from_airport_json(KSFO, &sim.state)
            .unwrap_or_else(|_| rendering::scene::Scene::from_cockpit(&sim.state));
        rendering::SceneParts::new().with_cockpit(cockpit).with_exterior(exterior)
    });
    #[cfg(not(feature = "gpu"))]
    let parts: rendering::ScenePartsHandle = None;

    let hub = Rc::new(RefCell::new(input_audio::InputHub::new()));
    let config = GuiConfig::default()
        .with_title("Airbus A320-200 — Engineering Simulator")
        .with_camera_mode(CameraMode::External);
    let source = LiveFrameSource {
        sim,
        hub: hub.clone(),
        debug_overlay: config.debug_overlay,
        last_elapsed: 0.0,
        errors: Vec::new(),
    };

    #[cfg(feature = "gpu")]
    {
        rendering::run_gui_with_parts_and_input(
            config,
            Box::new(source),
            parts,
            Some(Box::new(WinitInputSink { hub })),
        )
    }
    #[cfg(not(feature = "gpu"))]
    {
        let _ = (config, source, hub);
        Err(SimError::NotImplemented("gpu feature disabled".into()))
    }
}
