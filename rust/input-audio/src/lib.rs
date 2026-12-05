//! # input-audio
//!
//! Input mapping and the sound-event architecture for the A320 simulator.
//!
//! **Scope / honesty note:** this crate reads OS input events *only* through
//! the device layer in [`keyboard`], [`mouse`], [`joystick`] and [`device_input`].
//! It maps caller-supplied (or real winit/gilrs) raw axes, buttons and keys into
//! an abstract [`ControlState`], and turns state/control transitions into
//! [`SoundEvent`]s that a mixer consumes. The always-available mixer is
//! [`NullAudio`], which records events in memory for tests and headless runs.
//! With the `audio` feature enabled, `CpalMixer` renders synthesised engine,
//! wind, alert and click sounds through a real cpal 0.16 output stream, driven
//! by the deterministic, asset-free [`synth::Synth`]. See `README.md` for the
//! fidelity statement and for what has actually been verified on hardware.
//!
//! Real user input always exits through `cockpit::CockpitAction`:
//!
//! ```text
//! winit / gilrs events -> VirtualKey / MouseEvent / JoystickEvent
//!        -> InputHub -> InputMapper -> ControlState -> CockpitAction
//!        -> CockpitControls -> owning subsystem setter -> FBW -> physics
//! ```
//!
//! `InputHub` never writes `AircraftState`. The design is deterministic and
//! `std`-only in its core: no randomness, no wall-clock reads and no global
//! mutable state.
//!
//! For frame-rate audio state refresh use
//! [`InputAudio::update_audio_from_state`]: a no-op with [`NullAudio`], and a
//! forwarder to `CpalHandle::update_from_state` when the optional `audio`
//! feature provides a real backend.

#![forbid(unsafe_code)]

pub mod audio;
pub mod config;
#[cfg(feature = "audio")]
pub mod cpal_audio;
pub mod input;
pub mod joystick;
pub mod keyboard;
pub mod mouse;
pub mod synth;
mod json;

pub use audio::{AudioEventQueue, AudioMixer, AudioSystem, NullAudio, SoundEvent};
#[cfg(feature = "audio")]
pub use cpal_audio::{
    list_output_devices, AudioInitError, CpalHandle, CpalMixer,
};
pub use synth::{Cue, Synth, SynthSnapshot};
pub use device_input::InputHub;
pub use input::{
    calibrate_axis, calibrate_throttle, deadzone, exponential, Action, AxisCalibration,
    AxisCalibration as Calibration, Binding, ControlState, InputMapper, InputSource,
    MOUSE_AXIS_COUNT, NOMINAL_DT, THROTTLE_RATE_PER_S,
};

use sim_types::{AircraftState, Environment, SimError, Subsystem};

/// Stable module identifier used by the application/telemetry layer.
pub fn module_name() -> &'static str {
    "input-audio"
}

/// Aggregates the input mapper and the audio event pipeline.
///
/// The application feeds input with [`InputAudio::apply_raw`], reads the
/// resulting [`ControlState`] with [`InputAudio::control_state`], and calls
/// `Subsystem::update` once per step (or at frame rate) to drain sound events.
pub struct InputAudio {
    mapper: InputMapper,
    audio: AudioSystem,
    control: ControlState,
}

impl Default for InputAudio {
    fn default() -> Self {
        Self::new()
    }
}

impl InputAudio {
    pub fn new() -> Self {
        Self {
            mapper: InputMapper::default(),
            audio: AudioSystem::default(),
            control: ControlState::default(),
        }
    }

    /// Build with a specific mixer backend.
    pub fn with_mixer(mixer: Box<dyn AudioMixer>) -> Self {
        Self::with_audio_system(AudioSystem::new(mixer))
    }

    /// Wrap an already-configured audio system (e.g. the application's
    /// cpal-with-NullAudio-fallback setup) in the facade. This keeps the state
    /// refresh available without rebuilding the mixer or losing queued cues.
    pub fn with_audio_system(audio: AudioSystem) -> Self {
        Self {
            mapper: InputMapper::default(),
            audio,
            control: ControlState::default(),
        }
    }

    pub fn mapper(&self) -> &InputMapper {
        &self.mapper
    }

    pub fn mapper_mut(&mut self) -> &mut InputMapper {
        &mut self.mapper
    }

    pub fn control_state(&self) -> &ControlState {
        &self.control
    }

    pub fn control_state_mut(&mut self) -> &mut ControlState {
        &mut self.control
    }

    pub fn audio(&self) -> &AudioSystem {
        &self.audio
    }

    pub fn audio_mut(&mut self) -> &mut AudioSystem {
        &mut self.audio
    }

    /// Apply one frame of raw input and queue any resulting one-shot cues.
    pub fn apply_raw(&mut self, axis_values: &[f64], buttons: &[bool], keys: &[char]) {
        let before = self.control;
        self.mapper
            .apply_raw(axis_values, buttons, keys, &mut self.control);
        self.audio.notify_control_changes(&before, &self.control);
    }

    /// Refresh state-driven audio once per frame from read-only aircraft data.
    ///
    /// This is the stable C1 facade entry point for the application. With the
    /// default `NullAudio` backend it is a **no-op** (it compiles and runs with
    /// no audio dependency at all). With the optional `audio` feature and a
    /// `CpalMixer` — whether created by `AudioSystem::with_cpal()` or by
    /// `AudioSystem::new(Box::new(CpalMixer::new()?))` — it forwards through
    /// `AudioMixer::update_from_state` to `CpalHandle::update_from_state`,
    /// driving per-engine N1/running and airborne wind intensity.
    ///
    /// It never mutates `AircraftState`, emits discrete cues, or reads the
    /// clock; call it at frame rate alongside `Subsystem::update`.
    pub fn update_audio_from_state(&self, state: &AircraftState) {
        self.audio.update_from_state(state);
    }
}

impl Subsystem for InputAudio {
    fn name(&self) -> &'static str {
        module_name()
    }

    /// Forward queued events to the mixer and clear consumed one-shot flags.
    /// Reads `state` only; never writes it.
    fn update(&mut self, state: &mut AircraftState, env: &Environment) -> Result<(), SimError> {
        let result = self.audio.update(state, env);
        self.control.clear_edges();
        result
    }
}

// ---------------------------------------------------------------------------
// Real-device input hub.
// ---------------------------------------------------------------------------

/// Real user-input integration.
///
/// `InputHub` is the stable entry point recommended by
/// `docs/architecture/PHASE4_INTERFACES.md`. It accepts winit window events
/// (or hardware-agnostic simulated events), polls the gilrs gamepad backend (or
/// a simulated source), applies the saved [`InputConfig`] shaping and mapping,
/// and returns [`CockpitAction`]s. It owns an input-side `ControlState` for the
/// legacy mapper and small input latches (flap detent, speedbrake, camera), but
/// it **never** mutates `AircraftState` or any physics subsystem.
pub mod device_input {
    use super::{config::DeviceAction, ControlState, InputMapper, NOMINAL_DT};
    use crate::config::{DeviceKind, InputConfig, InputLayout};
    use crate::input::InputSource;
    use crate::joystick::{JoystickEvent, JoystickManager};
    use crate::keyboard::{KeyboardEvent, KeyboardState};
    use crate::mouse::{MouseEvent, MouseState};
    use cockpit::{CameraId, CockpitAction, EngineId, FlapDetent, GearLeverPosition};
    use sim_types::SimError;
    use std::collections::HashMap;
    use std::path::Path;

    /// Camera order used by `camera_next` / `camera_prev` bindings.
    const CAMERA_ORDER: [CameraId; 9] = [
        CameraId::Wide,
        CameraId::Captain,
        CameraId::FirstOfficer,
        CameraId::Overhead,
        CameraId::Pedestal,
        CameraId::Pfd,
        CameraId::Nd,
        CameraId::Ecam,
        CameraId::Exterior,
    ];
    /// Speedbrake increment per discrete key/button edge.
    const SPEEDBRAKE_STEP: f64 = 0.2;
    /// Speedbrake rate per second of full deflection for an analogue axis.
    const SPEEDBRAKE_RATE_PER_S: f64 = 0.6;

    /// The complete real-input pipeline.
    pub struct InputHub {
        config: InputConfig,
        mapper: InputMapper,
        keyboard: KeyboardState,
        mouse: MouseState,
        joysticks: JoystickManager,
        control: ControlState,
        // Input-side latches; mirrors of cockpit controls, never of physics.
        flap_detent: FlapDetent,
        speedbrake_extension: f64,
        camera_index: usize,
        paused: bool,
        prev_extra: HashMap<String, bool>,
        prev_parking_brake: bool,
        prev_ap: bool,
    }

    impl std::fmt::Debug for InputHub {
        fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
            f.debug_struct("InputHub")
                .field("config", &self.config)
                .field("control", &self.control)
                .field("keyboard", &self.keyboard)
                .field("mouse", &self.mouse)
                .field("joysticks", &self.joysticks)
                .field("paused", &self.paused)
                .finish()
        }
    }

    impl Default for InputHub {
        fn default() -> Self { Self::new() }
    }

    impl InputHub {
        /// Build with the default configuration (keyboard + mouse + one
        /// joystick layout, no real backend attached).
        pub fn new() -> Self {
            Self::with_config(InputConfig::default())
        }

        /// Build with a specific configuration.
        pub fn with_config(config: InputConfig) -> Self {
            let mut hub = Self {
                config,
                mapper: InputMapper::empty(),
                keyboard: KeyboardState::new(),
                mouse: MouseState::new(),
                joysticks: JoystickManager::new(),
                control: ControlState::default(),
                flap_detent: FlapDetent::D0,
                speedbrake_extension: 0.0,
                camera_index: 0,
                paused: false,
                prev_extra: HashMap::new(),
                prev_parking_brake: false,
                prev_ap: false,
            };
            hub.rebuild_mapper();
            hub
        }

        /// Build with a real gilrs gamepad backend attached.
        pub fn with_gilrs() -> Result<Self, SimError> {
            let mut hub = Self::new();
            hub.joysticks = JoystickManager::with_gilrs()?;
            Ok(hub)
        }

        // ---- configuration ------------------------------------------------

        pub fn config(&self) -> &InputConfig { &self.config }
        pub fn config_mut(&mut self) -> &mut InputConfig { &mut self.config }

        /// Replace the configuration and rebuild the mapper. Invalid config is
        /// rejected via `validate()` before anything changes.
        pub fn set_config(&mut self, config: InputConfig) -> Result<(), SimError> {
            config.validate()?;
            self.config = config;
            self.rebuild_mapper();
            self.reset();
            Ok(())
        }

        /// Load configuration from a JSON file.
        pub fn load_config(&mut self, path: impl AsRef<Path>) -> Result<(), SimError> {
            let config = InputConfig::load(path)?;
            self.set_config(config)
        }

        /// Load configuration from a JSON string.
        pub fn load_config_str(&mut self, json: &str) -> Result<(), SimError> {
            let config = InputConfig::from_json_str(json)?;
            self.set_config(config)
        }

        /// Save the current configuration to a JSON file.
        pub fn save_config(&self, path: impl AsRef<Path>) -> Result<(), SimError> {
            self.config.save(path)
        }

        pub fn config_json(&self) -> String { self.config.to_json_str() }

        fn rebuild_mapper(&mut self) {
            let bindings: Vec<_> = self.config.bindings.iter().filter_map(|b| {
                let source = InputSource::from_str(&b.source)?;
                let action = DeviceAction::from_str(&b.action)?.to_mapper_action()?;
                Some(crate::Binding::new(source, action)
                    .with_scale(b.scale)
                    .with_invert(b.invert)
                    .with_deadzone(b.deadzone))
            }).collect();
            self.mapper.set_bindings(bindings);
        }

        // ---- accessors ----------------------------------------------------

        pub fn mapper(&self) -> &InputMapper { &self.mapper }
        pub fn mapper_mut(&mut self) -> &mut InputMapper { &mut self.mapper }
        pub fn control_state(&self) -> &ControlState { &self.control }
        pub fn keyboard(&self) -> &KeyboardState { &self.keyboard }
        pub fn keyboard_mut(&mut self) -> &mut KeyboardState { &mut self.keyboard }
        pub fn mouse(&self) -> &MouseState { &self.mouse }
        pub fn mouse_mut(&mut self) -> &mut MouseState { &mut self.mouse }
        pub fn joysticks(&self) -> &JoystickManager { &self.joysticks }
        pub fn joysticks_mut(&mut self) -> &mut JoystickManager { &mut self.joysticks }

        /// Attach a polling backend (e.g. a `SimulatedJoystick` or
        /// `GilrsJoystick`). Replaces any existing source.
        pub fn set_joystick_source(&mut self, source: Box<dyn crate::joystick::JoystickPoll>) {
            self.joysticks.set_source(source);
        }

        pub fn is_paused(&self) -> bool { self.paused }
        pub fn camera_id(&self) -> CameraId { CAMERA_ORDER[self.camera_index] }
        pub fn flap_detent(&self) -> FlapDetent { self.flap_detent }
        pub fn speedbrake_extension(&self) -> f64 { self.speedbrake_extension }
        pub fn layout(&self) -> InputLayout { self.config.layout() }

        /// Connected gamepad names, for UI display / diagnostics.
        pub fn connected_gamepads(&self) -> Vec<(usize, String)> {
            self.joysticks.device_names()
        }

        /// Forget all held state and latches (e.g. after a focus change).
        pub fn reset(&mut self) {
            self.keyboard.clear();
            self.mouse.clear();
            self.joysticks.state_mut().clear();
            self.mapper.reset_edges();
            self.control = ControlState::default();
            self.flap_detent = FlapDetent::D0;
            self.speedbrake_extension = 0.0;
            self.camera_index = 0;
            self.paused = false;
            self.prev_extra.clear();
            self.prev_parking_brake = false;
            self.prev_ap = false;
        }

        // ---- event injection ----------------------------------------------

        pub fn feed_keyboard(&mut self, event: KeyboardEvent) { self.keyboard.apply(event); }
        pub fn feed_mouse(&mut self, event: MouseEvent) { self.mouse.apply(event); }
        pub fn feed_joystick(&mut self, event: JoystickEvent) { self.joysticks.feed(event); }

        /// Feed a real winit window event. Only input-relevant variants are
        /// handled; everything else is ignored.
        pub fn handle_winit_window_event(&mut self, event: &winit::event::WindowEvent) {
            use winit::event::WindowEvent as W;
            match event {
                W::KeyboardInput { event: key, .. } => {
                    self.feed_keyboard(crate::keyboard::from_winit_key_event(key));
                }
                W::MouseInput { state, button, .. } => {
                    self.feed_mouse(MouseEvent::Button {
                        button: crate::mouse::from_winit_mouse_button(*button),
                        pressed: state.is_pressed(),
                    });
                }
                W::CursorMoved { position, .. } => {
                    self.feed_mouse(crate::mouse::from_winit_cursor_position(*position));
                }
                W::MouseWheel { delta, .. } => {
                    let (dx, dy) = crate::mouse::from_winit_scroll(*delta);
                    self.feed_mouse(MouseEvent::Wheel { dx, dy });
                }
                _ => {}
            }
        }

        /// Convenience wrapper for the top-level winit event.
        pub fn handle_winit_event<T>(&mut self, event: &winit::event::Event<T>) {
            if let winit::event::Event::WindowEvent { event, .. } = event {
                self.handle_winit_window_event(event);
            }
        }

        // ---- polling -------------------------------------------------------

        /// Poll devices and produce control intents using the nominal 60 Hz dt.
        pub fn poll(&mut self) -> Vec<CockpitAction> {
            self.poll_with_dt(NOMINAL_DT)
        }

        /// Poll devices with an explicit dt for rate-based controls.
        pub fn poll_with_dt(&mut self, dt: f64) -> Vec<CockpitAction> {
            let dt = if dt.is_finite() && dt > 0.0 { dt } else { 0.0 };
            self.joysticks.poll();

            let layout = self.config.layout();
            let mut axes = vec![0.0f64; layout.total_axes];
            let mut buttons = vec![false; layout.total_buttons];

            // Build the flat arrays. InputMapper convention: mouse axes at 0/1,
            // joystick axis i at 2+i; buttons follow the enabled-device order.
            let enabled: Vec<_> = self.config.devices.iter().filter(|d| d.enabled).collect();
            let mut joystick_ordinal = 0usize;
            let (mouse_dx, mouse_dy) = self.mouse.take_axes();
            let mouse_buttons = self.mouse.held_button_indices();
            for (index, device) in enabled.iter().enumerate() {
                let axis_base = self.config.axis_offset(index).unwrap_or(0);
                let button_base = self.config.button_offset(index).unwrap_or(0);
                match device.kind {
                    DeviceKind::Mouse => {
                        if axis_base + 1 < axes.len() {
                            axes[axis_base] = mouse_dx;
                            axes[axis_base + 1] = mouse_dy;
                        }
                        for button in &mouse_buttons {
                            let flat = button_base + button;
                            if flat < buttons.len() { buttons[flat] = true; }
                        }
                    }
                    DeviceKind::Joystick => {
                        let id = joystick_ordinal;
                        joystick_ordinal += 1;
                        for axis in 0..device.axis_count {
                            let flat = axis_base + axis;
                            if flat < axes.len() {
                                axes[flat] = self.joysticks.state().axis(id, axis);
                            }
                        }
                        for button in 0..device.button_count {
                            let flat = button_base + button;
                            if flat < buttons.len() {
                                buttons[flat] = self.joysticks.state().button(id, button);
                            }
                        }
                    }
                    DeviceKind::Keyboard => {}
                }
            }

            // Per-axis calibration, deadzone, reversal and sensitivity.
            for axis in &self.config.axes {
                if let Some(source) = InputSource::from_str(&axis.source) {
                    if let Some(index) = source.axis_index() {
                        if let Some(value) = axes.get_mut(index) {
                            *value = axis.shape(*value) * self.config.sensitivity;
                        }
                    }
                }
            }

            let keys = self.keyboard.held_chars();
            self.mapper.apply_raw_with_dt(&axes, &buttons, &keys, &mut self.control, dt);

            let actions = self.translate_controls(&axes, &buttons, &keys, dt);
            self.control.clear_edges();
            self.keyboard.finish_frame();
            self.mouse.finish_frame();
            actions
        }

        // ---- internals -----------------------------------------------------

        /// Whether the physical axis behind `source` has actually been
        /// reported. `joystick_axis:N` sources address the first joystick
        /// device; a device that has never reported axis N is treated as
        /// absent, so an absolute throttle binding cannot fabricate a zero
        /// reading and override the keyboard.
        fn absolute_axis_present(&self, source: &InputSource) -> bool {
            match source {
                InputSource::JoystickAxis(axis) => self.joysticks.state().has_axis(0, *axis),
                _ => true,
            }
        }

        fn source_level(
            source: &InputSource,
            axes: &[f64],
            buttons: &[bool],
            keys: &[char],
        ) -> Option<f64> {
            match source {
                InputSource::Key(c) => Some(if keys.contains(c) { 1.0 } else { 0.0 }),
                InputSource::Button(i) => buttons.get(*i).map(|b| if *b { 1.0 } else { 0.0 }),
                _ => source.axis_index().and_then(|i| axes.get(i).copied()),
            }
        }

        /// Translate the legacy `ControlState` plus the extra bindings into
        /// cockpit intents. All writes are to `CockpitAction` values and
        /// input-side latches only.
        fn translate_controls(
            &mut self,
            axes: &[f64],
            buttons: &[bool],
            keys: &[char],
            dt: f64,
        ) -> Vec<CockpitAction> {
            use DeviceAction as A;

            let mut actions = Vec::new();
            let control = self.control;

            // Absolute throttle axes override the rate-based keyboard throttles.
            let mut throttle_axes: [Option<f64>; 2] = [None, None];
            let mut prev = std::mem::take(&mut self.prev_extra);
            for binding in &self.config.bindings {
                let action = match DeviceAction::from_str(&binding.action) {
                    Some(action) => action,
                    None => continue,
                };
                let source = match InputSource::from_str(&binding.source) {
                    Some(source) => source,
                    None => continue,
                };
                let level = Self::source_level(&source, axes, buttons, keys).unwrap_or(0.0);
                let key = format!("{}|{}", binding.source, binding.action);
                let edge = source.is_digital()
                    && level > 0.5
                    && !prev.get(&key).copied().unwrap_or(false);
                if source.is_digital() {
                    prev.insert(key, level > 0.5);
                }

                match action {
                    A::Throttle1Axis | A::Throttle2Axis => {
                        let engine = if action == A::Throttle1Axis { 0 } else { 1 };
                        // An absolute axis may only take over the lever when the
                        // hardware axis actually exists. The default config
                        // always binds the first joystick's throttle axes, so
                        // without this check a missing joystick reads 0.0 and
                        // silently overwrites every keyboard throttle command.
                        if !self.absolute_axis_present(&source) {
                            continue;
                        }
                        let unipolar = self.config.axis_config(&binding.source)
                            .map(|a| a.unipolar).unwrap_or(true);
                        let value = if unipolar {
                            level.clamp(0.0, 1.0)
                        } else {
                            ((level + 1.0) * 0.5).clamp(0.0, 1.0)
                        };
                        throttle_axes[engine] = Some(value);
                    }
                    A::SpeedbrakeUp | A::SpeedbrakeDown => {
                        let sign = if action == A::SpeedbrakeUp { 1.0 } else { -1.0 };
                        let delta = if source.is_digital() {
                            if edge { sign * SPEEDBRAKE_STEP } else { 0.0 }
                        } else {
                            sign * level * SPEEDBRAKE_RATE_PER_S * dt
                        };
                        self.speedbrake_extension =
                            (self.speedbrake_extension + delta).clamp(0.0, 1.0);
                    }
                    A::CameraNext | A::CameraPrev if edge => {
                        let delta = if action == A::CameraNext { 1 } else { -1 };
                        let count = CAMERA_ORDER.len() as isize;
                        self.camera_index =
                            (self.camera_index as isize + delta).rem_euclid(count) as usize;
                        actions.push(CockpitAction::Camera(self.camera_id()));
                    }
                    A::Pause if edge => {
                        self.paused = !self.paused;
                    }
                    _ => {}
                }
            }
            self.prev_extra = prev;

            // Mirror pause onto the input-side legacy state for diagnostics.
            self.control.paused = self.paused;

            for engine in 0..2 {
                if let Some(value) = throttle_axes[engine] {
                    self.control.throttles[engine] = value;
                }
            }

            // Continuous cockpit inputs. These are levels, safe to re-apply
            // every poll; Cockpit::apply clamps them.
            actions.push(CockpitAction::Sidestick {
                roll: control.roll,
                pitch: control.pitch,
            });
            actions.push(CockpitAction::RudderPedal(control.rudder));
            actions.push(CockpitAction::BrakePedals {
                left: control.brakes[0],
                right: control.brakes[1],
            });
            actions.push(CockpitAction::ThrottleLever(EngineId::One, self.control.throttles[0]));
            actions.push(CockpitAction::ThrottleLever(EngineId::Two, self.control.throttles[1]));

            // Discrete edges from the mapper.
            if control.gear_up {
                actions.push(CockpitAction::GearLever(GearLeverPosition::Up));
            }
            if control.gear_down {
                actions.push(CockpitAction::GearLever(GearLeverPosition::Down));
            }
            if control.flaps_up {
                self.flap_detent = self.flap_detent.prev();
                actions.push(CockpitAction::FlapHandle(self.flap_detent));
            }
            if control.flaps_down {
                self.flap_detent = self.flap_detent.next();
                actions.push(CockpitAction::FlapHandle(self.flap_detent));
            }
            if control.parking_brake != self.prev_parking_brake {
                self.prev_parking_brake = control.parking_brake;
                actions.push(CockpitAction::ParkingBrake(control.parking_brake));
            }
            if control.autopilot_engaged != self.prev_ap {
                self.prev_ap = control.autopilot_engaged;
                actions.push(CockpitAction::FcuButton(cockpit::FcuButton::Ap1));
            }
            actions.push(CockpitAction::SpeedbrakeExtension(self.speedbrake_extension));

            actions
        }
    }

    #[cfg(test)]
    mod tests {
        use super::*;
        use crate::keyboard::{KeyboardEvent, VirtualKey};
        use crate::mouse::MouseEvent;

        fn key(c: char) -> VirtualKey { VirtualKey::Char(c) }

        fn has_sidestick(actions: &[CockpitAction]) -> Option<(f64, f64)> {
            actions.iter().find_map(|a| match a {
                CockpitAction::Sidestick { roll, pitch } => Some((*roll, *pitch)),
                _ => None,
            })
        }

        fn has_throttle(actions: &[CockpitAction], engine: usize) -> Option<f64> {
            actions.iter().find_map(|a| match a {
                CockpitAction::ThrottleLever(id, value)
                    if id.index() == engine => Some(*value),
                _ => None,
            })
        }

        #[test]
        fn simulated_key_sequence_produces_expected_control_changes() {
            let mut hub = InputHub::new();
            hub.feed_keyboard(KeyboardEvent::press(key('w')));
            let actions = hub.poll();
            assert_eq!(has_sidestick(&actions), Some((0.0, 1.0)));
            assert!(matches!(
                actions.iter().find(|a| matches!(a, CockpitAction::GearLever(_))),
                None
            ));
            // Release recentres the spring-loaded sidestick.
            hub.feed_keyboard(KeyboardEvent::release(key('w')));
            let actions = hub.poll();
            assert_eq!(has_sidestick(&actions), Some((0.0, 0.0)));
        }

        #[test]
        fn discrete_keys_produce_gear_flaps_camera_pause_and_speedbrake() {
            let mut hub = InputHub::new();
            hub.feed_keyboard(KeyboardEvent::press(key('u')));
            hub.feed_keyboard(KeyboardEvent::press(key('k')));
            hub.feed_keyboard(KeyboardEvent::press(key('v')));
            hub.feed_keyboard(KeyboardEvent::press(key(' ')));
            hub.feed_keyboard(KeyboardEvent::press(key('o')));
            let actions = hub.poll();
            assert!(actions.contains(&CockpitAction::GearLever(GearLeverPosition::Up)));
            assert!(actions.contains(&CockpitAction::FlapHandle(FlapDetent::D1)));
            assert!(actions.contains(&CockpitAction::Camera(CameraId::Captain)));
            assert!(actions.contains(&CockpitAction::SpeedbrakeExtension(0.2)));
            assert!(hub.is_paused());
            // Edges do not repeat while the key is held.
            let actions = hub.poll();
            assert!(!actions.contains(&CockpitAction::GearLever(GearLeverPosition::Up)));
            assert!(!actions.contains(&CockpitAction::Camera(CameraId::FirstOfficer)));
            assert!(hub.is_paused());
        }

        #[test]
        fn mouse_motion_maps_to_roll_and_recentres() {
            let mut hub = InputHub::new();
            hub.feed_mouse(MouseEvent::Move { dx: 1.0, dy: 0.0 });
            let actions = hub.poll();
            let (roll, _) = has_sidestick(&actions).unwrap();
            assert!(roll > 0.0, "mouse right should command right roll, got {}", roll);
            let actions = hub.poll();
            assert_eq!(has_sidestick(&actions), Some((0.0, 0.0)));
        }

        #[test]
        fn joystick_axes_and_buttons_produce_throttle_and_brake() {
            let mut hub = InputHub::new();
            // Joystick axes 4/5 are throttles (unipolar in config); the
            // joystick's first button sits at flat index 4 and is the brake.
            hub.feed_joystick(JoystickEvent::axis(0, 4, 0.75));
            hub.feed_joystick(JoystickEvent::axis(0, 5, 0.25));
            hub.feed_joystick(JoystickEvent::button(0, 0, true));
            let actions = hub.poll();
            assert!((has_throttle(&actions, 0).unwrap() - 0.75).abs() < 1e-9);
            assert!((has_throttle(&actions, 1).unwrap() - 0.25).abs() < 1e-9);
            let brake = actions.iter().find_map(|a| match a {
                CockpitAction::BrakePedals { left, .. } => Some(*left),
                _ => None,
            });
            assert_eq!(brake, Some(1.0));
        }

        #[test]
        fn deadzone_reversal_and_calibration_are_applied_through_config() {
            let mut hub = InputHub::new();
            let mut cfg = hub.config().clone();
            {
                let axis = cfg.axes.iter_mut()
                    .find(|a| a.source == "joystick_axis:0").unwrap();
                axis.min = 0.0;
                axis.center = 0.5;
                axis.max = 1.0;
                axis.deadzone = 0.2;
                axis.reverse = true;
            }
            hub.set_config(cfg).unwrap();
            // Within the dead zone: no pitch.
            hub.feed_joystick(JoystickEvent::axis(0, 0, 0.55));
            let actions = hub.poll();
            assert_eq!(has_sidestick(&actions).unwrap().1, 0.0);
            // Full deflection: calibrated then reversed -> pitch down.
            hub.feed_joystick(JoystickEvent::axis(0, 0, 1.0));
            let actions = hub.poll();
            let pitch = has_sidestick(&actions).unwrap().1;
            assert!(pitch < 0.0, "reversed axis should command negative pitch, got {}", pitch);
            assert!((pitch + 1.0).abs() < 1e-9);
        }

        #[test]
        fn config_json_round_trip_and_file_io() {
            let hub = InputHub::new();
            let json = hub.config_json();
            let restored = InputConfig::from_json_str(&json).unwrap();
            assert_eq!(restored, *hub.config());

            let path = std::env::temp_dir().join(format!(
                "input_hub_config_{}.json", std::process::id()
            ));
            hub.save_config(&path).unwrap();
            let mut other = InputHub::new();
            other.load_config(&path).unwrap();
            assert_eq!(other.config(), hub.config());
            let _ = std::fs::remove_file(&path);
        }

        #[test]
        fn deterministic_replay_of_mixed_event_sequences() {
            let frames: Vec<Vec<Event>> = vec![
                vec![Event::Key(VirtualKey::Char('w'), true)],
                vec![Event::Key(VirtualKey::Char('d'), true), Event::Axis(0, 4, 0.6)],
                vec![Event::Mouse(1.0, -0.5)],
                vec![Event::Key(VirtualKey::Char(' '), true)],
                vec![Event::Key(VirtualKey::Char(' '), false)],
                vec![],
            ];
            let mut a = InputHub::new();
            let mut b = InputHub::new();
            for frame in &frames {
                for event in frame { feed(&mut a, *event); feed(&mut b, *event); }
                let aa = a.poll();
                let bb = b.poll();
                assert_eq!(aa, bb);
                assert_eq!(a.control_state(), b.control_state());
            }
            assert_eq!(a.config(), b.config());
        }

        #[derive(Copy, Clone)]
        enum Event { Key(VirtualKey, bool), Axis(usize, usize, f64), Mouse(f64, f64) }

        fn feed(hub: &mut InputHub, event: Event) {
            match event {
                Event::Key(k, pressed) => hub.feed_keyboard(KeyboardEvent { key: k, pressed }),
                Event::Axis(d, a, v) => hub.feed_joystick(JoystickEvent::axis(d, a, v)),
                Event::Mouse(dx, dy) => hub.feed_mouse(MouseEvent::Move { dx, dy }),
            }
        }

        #[test]
        fn joystick_source_can_be_injected() {
            use crate::joystick::{JoystickEventKind, SimulatedJoystick};
            let mut source = SimulatedJoystick::new();
            source.add_device(0, "Test Stick");
            source.push(JoystickEvent { device: 0, kind: JoystickEventKind::Connected });
            source.push_axis(0, 1, 0.5);
            let mut hub = InputHub::new();
            hub.set_joystick_source(Box::new(source));
            let _ = hub.poll();
            assert!((hub.joysticks().state().axis(0, 1) - 0.5).abs() < 1e-12);
            assert_eq!(hub.connected_gamepads(), vec![(0, "Test Stick".to_string())]);
        }

        #[test]
        fn invalid_config_is_rejected_without_changing_state() {
            let mut hub = InputHub::new();
            let before = hub.config().clone();
            assert!(hub.load_config_str("not json").is_err());
            assert_eq!(hub.config(), &before);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn module_name_is_stable() {
        assert_eq!(module_name(), "input-audio");
        let mut unit = InputAudio::new();
        assert_eq!(Subsystem::name(&unit), "input-audio");
        let env = Environment {
            dt: 1.0 / 120.0,
            time_of_day_s: 0.0,
            sea_level_pressure_pa: 101325.0,
            sea_level_temperature_k: 288.15,
        };
        let mut state = AircraftState::default();
        assert!(unit.update(&mut state, &env).is_ok());
    }

    #[test]
    fn input_audio_queues_click_on_toggle_and_clears_edges() {
        let mut unit = InputAudio::new();
        unit.apply_raw(&[], &[], &['p']);
        assert!(unit.control_state().parking_brake);
        assert_eq!(unit.audio().queue().len(), 1); // click for parking brake toggle
        let env = Environment {
            dt: 1.0 / 60.0,
            time_of_day_s: 0.0,
            sea_level_pressure_pa: 101325.0,
            sea_level_temperature_k: 288.15,
        };
        let mut state = AircraftState::default();
        unit.update(&mut state, &env).unwrap();
        assert!(unit.control_state().parking_brake);
        assert!(unit.audio().queue().is_empty());
        // No further click if nothing changes.
        unit.apply_raw(&[], &[], &[]);
        assert!(unit.audio().queue().is_empty());
    }
}
