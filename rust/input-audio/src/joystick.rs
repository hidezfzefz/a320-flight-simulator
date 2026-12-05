//! Joystick / gamepad discovery and polling.
//!
//! Real devices are read through [`GilrsJoystick`], which implements the
//! small portable [`JoystickPoll`] trait. Tests and headless runs use
//! [`SimulatedJoystick`] instead, so no gamepad (and no udev access) is needed.
//! Both produce the same [`JoystickEvent`] values, which are accumulated in
//! [`JoystickState`] — flat per-device axis and button state consumed by
//! `InputHub` each poll.

use sim_types::SimError;
use std::collections::{BTreeMap, VecDeque};

/// One gamepad event in device-independent form.
#[derive(Copy, Clone, Debug, PartialEq)]
pub enum JoystickEventKind {
    Axis { axis: usize, value: f64 },
    Button { button: usize, pressed: bool },
    Connected,
    Disconnected,
}

#[derive(Copy, Clone, Debug, PartialEq)]
pub struct JoystickEvent {
    /// Stable index of the device (gilrs `GamepadId` as `usize`).
    pub device: usize,
    pub kind: JoystickEventKind,
}

impl JoystickEvent {
    pub fn axis(device: usize, axis: usize, value: f64) -> Self {
        Self { device, kind: JoystickEventKind::Axis { axis, value } }
    }
    pub fn button(device: usize, button: usize, pressed: bool) -> Self {
        Self { device, kind: JoystickEventKind::Button { button, pressed } }
    }
}

/// Portable polling trait — the fallback interface if `gilrs` is unavailable
/// on a target platform. Any backend can be injected into a `JoystickManager`.
pub trait JoystickPoll {
    /// Drain pending events since the last call. Must never block.
    fn poll(&mut self) -> Vec<JoystickEvent>;
    /// Currently connected devices as `(index, name)` pairs.
    fn device_names(&self) -> Vec<(usize, String)>;
}

/// A deterministic, queue-backed source for tests and scripted replay.
#[derive(Clone, Debug, Default)]
pub struct SimulatedJoystick {
    queue: VecDeque<JoystickEvent>,
    names: Vec<(usize, String)>,
}

impl SimulatedJoystick {
    pub fn new() -> Self { Self::default() }
    pub fn push(&mut self, event: JoystickEvent) { self.queue.push_back(event); }
    pub fn push_axis(&mut self, device: usize, axis: usize, value: f64) {
        self.push(JoystickEvent::axis(device, axis, value));
    }
    pub fn push_button(&mut self, device: usize, button: usize, pressed: bool) {
        self.push(JoystickEvent::button(device, button, pressed));
    }
    pub fn set_names(&mut self, names: Vec<(usize, String)>) { self.names = names; }
    pub fn add_device(&mut self, device: usize, name: impl Into<String>) {
        self.names.push((device, name.into()));
    }
}

impl JoystickPoll for SimulatedJoystick {
    fn poll(&mut self) -> Vec<JoystickEvent> { self.queue.drain(..).collect() }
    fn device_names(&self) -> Vec<(usize, String)> { self.names.clone() }
}

/// Map gilrs axis identities to flat axis indices.
pub fn gilrs_axis_index(axis: gilrs::Axis) -> usize {
    use gilrs::Axis as A;
    match axis {
        A::LeftStickX => 0,
        A::LeftStickY => 1,
        A::RightStickX => 2,
        A::RightStickY => 3,
        A::LeftZ => 4,
        A::RightZ => 5,
        A::DPadX => 6,
        A::DPadY => 7,
        A::Unknown => 8,
    }
}

/// Map gilrs buttons to flat button indices.
pub fn gilrs_button_index(button: gilrs::Button) -> usize {
    use gilrs::Button as B;
    match button {
        B::South => 0,
        B::East => 1,
        B::North => 2,
        B::West => 3,
        B::LeftTrigger => 4,
        B::LeftTrigger2 => 5,
        B::RightTrigger => 6,
        B::RightTrigger2 => 7,
        B::Select => 8,
        B::Start => 9,
        B::Mode => 10,
        B::LeftThumb => 11,
        B::RightThumb => 12,
        B::DPadUp => 13,
        B::DPadDown => 14,
        B::DPadLeft => 15,
        B::DPadRight => 16,
        B::C => 17,
        B::Z => 18,
        B::Unknown => 19,
    }
}

/// Convert one gilrs event into the portable form. `None` for events that
/// carry no control data (force-feedback completion, dropped events, ...).
pub fn from_gilrs_event(event: &gilrs::Event) -> Option<JoystickEvent> {
    use gilrs::EventType as E;
    let device = usize::from(event.id);
    let kind = match event.event {
        E::AxisChanged(axis, value, _) => JoystickEventKind::Axis {
            axis: gilrs_axis_index(axis),
            value: value as f64,
        },
        E::ButtonPressed(button, _) => JoystickEventKind::Button {
            button: gilrs_button_index(button),
            pressed: true,
        },
        E::ButtonReleased(button, _) => JoystickEventKind::Button {
            button: gilrs_button_index(button),
            pressed: false,
        },
        E::ButtonChanged(button, value, _) => JoystickEventKind::Button {
            button: gilrs_button_index(button),
            pressed: value >= 0.5,
        },
        E::Connected => JoystickEventKind::Connected,
        E::Disconnected => JoystickEventKind::Disconnected,
        _ => return None,
    };
    Some(JoystickEvent { device, kind })
}

/// Real gamepad source backed by gilrs.
pub struct GilrsJoystick {
    gilrs: gilrs::Gilrs,
    names: Vec<(usize, String)>,
}

impl std::fmt::Debug for GilrsJoystick {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("GilrsJoystick").field("names", &self.names).finish()
    }
}

impl GilrsJoystick {
    /// Open the OS gamepad subsystem. Fails cleanly when no backend/udev is
    /// available; callers may keep using a simulated source instead.
    pub fn new() -> Result<Self, SimError> {
        let gilrs = gilrs::Gilrs::new()
            .map_err(|_| SimError::DependencyUnavailable("gilrs"))?;
        let mut this = Self { gilrs, names: Vec::new() };
        this.refresh_names();
        Ok(this)
    }

    fn refresh_names(&mut self) {
        self.names = self
            .gilrs
            .gamepads()
            .map(|(id, pad)| (usize::from(id), pad.name().to_string()))
            .collect();
    }
}

impl JoystickPoll for GilrsJoystick {
    fn poll(&mut self) -> Vec<JoystickEvent> {
        self.refresh_names();
        let mut out = Vec::new();
        while let Some(ev) = self.gilrs.next_event() {
            if let Some(event) = from_gilrs_event(&ev) {
                out.push(event);
            }
        }
        out
    }

    fn device_names(&self) -> Vec<(usize, String)> { self.names.clone() }
}

/// Accumulated state of all gamepads.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct JoystickState {
    axes: BTreeMap<usize, Vec<f64>>,
    buttons: BTreeMap<usize, Vec<bool>>,
    names: BTreeMap<usize, String>,
}

impl JoystickState {
    pub fn new() -> Self { Self::default() }

    pub fn apply(&mut self, event: JoystickEvent) {
        match event.kind {
            JoystickEventKind::Axis { axis, value } => {
                let axes = self.axes.entry(event.device).or_default();
                if axes.len() <= axis { axes.resize(axis + 1, 0.0); }
                if value.is_finite() { axes[axis] = value.clamp(-1.0, 1.0); }
            }
            JoystickEventKind::Button { button, pressed } => {
                let buttons = self.buttons.entry(event.device).or_default();
                if buttons.len() <= button { buttons.resize(button + 1, false); }
                buttons[button] = pressed;
            }
            JoystickEventKind::Connected => {
                self.names.entry(event.device).or_insert_with(|| format!("gamepad:{}", event.device));
            }
            JoystickEventKind::Disconnected => {
                self.axes.remove(&event.device);
                self.buttons.remove(&event.device);
                self.names.remove(&event.device);
            }
        }
    }

    pub fn axis(&self, device: usize, axis: usize) -> f64 {
        self.axes.get(&device).and_then(|a| a.get(axis)).copied().unwrap_or(0.0)
    }
    /// True when the device has reported this axis at least once.
    pub fn has_axis(&self, device: usize, axis: usize) -> bool {
        self.axes.get(&device).map_or(false, |a| axis < a.len())
    }
    pub fn button(&self, device: usize, button: usize) -> bool {
        self.buttons.get(&device).and_then(|b| b.get(button)).copied().unwrap_or(false)
    }
    pub fn set_name(&mut self, device: usize, name: impl Into<String>) {
        self.names.insert(device, name.into());
    }
    pub fn name(&self, device: usize) -> Option<&str> {
        self.names.get(&device).map(|s| s.as_str())
    }
    pub fn device_ids(&self) -> Vec<usize> {
        let mut ids: Vec<usize> = self.axes.keys().chain(self.buttons.keys()).copied().collect();
        ids.sort_unstable();
        ids.dedup();
        ids
    }
    pub fn clear(&mut self) {
        self.axes.clear();
        self.buttons.clear();
        self.names.clear();
    }
}

/// Owns the joystick state and an optional polling backend.
pub struct JoystickManager {
    state: JoystickState,
    source: Option<Box<dyn JoystickPoll>>,
}

impl std::fmt::Debug for JoystickManager {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("JoystickManager")
            .field("state", &self.state)
            .field("has_source", &self.source.is_some())
            .finish()
    }
}

impl Default for JoystickManager {
    fn default() -> Self { Self::new() }
}

impl JoystickManager {
    pub fn new() -> Self { Self { state: JoystickState::new(), source: None } }

    pub fn with_source(source: Box<dyn JoystickPoll>) -> Self {
        Self { state: JoystickState::new(), source: Some(source) }
    }

    /// Attach a real gilrs backend, replacing any previous source.
    pub fn with_gilrs() -> Result<Self, SimError> {
        Ok(Self::with_source(Box::new(GilrsJoystick::new()?)))
    }

    pub fn set_source(&mut self, source: Box<dyn JoystickPoll>) { self.source = Some(source); }
    pub fn source(&self) -> Option<&dyn JoystickPoll> {
        self.source.as_deref()
    }
    /// Replace the polling backend entirely when mutable access is needed.
    pub fn take_source(&mut self) -> Option<Box<dyn JoystickPoll>> {
        self.source.take()
    }
    pub fn state(&self) -> &JoystickState { &self.state }
    pub fn state_mut(&mut self) -> &mut JoystickState { &mut self.state }

    /// Inject one event directly (used by tests even with no backend).
    pub fn feed(&mut self, event: JoystickEvent) { self.state.apply(event); }

    /// Poll the backend, if any, and apply its events to the state.
    pub fn poll(&mut self) {
        if let Some(source) = self.source.as_mut() {
            for event in source.poll() {
                self.state.apply(event);
            }
            for (id, name) in self.source.as_ref().map(|s| s.device_names()).unwrap_or_default() {
                self.state.set_name(id, name);
            }
        }
    }

    pub fn device_names(&self) -> Vec<(usize, String)> {
        let mut names: Vec<(usize, String)> = self.state.device_ids().into_iter()
            .map(|id| (id, self.state.name(id).unwrap_or("gamepad").to_string()))
            .collect();
        if let Some(source) = &self.source {
            for (id, name) in source.device_names() {
                if let Some(entry) = names.iter_mut().find(|(i, _)| *i == id) {
                    entry.1 = name;
                } else {
                    names.push((id, name));
                }
            }
        }
        names.sort_by_key(|(id, _)| *id);
        names
    }
}

/// Best-effort device discovery that does not require keeping a gilrs context
/// alive. Returns an empty list when no gamepad subsystem is available.
pub fn discover_devices() -> Vec<(usize, String)> {
    match GilrsJoystick::new() {
        Ok(joystick) => joystick.device_names(),
        Err(_) => Vec::new(),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn simulated_joystick_events_update_state() {
        let mut manager = JoystickManager::new();
        manager.feed(JoystickEvent::axis(0, 1, -0.75));
        manager.feed(JoystickEvent::button(1, 0, true));
        manager.feed(JoystickEvent { device: 0, kind: JoystickEventKind::Connected });
        assert!((manager.state().axis(0, 1) + 0.75).abs() < 1e-12);
        assert!(manager.state().button(1, 0));
        // Device 1 has state but no name yet; the fallback spelling is shown.
        assert_eq!(
            manager.device_names(),
            vec![(0, "gamepad:0".to_string()), (1, "gamepad".to_string())]
        );
    }

    #[test]
    fn simulated_source_is_drained_on_poll() {
        let mut source = SimulatedJoystick::new();
        source.add_device(0, "Test Stick");
        source.push_axis(0, 0, 0.5);
        let mut manager = JoystickManager::with_source(Box::new(source));
        assert_eq!(manager.state().axis(0, 0), 0.0);
        manager.poll();
        assert!((manager.state().axis(0, 0) - 0.5).abs() < 1e-12);
        manager.poll();
        assert!((manager.state().axis(0, 0) - 0.5).abs() < 1e-12); // state persists
    }

    #[test]
    fn gilrs_axis_and_button_mapping_is_stable() {
        assert_eq!(gilrs_axis_index(gilrs::Axis::LeftStickX), 0);
        assert_eq!(gilrs_axis_index(gilrs::Axis::RightStickY), 3);
        assert_eq!(gilrs_button_index(gilrs::Button::South), 0);
        assert_eq!(gilrs_button_index(gilrs::Button::Start), 9);
    }
}
