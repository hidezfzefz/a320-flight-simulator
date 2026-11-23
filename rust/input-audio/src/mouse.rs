//! winit-based mouse handling, adapted into hardware-agnostic events.
//!
//! Mouse movement is *relative*: the accumulated delta is consumed and
//! recentred once per `InputHub::poll`, which makes the mouse behave like a
//! spring-centred sidestick rather than an absolute pointing device. Button
//! presses keep both held state and press/release edges.

/// A mouse button, independent of winit.
#[derive(Copy, Clone, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum MouseButtonKind {
    Left,
    Right,
    Middle,
    Back,
    Forward,
    Other(u16),
}

impl MouseButtonKind {
    /// Stable flat index used by `button:<n>` bindings.
    pub fn index(self) -> usize {
        match self {
            MouseButtonKind::Left => 0,
            MouseButtonKind::Right => 1,
            MouseButtonKind::Middle => 2,
            MouseButtonKind::Back => 3,
            MouseButtonKind::Forward => 4,
            MouseButtonKind::Other(n) => 5 + n as usize,
        }
    }
}

/// Convert a winit mouse button into the hardware-agnostic form.
pub fn from_winit_mouse_button(button: winit::event::MouseButton) -> MouseButtonKind {
    use winit::event::MouseButton as B;
    match button {
        B::Left => MouseButtonKind::Left,
        B::Right => MouseButtonKind::Right,
        B::Middle => MouseButtonKind::Middle,
        B::Back => MouseButtonKind::Back,
        B::Forward => MouseButtonKind::Forward,
        B::Other(n) => MouseButtonKind::Other(n),
    }
}

/// Convert a winit scroll delta into (x, y) doubles. Lines are kept as raw
/// counts; the caller decides what a " notch means in cockpit units.
pub fn from_winit_scroll(delta: winit::event::MouseScrollDelta) -> (f64, f64) {
    use winit::event::MouseScrollDelta as D;
    match delta {
        D::LineDelta(x, y) => (x as f64, y as f64),
        D::PixelDelta(p) => (p.x, p.y),
    }
}

/// One mouse transition.
#[derive(Copy, Clone, Debug, PartialEq)]
pub enum MouseEvent {
    Button { button: MouseButtonKind, pressed: bool },
    /// Direct relative motion (already in device-independent units).
    Move { dx: f64, dy: f64 },
    /// Absolute cursor position; converted to a delta using the last position.
    Cursor { x: f64, y: f64 },
    Wheel { dx: f64, dy: f64 },
}

impl MouseEvent {
    pub fn press(button: MouseButtonKind) -> Self {
        Self::Button { button, pressed: true }
    }
    pub fn release(button: MouseButtonKind) -> Self {
        Self::Button { button, pressed: false }
    }
}

/// Convert a winit cursor position into a [`MouseEvent::Cursor`].
pub fn from_winit_cursor_position(position: winit::dpi::PhysicalPosition<f64>) -> MouseEvent {
    MouseEvent::Cursor { x: position.x, y: position.y }
}

/// Deterministic mouse state with per-frame relative axes and button edges.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct MouseState {
    buttons: std::collections::BTreeSet<MouseButtonKind>,
    pressed_this_frame: Vec<MouseButtonKind>,
    released_this_frame: Vec<MouseButtonKind>,
    axis_x: f64,
    axis_y: f64,
    wheel_x: f64,
    wheel_y: f64,
    last_cursor: Option<(f64, f64)>,
}

impl MouseState {
    pub fn new() -> Self { Self::default() }

    pub fn apply(&mut self, event: MouseEvent) {
        match event {
            MouseEvent::Button { button, pressed } => {
                if pressed {
                    if self.buttons.insert(button) {
                        self.pressed_this_frame.push(button);
                    }
                } else if self.buttons.remove(&button) {
                    self.released_this_frame.push(button);
                }
            }
            MouseEvent::Move { dx, dy } => {
                if dx.is_finite() { self.axis_x += dx; }
                if dy.is_finite() { self.axis_y += dy; }
            }
            MouseEvent::Cursor { x, y } => {
                if let Some((px, py)) = self.last_cursor {
                    if x.is_finite() && y.is_finite() {
                        self.axis_x += x - px;
                        self.axis_y += y - py;
                    }
                }
                if x.is_finite() && y.is_finite() {
                    self.last_cursor = Some((x, y));
                }
            }
            MouseEvent::Wheel { dx, dy } => {
                if dx.is_finite() { self.wheel_x += dx; }
                if dy.is_finite() { self.wheel_y += dy; }
            }
        }
    }

    pub fn is_held(&self, button: MouseButtonKind) -> bool { self.buttons.contains(&button) }
    pub fn was_pressed(&self, button: MouseButtonKind) -> bool {
        self.pressed_this_frame.contains(&button)
    }
    pub fn was_released(&self, button: MouseButtonKind) -> bool {
        self.released_this_frame.contains(&button)
    }

    /// Held mouse buttons as flat `button:<n>` indices, sorted.
    pub fn held_button_indices(&self) -> Vec<usize> {
        self.buttons.iter().map(|b| b.index()).collect()
    }

    /// Return and clear the accumulated relative motion.
    pub fn take_axes(&mut self) -> (f64, f64) {
        let axes = (self.axis_x, self.axis_y);
        self.axis_x = 0.0;
        self.axis_y = 0.0;
        axes
    }

    /// Return and clear the accumulated scroll delta.
    pub fn take_wheel(&mut self) -> (f64, f64) {
        let wheel = (self.wheel_x, self.wheel_y);
        self.wheel_x = 0.0;
        self.wheel_y = 0.0;
        wheel
    }

    pub fn finish_frame(&mut self) {
        self.pressed_this_frame.clear();
        self.released_this_frame.clear();
        self.axis_x = 0.0;
        self.axis_y = 0.0;
        self.wheel_x = 0.0;
        self.wheel_y = 0.0;
    }

    pub fn clear(&mut self) {
        self.buttons.clear();
        self.last_cursor = None;
        self.finish_frame();
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use winit::event::{ElementState, MouseButton, MouseScrollDelta};

    #[test]
    fn relative_motion_is_accumulated_then_consumed() {
        let mut mouse = MouseState::new();
        mouse.apply(MouseEvent::Move { dx: 0.25, dy: -0.5 });
        mouse.apply(MouseEvent::Move { dx: 0.25, dy: 0.0 });
        assert_eq!(mouse.take_axes(), (0.5, -0.5));
        assert_eq!(mouse.take_axes(), (0.0, 0.0));
    }

    #[test]
    fn cursor_motion_converts_to_delta() {
        let mut mouse = MouseState::new();
        mouse.apply(MouseEvent::Cursor { x: 100.0, y: 100.0 });
        mouse.apply(MouseEvent::Cursor { x: 120.0, y: 90.0 });
        assert_eq!(mouse.take_axes(), (20.0, -10.0));
    }

    #[test]
    fn buttons_track_hold_and_edges() {
        let mut mouse = MouseState::new();
        mouse.apply(MouseEvent::press(MouseButtonKind::Left));
        assert!(mouse.is_held(MouseButtonKind::Left));
        assert!(mouse.was_pressed(MouseButtonKind::Left));
        assert_eq!(mouse.held_button_indices(), vec![0]);
        mouse.finish_frame();
        mouse.apply(MouseEvent::press(MouseButtonKind::Left));
        assert!(!mouse.was_pressed(MouseButtonKind::Left));
        mouse.apply(MouseEvent::release(MouseButtonKind::Left));
        assert!(mouse.was_released(MouseButtonKind::Left));
        assert!(mouse.held_button_indices().is_empty());
    }

    #[test]
    fn winit_conversions_are_stable() {
        assert_eq!(
            from_winit_mouse_button(MouseButton::Right),
            MouseButtonKind::Right
        );
        assert_eq!(from_winit_scroll(MouseScrollDelta::LineDelta(1.0, -2.0)), (1.0, -2.0));
        let pos = winit::dpi::PhysicalPosition::new(5.0, 6.0);
        assert_eq!(from_winit_cursor_position(pos), MouseEvent::Cursor { x: 5.0, y: 6.0 });
        // ElementState is used by the InputHub adapter; assert it maps as expected.
        assert!(ElementState::Pressed.is_pressed());
        assert!(!ElementState::Released.is_pressed());
    }
}
