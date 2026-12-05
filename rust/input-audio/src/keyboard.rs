//! winit-based keyboard handling, adapted into hardware-agnostic events.
//!
//! The heavy lifting is deliberately split in two:
//!
//! * [`VirtualKey`] / [`KeyboardEvent`] / [`KeyboardState`] are plain data with
//!   no OS dependency. Tests feed simulated events here and get deterministic
//!   hold / edge state without a window or a display server.
//! * [`from_winit_key_event`] converts a real `winit::event::KeyEvent` into a
//!   [`KeyboardEvent`]. `InputHub::handle_winit_window_event` uses it; the
//!   conversion is unit-tested directly with constructed `KeyEvent` values.
//!
//! Physical key positions are preferred over logical characters (the usual
//! game convention: WASD stays WASD on AZERTY), with the logical key as a
//! fallback for characters that have no physical KeyCode mapping.

use std::collections::BTreeSet;

/// A layout-independent logical key.
#[derive(Copy, Clone, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum VirtualKey {
    /// A printable character (usually lower-case from a physical key code).
    Char(char),
    Space,
    Tab,
    Enter,
    Escape,
    Backspace,
    Shift,
    Control,
    Alt,
    ArrowUp,
    ArrowDown,
    ArrowLeft,
    ArrowRight,
    Function(u8),
    /// Opaque fallback for keys with no stable binding spelling.
    Unknown(u32),
}

impl VirtualKey {
    /// Character used by the `key:<char>` binding spelling, when one exists.
    pub fn to_binding_char(self) -> Option<char> {
        match self {
            VirtualKey::Char(c) => Some(c.to_ascii_lowercase()),
            VirtualKey::Space => Some(' '),
            VirtualKey::Tab => Some('\t'),
            _ => None,
        }
    }

    fn from_winit_physical(code: winit::keyboard::KeyCode) -> Option<Self> {
        use winit::keyboard::KeyCode as K;
        let key = match code {
            K::KeyA => 'a', K::KeyB => 'b', K::KeyC => 'c', K::KeyD => 'd',
            K::KeyE => 'e', K::KeyF => 'f', K::KeyG => 'g', K::KeyH => 'h',
            K::KeyI => 'i', K::KeyJ => 'j', K::KeyK => 'k', K::KeyL => 'l',
            K::KeyM => 'm', K::KeyN => 'n', K::KeyO => 'o', K::KeyP => 'p',
            K::KeyQ => 'q', K::KeyR => 'r', K::KeyS => 's', K::KeyT => 't',
            K::KeyU => 'u', K::KeyV => 'v', K::KeyW => 'w', K::KeyX => 'x',
            K::KeyY => 'y', K::KeyZ => 'z',
            K::Digit0 => '0', K::Digit1 => '1', K::Digit2 => '2', K::Digit3 => '3',
            K::Digit4 => '4', K::Digit5 => '5', K::Digit6 => '6', K::Digit7 => '7',
            K::Digit8 => '8', K::Digit9 => '9',
            K::Minus => '-', K::Equal => '=', K::BracketLeft => '[',
            K::BracketRight => ']', K::Backslash => '\\', K::Semicolon => ';',
            K::Quote => '\'', K::Comma => ',', K::Period => '.', K::Slash => '/',
            K::Backquote => '`',
            K::Space => return Some(VirtualKey::Space),
            K::Tab => return Some(VirtualKey::Tab),
            K::Enter | K::NumpadEnter => return Some(VirtualKey::Enter),
            K::Escape => return Some(VirtualKey::Escape),
            K::Backspace => return Some(VirtualKey::Backspace),
            K::ShiftLeft | K::ShiftRight => return Some(VirtualKey::Shift),
            K::ControlLeft | K::ControlRight => return Some(VirtualKey::Control),
            K::AltLeft | K::AltRight => return Some(VirtualKey::Alt),
            K::ArrowUp => return Some(VirtualKey::ArrowUp),
            K::ArrowDown => return Some(VirtualKey::ArrowDown),
            K::ArrowLeft => return Some(VirtualKey::ArrowLeft),
            K::ArrowRight => return Some(VirtualKey::ArrowRight),
            K::F1 => return Some(VirtualKey::Function(1)),
            K::F2 => return Some(VirtualKey::Function(2)),
            K::F3 => return Some(VirtualKey::Function(3)),
            K::F4 => return Some(VirtualKey::Function(4)),
            K::F5 => return Some(VirtualKey::Function(5)),
            K::F6 => return Some(VirtualKey::Function(6)),
            K::F7 => return Some(VirtualKey::Function(7)),
            K::F8 => return Some(VirtualKey::Function(8)),
            K::F9 => return Some(VirtualKey::Function(9)),
            K::F10 => return Some(VirtualKey::Function(10)),
            K::F11 => return Some(VirtualKey::Function(11)),
            K::F12 => return Some(VirtualKey::Function(12)),
            _ => return None,
        };
        Some(VirtualKey::Char(key))
    }

    fn from_winit_logical(key: &winit::keyboard::Key) -> Self {
        use winit::keyboard::{Key, NamedKey};
        match key {
            Key::Character(s) => {
                let mut it = s.chars();
                match (it.next(), it.next()) {
                    (Some(c), None) => VirtualKey::Char(c.to_ascii_lowercase()),
                    _ => VirtualKey::Unknown(0),
                }
            }
            Key::Named(NamedKey::Space) => VirtualKey::Space,
            Key::Named(NamedKey::Tab) => VirtualKey::Tab,
            Key::Named(NamedKey::Enter) => VirtualKey::Enter,
            Key::Named(NamedKey::Escape) => VirtualKey::Escape,
            Key::Named(NamedKey::Backspace) => VirtualKey::Backspace,
            Key::Named(NamedKey::Shift) => VirtualKey::Shift,
            Key::Named(NamedKey::Control) => VirtualKey::Control,
            Key::Named(NamedKey::Alt) => VirtualKey::Alt,
            Key::Named(NamedKey::ArrowUp) => VirtualKey::ArrowUp,
            Key::Named(NamedKey::ArrowDown) => VirtualKey::ArrowDown,
            Key::Named(NamedKey::ArrowLeft) => VirtualKey::ArrowLeft,
            Key::Named(NamedKey::ArrowRight) => VirtualKey::ArrowRight,
            _ => VirtualKey::Unknown(0),
        }
    }
}

/// One key transition. `pressed = true` means key-down.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct KeyboardEvent {
    pub key: VirtualKey,
    pub pressed: bool,
}

impl KeyboardEvent {
    pub fn press(key: VirtualKey) -> Self { Self { key, pressed: true } }
    pub fn release(key: VirtualKey) -> Self { Self { key, pressed: false } }
}

/// Convert a real winit key event into the hardware-agnostic form.
pub fn from_winit_key_event(event: &winit::event::KeyEvent) -> KeyboardEvent {
    from_winit_key_parts(event.physical_key, &event.logical_key, event.state)
}

/// Convert the publicly constructible parts of a winit key event.
///
/// `from_winit_key_event` delegates here, so a caller that already has the
/// physical key, logical key and element state (e.g. a headless test feeding
/// real `winit::keyboard::KeyCode` values) gets exactly the same result as a
/// real window event. This exists because winit 0.30 gives `KeyEvent` a
/// `pub(crate)` field and no public constructor: a test cannot fabricate a
/// `WindowEvent::KeyboardInput` without a live window.
pub fn from_winit_key_parts(
    physical_key: winit::keyboard::PhysicalKey,
    logical_key: &winit::keyboard::Key,
    state: winit::event::ElementState,
) -> KeyboardEvent {
    use winit::keyboard::PhysicalKey;
    let key = match physical_key {
        PhysicalKey::Code(code) => VirtualKey::from_winit_physical(code)
            .unwrap_or_else(|| VirtualKey::from_winit_logical(logical_key)),
        PhysicalKey::Unidentified(_) => VirtualKey::from_winit_logical(logical_key),
    };
    KeyboardEvent {
        key,
        pressed: state.is_pressed(),
    }
}

/// Deterministic keyboard state: currently held keys plus per-frame edges.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct KeyboardState {
    held: BTreeSet<VirtualKey>,
    pressed_this_frame: Vec<VirtualKey>,
    released_this_frame: Vec<VirtualKey>,
}

impl KeyboardState {
    pub fn new() -> Self { Self::default() }

    /// Feed one keyboard transition.
    pub fn apply(&mut self, event: KeyboardEvent) {
        if event.pressed {
            if self.held.insert(event.key) {
                self.pressed_this_frame.push(event.key);
            }
        } else if self.held.remove(&event.key) {
            self.released_this_frame.push(event.key);
        }
    }

    pub fn is_held(&self, key: VirtualKey) -> bool { self.held.contains(&key) }
    pub fn was_pressed(&self, key: VirtualKey) -> bool {
        self.pressed_this_frame.contains(&key)
    }
    pub fn was_released(&self, key: VirtualKey) -> bool {
        self.released_this_frame.contains(&key)
    }

    /// Held keys as sorted, de-duplicated binding characters.
    pub fn held_chars(&self) -> Vec<char> {
        self.held.iter().filter_map(|k| k.to_binding_char()).collect()
    }

    pub fn pressed_chars(&self) -> Vec<char> {
        self.pressed_this_frame
            .iter()
            .filter_map(|k| k.to_binding_char())
            .collect()
    }

    /// Clear edges after a poll; held state persists.
    pub fn finish_frame(&mut self) {
        self.pressed_this_frame.clear();
        self.released_this_frame.clear();
    }

    /// Forget everything (e.g. on window focus loss).
    pub fn clear(&mut self) {
        self.held.clear();
        self.finish_frame();
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use winit::event::ElementState;
    use winit::keyboard::{Key, KeyCode, NamedKey, PhysicalKey};

    #[test]
    fn keyboard_state_tracks_hold_and_edges() {
        let mut state = KeyboardState::new();
        state.apply(KeyboardEvent::press(VirtualKey::Char('w')));
        assert!(state.is_held(VirtualKey::Char('w')));
        assert!(state.was_pressed(VirtualKey::Char('w')));
        assert_eq!(state.held_chars(), vec!['w']);
        state.finish_frame();
        assert!(!state.was_pressed(VirtualKey::Char('w')));
        assert!(state.is_held(VirtualKey::Char('w')));
        // Repeated press does not produce a second edge.
        state.apply(KeyboardEvent::press(VirtualKey::Char('w')));
        assert!(!state.was_pressed(VirtualKey::Char('w')));
        state.apply(KeyboardEvent::release(VirtualKey::Char('w')));
        assert!(!state.is_held(VirtualKey::Char('w')));
        assert!(state.was_released(VirtualKey::Char('w')));
        assert!(state.held_chars().is_empty());
    }

    #[test]
    fn winit_physical_key_mapping_is_layout_independent() {
        // `from_winit_key_event` prefers the physical key so WASD stays WASD on
        // AZERTY; the conversion itself is what we exercise here (winit does
        // not expose a public KeyEvent constructor for direct test injection).
        assert_eq!(
            VirtualKey::from_winit_physical(winit::keyboard::KeyCode::KeyW),
            Some(VirtualKey::Char('w'))
        );
        assert_eq!(
            VirtualKey::from_winit_physical(winit::keyboard::KeyCode::Space),
            Some(VirtualKey::Space)
        );
        assert_eq!(
            VirtualKey::from_winit_physical(winit::keyboard::KeyCode::F5),
            Some(VirtualKey::Function(5))
        );
        assert!(ElementState::Pressed.is_pressed());
        assert!(!ElementState::Released.is_pressed());
    }

    #[test]
    fn winit_key_parts_produce_the_binding_events_used_by_the_hub() {
        // Real winit key identities -> the exact KeyboardEvent the hub consumes.
        let press = |code| {
            from_winit_key_parts(
                PhysicalKey::Code(code),
                &Key::Character("ignored".into()),
                ElementState::Pressed,
            )
        };
        assert_eq!(press(KeyCode::KeyW), KeyboardEvent::press(VirtualKey::Char('w')));
        assert_eq!(press(KeyCode::KeyD), KeyboardEvent::press(VirtualKey::Char('d')));
        assert_eq!(press(KeyCode::KeyB), KeyboardEvent::press(VirtualKey::Char('b')));
        assert_eq!(press(KeyCode::KeyU), KeyboardEvent::press(VirtualKey::Char('u')));
        assert_eq!(press(KeyCode::KeyJ), KeyboardEvent::press(VirtualKey::Char('j')));
        assert_eq!(
            from_winit_key_parts(
                PhysicalKey::Code(KeyCode::Space),
                &Key::Named(NamedKey::Space),
                ElementState::Released,
            ),
            KeyboardEvent::release(VirtualKey::Space)
        );
        // Unknown physical code falls back to the logical key.
        assert_eq!(
            from_winit_key_parts(
                PhysicalKey::Code(KeyCode::F24),
                &Key::Character("Z".into()),
                ElementState::Pressed,
            ),
            KeyboardEvent::press(VirtualKey::Char('z'))
        );
    }

    #[test]
    fn winit_logical_fallback_handles_space_and_characters() {
        assert_eq!(
            VirtualKey::from_winit_logical(&Key::Named(NamedKey::Space)),
            VirtualKey::Space
        );
        assert_eq!(
            VirtualKey::from_winit_logical(&Key::Character("Z".into())),
            VirtualKey::Char('z')
        );
        assert_eq!(VirtualKey::Space.to_binding_char(), Some(' '));
        assert_eq!(VirtualKey::Char('W').to_binding_char(), Some('w'));
        assert_eq!(VirtualKey::ArrowUp.to_binding_char(), None);
    }
}
