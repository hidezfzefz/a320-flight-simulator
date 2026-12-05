//! Deterministic proof that OS-shaped input reaches `CockpitAction`.
//!
//! Every test here is hardware-free and window-free: no device is opened and
//! no event loop is run. Real winit `WindowEvent` values are constructed with
//! the dummy ids winit provides for unit tests; keyboard and gamepad input use
//! the exact hardware-agnostic events produced by this crate's winit/gilrs
//! adapters (see the limitation note below). Each sequence is followed by
//! `InputHub::poll_with_dt` and asserted on the resulting `CockpitAction`s.
//!
//! Limitation (winit 0.30.13): `winit::event::KeyEvent` has a `pub(crate)`
//! `platform_specific` field and no public constructor, so a headless test
//! cannot fabricate `WindowEvent::KeyboardInput`. The keyboard tests therefore
//! feed the `KeyboardEvent` values that `from_winit_key_parts` derives from
//! real winit `PhysicalKey`/`Key`/`ElementState` values — the same conversion
//! `from_winit_key_event` performs for a real window event. Likewise, winit
//! 0.30 has no gamepad `WindowEvent`; gamepad tests feed the `JoystickEvent`
//! values produced by the real gilrs axis/button index adapters through the
//! polling source that `poll_with_dt` drains.

use cockpit::{Cockpit, CockpitAction, CockpitControls, GearLeverPosition};
use input_audio::device_input::InputHub;
use input_audio::joystick::{
    gilrs_axis_index, gilrs_button_index, JoystickEvent, SimulatedJoystick,
};
use input_audio::keyboard::{from_winit_key_parts, KeyboardEvent};
use input_audio::mouse::MouseButtonKind;
use input_audio::NOMINAL_DT;
use sim_types::AircraftState;
use winit::dpi::{PhysicalPosition, PhysicalSize};
use winit::event::{
    DeviceId, ElementState, Event, MouseButton, MouseScrollDelta, TouchPhase, WindowEvent,
};
use winit::keyboard::{Key, KeyCode, NamedKey, PhysicalKey};
use winit::window::WindowId;

fn winit_key(code: KeyCode, logical: Key, state: ElementState) -> KeyboardEvent {
    from_winit_key_parts(PhysicalKey::Code(code), &logical, state)
}

fn press(code: KeyCode) -> KeyboardEvent {
    winit_key(code, Key::Character("?".into()), ElementState::Pressed)
}

fn release(code: KeyCode) -> KeyboardEvent {
    winit_key(code, Key::Character("?".into()), ElementState::Released)
}

fn sidestick(actions: &[CockpitAction]) -> Option<(f64, f64)> {
    actions.iter().find_map(|a| match a {
        CockpitAction::Sidestick { roll, pitch } => Some((*roll, *pitch)),
        _ => None,
    })
}

fn throttle(actions: &[CockpitAction], engine: usize) -> Option<f64> {
    actions.iter().find_map(|a| match a {
        CockpitAction::ThrottleLever(id, value) if id.index() == engine => Some(*value),
        _ => None,
    })
}

fn brake_left(actions: &[CockpitAction]) -> Option<f64> {
    actions.iter().find_map(|a| match a {
        CockpitAction::BrakePedals { left, .. } => Some(*left),
        _ => None,
    })
}

fn gear_actions(actions: &[CockpitAction]) -> Vec<GearLeverPosition> {
    actions
        .iter()
        .filter_map(|a| match a {
            CockpitAction::GearLever(position) => Some(*position),
            _ => None,
        })
        .collect()
}

#[test]
fn winit_cursor_window_events_reach_sidestick_actions() {
    let mut hub = InputHub::new();
    let device = DeviceId::dummy();

    // The first cursor position only establishes a reference: no delta yet.
    hub.handle_winit_window_event(&WindowEvent::CursorMoved {
        device_id: device,
        position: PhysicalPosition::new(500.0, 500.0),
    });
    let actions = hub.poll_with_dt(NOMINAL_DT);
    assert_eq!(sidestick(&actions), Some((0.0, 0.0)));

    // Real winit cursor delta: right + up commands right roll and nose-up pitch.
    hub.handle_winit_window_event(&WindowEvent::CursorMoved {
        device_id: device,
        position: PhysicalPosition::new(540.0, 480.0),
    });
    let actions = hub.poll_with_dt(NOMINAL_DT);
    let (roll, pitch) = sidestick(&actions).unwrap();
    assert!(
        roll > 0.0,
        "cursor right should command right roll, got {}",
        roll
    );
    assert!(
        pitch > 0.0,
        "cursor up should command nose-up pitch, got {}",
        pitch
    );

    // Mouse motion is consumed and the spring-centred stick recentres.
    let actions = hub.poll_with_dt(NOMINAL_DT);
    assert_eq!(sidestick(&actions), Some((0.0, 0.0)));
}

#[test]
fn winit_mouse_button_and_top_level_event_adapters_are_wired() {
    let mut hub = InputHub::new();
    let device = DeviceId::dummy();

    hub.handle_winit_window_event(&WindowEvent::MouseInput {
        device_id: device,
        state: ElementState::Pressed,
        button: MouseButton::Left,
    });
    assert!(hub.mouse().is_held(MouseButtonKind::Left));

    // The top-level Event wrapper delegates to the window-event handler.
    let event: Event<()> = Event::WindowEvent {
        window_id: WindowId::dummy(),
        event: WindowEvent::MouseInput {
            device_id: device,
            state: ElementState::Released,
            button: MouseButton::Left,
        },
    };
    hub.handle_winit_event(&event);
    assert!(!hub.mouse().is_held(MouseButtonKind::Left));

    // Non-input window events are ignored, leaving only neutral controls.
    hub.handle_winit_window_event(&WindowEvent::Resized(PhysicalSize::new(800, 600)));
    hub.handle_winit_window_event(&WindowEvent::Focused(false));
    let actions = hub.poll_with_dt(NOMINAL_DT);
    assert_eq!(sidestick(&actions), Some((0.0, 0.0)));
}

#[test]
fn winit_keyboard_identities_reach_sidestick_brake_and_rate_throttle_actions() {
    let mut hub = InputHub::new();
    hub.feed_keyboard(press(KeyCode::KeyW));
    hub.feed_keyboard(press(KeyCode::KeyT));
    hub.feed_keyboard(press(KeyCode::KeyB));

    // 0.5 s at THROTTLE_RATE_PER_S = 0.6 gives 0.3 of throttle travel.
    let actions = hub.poll_with_dt(0.5);
    assert_eq!(sidestick(&actions), Some((0.0, 1.0)));
    let t0 = throttle(&actions, 0).unwrap();
    assert!((t0 - 0.3).abs() < 1e-9, "throttle was {}, expected 0.3", t0);
    assert_eq!(brake_left(&actions), Some(1.0));

    // Releasing recentres the stick and pedals; throttle is a held level.
    hub.feed_keyboard(release(KeyCode::KeyW));
    hub.feed_keyboard(release(KeyCode::KeyT));
    hub.feed_keyboard(release(KeyCode::KeyB));
    let actions = hub.poll_with_dt(0.5);
    assert_eq!(sidestick(&actions), Some((0.0, 0.0)));
    assert_eq!(brake_left(&actions), Some(0.0));
    assert!((throttle(&actions, 0).unwrap() - 0.3).abs() < 1e-9);
}

#[test]
fn present_physical_throttle_axis_overrides_keyboard_throttle() {
    let mut hub = InputHub::new();
    hub.feed_keyboard(press(KeyCode::KeyT));
    let actions = hub.poll_with_dt(0.5);
    assert!((throttle(&actions, 0).unwrap() - 0.3).abs() < 1e-9);

    // Once a joystick reports its throttle axis, the absolute lever owns the
    // engine: holding the keyboard rate key must not move it further.
    hub.set_joystick_source(Box::new(SimulatedJoystick::new()));
    hub.feed_joystick(JoystickEvent::axis(0, 4, 0.7));
    let actions = hub.poll_with_dt(0.5);
    assert!((throttle(&actions, 0).unwrap() - 0.7).abs() < 1e-9);
}

#[test]
fn winit_keyboard_identities_emit_discrete_gear_actions_once_per_edge() {
    let mut hub = InputHub::new();
    hub.feed_keyboard(press(KeyCode::KeyU));
    let actions = hub.poll_with_dt(NOMINAL_DT);
    assert_eq!(gear_actions(&actions), vec![GearLeverPosition::Up]);

    // Holding the physical key must not repeat the one-shot gear command.
    let actions = hub.poll_with_dt(NOMINAL_DT);
    assert!(gear_actions(&actions).is_empty());

    hub.feed_keyboard(release(KeyCode::KeyU));
    let _ = hub.poll_with_dt(NOMINAL_DT);
    hub.feed_keyboard(press(KeyCode::KeyJ));
    let actions = hub.poll_with_dt(NOMINAL_DT);
    assert_eq!(gear_actions(&actions), vec![GearLeverPosition::Down]);

    // The space key uses the named logical key but the same physical path.
    hub.feed_keyboard(winit_key(
        KeyCode::Space,
        Key::Named(NamedKey::Space),
        ElementState::Pressed,
    ));
    let _ = hub.poll_with_dt(NOMINAL_DT);
    assert!(hub.is_paused());
}

#[test]
fn gilrs_identities_reach_throttle_brake_and_gear_actions() {
    // Real gilrs axis/button identities are mapped by this crate's adapters;
    // only synthetic events are queued (no gamepad is opened).
    let mut source = SimulatedJoystick::new();
    source.add_device(0, "synthetic stick");
    source.push(JoystickEvent::axis(
        0,
        gilrs_axis_index(gilrs::Axis::LeftZ),
        0.75,
    ));
    source.push(JoystickEvent::axis(
        0,
        gilrs_axis_index(gilrs::Axis::RightZ),
        0.25,
    ));
    // South -> flat button 4 (brake); East -> flat button 5 (gear up).
    source.push(JoystickEvent::button(
        0,
        gilrs_button_index(gilrs::Button::South),
        true,
    ));
    source.push(JoystickEvent::button(
        0,
        gilrs_button_index(gilrs::Button::East),
        true,
    ));

    let mut hub = InputHub::new();
    hub.set_joystick_source(Box::new(source));
    let actions = hub.poll_with_dt(NOMINAL_DT);
    assert!((throttle(&actions, 0).unwrap() - 0.75).abs() < 1e-9);
    assert!((throttle(&actions, 1).unwrap() - 0.25).abs() < 1e-9);
    assert_eq!(brake_left(&actions), Some(1.0));
    assert_eq!(gear_actions(&actions), vec![GearLeverPosition::Up]);
}

#[test]
fn winit_and_gilrs_actions_flow_into_cockpit_controls_without_writing_state() {
    let mut hub = InputHub::new();
    hub.feed_keyboard(press(KeyCode::KeyW));
    hub.feed_keyboard(press(KeyCode::KeyU));
    hub.feed_keyboard(press(KeyCode::KeyB));

    let mut source = SimulatedJoystick::new();
    source.push(JoystickEvent::axis(
        0,
        gilrs_axis_index(gilrs::Axis::LeftZ),
        0.6,
    ));
    hub.set_joystick_source(Box::new(source));
    let actions = hub.poll_with_dt(NOMINAL_DT);

    // Apply exactly as the application does: CockpitAction -> CockpitControls.
    let mut cockpit = Cockpit::new();
    let mut state = AircraftState::default();
    let mut controls = CockpitControls::default();
    let count = actions.len();
    for action in actions {
        cockpit
            .apply_action(action, &mut state, &mut controls)
            .unwrap();
    }
    assert_eq!(controls.sidestick_pitch, 1.0);
    assert_eq!(controls.brake_pedal_left, 1.0);
    assert_eq!(controls.brake_pedal_right, 1.0);
    assert!((controls.throttle_levers[0] - 0.6).abs() < 1e-9);
    assert_eq!(controls.gear_lever, GearLeverPosition::Up);
    assert_eq!(
        state,
        AircraftState::default(),
        "input must not write physics state"
    );
    assert_eq!(cockpit.actions_applied(), count as u64);
}

#[test]
fn identical_os_shaped_event_replays_produce_identical_actions() {
    let replay = || {
        let mut hub = InputHub::new();
        hub.handle_winit_window_event(&WindowEvent::CursorMoved {
            device_id: DeviceId::dummy(),
            position: PhysicalPosition::new(100.0, 100.0),
        });
        hub.handle_winit_window_event(&WindowEvent::CursorMoved {
            device_id: DeviceId::dummy(),
            position: PhysicalPosition::new(130.0, 90.0),
        });
        hub.handle_winit_window_event(&WindowEvent::MouseWheel {
            device_id: DeviceId::dummy(),
            delta: MouseScrollDelta::LineDelta(0.0, 3.0),
            phase: TouchPhase::Moved,
        });
        hub.feed_keyboard(press(KeyCode::KeyW));
        hub.feed_keyboard(press(KeyCode::KeyU));
        hub.set_joystick_source(Box::new(SimulatedJoystick::new()));
        hub.feed_joystick(JoystickEvent::axis(
            0,
            gilrs_axis_index(gilrs::Axis::LeftZ),
            0.4,
        ));
        let actions = hub.poll_with_dt(NOMINAL_DT);
        (hub, actions)
    };
    let (mut a, actions_a) = replay();
    let (b, actions_b) = replay();
    assert_eq!(actions_a, actions_b);
    assert_eq!(a.control_state(), b.control_state());

    // Mouse wheel is tracked by MouseState but currently maps to no cockpit
    // action; it must not disturb the mouse-driven sidestick. Release the
    // held keys so this poll isolates the pointer's spring recentring.
    a.feed_keyboard(release(KeyCode::KeyW));
    a.feed_keyboard(release(KeyCode::KeyU));
    let actions = a.poll_with_dt(NOMINAL_DT);
    assert_eq!(sidestick(&actions), Some((0.0, 0.0)));
}
