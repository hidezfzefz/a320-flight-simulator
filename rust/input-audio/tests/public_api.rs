//! Public-API tests covering the input mapper, calibration, JSON round trip
//! and the audio event pipeline. Run with `cargo test -p input-audio`.

use cockpit::{Cockpit, CockpitAction, CockpitControls};
use input_audio::config::InputConfig;
use input_audio::device_input::InputHub;
use input_audio::joystick::{discover_devices, JoystickEvent, SimulatedJoystick};
use input_audio::keyboard::{KeyboardEvent, VirtualKey};
use input_audio::mouse::MouseEvent;
use input_audio::{
    calibrate_axis, calibrate_throttle, deadzone, exponential, Action, AudioEventQueue, AudioMixer,
    AudioSystem, Binding, ControlState, InputAudio, InputMapper, InputSource, NullAudio, SoundEvent,
};
use sim_types::{AircraftState, Environment, Subsystem};
use std::cell::RefCell;
use std::rc::Rc;

fn env() -> Environment {
    Environment {
        dt: 1.0 / 120.0,
        time_of_day_s: 0.0,
        sea_level_pressure_pa: 101_325.0,
        sea_level_temperature_k: 288.15,
    }
}

#[derive(Clone)]
struct RecordingMixer {
    plays: Rc<RefCell<Vec<SoundEvent>>>,
    stops: Rc<RefCell<Vec<SoundEvent>>>,
}

impl RecordingMixer {
    fn new() -> (
        Self,
        Rc<RefCell<Vec<SoundEvent>>>,
        Rc<RefCell<Vec<SoundEvent>>>,
    ) {
        let plays = Rc::new(RefCell::new(Vec::new()));
        let stops = Rc::new(RefCell::new(Vec::new()));
        (
            Self {
                plays: plays.clone(),
                stops: stops.clone(),
            },
            plays,
            stops,
        )
    }
}

impl AudioMixer for RecordingMixer {
    fn play(&mut self, event: SoundEvent) {
        self.plays.borrow_mut().push(event);
    }
    fn stop(&mut self, event: SoundEvent) {
        self.stops.borrow_mut().push(event);
    }
}

#[test]
fn default_bindings_map_expected_keys() {
    let cases = [
        ('w', "pitch", 1.0),
        ('s', "pitch", -1.0),
        ('a', "roll", -1.0),
        ('d', "roll", 1.0),
        ('q', "rudder", -1.0),
        ('e', "rudder", 1.0),
    ];
    for (key, field, sign) in cases {
        let mut mapper = InputMapper::new();
        let mut control = ControlState::default();
        mapper.apply_raw(&[], &[], &[key], &mut control);
        let value = match field {
            "pitch" => control.pitch,
            "roll" => control.roll,
            _ => control.rudder,
        };
        assert_eq!(
            value, sign,
            "key '{}' should map to {} {}",
            key, sign, field
        );
    }

    // Holding a key keeps the deflection; releasing recentres it (sidestick).
    let mut mapper = InputMapper::new();
    let mut control = ControlState::default();
    mapper.apply_raw(&[], &[], &['w'], &mut control);
    mapper.apply_raw(&[], &[], &['w'], &mut control);
    assert_eq!(control.pitch, 1.0);
    mapper.apply_raw(&[], &[], &[], &mut control);
    assert_eq!(control.pitch, 0.0);
}

#[test]
fn default_bindings_include_expected_discrete_keys() {
    let mut mapper = InputMapper::new();
    let mut control = ControlState::default();
    mapper.apply_raw(&[], &[], &['u'], &mut control);
    assert!(control.gear_up);
    control.clear_edges();
    mapper.apply_raw(&[], &[], &['p'], &mut control);
    assert!(control.parking_brake);
    // Holding the key must not toggle again.
    mapper.apply_raw(&[], &[], &['p'], &mut control);
    assert!(control.parking_brake);
    mapper.apply_raw(&[], &[], &[], &mut control);
    mapper.apply_raw(&[], &[], &['p'], &mut control);
    assert!(!control.parking_brake);
}

#[test]
fn throttle_keys_increase_and_decrease() {
    let mut mapper = InputMapper::new();
    let mut control = ControlState::default();
    for _ in 0..100 {
        mapper.apply_raw(&[], &[], &['t', 'y'], &mut control);
    }
    assert!((control.throttles[0] - 1.0).abs() < 1e-9);
    assert!((control.throttles[1] - 1.0).abs() < 1e-9);
    for _ in 0..50 {
        mapper.apply_raw(&[], &[], &['g', 'h'], &mut control);
    }
    assert!((control.throttles[0] - 0.5).abs() < 1e-9);
    assert!((control.throttles[1] - 0.5).abs() < 1e-9);
}

#[test]
fn deadzone_removes_small_inputs() {
    assert_eq!(deadzone(0.05, 0.1), 0.0);
    assert_eq!(deadzone(-0.05, 0.1), 0.0);
    assert!(deadzone(0.2, 0.1) > 0.0);
    assert!(deadzone(-0.2, 0.1) < 0.0);

    let binding = Binding::new(InputSource::JoystickAxis(0), Action::PitchUp).with_deadzone(0.15);
    assert_eq!(binding.transform(0.10), 0.0);
    assert!(binding.transform(0.50) > 0.0);
}

#[test]
fn exponential_curve_is_monotonic() {
    for curve in [0.0, 0.25, 0.5, 0.75, 1.0] {
        let mut previous = f64::NEG_INFINITY;
        let mut steps = 0;
        let mut x = -1.0;
        while x <= 1.000_000_1 {
            let value = exponential(x, curve);
            assert!(value >= previous, "curve {} not monotonic at {}", curve, x);
            assert!(value >= -1.0 && value <= 1.0);
            previous = value;
            steps += 1;
            x += 0.02;
        }
        assert!(steps > 100);
        assert_eq!(exponential(1.0, curve), 1.0);
        assert_eq!(exponential(-1.0, curve), -1.0);
    }
}

#[test]
fn throttle_axis_calibration() {
    assert_eq!(calibrate_throttle(0.0, 0.0, 1.0, 0.0, 0.0), 0.0);
    assert_eq!(calibrate_throttle(1.0, 0.0, 1.0, 0.0, 0.0), 1.0);
    assert!((calibrate_throttle(0.5, 0.0, 1.0, 0.0, 0.0) - 0.5).abs() < 1e-12);
    assert_eq!(calibrate_throttle(0.05, 0.0, 1.0, 0.1, 0.0), 0.0);
    assert!((calibrate_throttle(1.0, 0.1, 0.9, 0.0, 1.0) - 1.0).abs() < 1e-12);

    let mut previous = -1.0;
    let mut raw = 0.0;
    while raw <= 1.000_000_1 {
        let v = calibrate_throttle(raw, 0.0, 1.0, 0.05, 0.5);
        assert!(v >= previous);
        previous = v;
        raw += 0.01;
    }

    // Symmetric axis calibration with an asymmetric physical range.
    assert_eq!(calibrate_axis(0.0, -1.0, 0.0, 1.0, 0.0, 0.0), 0.0);
    assert!((calibrate_axis(0.5, 0.0, 0.0, 1.0, 0.0, 0.0) - 0.5).abs() < 1e-12);
    assert!(calibrate_axis(0.2, -1.0, 0.0, 1.0, 0.25, 0.0) == 0.0);
}

#[test]
fn null_audio_records_events() {
    let mut null = NullAudio::new();
    null.play(SoundEvent::EngineStart);
    null.play(SoundEvent::Warning);
    null.stop(SoundEvent::Wind);
    assert_eq!(
        null.events(),
        &[SoundEvent::EngineStart, SoundEvent::Warning]
    );
    assert_eq!(null.stopped(), &[SoundEvent::Wind]);
    assert_eq!(
        null.drain_events(),
        vec![SoundEvent::EngineStart, SoundEvent::Warning]
    );
    assert!(null.events().is_empty());
}

#[test]
fn audio_event_queue_drains_into_mixer() {
    let mut queue = AudioEventQueue::new();
    queue.push_many([SoundEvent::Click, SoundEvent::Gear, SoundEvent::Caution]);
    let mut null = NullAudio::new();
    assert_eq!(queue.len(), 3);
    assert_eq!(queue.drain_into(&mut null), 3);
    assert!(queue.is_empty());
    assert_eq!(
        null.events(),
        &[SoundEvent::Click, SoundEvent::Gear, SoundEvent::Caution]
    );
    assert_eq!(queue.drain_into(&mut null), 0);
}

#[test]
fn audio_system_generates_and_stops_continuous_events() {
    let (mixer, plays, stops) = RecordingMixer::new();
    let mut audio = AudioSystem::new(Box::new(mixer));
    let mut state = AircraftState::default();
    state.physics.alpha_rad = 0.4;
    state.physics.eas_m_s = 60.0;
    state.engines[0].running = true;
    state.warnings = 1;
    state.failure_active = true;

    audio.update(&mut state, &env()).unwrap();
    let first = plays.borrow().clone();
    assert!(first.contains(&SoundEvent::Stall));
    assert!(first.contains(&SoundEvent::EngineRunning));
    assert!(first.contains(&SoundEvent::Warning));
    assert!(first.contains(&SoundEvent::Caution));
    assert!(audio.queue().is_empty(), "queue should be drained");

    // Rising conditions must not repeat; falling conditions emit a stop.
    audio.update(&mut state, &env()).unwrap();
    assert_eq!(plays.borrow().len(), first.len());

    state.physics.alpha_rad = 0.0;
    state.engines[0].running = false;
    state.warnings = 0;
    state.failure_active = false;
    audio.update(&mut state, &env()).unwrap();
    let stopped = stops.borrow().clone();
    assert!(stopped.contains(&SoundEvent::Stall));
    assert!(stopped.contains(&SoundEvent::EngineRunning));
}

/// The C1 facade must be callable in the default (audio-free) build and must
/// not produce sound events or touch state when NullAudio is the backend.
#[test]
fn facade_update_audio_from_state_is_a_no_op_with_null_audio() {
    let mut unit = InputAudio::new();
    let mut state = AircraftState::default();
    state.engines[0].running = true;
    state.engines[0].n1 = 0.91;
    state.engines[1].n1 = 0.5;
    state.weather.wind_speed_kt = 70.0;
    state.physics.on_ground = 0;
    let before = state.clone();

    unit.update_audio_from_state(&state);
    unit.update_audio_from_state(&state);

    assert!(unit.audio().queue().is_empty());
    assert_eq!(state, before);
    // The normal event path still works after a state refresh.
    assert!(unit.update(&mut state, &env()).is_ok());
    assert!(unit.audio().queue().is_empty());
}

/// Verifies the facade actually delegates to its mixer rather than hard-coding
/// a no-op. Hardware-free: a custom recorder counts the calls in every build.
#[test]
fn facade_update_audio_from_state_delegates_to_the_active_mixer() {
    struct CountingMixer(Rc<RefCell<(usize, Vec<AircraftState>)>>);

    impl AudioMixer for CountingMixer {
        fn play(&mut self, _: SoundEvent) {}
        fn update_from_state(&self, state: &AircraftState) {
            let mut guard = self.0.borrow_mut();
            guard.0 += 1;
            guard.1.push(*state);
        }
    }

    let calls = Rc::new(RefCell::new((0usize, Vec::new())));
    let mixer = CountingMixer(Rc::clone(&calls));
    let unit = InputAudio::with_mixer(Box::new(mixer));

    let mut state = AircraftState::default();
    state.engines[0].n1 = 0.77;
    unit.update_audio_from_state(&state);
    unit.update_audio_from_state(&state);

    let (count, seen) = calls.borrow().clone();
    assert_eq!(count, 2);
    assert_eq!(seen, vec![state, state]);

    // Wrapping a pre-built AudioSystem keeps the same delegation path.
    let wrapped_calls = Rc::new(RefCell::new(0usize));
    struct WrapMixer(Rc<RefCell<usize>>);
    impl AudioMixer for WrapMixer {
        fn play(&mut self, _: SoundEvent) {}
        fn update_from_state(&self, _: &AircraftState) {
            *self.0.borrow_mut() += 1;
        }
    }
    let wrapped = InputAudio::with_audio_system(AudioSystem::new(Box::new(WrapMixer(
        Rc::clone(&wrapped_calls),
    ))));
    wrapped.update_audio_from_state(&state);
    assert_eq!(*wrapped_calls.borrow(), 1);
}

#[test]
fn json_mapping_round_trip() {
    let mut mapper = InputMapper::new();
    let json = mapper.to_json_str();
    assert!(json.contains("\"schema_version\": 1"));

    let mut restored = InputMapper::from_json_str(&json).unwrap();
    assert_eq!(restored.bindings(), mapper.bindings());

    let mut edited = InputMapper::empty();
    edited.load_from_json_str(&json).unwrap();
    assert_eq!(edited.bindings(), mapper.bindings());

    let mut control_a = ControlState::default();
    let mut control_b = ControlState::default();
    mapper.apply_raw(&[], &[], &['w', 't'], &mut control_a);
    restored.apply_raw(&[], &[], &['w', 't'], &mut control_b);
    assert_eq!(control_a, control_b);
}

#[test]
fn json_mapping_rejects_invalid_documents_without_changes() {
    let mut mapper = InputMapper::new();
    let before = mapper.bindings().to_vec();
    assert!(mapper.load_from_json_str("not json").is_err());
    assert!(mapper
        .load_from_json_str(r#"{"schema_version": 2, "bindings": []}"#)
        .is_err());
    assert!(mapper
        .load_from_json_str(r#"{"schema_version": 1, "bindings": [{"source": "key:w"}]}"#)
        .is_err());
    assert!(mapper
        .load_from_json_str(
            r#"{"schema_version": 1, "bindings": [{"source": "key:w", "action": "nope"}]}"#
        )
        .is_err());
    assert_eq!(mapper.bindings(), before.as_slice());
}

#[test]
fn custom_bindings_and_axes_are_applied() {
    let bindings = vec![
        Binding::new(InputSource::JoystickAxis(0), Action::PitchUp),
        Binding::new(InputSource::Button(0), Action::Brake),
    ];
    let mut mapper = InputMapper::empty();
    mapper.set_bindings(bindings);
    let mut control = ControlState::default();
    // Joystick axis 0 lives at flat index 2.
    mapper.apply_raw(&[0.0, 0.0, 0.6], &[], &[], &mut control);
    assert!((control.pitch - 0.6).abs() < 1e-12);
    mapper.apply_raw(&[0.0, 0.0, 0.6], &[true], &[], &mut control);
    assert_eq!(control.brakes, [1.0, 1.0]);
}

#[test]
fn input_is_deterministic() {
    let frames: Vec<(Vec<f64>, Vec<bool>, Vec<char>)> = vec![
        (vec![], vec![], vec!['w']),
        (vec![], vec![], vec!['w', 'd', 't']),
        (vec![0.0, 0.0, -0.5], vec![true], vec![]),
        (vec![], vec![], vec![]),
        (vec![], vec![], vec!['u', 'p', ' ']),
        (vec![], vec![], vec![]),
        (vec![], vec![], vec!['u', 'p', ' ']),
    ];
    let mut a = InputMapper::new();
    let mut b = InputMapper::new();
    let mut control_a = ControlState::default();
    let mut control_b = ControlState::default();
    for (axes, buttons, keys) in &frames {
        a.apply_raw(axes, buttons, keys, &mut control_a);
        b.apply_raw(axes, buttons, keys, &mut control_b);
        assert_eq!(control_a, control_b);
    }
    assert_eq!(a, b);
    assert_eq!(a.to_json_str(), b.to_json_str());
}

// ---- Real-device layer (public API, hardware-free) ------------------------

#[test]
fn input_hub_actions_flow_into_cockpit_controls() {
    let mut hub = InputHub::new();
    hub.feed_keyboard(KeyboardEvent::press(VirtualKey::Char('w')));
    hub.feed_keyboard(KeyboardEvent::press(VirtualKey::Char('b')));
    let actions = hub.poll();

    // Apply exactly as the application does: CockpitAction -> CockpitControls.
    // No AircraftState field is written by the input layer.
    let mut cockpit = Cockpit::new();
    let mut state = AircraftState::default();
    let mut controls = CockpitControls::default();
    let action_count = actions.len();
    for action in actions {
        cockpit.apply_action(action, &mut state, &mut controls).unwrap();
    }
    assert_eq!(controls.sidestick_pitch, 1.0);
    assert_eq!(controls.brake_pedal_left, 1.0);
    assert_eq!(controls.brake_pedal_right, 1.0);
    // The input layer left physics state untouched.
    assert_eq!(state, AircraftState::default());
    assert_eq!(cockpit.actions_applied(), action_count as u64);
}

#[test]
fn input_hub_mouse_and_joystick_public_events_produce_actions() {
    let mut hub = InputHub::new();
    hub.feed_mouse(MouseEvent::Move { dx: 1.0, dy: 0.0 });
    let actions = hub.poll();
    assert!(actions.iter().any(|a| matches!(
        a,
        CockpitAction::Sidestick { roll, .. } if *roll > 0.0
    )));

    let mut source = SimulatedJoystick::new();
    source.push(JoystickEvent::axis(0, 4, 0.6));
    hub.set_joystick_source(Box::new(source));
    let actions = hub.poll();
    assert!(actions.iter().any(|a| matches!(
        a,
        CockpitAction::ThrottleLever(id, value)
            if id.index() == 0 && (*value - 0.6).abs() < 1e-9
    )));
}

#[test]
fn input_config_public_round_trip_and_validation() {
    let config = InputConfig::default();
    config.validate().unwrap();
    let json = config.to_json_str();
    assert_eq!(InputConfig::from_json_str(&json).unwrap(), config);

    let mut hub = InputHub::new();
    hub.load_config_str(&json).unwrap();
    assert_eq!(hub.config(), &config);
    assert_eq!(hub.config_json(), json);
}

/// Optional hardware probe: run with
/// `cargo test -p input-audio --test public_api -- --ignored --nocapture`.
/// It never asserts because headless CI machines have no gamepad.
#[test]
#[ignore = "requires a real gamepad to be meaningful"]
fn hardware_probe_gilrs_discovery() {
    let devices = discover_devices();
    println!("gilrs gamepads discovered on this host: {:?}", devices);
    let _hub = InputHub::with_gilrs();
}
