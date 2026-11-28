//! Regression: saved axis calibration must survive a file round trip and must
//! keep producing the same cockpit actions when the events are replayed.
//!
//! This guards the exact bug where calibration was honoured live but lost on
//! reload (or where a reload silently changed dead-zone/reversal/throttle
//! shaping). No audio device or real joystick is needed.

use cockpit::CockpitAction;
use input_audio::calibrate_throttle;
use input_audio::config::InputConfig;
use input_audio::device_input::InputHub;
use input_audio::joystick::JoystickEvent;

fn calibrated_config() -> InputConfig {
    let mut cfg = InputConfig::default();
    let pitch = cfg
        .axes
        .iter_mut()
        .find(|axis| axis.source == "joystick_axis:0")
        .expect("default config must contain the pitch axis");
    pitch.min = 0.1;
    pitch.center = 0.55;
    pitch.max = 0.95;
    pitch.deadzone = 0.12;
    pitch.reverse = true;
    pitch.curve = 0.7;
    pitch.sensitivity = 1.3;

    let throttle = cfg
        .axes
        .iter_mut()
        .find(|axis| axis.source == "joystick_axis:4")
        .expect("default config must contain the throttle axis");
    throttle.min = 0.05;
    // Validation requires min <= center <= max even for unipolar axes; the
    // throttle shaping itself only uses min/max.
    throttle.center = 0.05;
    throttle.max = 0.98;
    throttle.deadzone = 0.02;
    throttle.sensitivity = 1.1;
    throttle.unipolar = true;
    cfg.validate().unwrap();
    cfg
}

fn pitch_of(actions: &[CockpitAction]) -> f64 {
    actions
        .iter()
        .find_map(|action| match action {
            CockpitAction::Sidestick { pitch, .. } => Some(*pitch),
            _ => None,
        })
        .expect("poll must emit a sidestick action")
}

fn throttle_of(actions: &[CockpitAction], engine: usize) -> f64 {
    actions
        .iter()
        .find_map(|action| match action {
            CockpitAction::ThrottleLever(id, value) if id.index() == engine => Some(*value),
            _ => None,
        })
        .expect("poll must emit a throttle action")
}

#[test]
fn calibration_survives_save_load_and_replays_identically() {
    let cfg = calibrated_config();
    let path = std::env::temp_dir().join(format!(
        "a320_calibration_round_trip_{}.json",
        std::process::id()
    ));
    let _ = std::fs::remove_file(&path);
    cfg.save(&path).unwrap();
    let restored = InputConfig::load(&path).unwrap();
    assert_eq!(restored, cfg);
    assert_eq!(restored.to_json_str(), cfg.to_json_str());

    let mut live = InputHub::with_config(cfg);
    let mut reloaded = InputHub::with_config(restored);
    let default = InputHub::new();

    // A raw value at the top of the physical range is reversed by the saved
    // calibration, so the sign must differ from the default layout.
    for hub in [&mut live, &mut reloaded] {
        hub.feed_joystick(JoystickEvent::axis(0, 0, 0.95));
    }
    let live_actions = live.poll();
    let reloaded_actions = reloaded.poll();
    assert_eq!(live_actions, reloaded_actions);
    assert_eq!(live.control_state(), reloaded.control_state());
    assert!(pitch_of(&live_actions) < 0.0, "saved axis must be reversed");

    let mut default_probe = default;
    default_probe.feed_joystick(JoystickEvent::axis(0, 0, 0.95));
    default_probe.feed_joystick(JoystickEvent::axis(0, 4, 0.5));
    let default_actions = default_probe.poll();
    assert!(pitch_of(&default_actions) > 0.0);

    // The unipolar throttle calibration (min/max/sensitivity) must also be
    // preserved: mid travel is not 0.5 any more.
    live.feed_joystick(JoystickEvent::axis(0, 4, 0.5));
    reloaded.feed_joystick(JoystickEvent::axis(0, 4, 0.5));
    let live_actions = live.poll();
    let reloaded_actions = reloaded.poll();
    assert_eq!(live_actions, reloaded_actions);
    let expected = calibrate_throttle(0.5, 0.05, 0.98, 0.02, 0.0) * 1.1;
    assert!((throttle_of(&live_actions, 0) - expected).abs() < 1e-9);
    assert!((throttle_of(&default_actions, 0) - 0.5).abs() < 1e-9);

    // Replay a longer deterministic sequence through both hubs; the
    // dead-zone centre, reversal and curve must stay aligned after reload.
    for raw in [0.0, 0.3, 0.55, 0.6, 0.75, 1.0, 0.55, 0.2] {
        live.feed_joystick(JoystickEvent::axis(0, 0, raw));
        reloaded.feed_joystick(JoystickEvent::axis(0, 0, raw));
        live.feed_joystick(JoystickEvent::axis(0, 4, raw.max(0.0)));
        reloaded.feed_joystick(JoystickEvent::axis(0, 4, raw.max(0.0)));
        assert_eq!(live.poll(), reloaded.poll());
        assert_eq!(live.control_state(), reloaded.control_state());
    }
    let _ = std::fs::remove_file(&path);
}

#[test]
fn invalid_calibration_file_is_rejected_without_changing_the_hub() {
    let mut hub = InputHub::new();
    let before = hub.config().clone();
    let path = std::env::temp_dir().join(format!(
        "a320_calibration_invalid_{}.json",
        std::process::id()
    ));

    // Same schema, but the pitch axis range is inverted (min > center).
    let mut bad = calibrated_config();
    bad.axes
        .iter_mut()
        .find(|axis| axis.source == "joystick_axis:0")
        .unwrap()
        .min = 0.8;
    std::fs::write(&path, bad.to_json_str()).unwrap();
    assert!(hub.load_config(&path).is_err());
    assert_eq!(hub.config(), &before);

    // Truncated JSON must fail atomically too.
    std::fs::write(&path, "{\"schema_version\": 2, \"axes\": [").unwrap();
    assert!(hub.load_config(&path).is_err());
    assert_eq!(hub.config(), &before);
    let _ = std::fs::remove_file(&path);
}
