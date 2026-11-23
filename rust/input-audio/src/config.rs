//! Saved, portable input configuration.
//!
//! This module is the *data* side of real-device input: sensitivity, dead
//! zones, reversed axes, per-axis calibration, several devices at once and the
//! source → action bindings that feed the deterministic [`InputMapper`](crate::InputMapper).
//!
//! It is deliberately a plain, `serde`-derived data model with no OS types in
//! it, so a configuration saved on one machine can be loaded on another. The
//! JSON is schema-versioned and every numeric field is validated on load.
//!
//! Hardware (winit / gilrs) is adapted into the event types in
//! [`keyboard`](crate::keyboard), [`mouse`](crate::mouse) and
//! [`joystick`](crate::joystick); none of those types appear here.

use crate::input::{Action as MapperAction, InputSource};
use sim_types::SimError;
use std::path::Path;

/// Current schema version. Version 1 is the legacy `InputMapper` mapping
/// document; version 2 adds devices, axes, sensitivity and reversal.
pub const INPUT_CONFIG_SCHEMA_VERSION: u32 = 2;

fn one() -> f64 { 1.0 }
fn neg_one() -> f64 { -1.0 }
fn one_u32() -> u32 { INPUT_CONFIG_SCHEMA_VERSION }
fn enabled() -> bool { true }

/// The kind of physical device a [`DeviceConfig`] describes.
#[derive(Copy, Clone, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum DeviceKind {
    Keyboard,
    Mouse,
    Joystick,
}

impl DeviceKind {
    pub fn as_str(self) -> &'static str {
        match self {
            DeviceKind::Keyboard => "keyboard",
            DeviceKind::Mouse => "mouse",
            DeviceKind::Joystick => "joystick",
        }
    }
}

/// A device participating in the flattened input space.
///
/// `axis_count` / `button_count` describe how many flat axes and buttons the
/// device occupies. Offsets are derived deterministically from the order of
/// devices (see [`InputConfig::layout`]), never from wall-clock or enumeration
/// order, so replaying a saved config is stable.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct DeviceConfig {
    /// Stable identifier. Real gilrs gamepads use `gamepad:<n>:<name>`;
    /// synthetic devices use `sim:<name>`.
    pub id: String,
    pub kind: DeviceKind,
    #[serde(default = "enabled")]
    pub enabled: bool,
    #[serde(default)]
    pub axis_count: usize,
    #[serde(default)]
    pub button_count: usize,
}

impl DeviceConfig {
    pub fn new(id: impl Into<String>, kind: DeviceKind, axes: usize, buttons: usize) -> Self {
        Self {
            id: id.into(),
            kind,
            enabled: true,
            axis_count: axes,
            button_count: buttons,
        }
    }
}

/// Shaping applied to one raw axis *before* it reaches the `InputMapper`.
///
/// The order is: calibration (min/center/max → [-1,1]) → deadzone → reverse →
/// sensitivity. `min`/`center`/`max` use the same asymmetric-range semantics
/// as [`crate::calibrate_axis`]; for a unipolar throttle set `min: 0`,
/// `center: 0`, `max: 1`.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct AxisConfig {
    /// Flat source spelling, e.g. `mouse_axis:0` or `joystick_axis:3`.
    pub source: String,
    #[serde(default)]
    pub deadzone: f64,
    /// Flip the sign of the calibrated axis.
    #[serde(default)]
    pub reverse: bool,
    /// Multiplicative gain applied last.
    #[serde(default = "one")]
    pub sensitivity: f64,
    #[serde(default = "neg_one")]
    pub min: f64,
    #[serde(default)]
    pub center: f64,
    #[serde(default = "one")]
    pub max: f64,
    /// 0 = linear, 1 = cubic response curve.
    #[serde(default)]
    pub curve: f64,
    /// Treat as a unipolar `[0,1]` axis (throttle) rather than bipolar.
    #[serde(default)]
    pub unipolar: bool,
}

impl AxisConfig {
    pub fn new(source: impl Into<String>) -> Self {
        Self {
            source: source.into(),
            deadzone: 0.0,
            reverse: false,
            sensitivity: 1.0,
            min: -1.0,
            center: 0.0,
            max: 1.0,
            curve: 0.0,
            unipolar: false,
        }
    }

    /// Apply calibration → deadzone → reversal → sensitivity to a raw value.
    /// Non-finite or malformed ranges yield 0.0 (never a NaN/infinity).
    pub fn shape(&self, raw: f64) -> f64 {
        let mut v = if self.unipolar {
            crate::calibrate_throttle(raw, self.min, self.max, self.deadzone, self.curve)
        } else {
            crate::calibrate_axis(
                raw,
                self.min,
                self.center,
                self.max,
                self.deadzone,
                self.curve,
            )
        };
        if self.reverse {
            v = -v;
        }
        let s = if self.sensitivity.is_finite() {
            self.sensitivity
        } else {
            1.0
        };
        v * s
    }
}

/// One source → action line in the saved layout.
///
/// `action` is a [`DeviceAction`] spelling; actions shared with the legacy
/// mapper are converted to `InputMapper` bindings, while the extras
/// (speedbrakes, camera, pause, absolute throttles) are handled by `InputHub`.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct BindingConfig {
    pub source: String,
    pub action: String,
    #[serde(default = "one")]
    pub scale: f64,
    #[serde(default)]
    pub invert: bool,
    #[serde(default)]
    pub deadzone: f64,
}

impl BindingConfig {
    pub fn new(source: impl Into<String>, action: DeviceAction) -> Self {
        Self {
            source: source.into(),
            action: action.as_str().to_string(),
            scale: 1.0,
            invert: false,
            deadzone: 0.0,
        }
    }
}

/// Superset of `input::Action` used by the device layer.
///
/// The first block maps one-to-one onto [`crate::Action`] and is fed through
/// the existing `InputMapper`. The `Axis`/`Speedbrake`/`Camera`/`Pause` variants
/// are cockpit-level intents that have no legacy mapper equivalent and are
/// produced directly as `CockpitAction`s (or exposed on the `ControlState`).
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum DeviceAction {
    PitchUp,
    PitchDown,
    RollLeft,
    RollRight,
    RudderLeft,
    RudderRight,
    Throttle1Up,
    Throttle1Down,
    Throttle2Up,
    Throttle2Down,
    Throttle1Axis,
    Throttle2Axis,
    Brake,
    ParkingBrake,
    GearUp,
    GearDown,
    FlapsUp,
    FlapsDown,
    SpeedbrakeUp,
    SpeedbrakeDown,
    CameraNext,
    CameraPrev,
    ApToggle,
    Pause,
    EngineStart,
    EngineStop,
    Reset,
}

impl DeviceAction {
    pub const ALL: &'static [DeviceAction] = &[
        DeviceAction::PitchUp,
        DeviceAction::PitchDown,
        DeviceAction::RollLeft,
        DeviceAction::RollRight,
        DeviceAction::RudderLeft,
        DeviceAction::RudderRight,
        DeviceAction::Throttle1Up,
        DeviceAction::Throttle1Down,
        DeviceAction::Throttle2Up,
        DeviceAction::Throttle2Down,
        DeviceAction::Throttle1Axis,
        DeviceAction::Throttle2Axis,
        DeviceAction::Brake,
        DeviceAction::ParkingBrake,
        DeviceAction::GearUp,
        DeviceAction::GearDown,
        DeviceAction::FlapsUp,
        DeviceAction::FlapsDown,
        DeviceAction::SpeedbrakeUp,
        DeviceAction::SpeedbrakeDown,
        DeviceAction::CameraNext,
        DeviceAction::CameraPrev,
        DeviceAction::ApToggle,
        DeviceAction::Pause,
        DeviceAction::EngineStart,
        DeviceAction::EngineStop,
        DeviceAction::Reset,
    ];

    pub fn as_str(self) -> &'static str {
        match self {
            DeviceAction::PitchUp => "pitch_up",
            DeviceAction::PitchDown => "pitch_down",
            DeviceAction::RollLeft => "roll_left",
            DeviceAction::RollRight => "roll_right",
            DeviceAction::RudderLeft => "rudder_left",
            DeviceAction::RudderRight => "rudder_right",
            DeviceAction::Throttle1Up => "throttle_1_up",
            DeviceAction::Throttle1Down => "throttle_1_down",
            DeviceAction::Throttle2Up => "throttle_2_up",
            DeviceAction::Throttle2Down => "throttle_2_down",
            DeviceAction::Throttle1Axis => "throttle_1_axis",
            DeviceAction::Throttle2Axis => "throttle_2_axis",
            DeviceAction::Brake => "brake",
            DeviceAction::ParkingBrake => "parking_brake",
            DeviceAction::GearUp => "gear_up",
            DeviceAction::GearDown => "gear_down",
            DeviceAction::FlapsUp => "flaps_up",
            DeviceAction::FlapsDown => "flaps_down",
            DeviceAction::SpeedbrakeUp => "speedbrake_up",
            DeviceAction::SpeedbrakeDown => "speedbrake_down",
            DeviceAction::CameraNext => "camera_next",
            DeviceAction::CameraPrev => "camera_prev",
            DeviceAction::ApToggle => "ap_toggle",
            DeviceAction::Pause => "pause",
            DeviceAction::EngineStart => "engine_start",
            DeviceAction::EngineStop => "engine_stop",
            DeviceAction::Reset => "reset",
        }
    }

    pub fn from_str(value: &str) -> Option<Self> {
        let key = value.trim();
        Self::ALL.iter().copied().find(|a| a.as_str() == key)
    }

    /// The subset understood by the legacy `InputMapper`.
    pub fn to_mapper_action(self) -> Option<MapperAction> {
        Some(match self {
            DeviceAction::PitchUp => MapperAction::PitchUp,
            DeviceAction::PitchDown => MapperAction::PitchDown,
            DeviceAction::RollLeft => MapperAction::RollLeft,
            DeviceAction::RollRight => MapperAction::RollRight,
            DeviceAction::RudderLeft => MapperAction::RudderLeft,
            DeviceAction::RudderRight => MapperAction::RudderRight,
            DeviceAction::Throttle1Up => MapperAction::Throttle1Up,
            DeviceAction::Throttle1Down => MapperAction::Throttle1Down,
            DeviceAction::Throttle2Up => MapperAction::Throttle2Up,
            DeviceAction::Throttle2Down => MapperAction::Throttle2Down,
            DeviceAction::Brake => MapperAction::Brake,
            DeviceAction::ParkingBrake => MapperAction::ParkingBrake,
            DeviceAction::GearUp => MapperAction::GearUp,
            DeviceAction::GearDown => MapperAction::GearDown,
            DeviceAction::FlapsUp => MapperAction::FlapsUp,
            DeviceAction::FlapsDown => MapperAction::FlapsDown,
            DeviceAction::ApToggle => MapperAction::ApToggle,
            DeviceAction::Pause => MapperAction::Pause,
            DeviceAction::EngineStart => MapperAction::EngineStart,
            DeviceAction::EngineStop => MapperAction::EngineStop,
            DeviceAction::Reset => MapperAction::Reset,
            DeviceAction::Throttle1Axis
            | DeviceAction::Throttle2Axis
            | DeviceAction::SpeedbrakeUp
            | DeviceAction::SpeedbrakeDown
            | DeviceAction::CameraNext
            | DeviceAction::CameraPrev => return None,
        })
    }
}

/// Flattened layout derived from the ordered device list.
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct InputLayout {
    pub total_axes: usize,
    pub total_buttons: usize,
}

/// The complete, serialisable input configuration.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct InputConfig {
    #[serde(default = "one_u32")]
    pub schema_version: u32,
    /// Global axis gain, applied in addition to per-axis sensitivity.
    #[serde(default = "one")]
    pub sensitivity: f64,
    #[serde(default)]
    pub devices: Vec<DeviceConfig>,
    #[serde(default)]
    pub axes: Vec<AxisConfig>,
    #[serde(default)]
    pub bindings: Vec<BindingConfig>,
}

impl Default for InputConfig {
    fn default() -> Self {
        use DeviceAction as A;
        let mk = |s: &str, a: DeviceAction| BindingConfig::new(s, a);
        // For a bipolar axis wired to two opposing actions, the negative-side
        // binding must invert the raw value. Otherwise the signed contributions
        // cancel and the axis produces no deflection (see `InputMapper`).
        let mki = |s: &str, a: DeviceAction| {
            let mut b = BindingConfig::new(s, a);
            b.invert = true;
            b
        };
        Self {
            schema_version: INPUT_CONFIG_SCHEMA_VERSION,
            sensitivity: 1.0,
            devices: vec![
                DeviceConfig::new("sim:keyboard", DeviceKind::Keyboard, 0, 0),
                DeviceConfig::new("sim:mouse", DeviceKind::Mouse, 2, 4),
                DeviceConfig::new("sim:joystick", DeviceKind::Joystick, 8, 16),
            ],
            axes: vec![
                // Mouse axes are inverted in pitch (up = +1) and roll is
                // centred; relative motion is consumed and recentred per poll.
                {
                    let mut a = AxisConfig::new("mouse_axis:0");
                    a.deadzone = 0.02;
                    a.sensitivity = 0.6;
                    a
                },
                {
                    let mut a = AxisConfig::new("mouse_axis:1");
                    a.deadzone = 0.02;
                    a.sensitivity = 0.6;
                    a.reverse = true;
                    a
                },
                {
                    let mut a = AxisConfig::new("joystick_axis:0");
                    a.deadzone = 0.05;
                    a
                },
                {
                    let mut a = AxisConfig::new("joystick_axis:1");
                    a.deadzone = 0.05;
                    a
                },
                {
                    let mut a = AxisConfig::new("joystick_axis:2");
                    a.deadzone = 0.05;
                    a
                },
                {
                    // Left / right throttle levers: unipolar 0..1 axes.
                    let mut a = AxisConfig::new("joystick_axis:4");
                    a.unipolar = true;
                    a.min = 0.0;
                    a.center = 0.0;
                    a.max = 1.0;
                    a
                },
                {
                    let mut a = AxisConfig::new("joystick_axis:5");
                    a.unipolar = true;
                    a.min = 0.0;
                    a.center = 0.0;
                    a.max = 1.0;
                    a
                },
                {
                    // Speedbrake lever on axis 3 (bipolar, forward = extend).
                    let mut a = AxisConfig::new("joystick_axis:3");
                    a.deadzone = 0.05;
                    a
                },
            ],
            bindings: vec![
                // Keyboard (flight controls).
                mk("key:w", A::PitchUp),
                mk("key:s", A::PitchDown),
                mk("key:a", A::RollLeft),
                mk("key:d", A::RollRight),
                mk("key:q", A::RudderLeft),
                mk("key:e", A::RudderRight),
                mk("key:t", A::Throttle1Up),
                mk("key:g", A::Throttle1Down),
                mk("key:y", A::Throttle2Up),
                mk("key:h", A::Throttle2Down),
                mk("key:b", A::Brake),
                mk("key:p", A::ParkingBrake),
                mk("key:u", A::GearUp),
                mk("key:j", A::GearDown),
                mk("key:i", A::FlapsUp),
                mk("key:k", A::FlapsDown),
                mk("key:o", A::SpeedbrakeUp),
                mk("key:l", A::SpeedbrakeDown),
                mk("key:v", A::CameraNext),
                mk("key:n", A::CameraPrev),
                mk("key:m", A::ApToggle),
                mk("key:space", A::Pause),
                mk("key:c", A::EngineStart),
                mk("key:x", A::EngineStop),
                mk("key:r", A::Reset),
                // Mouse as a spring-centred sidestick (axes 0/1).
                mki("mouse_axis:0", A::RollLeft),
                mk("mouse_axis:0", A::RollRight),
                mk("mouse_axis:1", A::PitchUp),
                mki("mouse_axis:1", A::PitchDown),
                // Joystick axes and buttons (flat device 0).
                mk("joystick_axis:0", A::PitchUp),
                mki("joystick_axis:0", A::PitchDown),
                mki("joystick_axis:1", A::RollLeft),
                mk("joystick_axis:1", A::RollRight),
                mki("joystick_axis:2", A::RudderLeft),
                mk("joystick_axis:2", A::RudderRight),
                mk("joystick_axis:3", A::SpeedbrakeUp),
                mki("joystick_axis:3", A::SpeedbrakeDown),
                mk("joystick_axis:4", A::Throttle1Axis),
                mk("joystick_axis:5", A::Throttle2Axis),
                // Flat button space: mouse buttons 0..3, then joystick 0's
                // buttons from 4 onwards (see DeviceConfig order / offsets).
                mk("button:4", A::Brake),
                mk("button:5", A::GearUp),
                mk("button:6", A::GearDown),
                mk("button:7", A::ParkingBrake),
                mk("button:8", A::CameraNext),
                mk("button:9", A::CameraPrev),
                mk("button:10", A::FlapsUp),
                mk("button:11", A::FlapsDown),
            ],
        }
    }
}

impl InputConfig {
    /// Parse a configuration document. Invalid documents are rejected in full.
    pub fn from_json_str(json: &str) -> Result<Self, SimError> {
        let cfg: InputConfig = serde_json::from_str(json).map_err(|e| {
            SimError::InvalidConfiguration(format!("input config JSON: {}", e))
        })?;
        cfg.validate()?;
        Ok(cfg)
    }

    /// Serialise compactly.
    pub fn to_json_str(&self) -> String {
        serde_json::to_string(self).unwrap_or_default()
    }

    /// Serialise for human editing / saving to disk.
    pub fn to_json_pretty(&self) -> String {
        serde_json::to_string_pretty(self).unwrap_or_default()
    }

    /// Load from a JSON file.
    pub fn load(path: impl AsRef<Path>) -> Result<Self, SimError> {
        let text = std::fs::read_to_string(path.as_ref())
            .map_err(|e| SimError::Io(format!("input config {:?}: {}", path.as_ref(), e)))?;
        Self::from_json_str(&text)
    }

    /// Save to a JSON file (pretty printed, trailing newline).
    pub fn save(&self, path: impl AsRef<Path>) -> Result<(), SimError> {
        let mut text = self.to_json_pretty();
        text.push('\n');
        std::fs::write(path.as_ref(), text)
            .map_err(|e| SimError::Io(format!("input config {:?}: {}", path.as_ref(), e)))
    }

    /// Derive the flat axis/button layout from the ordered device list.
    pub fn layout(&self) -> InputLayout {
        let mut layout = InputLayout::default();
        for d in &self.devices {
            if !d.enabled {
                continue;
            }
            layout.total_axes += d.axis_count;
            layout.total_buttons += d.button_count;
        }
        layout
    }

    /// Return the flat axis offset of the nth enabled device.
    pub fn axis_offset(&self, device_index: usize) -> Option<usize> {
        let mut offset = 0;
        let mut seen = 0;
        for d in &self.devices {
            if !d.enabled {
                continue;
            }
            if seen == device_index {
                return Some(offset);
            }
            seen += 1;
            offset += d.axis_count;
        }
        None
    }

    /// Return the flat button offset of the nth enabled device.
    pub fn button_offset(&self, device_index: usize) -> Option<usize> {
        let mut offset = 0;
        let mut seen = 0;
        for d in &self.devices {
            if !d.enabled {
                continue;
            }
            if seen == device_index {
                return Some(offset);
            }
            seen += 1;
            offset += d.button_count;
        }
        None
    }

    /// Find the shaping rule for a flat source spelling.
    pub fn axis_config(&self, source: &str) -> Option<&AxisConfig> {
        self.axes.iter().find(|a| a.source == source)
    }

    /// Validate numeric fields and vocabulary. Never mutates `self`.
    pub fn validate(&self) -> Result<(), SimError> {
        if self.schema_version != INPUT_CONFIG_SCHEMA_VERSION {
            return Err(SimError::InvalidConfiguration(format!(
                "unsupported input config schema_version {}",
                self.schema_version
            )));
        }
        let finite = |v: f64, what: &str| {
            if v.is_finite() {
                Ok(())
            } else {
                Err(SimError::InvalidConfiguration(format!(
                    "{} must be finite",
                    what
                )))
            }
        };
        finite(self.sensitivity, "sensitivity")?;
        if self.sensitivity < 0.0 {
            return Err(SimError::InvalidConfiguration(
                "sensitivity must be >= 0".into(),
            ));
        }
        let mut sources = std::collections::HashSet::new();
        for axis in &self.axes {
            finite(axis.deadzone, "axis deadzone")?;
            finite(axis.sensitivity, "axis sensitivity")?;
            finite(axis.min, "axis min")?;
            finite(axis.center, "axis center")?;
            finite(axis.max, "axis max")?;
            finite(axis.curve, "axis curve")?;
            if axis.min >= axis.max || axis.center < axis.min || axis.center > axis.max {
                return Err(SimError::InvalidConfiguration(format!(
                    "invalid axis range for '{}'",
                    axis.source
                )));
            }
            if !(0.0..1.0).contains(&axis.deadzone) {
                return Err(SimError::InvalidConfiguration(format!(
                    "axis deadzone out of range for '{}'",
                    axis.source
                )));
            }
            if !(0.0..=1.0).contains(&axis.curve) {
                return Err(SimError::InvalidConfiguration(format!(
                    "axis curve out of range for '{}'",
                    axis.source
                )));
            }
            if InputSource::from_str(&axis.source).is_none() {
                return Err(SimError::InvalidConfiguration(format!(
                    "unknown axis source '{}'",
                    axis.source
                )));
            }
            if !sources.insert(axis.source.clone()) {
                return Err(SimError::InvalidConfiguration(format!(
                    "duplicate axis source '{}'",
                    axis.source
                )));
            }
        }
        for binding in &self.bindings {
            finite(binding.scale, "binding scale")?;
            finite(binding.deadzone, "binding deadzone")?;
            if InputSource::from_str(&binding.source).is_none() {
                return Err(SimError::InvalidConfiguration(format!(
                    "unknown binding source '{}'",
                    binding.source
                )));
            }
            if DeviceAction::from_str(&binding.action).is_none() {
                return Err(SimError::InvalidConfiguration(format!(
                    "unknown binding action '{}'",
                    binding.action
                )));
            }
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn default_config_validates_and_round_trips() {
        let cfg = InputConfig::default();
        cfg.validate().unwrap();
        let json = cfg.to_json_str();
        let restored = InputConfig::from_json_str(&json).unwrap();
        assert_eq!(restored, cfg);
    }

    #[test]
    fn shaping_covers_deadzone_reverse_and_calibration() {
        let mut axis = AxisConfig::new("joystick_axis:0");
        axis.min = 0.0;
        axis.center = 0.5;
        axis.max = 1.0;
        axis.deadzone = 0.1;
        assert_eq!(axis.shape(0.5), 0.0);
        assert!(axis.shape(0.75) > 0.0);
        assert!(axis.shape(0.25) < 0.0);
        let before = axis.shape(0.75);
        axis.reverse = true;
        assert!((axis.shape(0.75) + before).abs() < 1e-12);
    }

    #[test]
    fn invalid_config_rejected() {
        let mut cfg = InputConfig::default();
        cfg.sensitivity = f64::NAN;
        assert!(cfg.validate().is_err());
        let bad = InputConfig::from_json_str(r#"{"schema_version": 99}"#);
        assert!(bad.is_err());
    }

    #[test]
    fn device_action_strings_round_trip() {
        for a in DeviceAction::ALL {
            assert_eq!(DeviceAction::from_str(a.as_str()), Some(*a));
        }
    }
}
