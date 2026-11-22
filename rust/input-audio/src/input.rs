//! Deterministic, extensible input mapping.
//!
//! The crate never talks to an operating-system input device. Callers feed raw
//! axis values, button states and pressed keys into [`InputMapper::apply_raw`];
//! the mapper writes an abstract [`ControlState`] that the application consumes
//! once per frame/step.
//!
//! Axis indexing convention: `axis_values[0..2]` are mouse axes (X, Y) and
//! `axis_values[2..]` are joystick axes. See [`InputSource::axis_index`].

use crate::json::{self, JsonValue};
use sim_types::SimError;

/// Number of mouse axes stored at the front of the raw axis slice.
pub const MOUSE_AXIS_COUNT: usize = 2;
/// dt assumed by [`InputMapper::apply_raw`] (a nominal 60 Hz input loop).
pub const NOMINAL_DT: f64 = 1.0 / 60.0;
/// Full-travel rate for key-driven throttle changes, in fraction/second.
pub const THROTTLE_RATE_PER_S: f64 = 0.6;

/// Abstract control action. Strings are the canonical JSON spellings.
#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash)]
pub enum Action {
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
    GearUp,
    GearDown,
    FlapsUp,
    FlapsDown,
    Brake,
    ParkingBrake,
    ApToggle,
    ViewNext,
    Pause,
    EngineStart,
    EngineStop,
    Reset,
}

impl Action {
    /// All variants, in declaration order (useful for validation/UI).
    pub const ALL: &'static [Action] = &[
        Action::PitchUp,
        Action::PitchDown,
        Action::RollLeft,
        Action::RollRight,
        Action::RudderLeft,
        Action::RudderRight,
        Action::Throttle1Up,
        Action::Throttle1Down,
        Action::Throttle2Up,
        Action::Throttle2Down,
        Action::GearUp,
        Action::GearDown,
        Action::FlapsUp,
        Action::FlapsDown,
        Action::Brake,
        Action::ParkingBrake,
        Action::ApToggle,
        Action::ViewNext,
        Action::Pause,
        Action::EngineStart,
        Action::EngineStop,
        Action::Reset,
    ];

    pub fn as_str(self) -> &'static str {
        match self {
            Action::PitchUp => "pitch_up",
            Action::PitchDown => "pitch_down",
            Action::RollLeft => "roll_left",
            Action::RollRight => "roll_right",
            Action::RudderLeft => "rudder_left",
            Action::RudderRight => "rudder_right",
            Action::Throttle1Up => "throttle_1_up",
            Action::Throttle1Down => "throttle_1_down",
            Action::Throttle2Up => "throttle_2_up",
            Action::Throttle2Down => "throttle_2_down",
            Action::GearUp => "gear_up",
            Action::GearDown => "gear_down",
            Action::FlapsUp => "flaps_up",
            Action::FlapsDown => "flaps_down",
            Action::Brake => "brake",
            Action::ParkingBrake => "parking_brake",
            Action::ApToggle => "ap_toggle",
            Action::ViewNext => "view_next",
            Action::Pause => "pause",
            Action::EngineStart => "engine_start",
            Action::EngineStop => "engine_stop",
            Action::Reset => "reset",
        }
    }

    pub fn from_str(value: &str) -> Option<Self> {
        let key = value.trim();
        Self::ALL.iter().copied().find(|a| a.as_str() == key)
    }

    /// True for actions that produce a one-shot edge rather than a level.
    pub fn is_discrete(self) -> bool {
        matches!(
            self,
            Action::GearUp
                | Action::GearDown
                | Action::FlapsUp
                | Action::FlapsDown
                | Action::ParkingBrake
                | Action::ApToggle
                | Action::ViewNext
                | Action::Pause
                | Action::EngineStart
                | Action::EngineStop
                | Action::Reset
        )
    }
}

/// Where a binding reads its value from.
///
/// `MouseAxis(i)` uses indices 0 (X) and 1 (Y); `JoystickAxis(i)` uses `i`
/// starting at zero. In a flat axis slice supplied to `apply_raw`, joystick
/// axes begin at index 2.
#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash)]
pub enum InputSource {
    Key(char),
    MouseAxis(usize),
    JoystickAxis(usize),
    Button(usize),
}

impl InputSource {
    /// Canonical string form: `key:w`, `mouse_axis:0`, `joystick_axis:0`, `button:0`.
    pub fn as_string(&self) -> String {
        match self {
            InputSource::Key(' ') => "key:space".to_string(),
            InputSource::Key('\t') => "key:tab".to_string(),
            InputSource::Key(c) => format!("key:{}", c),
            InputSource::MouseAxis(i) => format!("mouse_axis:{}", i),
            InputSource::JoystickAxis(i) => format!("joystick_axis:{}", i),
            InputSource::Button(i) => format!("button:{}", i),
        }
    }

    pub fn from_str(value: &str) -> Option<Self> {
        let value = value.trim();
        let (prefix, tail) = value.split_once(':')?;
        match prefix {
            "key" => {
                let ch = match tail {
                    "space" => ' ',
                    "tab" => '\t',
                    _ => {
                        let mut it = tail.chars();
                        let ch = it.next()?;
                        if it.next().is_some() {
                            return None;
                        }
                        ch
                    }
                };
                Some(InputSource::Key(ch))
            }
            "mouse_axis" => tail.parse::<usize>().ok().map(InputSource::MouseAxis),
            "joystick_axis" => tail.parse::<usize>().ok().map(InputSource::JoystickAxis),
            "button" => tail.parse::<usize>().ok().map(InputSource::Button),
            _ => None,
        }
    }

    /// Flat index into the raw axis slice. Keys and buttons return `None`.
    pub fn axis_index(&self) -> Option<usize> {
        match self {
            InputSource::MouseAxis(i) => Some(*i),
            InputSource::JoystickAxis(i) => Some(MOUSE_AXIS_COUNT + *i),
            _ => None,
        }
    }

    /// Whether this source produces a binary (held/pressed) value.
    pub fn is_digital(&self) -> bool {
        matches!(self, InputSource::Key(_) | InputSource::Button(_))
    }
}

/// One source → action mapping with per-binding shaping.
#[derive(Copy, Clone, Debug, PartialEq)]
pub struct Binding {
    pub source: InputSource,
    pub action: Action,
    /// Multiplicative gain applied after the deadzone/inversion.
    pub scale: f64,
    /// Flip the sign of the shaped value.
    pub invert: bool,
    /// Normalised deadzone in `[0, 1)`; values at or below it become zero.
    pub deadzone: f64,
}

impl Binding {
    pub fn new(source: InputSource, action: Action) -> Self {
        Self {
            source,
            action,
            scale: 1.0,
            invert: false,
            deadzone: 0.0,
        }
    }

    pub fn with_scale(mut self, scale: f64) -> Self {
        self.scale = scale;
        self
    }

    pub fn with_invert(mut self, invert: bool) -> Self {
        self.invert = invert;
        self
    }

    pub fn with_deadzone(mut self, deadzone: f64) -> Self {
        self.deadzone = deadzone;
        self
    }

    /// Apply deadzone, inversion and scale to a raw value.
    pub fn transform(&self, raw: f64) -> f64 {
        let mut value = deadzone(raw, self.deadzone);
        if self.invert {
            value = -value;
        }
        value * self.scale
    }

    fn from_json(value: &JsonValue) -> Result<Self, String> {
        let source_s = value
            .get("source")
            .and_then(JsonValue::as_str)
            .ok_or("binding missing string 'source'")?;
        let action_s = value
            .get("action")
            .and_then(JsonValue::as_str)
            .ok_or("binding missing string 'action'")?;
        let source = InputSource::from_str(source_s)
            .ok_or_else(|| format!("unknown input source '{}'", source_s))?;
        let action =
            Action::from_str(action_s).ok_or_else(|| format!("unknown action '{}'", action_s))?;
        let scale = match value.get("scale") {
            Some(v) => v.as_f64().ok_or("binding 'scale' must be a number")?,
            None => 1.0,
        };
        let invert = match value.get("invert") {
            Some(v) => v.as_bool().ok_or("binding 'invert' must be a boolean")?,
            None => false,
        };
        let deadzone = match value.get("deadzone") {
            Some(v) => v.as_f64().ok_or("binding 'deadzone' must be a number")?,
            None => 0.0,
        };
        if !scale.is_finite() || !deadzone.is_finite() {
            return Err("binding scale/deadzone must be finite".to_string());
        }
        Ok(Self {
            source,
            action,
            scale,
            invert,
            deadzone,
        })
    }

    fn to_json(&self) -> String {
        format!(
            "{{\"source\": {}, \"action\": {}, \"scale\": {}, \"invert\": {}, \"deadzone\": {}}}",
            json::quote(&self.source.as_string()),
            json::quote(self.action.as_str()),
            self.scale,
            self.invert,
            self.deadzone,
        )
    }
}

/// Symmetric deadzone with rescaling so the surviving range still spans [-1, 1].
///
/// Small inputs (|value| <= `width`) map to exactly 0.0. `width` is clamped to
/// `[0, 0.99]` to avoid a division by zero.
pub fn deadzone(value: f64, width: f64) -> f64 {
    if !value.is_finite() {
        return 0.0;
    }
    let value = value.clamp(-1.0, 1.0);
    let width = width.clamp(0.0, 0.99);
    if value.abs() <= width {
        0.0
    } else {
        (value.signum() * (value.abs() - width) / (1.0 - width)).clamp(-1.0, 1.0)
    }
}

/// Monotonic exponential-style response curve on [-1, 1].
///
/// `curve` in [0, 1] mixes a linear response with a cubic one:
/// `(1 - c) * x + c * x^3`. Its derivative is always non-negative, so the
/// mapping is monotonic for every valid `curve`.
pub fn exponential(value: f64, curve: f64) -> f64 {
    if !value.is_finite() {
        return 0.0;
    }
    let x = value.clamp(-1.0, 1.0);
    let c = curve.clamp(0.0, 1.0);
    (1.0 - c) * x + c * x * x * x
}

/// Normalise a raw axis to [-1, 1], then apply deadzone and response curve.
///
/// `center` splits the range into a negative and a positive half so asymmetric
/// joystick ranges are handled. Degenerate or non-finite ranges yield 0.0.
pub fn calibrate_axis(raw: f64, min: f64, center: f64, max: f64, dz: f64, curve: f64) -> f64 {
    if !raw.is_finite()
        || !min.is_finite()
        || !center.is_finite()
        || !max.is_finite()
        || min >= max
        || center < min
        || center > max
    {
        return 0.0;
    }
    let normalised = if raw >= center {
        if max > center {
            (raw - center) / (max - center)
        } else {
            0.0
        }
    } else if center > min {
        (raw - center) / (center - min)
    } else {
        0.0
    };
    exponential(deadzone(normalised.clamp(-1.0, 1.0), dz), curve)
}

/// Normalise a unipolar (throttle-like) axis to [0, 1].
///
/// A deadzone near the minimum stops drift at the idle stop; the curve blends
/// linear and quadratic response and is monotonic on [0, 1].
pub fn calibrate_throttle(raw: f64, min: f64, max: f64, dz: f64, curve: f64) -> f64 {
    if !raw.is_finite() || !min.is_finite() || !max.is_finite() || min >= max {
        return 0.0;
    }
    let n = ((raw - min) / (max - min)).clamp(0.0, 1.0);
    let dz = dz.clamp(0.0, 0.99);
    let n = if n <= dz { 0.0 } else { (n - dz) / (1.0 - dz) };
    let c = curve.clamp(0.0, 1.0);
    (1.0 - c) * n + c * n * n
}

/// Per-instance axis calibration. `apply` uses [`calibrate_axis`].
#[derive(Copy, Clone, Debug, PartialEq)]
pub struct AxisCalibration {
    pub min: f64,
    pub center: f64,
    pub max: f64,
    pub deadzone: f64,
    pub curve: f64,
}

impl AxisCalibration {
    /// Default full-range, linear, no deadzone calibration.
    pub const IDENTITY: Self = Self {
        min: -1.0,
        center: 0.0,
        max: 1.0,
        deadzone: 0.0,
        curve: 0.0,
    };

    pub fn apply(&self, raw: f64) -> f64 {
        calibrate_axis(
            raw,
            self.min,
            self.center,
            self.max,
            self.deadzone,
            self.curve,
        )
    }

    /// Apply as a unipolar throttle calibration.
    pub fn apply_throttle(&self, raw: f64) -> f64 {
        calibrate_throttle(raw, self.min, self.max, self.deadzone, self.curve)
    }
}

impl Default for AxisCalibration {
    fn default() -> Self {
        Self::IDENTITY
    }
}

/// The abstract control output consumed by the application.
///
/// Continuous fields are normalised: pitch/roll/rudder in [-1, 1], throttles
/// and brakes in [0, 1]. One-shot fields are set on a key/button press edge and
/// should be cleared with [`ControlState::clear_edges`] after being consumed.
#[derive(Copy, Clone, Debug, Default, PartialEq)]
pub struct ControlState {
    pub pitch: f64,
    pub roll: f64,
    pub rudder: f64,
    pub throttles: [f64; 2],
    pub brakes: [f64; 2],
    pub gear_up: bool,
    pub gear_down: bool,
    pub flaps_up: bool,
    pub flaps_down: bool,
    /// Toggle state (not an edge).
    pub parking_brake: bool,
    /// Toggle state (not an edge).
    pub autopilot_engaged: bool,
    /// Toggle state (not an edge).
    pub paused: bool,
    pub view_index: usize,
    pub engine_start: bool,
    pub engine_stop: bool,
    pub reset: bool,
}

impl ControlState {
    /// Clear one-shot request flags; retain toggle and continuous state.
    pub fn clear_edges(&mut self) {
        self.gear_up = false;
        self.gear_down = false;
        self.flaps_up = false;
        self.flaps_down = false;
        self.engine_start = false;
        self.engine_stop = false;
        self.reset = false;
    }

    pub fn is_neutral(&self) -> bool {
        self.pitch == 0.0
            && self.roll == 0.0
            && self.rudder == 0.0
            && self.throttles == [0.0, 0.0]
            && self.brakes == [0.0, 0.0]
    }
}

/// Stateless-in-principle mapper with only previous key/button edges retained.
///
/// Identical input sequences applied to identical mappers always produce
/// identical `ControlState` values. No randomness, wall-clock reads or global
/// state are used.
#[derive(Clone, Debug, PartialEq)]
pub struct InputMapper {
    bindings: Vec<Binding>,
    prev_keys: Vec<char>,
    prev_buttons: Vec<bool>,
}

impl Default for InputMapper {
    fn default() -> Self {
        Self::default_layout()
    }
}

impl InputMapper {
    pub fn new() -> Self {
        Self::default()
    }

    /// A320-ish keyboard layout (see README for the key table).
    pub fn default_layout() -> Self {
        use {Action as A, InputSource as S};
        let bindings = vec![
            Binding::new(S::Key('w'), A::PitchUp),
            Binding::new(S::Key('s'), A::PitchDown),
            Binding::new(S::Key('a'), A::RollLeft),
            Binding::new(S::Key('d'), A::RollRight),
            Binding::new(S::Key('q'), A::RudderLeft),
            Binding::new(S::Key('e'), A::RudderRight),
            Binding::new(S::Key('t'), A::Throttle1Up),
            Binding::new(S::Key('g'), A::Throttle1Down),
            Binding::new(S::Key('y'), A::Throttle2Up),
            Binding::new(S::Key('h'), A::Throttle2Down),
            Binding::new(S::Key('b'), A::Brake),
            Binding::new(S::Key('p'), A::ParkingBrake),
            Binding::new(S::Key('u'), A::GearUp),
            Binding::new(S::Key('j'), A::GearDown),
            Binding::new(S::Key('i'), A::FlapsUp),
            Binding::new(S::Key('k'), A::FlapsDown),
            Binding::new(S::Key('m'), A::ApToggle),
            Binding::new(S::Key('v'), A::ViewNext),
            Binding::new(S::Key(' '), A::Pause),
            Binding::new(S::Key('c'), A::EngineStart),
            Binding::new(S::Key('x'), A::EngineStop),
            Binding::new(S::Key('r'), A::Reset),
        ];
        Self {
            bindings,
            prev_keys: Vec::new(),
            prev_buttons: Vec::new(),
        }
    }

    /// Optional joystick/axis extension of the default layout.
    ///
    /// Axis values are expected pre-calibrated into [-1, 1]; apply
    /// [`AxisCalibration`] in the caller before passing them in.
    pub fn joystick_layout() -> Self {
        use {Action as A, InputSource as S};
        let bindings = vec![
            Binding::new(S::JoystickAxis(0), A::PitchUp),
            Binding::new(S::JoystickAxis(1), A::RollLeft).with_invert(true),
            Binding::new(S::JoystickAxis(1), A::RollRight),
            Binding::new(S::JoystickAxis(2), A::RudderLeft).with_invert(true),
            Binding::new(S::JoystickAxis(2), A::RudderRight),
            Binding::new(S::Button(0), A::Brake),
            Binding::new(S::Button(1), A::GearUp),
            Binding::new(S::Button(2), A::GearDown),
            Binding::new(S::Button(3), A::ParkingBrake),
        ];
        Self {
            bindings,
            prev_keys: Vec::new(),
            prev_buttons: Vec::new(),
        }
    }

    /// Empty mapper; bindings can be added with [`InputMapper::set_bindings`].
    pub fn empty() -> Self {
        Self {
            bindings: Vec::new(),
            prev_keys: Vec::new(),
            prev_buttons: Vec::new(),
        }
    }

    pub fn bindings(&self) -> &[Binding] {
        &self.bindings
    }

    pub fn bindings_mut(&mut self) -> &mut Vec<Binding> {
        &mut self.bindings
    }

    pub fn set_bindings(&mut self, bindings: Vec<Binding>) {
        self.bindings = bindings;
        self.prev_keys.clear();
        self.prev_buttons.clear();
    }

    /// Replace bindings from a JSON document. The old mapping is kept intact
    /// if parsing fails.
    ///
    /// Schema: `{"schema_version": 1, "bindings": [{"source": "key:w",
    /// "action": "pitch_up", "scale": 1.0, "invert": false,
    /// "deadzone": 0.0}, ...]}`.
    pub fn load_from_json_str(&mut self, json: &str) -> Result<(), SimError> {
        let loaded = Self::from_json_str(json)?;
        self.bindings = loaded.bindings;
        self.prev_keys.clear();
        self.prev_buttons.clear();
        Ok(())
    }

    pub fn from_json_str(json: &str) -> Result<Self, SimError> {
        let root = json::parse(json)
            .map_err(|e| SimError::InvalidConfiguration(format!("input mapping JSON: {}", e)))?;
        let version = root
            .get("schema_version")
            .and_then(JsonValue::as_f64)
            .ok_or_else(|| {
                SimError::InvalidConfiguration("input mapping JSON: missing schema_version".into())
            })?;
        if version != 1.0 {
            return Err(SimError::InvalidConfiguration(format!(
                "input mapping JSON: unsupported schema_version {}",
                version
            )));
        }
        let array = root
            .get("bindings")
            .and_then(JsonValue::as_array)
            .ok_or_else(|| {
                SimError::InvalidConfiguration("input mapping JSON: missing bindings array".into())
            })?;
        let mut bindings = Vec::with_capacity(array.len());
        for (index, item) in array.iter().enumerate() {
            let binding = Binding::from_json(item).map_err(|e| {
                SimError::InvalidConfiguration(format!(
                    "input mapping JSON: binding {}: {}",
                    index, e
                ))
            })?;
            bindings.push(binding);
        }
        Ok(Self {
            bindings,
            prev_keys: Vec::new(),
            prev_buttons: Vec::new(),
        })
    }

    /// Serialize the current mapping into the schema accepted by
    /// [`InputMapper::from_json_str`]. Guarantees a lossless round trip.
    pub fn to_json_str(&self) -> String {
        let entries: Vec<String> = self.bindings.iter().map(Binding::to_json).collect();
        format!(
            "{{\n  \"schema_version\": 1,\n  \"bindings\": [{}]\n}}\n",
            entries.join(", ")
        )
    }

    /// Apply raw input using a nominal 60 Hz step. Prefer
    /// [`InputMapper::apply_raw_with_dt`] when the real frame dt is known.
    pub fn apply_raw(
        &mut self,
        axis_values: &[f64],
        buttons: &[bool],
        keys: &[char],
        control: &mut ControlState,
    ) {
        self.apply_raw_with_dt(axis_values, buttons, keys, control, NOMINAL_DT);
    }

    /// Apply raw input with an explicit dt for rate-based throttle movement.
    pub fn apply_raw_with_dt(
        &mut self,
        axis_values: &[f64],
        buttons: &[bool],
        keys: &[char],
        control: &mut ControlState,
        dt: f64,
    ) {
        let dt = if dt.is_finite() && dt > 0.0 { dt } else { 0.0 };
        let key_held = |c: char| keys.iter().any(|k| *k == c);
        let key_edge = |c: char| key_held(c) && !self.prev_keys.contains(&c);
        let button_held = |i: usize| buttons.get(i).copied().unwrap_or(false);
        let button_edge =
            |i: usize| button_held(i) && !self.prev_buttons.get(i).copied().unwrap_or(false);

        // Analog and digital contributions are collected separately; digital
        // (key/button) input wins when both target the same continuous action.
        let mut analog = [0.0f64; 3]; // pitch, roll, rudder
        let mut digital = [0.0f64; 3];
        let mut digital_used = [false; 3];
        let mut throttle_delta = [0.0f64; 2];
        let mut brake_max: Option<f64> = None;

        for binding in &self.bindings {
            let (value, held, edge) = match binding.source {
                InputSource::Key(ch) => {
                    let held = key_held(ch);
                    (
                        if held { binding.transform(1.0) } else { 0.0 },
                        held,
                        key_edge(ch),
                    )
                }
                InputSource::Button(index) => {
                    let held = button_held(index);
                    (
                        if held { binding.transform(1.0) } else { 0.0 },
                        held,
                        button_edge(index),
                    )
                }
                InputSource::MouseAxis(_) | InputSource::JoystickAxis(_) => {
                    let raw = binding
                        .source
                        .axis_index()
                        .and_then(|i| axis_values.get(i).copied())
                        .unwrap_or(0.0);
                    (binding.transform(raw), false, false)
                }
            };

            let axis_slot = match binding.action {
                Action::PitchUp | Action::PitchDown => Some(0),
                Action::RollLeft | Action::RollRight => Some(1),
                Action::RudderLeft | Action::RudderRight => Some(2),
                _ => None,
            };
            if let Some(slot) = axis_slot {
                let positive = matches!(
                    binding.action,
                    Action::PitchUp | Action::RollRight | Action::RudderRight
                );
                let signed = if positive { value } else { -value };
                if held {
                    digital[slot] += signed;
                    digital_used[slot] = true;
                } else {
                    analog[slot] += signed;
                }
                continue;
            }

            match binding.action {
                Action::Throttle1Up
                | Action::Throttle1Down
                | Action::Throttle2Up
                | Action::Throttle2Down => {
                    let engine = match binding.action {
                        Action::Throttle1Up | Action::Throttle1Down => 0,
                        _ => 1,
                    };
                    let positive =
                        matches!(binding.action, Action::Throttle1Up | Action::Throttle2Up);
                    let sign = if positive { 1.0 } else { -1.0 };
                    throttle_delta[engine] += sign * value.abs() * THROTTLE_RATE_PER_S * dt;
                }
                Action::Brake => {
                    let target = if held { 1.0 } else { value.clamp(0.0, 1.0) };
                    brake_max = Some(brake_max.map_or(target, |m| m.max(target)));
                }
                Action::GearUp if edge => control.gear_up = true,
                Action::GearDown if edge => control.gear_down = true,
                Action::FlapsUp if edge => control.flaps_up = true,
                Action::FlapsDown if edge => control.flaps_down = true,
                Action::ParkingBrake if edge => control.parking_brake = !control.parking_brake,
                Action::ApToggle if edge => {
                    control.autopilot_engaged = !control.autopilot_engaged;
                }
                Action::ViewNext if edge => {
                    control.view_index = control.view_index.saturating_add(1);
                }
                Action::Pause if edge => control.paused = !control.paused,
                Action::EngineStart if edge => control.engine_start = true,
                Action::EngineStop if edge => control.engine_stop = true,
                Action::Reset if edge => control.reset = true,
                _ => {}
            }
        }

        for i in 0..3 {
            let combined = if digital_used[i] {
                digital[i]
            } else {
                analog[i]
            };
            let combined = combined.clamp(-1.0, 1.0);
            match i {
                0 => control.pitch = combined,
                1 => control.roll = combined,
                _ => control.rudder = combined,
            }
        }
        for i in 0..2 {
            control.throttles[i] = (control.throttles[i] + throttle_delta[i]).clamp(0.0, 1.0);
        }
        if let Some(target) = brake_max {
            control.brakes = [target, target];
        }

        // Remember edge state for the next call. Sorting makes the retained
        // representation deterministic regardless of caller key ordering.
        self.prev_keys = keys.to_vec();
        self.prev_keys.sort_unstable();
        self.prev_keys.dedup();
        self.prev_buttons = buttons.to_vec();
    }

    /// Positional throttle axis helper: map a raw axis directly into [0, 1].
    pub fn apply_throttle_axis(
        raw: f64,
        engine: usize,
        calibration: &AxisCalibration,
        control: &mut ControlState,
    ) {
        if engine >= control.throttles.len() {
            return;
        }
        control.throttles[engine] = calibration.apply_throttle(raw);
    }

    /// Forget remembered edges (e.g. after a focus change).
    pub fn reset_edges(&mut self) {
        self.prev_keys.clear();
        self.prev_buttons.clear();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn action_and_source_strings_round_trip() {
        for action in Action::ALL {
            assert_eq!(Action::from_str(action.as_str()), Some(*action));
        }
        let sources = [
            InputSource::Key('w'),
            InputSource::Key(' '),
            InputSource::MouseAxis(0),
            InputSource::JoystickAxis(3),
            InputSource::Button(7),
        ];
        for source in sources {
            assert_eq!(InputSource::from_str(&source.as_string()), Some(source));
        }
    }

    #[test]
    fn calibration_helpers_are_bounded() {
        assert_eq!(calibrate_axis(f64::NAN, -1.0, 0.0, 1.0, 0.0, 0.0), 0.0);
        assert_eq!(calibrate_axis(0.0, 0.0, 0.0, 0.0, 0.0, 0.0), 0.0);
        assert!((calibrate_axis(0.5, 0.0, 0.0, 1.0, 0.0, 0.0) - 0.5).abs() < 1e-12);
        assert_eq!(calibrate_throttle(-1.0, 0.0, 1.0, 0.0, 0.0), 0.0);
        assert_eq!(calibrate_throttle(2.0, 0.0, 1.0, 0.0, 0.0), 1.0);
    }
}
