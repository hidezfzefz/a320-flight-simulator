//! User-facing settings model: keyboard bindings, graphics options and the
//! top-level [`Settings`] document.
//!
//! Defaults are fixed constants (no wall-clock or environment reads) so that
//! two fresh `Settings` values are always byte-identical. JSON helpers are
//! intentionally strict about required fields and types, but tolerate unknown
//! keys so newer config files can be read by older builds.
//!
//! Approximation: these bindings are *data* for a future input backend; they
//! are not connected to a live input handler by this crate.

use crate::json::{self, JsonValue};
use sim_types::SimError;
use std::collections::BTreeMap;
use std::str::FromStr;

/// Schema version written into settings JSON (see INTERFACES.md §7).
pub const SETTINGS_SCHEMA_VERSION: u32 = 1;

/// Preset rendering quality. This is a setting only; no renderer is provided
/// by this crate.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum RenderQuality {
    Low,
    Medium,
    High,
}

impl RenderQuality {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Low => "low",
            Self::Medium => "medium",
            Self::High => "high",
        }
    }
}

impl FromStr for RenderQuality {
    type Err = SimError;

    fn from_str(s: &str) -> Result<Self, Self::Err> {
        match s.to_ascii_lowercase().as_str() {
            "low" => Ok(Self::Low),
            "medium" => Ok(Self::Medium),
            "high" => Ok(Self::High),
            _ => Err(SimError::InvalidConfiguration(format!(
                "unknown render quality: {}",
                s
            ))),
        }
    }
}

/// Keyboard bindings. Keys are logical action names, values are human-readable
/// key names (e.g. `"W"`, `"ShiftLeft"`).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ControlSettings {
    pub bindings: BTreeMap<String, String>,
}

impl Default for ControlSettings {
    fn default() -> Self {
        const DEFAULTS: [(&str, &str); 10] = [
            ("pitch_up", "W"),
            ("pitch_down", "S"),
            ("roll_left", "A"),
            ("roll_right", "D"),
            ("yaw_left", "Q"),
            ("yaw_right", "E"),
            ("throttle_increase", "ShiftLeft"),
            ("throttle_decrease", "ControlLeft"),
            ("toggle_pause", "Escape"),
            ("toggle_gear", "G"),
        ];
        let bindings = DEFAULTS
            .iter()
            .map(|(action, key)| ((*action).to_string(), (*key).to_string()))
            .collect();
        Self { bindings }
    }
}

impl ControlSettings {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn to_json(&self) -> String {
        let mut object = JsonValue::object();
        let mut bindings = JsonValue::object();
        for (action, key) in &self.bindings {
            bindings.insert(action, JsonValue::String(key.clone()));
        }
        object.insert("bindings", bindings);
        json::stringify(&object)
    }

    pub fn from_json(text: &str) -> Result<Self, SimError> {
        let value = json::parse(text).map_err(invalid)?;
        let map = as_object(&value, "control settings")?;
        let bindings = required(map, "bindings")?;
        let bindings = as_object(bindings, "bindings")?;
        let mut result = BTreeMap::new();
        for (action, key) in bindings {
            let key = key
                .as_str()
                .ok_or_else(|| invalid(format!("binding '{}' must be a string", action)))?;
            if action.is_empty() || key.is_empty() {
                return Err(invalid("binding action and key must not be empty"));
            }
            result.insert(action.clone(), key.to_string());
        }
        Ok(Self { bindings: result })
    }
}

/// Display options. Values are intentionally conservative and do not imply a
/// working graphics backend.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct GraphicsSettings {
    pub resolution_width: u32,
    pub resolution_height: u32,
    pub fullscreen: bool,
    pub vsync: bool,
    pub max_fps: u32,
    pub quality: RenderQuality,
    pub show_debug_hud: bool,
}

impl Default for GraphicsSettings {
    fn default() -> Self {
        Self {
            resolution_width: 1280,
            resolution_height: 720,
            fullscreen: false,
            vsync: true,
            max_fps: 60,
            quality: RenderQuality::Medium,
            show_debug_hud: false,
        }
    }
}

impl GraphicsSettings {
    pub fn new() -> Self {
        Self::default()
    }

    /// Rejects zero-sized resolutions and an uncapped zero FPS value.
    pub fn validate(&self) -> Result<(), SimError> {
        if self.resolution_width == 0 || self.resolution_height == 0 {
            return Err(invalid("resolution dimensions must be positive"));
        }
        if self.max_fps == 0 {
            return Err(invalid("max_fps must be positive"));
        }
        Ok(())
    }

    pub fn to_json(&self) -> String {
        let mut object = JsonValue::object();
        object.insert("resolution_width", JsonValue::Number(self.resolution_width as f64));
        object.insert("resolution_height", JsonValue::Number(self.resolution_height as f64));
        object.insert("fullscreen", JsonValue::Bool(self.fullscreen));
        object.insert("vsync", JsonValue::Bool(self.vsync));
        object.insert("max_fps", JsonValue::Number(self.max_fps as f64));
        object.insert("quality", JsonValue::String(self.quality.as_str().to_string()));
        object.insert("show_debug_hud", JsonValue::Bool(self.show_debug_hud));
        json::stringify(&object)
    }

    pub fn from_json(text: &str) -> Result<Self, SimError> {
        let value = json::parse(text).map_err(invalid)?;
        let map = as_object(&value, "graphics settings")?;
        let settings = Self {
            resolution_width: field_u32(map, "resolution_width")?,
            resolution_height: field_u32(map, "resolution_height")?,
            fullscreen: field_bool(map, "fullscreen")?,
            vsync: field_bool(map, "vsync")?,
            max_fps: field_u32(map, "max_fps")?,
            quality: RenderQuality::from_str(&field_str(map, "quality")?)?,
            show_debug_hud: field_bool(map, "show_debug_hud")?,
        };
        settings.validate()?;
        Ok(settings)
    }
}

/// Complete settings document persisted as JSON.
#[derive(Clone, Debug, PartialEq)]
pub struct Settings {
    pub schema_version: u32,
    pub controls: ControlSettings,
    pub graphics: GraphicsSettings,
}

impl Default for Settings {
    fn default() -> Self {
        Self {
            schema_version: SETTINGS_SCHEMA_VERSION,
            controls: ControlSettings::default(),
            graphics: GraphicsSettings::default(),
        }
    }
}

impl Settings {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn to_json(&self) -> String {
        let mut object = JsonValue::object();
        object.insert("schema_version", JsonValue::Number(self.schema_version as f64));
        object.insert("controls", json::parse(&self.controls.to_json()).expect("own JSON is valid"));
        object.insert("graphics", json::parse(&self.graphics.to_json()).expect("own JSON is valid"));
        json::stringify(&object)
    }

    pub fn from_json(text: &str) -> Result<Self, SimError> {
        let value = json::parse(text).map_err(invalid)?;
        let map = as_object(&value, "settings")?;
        let schema_version = field_u32(map, "schema_version")?;
        if schema_version != SETTINGS_SCHEMA_VERSION {
            return Err(invalid(format!(
                "unsupported settings schema_version {} (expected {})",
                schema_version, SETTINGS_SCHEMA_VERSION
            )));
        }
        let controls_text = json::stringify(required(map, "controls")?);
        let graphics_text = json::stringify(required(map, "graphics")?);
        Ok(Self {
            schema_version,
            controls: ControlSettings::from_json(&controls_text)?,
            graphics: GraphicsSettings::from_json(&graphics_text)?,
        })
    }
}

fn invalid(message: impl Into<String>) -> SimError {
    SimError::InvalidConfiguration(format!("settings: {}", message.into()))
}

fn as_object<'a>(value: &'a JsonValue, what: &str) -> Result<&'a BTreeMap<String, JsonValue>, SimError> {
    match value {
        JsonValue::Object(map) => Ok(map),
        _ => Err(invalid(format!("{} must be a JSON object", what))),
    }
}

fn required<'a>(map: &'a BTreeMap<String, JsonValue>, key: &str) -> Result<&'a JsonValue, SimError> {
    map.get(key)
        .ok_or_else(|| invalid(format!("missing required field '{}'", key)))
}

fn field_str(map: &BTreeMap<String, JsonValue>, key: &str) -> Result<String, SimError> {
    required(map, key)?
        .as_str()
        .map(str::to_string)
        .ok_or_else(|| invalid(format!("field '{}' must be a string", key)))
}

fn field_bool(map: &BTreeMap<String, JsonValue>, key: &str) -> Result<bool, SimError> {
    required(map, key)?
        .as_bool()
        .ok_or_else(|| invalid(format!("field '{}' must be a boolean", key)))
}

fn field_u32(map: &BTreeMap<String, JsonValue>, key: &str) -> Result<u32, SimError> {
    required(map, key)?
        .as_u32()
        .ok_or_else(|| invalid(format!("field '{}' must be a non-negative integer", key)))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn defaults_are_sane_and_fixed() {
        let settings = Settings::default();
        assert_eq!(settings.schema_version, 1);
        assert_eq!(settings.controls.bindings["pitch_up"], "W");
        assert_eq!(settings.graphics.resolution_width, 1280);
        assert_eq!(settings.graphics.resolution_height, 720);
        assert!(settings.graphics.vsync);
        assert!(!settings.graphics.fullscreen);
        assert_eq!(settings.graphics.max_fps, 60);
        assert_eq!(settings.graphics.quality, RenderQuality::Medium);
        assert_eq!(settings, Settings::new());
        assert!(settings.graphics.validate().is_ok());
    }

    #[test]
    fn json_round_trip_and_determinism() {
        let settings = Settings::default();
        let json = settings.to_json();
        assert_eq!(json, settings.to_json());
        assert_eq!(Settings::from_json(&json).unwrap(), settings);
    }

    #[test]
    fn json_rejects_bad_documents() {
        assert!(Settings::from_json("{").is_err());
        assert!(Settings::from_json("{}").is_err());
        let mut bad = Settings::default();
        bad.schema_version = 99;
        assert!(Settings::from_json(&bad.to_json()).is_err());
        let mut bad = Settings::default();
        bad.graphics.resolution_width = 0;
        assert!(GraphicsSettings::from_json(&bad.graphics.to_json()).is_err());
    }
}
