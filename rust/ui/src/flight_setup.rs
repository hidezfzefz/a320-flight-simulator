//! Flight setup form model used by the `FlightSetup` screen.
//!
//! Every textual field is normalised and validated in its setter, and
//! [`FlightSetup::validate`] re-checks the whole struct before a flight is
//! started. Validation is *format only*: no airport, runway or weather dataset
//! is consulted by this crate.

use crate::json::{self, JsonValue};
use sim_types::SimError;
use std::collections::BTreeMap;
use std::str::FromStr;

/// Inclusive bounds for the simulation speed factor. 1.0 means real time.
pub const SIM_SPEED_MIN: f64 = 0.1;
pub const SIM_SPEED_MAX: f64 = 10.0;

/// Initial aircraft state chosen for the flight.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum StartMode {
    ColdAndDark,
    Powered,
    ReadyForTakeoff,
    InFlight,
}

impl StartMode {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::ColdAndDark => "cold_and_dark",
            Self::Powered => "powered",
            Self::ReadyForTakeoff => "ready_for_takeoff",
            Self::InFlight => "in_flight",
        }
    }

    /// Human-readable form for text menus.
    pub fn label(self) -> &'static str {
        match self {
            Self::ColdAndDark => "Cold and dark",
            Self::Powered => "Powered",
            Self::ReadyForTakeoff => "Ready for takeoff",
            Self::InFlight => "In flight",
        }
    }
}

impl FromStr for StartMode {
    type Err = SimError;

    fn from_str(s: &str) -> Result<Self, Self::Err> {
        match s {
            "cold_and_dark" => Ok(Self::ColdAndDark),
            "powered" => Ok(Self::Powered),
            "ready_for_takeoff" => Ok(Self::ReadyForTakeoff),
            "in_flight" => Ok(Self::InFlight),
            _ => Err(invalid(format!("unknown start mode: {}", s))),
        }
    }
}

/// Coarse weather preset. These are labels, not meteorological data.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum WeatherPreset {
    Clear,
    Overcast,
    Rain,
    Thunderstorm,
    Fog,
}

impl WeatherPreset {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Clear => "clear",
            Self::Overcast => "overcast",
            Self::Rain => "rain",
            Self::Thunderstorm => "thunderstorm",
            Self::Fog => "fog",
        }
    }

    pub fn label(self) -> &'static str {
        match self {
            Self::Clear => "Clear",
            Self::Overcast => "Overcast",
            Self::Rain => "Rain",
            Self::Thunderstorm => "Thunderstorm",
            Self::Fog => "Fog",
        }
    }
}

impl FromStr for WeatherPreset {
    type Err = SimError;

    fn from_str(s: &str) -> Result<Self, Self::Err> {
        match s {
            "clear" => Ok(Self::Clear),
            "overcast" => Ok(Self::Overcast),
            "rain" => Ok(Self::Rain),
            "thunderstorm" => Ok(Self::Thunderstorm),
            "fog" => Ok(Self::Fog),
            _ => Err(invalid(format!("unknown weather preset: {}", s))),
        }
    }
}

/// Time-of-day preset used by the setup form. No clock is read.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum TimeOfDay {
    Dawn,
    Day,
    Dusk,
    Night,
}

impl TimeOfDay {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Dawn => "dawn",
            Self::Day => "day",
            Self::Dusk => "dusk",
            Self::Night => "night",
        }
    }

    pub fn label(self) -> &'static str {
        match self {
            Self::Dawn => "Dawn",
            Self::Day => "Day",
            Self::Dusk => "Dusk",
            Self::Night => "Night",
        }
    }
}

impl FromStr for TimeOfDay {
    type Err = SimError;

    fn from_str(s: &str) -> Result<Self, Self::Err> {
        match s {
            "dawn" => Ok(Self::Dawn),
            "day" => Ok(Self::Day),
            "dusk" => Ok(Self::Dusk),
            "night" => Ok(Self::Night),
            _ => Err(invalid(format!("unknown time of day: {}", s))),
        }
    }
}

/// A complete flight setup. Fields are public so a caller can build one
/// literally, but [`FlightSetup::validate`] must be called before transitioning
/// to the `Simulation` screen; the setters are the preferred way to mutate it.
#[derive(Clone, Debug, PartialEq)]
pub struct FlightSetup {
    pub airport_icao: String,
    pub runway_id: String,
    pub weather: WeatherPreset,
    pub time_of_day: TimeOfDay,
    pub start_mode: StartMode,
    pub sim_speed_factor: f64,
}

impl Default for FlightSetup {
    fn default() -> Self {
        Self {
            airport_icao: "LFPG".to_string(),
            runway_id: "08L".to_string(),
            weather: WeatherPreset::Clear,
            time_of_day: TimeOfDay::Day,
            start_mode: StartMode::ColdAndDark,
            sim_speed_factor: 1.0,
        }
    }
}

impl FlightSetup {
    pub fn new() -> Self {
        Self::default()
    }

    /// Accepts exactly four ASCII letters (case-insensitive, normalised to
    /// uppercase). Leading/trailing whitespace is ignored.
    pub fn set_airport_icao(&mut self, icao: &str) -> Result<(), SimError> {
        let normalized = validate_icao(icao)?;
        self.airport_icao = normalized;
        Ok(())
    }

    /// Accepts `01`–`36` with an optional `L`, `C` or `R` suffix.
    pub fn set_runway_id(&mut self, id: &str) -> Result<(), SimError> {
        let normalized = validate_runway(id)?;
        self.runway_id = normalized;
        Ok(())
    }

    /// Enum values are self-validating; the `Result` keeps all setters uniform.
    pub fn set_weather(&mut self, weather: WeatherPreset) -> Result<(), SimError> {
        self.weather = weather;
        Ok(())
    }

    /// Enum values are self-validating; the `Result` keeps all setters uniform.
    pub fn set_time_of_day(&mut self, time_of_day: TimeOfDay) -> Result<(), SimError> {
        self.time_of_day = time_of_day;
        Ok(())
    }

    /// Enum values are self-validating; the `Result` keeps all setters uniform.
    pub fn set_start_mode(&mut self, start_mode: StartMode) -> Result<(), SimError> {
        self.start_mode = start_mode;
        Ok(())
    }

    /// Requires a finite factor in `[0.1, 10.0]`.
    pub fn set_sim_speed_factor(&mut self, factor: f64) -> Result<(), SimError> {
        validate_speed(factor)?;
        self.sim_speed_factor = factor;
        Ok(())
    }

    /// Re-checks every field. Called automatically by
    /// `UiState::navigate(Screen::Simulation)`.
    pub fn validate(&self) -> Result<(), SimError> {
        validate_icao(&self.airport_icao)?;
        validate_runway(&self.runway_id)?;
        validate_speed(self.sim_speed_factor)?;
        Ok(())
    }

    pub fn to_json(&self) -> String {
        let mut object = JsonValue::object();
        object.insert("airport_icao", JsonValue::String(self.airport_icao.clone()));
        object.insert("runway_id", JsonValue::String(self.runway_id.clone()));
        object.insert("weather", JsonValue::String(self.weather.as_str().to_string()));
        object.insert("time_of_day", JsonValue::String(self.time_of_day.as_str().to_string()));
        object.insert("start_mode", JsonValue::String(self.start_mode.as_str().to_string()));
        object.insert("sim_speed_factor", JsonValue::Number(self.sim_speed_factor));
        json::stringify(&object)
    }

    pub fn from_json(text: &str) -> Result<Self, SimError> {
        let value = json::parse(text).map_err(invalid)?;
        let map = match value {
            JsonValue::Object(map) => map,
            _ => return Err(invalid("flight setup must be a JSON object")),
        };
        let setup = Self {
            airport_icao: field_str(&map, "airport_icao")?,
            runway_id: field_str(&map, "runway_id")?,
            weather: WeatherPreset::from_str(&field_str(&map, "weather")?)?,
            time_of_day: TimeOfDay::from_str(&field_str(&map, "time_of_day")?)?,
            start_mode: StartMode::from_str(&field_str(&map, "start_mode")?)?,
            sim_speed_factor: field_f64(&map, "sim_speed_factor")?,
        };
        setup.validate()?;
        Ok(setup)
    }
}

fn invalid(message: impl Into<String>) -> SimError {
    SimError::InvalidConfiguration(format!("flight setup: {}", message.into()))
}

fn validate_icao(icao: &str) -> Result<String, SimError> {
    let normalized = icao.trim().to_ascii_uppercase();
    if normalized.len() != 4 || !normalized.bytes().all(|b| b.is_ascii_alphabetic()) {
        return Err(invalid(format!("invalid ICAO identifier: '{}'", icao)));
    }
    Ok(normalized)
}

fn validate_runway(id: &str) -> Result<String, SimError> {
    let normalized = id.trim().to_ascii_uppercase();
    let bytes = normalized.as_bytes();
    if !(bytes.len() == 2 || bytes.len() == 3)
        || !bytes[0].is_ascii_digit()
        || !bytes[1].is_ascii_digit()
    {
        return Err(invalid(format!("invalid runway identifier: '{}'", id)));
    }
    let number = (bytes[0] - b'0') * 10 + (bytes[1] - b'0');
    if !(1..=36).contains(&number) {
        return Err(invalid(format!("runway number out of range: '{}'", id)));
    }
    if bytes.len() == 3 && !matches!(bytes[2], b'L' | b'C' | b'R') {
        return Err(invalid(format!("invalid runway suffix: '{}'", id)));
    }
    Ok(normalized)
}

fn validate_speed(factor: f64) -> Result<(), SimError> {
    if !factor.is_finite() || !(SIM_SPEED_MIN..=SIM_SPEED_MAX).contains(&factor) {
        return Err(invalid(format!(
            "simulation speed must be finite and in [{}, {}], got {}",
            SIM_SPEED_MIN, SIM_SPEED_MAX, factor
        )));
    }
    Ok(())
}

fn field_str(map: &BTreeMap<String, JsonValue>, key: &str) -> Result<String, SimError> {
    map.get(key)
        .and_then(JsonValue::as_str)
        .map(str::to_string)
        .ok_or_else(|| invalid(format!("field '{}' must be a string", key)))
}

fn field_f64(map: &BTreeMap<String, JsonValue>, key: &str) -> Result<f64, SimError> {
    map.get(key)
        .and_then(JsonValue::as_f64)
        .ok_or_else(|| invalid(format!("field '{}' must be a number", key)))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn default_is_valid() {
        assert!(FlightSetup::default().validate().is_ok());
        assert_eq!(FlightSetup::new(), FlightSetup::default());
    }

    #[test]
    fn setters_normalize_valid_values() {
        let mut setup = FlightSetup::default();
        assert!(setup.set_airport_icao(" lfpg ").is_ok());
        assert_eq!(setup.airport_icao, "LFPG");
        assert!(setup.set_runway_id("26r").is_ok());
        assert_eq!(setup.runway_id, "26R");
        assert!(setup.set_weather(WeatherPreset::Rain).is_ok());
        assert!(setup.set_time_of_day(TimeOfDay::Night).is_ok());
        assert!(setup.set_start_mode(StartMode::InFlight).is_ok());
        assert!(setup.set_sim_speed_factor(0.1).is_ok());
        assert!(setup.set_sim_speed_factor(10.0).is_ok());
        assert!(setup.validate().is_ok());
    }

    #[test]
    fn setters_reject_bad_values_without_mutating() {
        let mut setup = FlightSetup::default();
        let before = setup.clone();
        for bad in ["", "ABC", "AB12", "LFPG1", "LF G", "LFPG\nX"] {
            assert!(setup.set_airport_icao(bad).is_err(), "accepted ICAO {:?}", bad);
            assert_eq!(setup, before);
        }
        for bad in ["", "0", "00", "37", "99", "08X", "XY", "008", "8L"] {
            assert!(setup.set_runway_id(bad).is_err(), "accepted runway {:?}", bad);
            assert_eq!(setup, before);
        }
        for bad in [0.0, -1.0, 0.09, 10.01, f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            assert!(setup.set_sim_speed_factor(bad).is_err(), "accepted speed {}", bad);
            assert_eq!(setup, before);
        }
    }

    #[test]
    fn validate_rejects_directly_corrupted_fields() {
        let mut setup = FlightSetup::default();
        setup.airport_icao = "LFP!".to_string();
        assert!(setup.validate().is_err());
        let mut setup = FlightSetup::default();
        setup.runway_id = "37".to_string();
        assert!(setup.validate().is_err());
        let mut setup = FlightSetup::default();
        setup.sim_speed_factor = f64::NAN;
        assert!(setup.validate().is_err());
    }

    #[test]
    fn json_round_trip_and_rejection() {
        let mut setup = FlightSetup::default();
        setup.set_airport_icao("KJFK").unwrap();
        setup.set_runway_id("31L").unwrap();
        setup.set_weather(WeatherPreset::Fog).unwrap();
        setup.set_time_of_day(TimeOfDay::Dawn).unwrap();
        setup.set_start_mode(StartMode::ReadyForTakeoff).unwrap();
        setup.set_sim_speed_factor(2.5).unwrap();
        let json = setup.to_json();
        assert_eq!(json, setup.to_json());
        assert_eq!(FlightSetup::from_json(&json).unwrap(), setup);
        assert!(FlightSetup::from_json("{}").is_err());
        assert!(FlightSetup::from_json(&format!("{{\"airport_icao\":\"BAD\"}}")).is_err());
    }
}
