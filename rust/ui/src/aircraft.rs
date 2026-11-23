//! Aircraft catalogue for the selection screen.
//!
//! The simulator supports exactly one airframe. The catalogue is intentionally
//! a one-entry table so the UI can render an explicit, clearly labelled
//! selection and reject every unsupported aircraft name. No performance or
//! certification claim is made by the label.

#![forbid(unsafe_code)]

use sim_types::SimError;
use std::str::FromStr;

/// The only supported aircraft.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum AircraftId {
    A320,
}

impl AircraftId {
    pub const ALL: [Self; 1] = [Self::A320];
    pub const COUNT: usize = 1;

    /// Stable machine-readable identifier.
    pub fn as_str(self) -> &'static str {
        match self {
            Self::A320 => "A320",
        }
    }

    /// Unambiguous human-readable label used by the selection screen.
    pub const fn label(self) -> &'static str {
        match self {
            Self::A320 => "Airbus A320 (CFM56-5B)",
        }
    }

    /// Short note shown under the label. The engine model is an engineering
    /// estimate, not a certified CFM56-5B performance deck.
    pub const fn note(self) -> &'static str {
        match self {
            Self::A320 => "CFM56-5B class engine model (estimated) - non-certified simulation",
        }
    }
}

impl FromStr for AircraftId {
    type Err = SimError;

    fn from_str(s: &str) -> Result<Self, Self::Err> {
        let normalized = s.trim().to_ascii_lowercase();
        if is_a320_spelling(&normalized) {
            Ok(Self::A320)
        } else {
            Err(invalid(format!(
                "only the Airbus A320 is supported, got '{}'",
                s
            )))
        }
    }
}

/// One row of the selection catalogue.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct AircraftInfo {
    pub id: AircraftId,
    pub label: &'static str,
    pub note: &'static str,
}

pub const A320: AircraftInfo = AircraftInfo {
    id: AircraftId::A320,
    label: AircraftId::A320.label(),
    note: AircraftId::A320.note(),
};

/// Stable catalogue order for menus.
pub const AIRCRAFT_CATALOG: &[AircraftInfo] = &[A320];

/// Case-insensitive lookup, also accepting the long label.
pub fn aircraft_by_id(id: &str) -> Option<&'static AircraftInfo> {
    let normalized = id.trim().to_ascii_lowercase();
    if is_a320_spelling(&normalized) {
        AIRCRAFT_CATALOG.first()
    } else {
        None
    }
}

/// Accepted spellings, already lowercased by the caller.
fn is_a320_spelling(normalized: &str) -> bool {
    matches!(
        normalized,
        "a320"
            | "airbus a320"
            | "a320 cfm56-5b"
            | "airbus a320 cfm56-5b"
            | "airbus a320 (cfm56-5b)"
    )
}

/// Validates and normalises a requested aircraft id.
pub fn parse_aircraft_id(id: &str) -> Result<AircraftId, SimError> {
    AircraftId::from_str(id)
}

/// True for the one supported aircraft.
pub fn is_supported(id: &str) -> bool {
    aircraft_by_id(id).is_some()
}

fn invalid(message: impl Into<String>) -> SimError {
    SimError::InvalidConfiguration(format!("ui: aircraft selection: {}", message.into()))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn catalogue_has_only_a320_and_is_clearly_labelled() {
        assert_eq!(AIRCRAFT_CATALOG.len(), 1);
        assert_eq!(AIRCRAFT_CATALOG[0].id, AircraftId::A320);
        assert!(AIRCRAFT_CATALOG[0].label.contains("Airbus A320"));
        assert!(AIRCRAFT_CATALOG[0].note.contains("estimated"));
    }

    #[test]
    fn accepts_only_a320_spellings() {
        for ok in ["A320", " a320 ", "Airbus A320", "A320 CFM56-5B"] {
            assert_eq!(parse_aircraft_id(ok).unwrap(), AircraftId::A320, "{}", ok);
            assert!(is_supported(ok));
        }
        for bad in ["", "B737", "A321", "a380", "A320 Neo", "ATR72"] {
            assert!(parse_aircraft_id(bad).is_err(), "{}", bad);
            assert!(!is_supported(bad));
        }
        assert_eq!(parse_aircraft_id("a320").unwrap().label(), "Airbus A320 (CFM56-5B)");
    }
}
