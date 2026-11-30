//! Demonstration airport / runway catalogue used by the flight-setup flow.
//!
//! This is **not** navigation data: it is a small fixed list of well-known
//! ICAO locations and runway identifiers so the selection screen can validate
//! a choice against something more useful than string format. The only airport
//! dataset shipped with the simulator is `data/airports/ksfo.json`; entries for
//! other airports are labelled placeholders. No runway length, heading or
//! procedure here should be treated as authoritative.

#![forbid(unsafe_code)]

/// One selectable runway. `heading_deg` and `length_m` are display hints only.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct RunwayInfo {
    pub id: &'static str,
    pub heading_deg: u16,
    pub length_m: u32,
}

/// One selectable airport and its runways.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct AirportInfo {
    pub icao: &'static str,
    pub name: &'static str,
    pub runways: &'static [RunwayInfo],
}

pub const KSFO: AirportInfo = AirportInfo {
    icao: "KSFO",
    name: "San Francisco International Airport",
    runways: &[
        RunwayInfo { id: "01L", heading_deg: 10, length_m: 3618 },
        RunwayInfo { id: "01R", heading_deg: 10, length_m: 2865 },
        RunwayInfo { id: "10L", heading_deg: 100, length_m: 3189 },
        RunwayInfo { id: "10R", heading_deg: 100, length_m: 3618 },
        RunwayInfo { id: "19L", heading_deg: 190, length_m: 2865 },
        RunwayInfo { id: "19R", heading_deg: 190, length_m: 3618 },
        RunwayInfo { id: "28L", heading_deg: 280, length_m: 3618 },
        RunwayInfo { id: "28R", heading_deg: 280, length_m: 3189 },
    ],
};

pub const LFPG: AirportInfo = AirportInfo {
    icao: "LFPG",
    name: "Paris Charles de Gaulle (placeholder entry)",
    runways: &[
        RunwayInfo { id: "08L", heading_deg: 80, length_m: 3460 },
        RunwayInfo { id: "08R", heading_deg: 80, length_m: 2700 },
        RunwayInfo { id: "09L", heading_deg: 90, length_m: 3600 },
        RunwayInfo { id: "09R", heading_deg: 90, length_m: 2700 },
        RunwayInfo { id: "26L", heading_deg: 260, length_m: 2700 },
        RunwayInfo { id: "26R", heading_deg: 260, length_m: 3460 },
        RunwayInfo { id: "27L", heading_deg: 270, length_m: 2700 },
        RunwayInfo { id: "27R", heading_deg: 270, length_m: 3600 },
    ],
};

pub const KJFK: AirportInfo = AirportInfo {
    icao: "KJFK",
    name: "New York John F. Kennedy (placeholder entry)",
    runways: &[
        RunwayInfo { id: "04L", heading_deg: 40, length_m: 3437 },
        RunwayInfo { id: "04R", heading_deg: 40, length_m: 2560 },
        RunwayInfo { id: "13L", heading_deg: 130, length_m: 3170 },
        RunwayInfo { id: "13R", heading_deg: 130, length_m: 3681 },
        RunwayInfo { id: "22L", heading_deg: 220, length_m: 2560 },
        RunwayInfo { id: "22R", heading_deg: 220, length_m: 3437 },
        RunwayInfo { id: "31L", heading_deg: 310, length_m: 3681 },
        RunwayInfo { id: "31R", heading_deg: 310, length_m: 3170 },
    ],
};

pub const EGLL: AirportInfo = AirportInfo {
    icao: "EGLL",
    name: "London Heathrow (placeholder entry)",
    runways: &[
        RunwayInfo { id: "09L", heading_deg: 90, length_m: 3902 },
        RunwayInfo { id: "09R", heading_deg: 90, length_m: 3658 },
        RunwayInfo { id: "27L", heading_deg: 270, length_m: 3658 },
        RunwayInfo { id: "27R", heading_deg: 270, length_m: 3902 },
    ],
};

pub const KSEA: AirportInfo = AirportInfo {
    icao: "KSEA",
    name: "Seattle–Tacoma International",
    runways: &[
        RunwayInfo { id: "16C", heading_deg: 180, length_m: 2873 },
        RunwayInfo { id: "34C", heading_deg: 0, length_m: 2873 },
        RunwayInfo { id: "16L", heading_deg: 180, length_m: 3627 },
        RunwayInfo { id: "34R", heading_deg: 0, length_m: 3627 },
        RunwayInfo { id: "16R", heading_deg: 180, length_m: 2591 },
        RunwayInfo { id: "34L", heading_deg: 0, length_m: 2591 },
    ],
};

/// Stable catalogue order for menus.
pub const AIRPORTS: &[AirportInfo] = &[KSFO, LFPG, KJFK, EGLL, KSEA];

/// Case-insensitive ICAO lookup.
pub fn airport_by_icao(icao: &str) -> Option<&'static AirportInfo> {
    let normalized = icao.trim().to_ascii_uppercase();
    AIRPORTS.iter().find(|a| a.icao == normalized)
}

/// Runway lookup within a selected airport, case-insensitive.
pub fn runway_by_id(airport: &'static AirportInfo, id: &str) -> Option<&'static RunwayInfo> {
    let normalized = id.trim().to_ascii_uppercase();
    airport.runways.iter().find(|r| r.id == normalized)
}

pub fn is_known_airport(icao: &str) -> bool {
    airport_by_icao(icao).is_some()
}

pub fn is_known_runway(icao: &str, id: &str) -> bool {
    airport_by_icao(icao)
        .and_then(|airport| runway_by_id(airport, id))
        .is_some()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn catalogue_is_consistent_and_covers_the_default() {
        assert_eq!(AIRPORTS.len(), 5);
        let mut icaos = std::collections::HashSet::new();
        for airport in AIRPORTS {
            assert!(icaos.insert(airport.icao));
            assert!(airport.icao.len() == 4);
            assert!(!airport.runways.is_empty());
            for runway in airport.runways {
                assert!(runway.id.len() >= 2);
                // 0 deg is a valid true heading (due north).
                assert!((0..360).contains(&runway.heading_deg));
                assert!(runway.length_m > 0);
            }
        }
        assert!(is_known_runway("LFPG", "08L"));
        assert!(is_known_runway("ksfo", "28r"));
        assert!(!is_known_airport("ZZZZ"));
        assert!(!is_known_runway("KSFO", "08L"));
        assert!(!is_known_runway("ZZZZ", "08L"));
    }

    #[test]
    fn runway_lookup_is_case_insensitive() {
        let ksfo = airport_by_icao("ksfo").unwrap();
        assert_eq!(runway_by_id(ksfo, "01l").unwrap().id, "01L");
        assert!(runway_by_id(ksfo, "99L").is_none());
    }
}
