//! Autoflight mode codes and FMA (Flight Mode Annunciator) strings.
//!
//! The codes are the values written into `sim_types::ApState`'s u8 fields and
//! are therefore part of this crate's public surface (instruments decode them).
//! The values are *simulator-defined*; they are not copied from any proprietary
//! Airbus documentation. See README.md for the fidelity statement.

#![forbid(unsafe_code)]

/// Lateral modes announced on the FMA. `#[repr(u8)]` because these values are
/// stored directly in `ApState::active_lateral_mode` / `armed_lateral_mode`.
#[repr(u8)]
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum LateralMode {
    None = 0,
    /// Heading select (FCU heading).
    Hdg = 1,
    /// Navigation: track the active FMS waypoint bearing.
    Nav = 2,
    /// Localizer / approach course captured.
    Loc = 3,
    /// Approach armed (LOC + GLIDE armed together).
    Apr = 4,
}

impl LateralMode {
    /// Numeric code stored in `ApState`.
    pub const fn code(self) -> u8 {
        self as u8
    }
    /// Decode a code from `ApState`; unknown codes map to `None`.
    pub const fn from_code(code: u8) -> Self {
        match code {
            1 => Self::Hdg,
            2 => Self::Nav,
            3 => Self::Loc,
            4 => Self::Apr,
            _ => Self::None,
        }
    }
    /// Human-readable FMA annunciation.
    pub const fn fma(self) -> &'static str {
        match self {
            Self::None => "",
            Self::Hdg => "HDG",
            Self::Nav => "NAV",
            Self::Loc => "LOC",
            Self::Apr => "APPR",
        }
    }
}

/// Vertical modes announced on the FMA.
#[repr(u8)]
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum VerticalMode {
    None = 0,
    /// Altitude hold.
    Alt = 1,
    /// Vertical speed select.
    Vs = 2,
    /// FCU altitude capture ("ALT*").
    AltStar = 3,
    /// Glide slope / approach descent ("G/S").
    Glide = 4,
    /// Flare (short final).
    Flare = 5,
}

impl VerticalMode {
    pub const fn code(self) -> u8 {
        self as u8
    }
    pub const fn from_code(code: u8) -> Self {
        match code {
            1 => Self::Alt,
            2 => Self::Vs,
            3 => Self::AltStar,
            4 => Self::Glide,
            5 => Self::Flare,
            _ => Self::None,
        }
    }
    pub const fn fma(self) -> &'static str {
        match self {
            Self::None => "",
            Self::Alt => "ALT",
            Self::Vs => "V/S",
            Self::AltStar => "ALT*",
            Self::Glide => "G/S",
            Self::Flare => "FLARE",
        }
    }
}

/// Raw u8 constants for consumers that read `ApState` without depending on the
/// enums (e.g. an instrument crate decoding telemetry).
pub const LAT_NONE: u8 = LateralMode::None.code();
pub const LAT_HDG: u8 = LateralMode::Hdg.code();
pub const LAT_NAV: u8 = LateralMode::Nav.code();
pub const LAT_LOC: u8 = LateralMode::Loc.code();
pub const LAT_APPR: u8 = LateralMode::Apr.code();

pub const VERT_NONE: u8 = VerticalMode::None.code();
pub const VERT_ALT: u8 = VerticalMode::Alt.code();
pub const VERT_VS: u8 = VerticalMode::Vs.code();
pub const VERT_ALT_STAR: u8 = VerticalMode::AltStar.code();
pub const VERT_GLIDE: u8 = VerticalMode::Glide.code();
pub const VERT_FLARE: u8 = VerticalMode::Flare.code();

/// Decode a lateral code stored in `ApState` into an FMA string.
pub fn lateral_mode_name(code: u8) -> &'static str {
    LateralMode::from_code(code).fma()
}

/// Decode a vertical code stored in `ApState` into an FMA string.
pub fn vertical_mode_name(code: u8) -> &'static str {
    VerticalMode::from_code(code).fma()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn codes_round_trip_and_fma_strings() {
        for m in [
            LateralMode::None,
            LateralMode::Hdg,
            LateralMode::Nav,
            LateralMode::Loc,
            LateralMode::Apr,
        ] {
            assert_eq!(LateralMode::from_code(m.code()), m);
        }
        for m in [
            VerticalMode::None,
            VerticalMode::Alt,
            VerticalMode::Vs,
            VerticalMode::AltStar,
            VerticalMode::Glide,
            VerticalMode::Flare,
        ] {
            assert_eq!(VerticalMode::from_code(m.code()), m);
        }
        assert_eq!(lateral_mode_name(LAT_HDG), "HDG");
        assert_eq!(vertical_mode_name(VERT_ALT_STAR), "ALT*");
        assert_eq!(vertical_mode_name(VERT_GLIDE), "G/S");
        assert_eq!(VerticalMode::Flare.fma(), "FLARE");
        assert_eq!(LateralMode::from_code(99), LateralMode::None);
    }
}
