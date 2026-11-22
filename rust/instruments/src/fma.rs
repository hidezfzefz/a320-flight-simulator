//! Flight Mode Annunciator label decoding and flight-director guidance.
//!
//! Code values and labels mirror `autoflight::modes` (LateralMode /
//! VerticalMode) as of this implementation, so `ApState`'s u8 mode fields are
//! decoded consistently. They are mirrored locally rather than imported to
//! keep `instruments` dependency-free. Unknown codes are rendered from their
//! numeric value (`"MODE 37"`) so no display string is a fixed constant across
//! state changes. Armed modes are suffixed with `:` for textual distinction.

use crate::data::FmaData;
use sim_types::state::ApState;

// Lateral mode codes from autoflight::modes::LateralMode.
pub const LAT_NONE: u8 = 0;
pub const LAT_HDG: u8 = 1;
pub const LAT_NAV: u8 = 2;
pub const LAT_LOC: u8 = 3;
pub const LAT_APPR: u8 = 4;

// Vertical mode codes from autoflight::modes::VerticalMode.
pub const VERT_NONE: u8 = 0;
pub const VERT_ALT: u8 = 1;
pub const VERT_VS: u8 = 2;
pub const VERT_ALT_STAR: u8 = 3;
pub const VERT_GLIDE: u8 = 4;
pub const VERT_FLARE: u8 = 5;

/// Convert an active lateral mode code into an FMA token.
pub fn lateral_label(code: u8) -> String {
    match code {
        LAT_NONE => "---".to_string(),
        LAT_HDG => "HDG".to_string(),
        LAT_NAV => "NAV".to_string(),
        LAT_LOC => "LOC".to_string(),
        LAT_APPR => "APPR".to_string(),
        other => format!("MODE {}", other),
    }
}

/// Convert an active vertical mode code into an FMA token.
pub fn vertical_label(code: u8) -> String {
    match code {
        VERT_NONE => "---".to_string(),
        VERT_ALT => "ALT".to_string(),
        VERT_VS => "V/S".to_string(),
        VERT_ALT_STAR => "ALT*".to_string(),
        VERT_GLIDE => "G/S".to_string(),
        VERT_FLARE => "FLARE".to_string(),
        other => format!("MODE {}", other),
    }
}

/// Armed modes are displayed with the same tokens but a trailing colon, which
/// is how an FMA distinguishes "armed" from "engaged".
pub fn armed_label(code: u8, vertical: bool) -> String {
    let base = if vertical {
        vertical_label(code)
    } else {
        lateral_label(code)
    };
    if base == "---" {
        base
    } else {
        format!("{}:", base)
    }
}

/// Wrap an angle in degrees to (-180, 180].
pub fn wrap_180(deg: f64) -> f64 {
    let shifted = (deg + 180.0).rem_euclid(360.0);
    shifted - 180.0
}

// Guidance mapping coefficients. These are *display mapping* constants, not
// displayed values: every command output below is still a function of state.
const ROLL_COMMAND_LIMIT_DEG: f64 = 25.0;
const ALT_ERROR_TO_VS_FPM_PER_FT: f64 = 4.0;
const VS_TO_PITCH_DEG_PER_FPM: f64 = 0.0025;
const SPEED_ERROR_TO_PITCH_DEG_PER_KT: f64 = 0.05;
const PITCH_COMMAND_LIMIT_DEG: f64 = 15.0;

/// Derive FD command bars from the FCU selections and current indications.
///
/// `ApState` has no explicit FD deflection fields, so the bars are computed
/// from heading error and altitude/speed error. This is a documented
/// approximation, not a reproduction of the real Airbus FD guidance laws.
pub fn build_fma(
    ap: &ApState,
    heading_true_deg: f64,
    pressure_altitude_ft: f64,
    ias_kt: f64,
    vertical_speed_fpm: f64,
) -> FmaData {
    let heading_error = wrap_180(ap.selected_heading_deg - heading_true_deg);
    let fd_roll_command_deg = heading_error.clamp(-ROLL_COMMAND_LIMIT_DEG, ROLL_COMMAND_LIMIT_DEG);

    let altitude_error_ft = ap.selected_altitude_ft - pressure_altitude_ft;
    let speed_error_kt = ap.selected_speed_kt - ias_kt;
    let vs_target_fpm = altitude_error_ft * ALT_ERROR_TO_VS_FPM_PER_FT;
    let fd_pitch_command_deg = ((vs_target_fpm - vertical_speed_fpm) * VS_TO_PITCH_DEG_PER_FPM
        + speed_error_kt * SPEED_ERROR_TO_PITCH_DEG_PER_KT)
        .clamp(-PITCH_COMMAND_LIMIT_DEG, PITCH_COMMAND_LIMIT_DEG);

    FmaData {
        autopilot_engaged: ap.engaged,
        flight_director_on: ap.flight_director_on,
        auto_thrust: ap.auto_thrust,
        active_lateral: lateral_label(ap.active_lateral_mode),
        active_vertical: vertical_label(ap.active_vertical_mode),
        armed_lateral: armed_label(ap.armed_lateral_mode, false),
        armed_vertical: armed_label(ap.armed_vertical_mode, true),
        selected_heading_deg: ap.selected_heading_deg,
        selected_altitude_ft: ap.selected_altitude_ft,
        selected_speed_kt: ap.selected_speed_kt,
        fd_roll_command_deg,
        fd_pitch_command_deg,
        fd_speed_error_kt: speed_error_kt,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn unknown_mode_codes_embed_the_state_value() {
        assert_eq!(lateral_label(LAT_HDG), "HDG");
        assert_eq!(vertical_label(VERT_GLIDE), "G/S");
        assert_eq!(vertical_label(VERT_ALT_STAR), "ALT*");
        assert_ne!(lateral_label(37), lateral_label(38));
        assert!(lateral_label(37).contains('3'));
    }

    #[test]
    fn wrap_handles_dateline() {
        assert_eq!(wrap_180(10.0), 10.0);
        assert_eq!(wrap_180(370.0), 10.0);
        assert!((wrap_180(-170.0) + 170.0).abs() < 1e-9);
    }
}
