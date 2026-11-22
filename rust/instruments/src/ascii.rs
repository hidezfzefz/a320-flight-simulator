//! Terminal renderers for developer mode. Pure string formatting; no I/O.

use crate::data::InstrumentData;
use crate::views::DisplayView;

fn signed(value: f64, digits: usize) -> String {
    let sign = if value >= 0.0 { '+' } else { '-' };
    format!("{}{:.*}", sign, digits, value.abs())
}

/// Compact single-screen PFD rendered as text. All values come from the
/// supplied snapshot; this function never reaches into `AircraftState` itself.
pub fn render_pfd_ascii(d: &InstrumentData) -> String {
    let mut out = String::new();
    out.push_str("=== PFD (ASCII) ===\n");
    out.push_str(&format!(
        "SPEED   IAS {:>7.1} kt  EAS {:>7.1} kt  TAS {:>7.1} kt  MACH {:.3}  GS {:>7.1} kt\n",
        d.airspeed.ias_kt,
        d.airspeed.eas_kt,
        d.airspeed.tas_kt,
        d.airspeed.mach,
        d.airspeed.ground_speed_kt
    ));
    out.push_str(&format!(
        "ATT     PITCH {} deg  ROLL {} deg  G {:.2} g  AOA {:.1} deg\n",
        signed(d.attitude.pitch_deg, 1),
        signed(d.attitude.roll_deg, 1),
        d.attitude.load_factor_g,
        d.attitude.alpha_deg
    ));
    out.push_str(&format!(
        "ALT     PRESS {:>6.0} ft  RADIO {:>6.0} ft  V/S {} fpm\n",
        d.altitude.pressure_altitude_ft,
        d.altitude.radio_altitude_ft,
        signed(d.altitude.vertical_speed_fpm, 0)
    ));
    out.push_str(&format!(
        "HDG     TRUE {:>6.1} deg  TRACK {:>6.1} deg\n",
        d.attitude.heading_true_deg, d.attitude.track_deg
    ));
    out.push_str(&format!(
        "FD      ROLL {} deg  PITCH {} deg\n",
        signed(d.fma.fd_roll_command_deg, 1),
        signed(d.fma.fd_pitch_command_deg, 1)
    ));
    out.push_str(&format!(
        "FMA     AP {}  FD {}  A/THR {}  LAT {}  VERT {}\n",
        if d.fma.autopilot_engaged { "ON " } else { "OFF" },
        if d.fma.flight_director_on { "ON " } else { "OFF" },
        if d.fma.auto_thrust { "ON " } else { "OFF" },
        d.fma.active_lateral,
        d.fma.active_vertical
    ));
    out
}

/// Generic ASCII dump of any structured view (useful for ND/ECAM debugging).
pub fn render_view_ascii(view: &DisplayView) -> String {
    let mut out = format!("=== {} ===\n", view.title);
    for group in &view.groups {
        out.push_str(&format!("[{}]\n", group.title));
        for field in &group.fields {
            let unit = if field.unit.is_empty() {
                String::new()
            } else {
                format!(" {}", field.unit)
            };
            out.push_str(&format!(
                "  {:<12} {:>12}{}\n",
                field.label, field.value, unit
            ));
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn signed_formats_both_directions() {
        assert_eq!(signed(5.0, 1), "+5.0");
        assert_eq!(signed(-5.0, 1), "-5.0");
    }
}
