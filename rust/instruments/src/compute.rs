//! Pure computation: `AircraftState` in, `InstrumentData` out.
//!
//! No I/O, no global state, no mutation, no wall-clock reads. Every displayed
//! number is a function of the supplied state. Where a source value is absent
//! or unusable (e.g. a zero-length quaternion) the fallback is recorded in
//! `InstrumentData::notes`.

use crate::alerts::{build_alerts, PA_PER_PSI};
use crate::data::*;
use crate::fma::build_fma;
use sim_types::state::{AircraftState, A320PhysicsState};
use sim_types::units::{
    m_s_to_kt, m_to_ft, rad_to_deg, G0, LAPSE_K_PER_M, M_TO_FT, P0_PA, R_AIR, T0_K,
};

/// Compressible subsonic impact-pressure ratio qc/qbar, used to turn EAS into
/// IAS. At M=0 the limit is 1, so IAS == EAS in incompressible flow.
///
/// Approximation: perfect gas, gamma = 1.4, no position/installation error and
/// no transonic shock effects (the airframe is limited to subsonic flight).
fn impact_pressure_ratio(mach: f64) -> f64 {
    if mach.abs() < 1e-9 {
        return 1.0;
    }
    let m2 = mach * mach;
    let ratio = ((1.0 + 0.2 * m2).powf(3.5) - 1.0) / (0.7 * m2);
    if ratio.is_finite() && ratio > 0.0 {
        ratio.sqrt()
    } else {
        1.0
    }
}

/// ISA inversion: pressure (Pa) to pressure altitude (m).
///
/// h = (T0 / L) * [1 - (p / P0)^(R*L/g)]
fn pressure_altitude_m(static_pressure_pa: f64) -> Option<f64> {
    if static_pressure_pa <= 0.0 || !static_pressure_pa.is_finite() {
        return None;
    }
    let ratio = static_pressure_pa / P0_PA;
    let altitude = (T0_K / LAPSE_K_PER_M)
        * (1.0 - ratio.powf(R_AIR * LAPSE_K_PER_M / G0));
    if altitude.is_finite() {
        Some(altitude)
    } else {
        None
    }
}

/// Extract pitch, roll and yaw in degrees from a scalar-first [w, x, y, z]
/// quaternion rotating body axes into NED (the convention declared in
/// `cpp/include/a320_internal.hpp`). Returns `None` for a degenerate quaternion.
fn quat_to_euler_deg(q: [f64; 4]) -> Option<(f64, f64, f64)> {
    let norm = (q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]).sqrt();
    if !norm.is_finite() || norm < 1e-12 {
        return None;
    }
    let (w, x, y, z) = (q[0] / norm, q[1] / norm, q[2] / norm, q[3] / norm);
    // NED 3-2-1 Euler angles from the body->NED rotation matrix.
    let sin_pitch = (2.0 * (w * y - x * z)).clamp(-1.0, 1.0);
    let pitch = sin_pitch.asin();
    let roll = (2.0 * (w * x + y * z)).atan2(1.0 - 2.0 * (x * x + y * y));
    let yaw = (2.0 * (w * z + x * y)).atan2(1.0 - 2.0 * (y * y + z * z));
    // Compass convention: 0..360 deg rather than atan2's (-180, 180].
    Some((rad_to_deg(pitch), rad_to_deg(roll), rad_to_deg(yaw).rem_euclid(360.0)))
}

/// Decode the fixed-size waypoint callsign. Empty slots yield a default label,
/// which is recorded as a missing-optional-data fallback by the caller.
fn waypoint_label(bytes: &[u8; 8]) -> String {
    let label: String = bytes
        .iter()
        .take_while(|&&b| b != 0)
        .map(|&b| (b as char).to_ascii_uppercase())
        .collect();
    if label.is_empty() {
        "----".to_string()
    } else {
        label
    }
}

fn gear_status(position: f64, down_and_locked: &[bool; 3]) -> String {
    if down_and_locked.iter().all(|&locked| locked) {
        "DOWN".to_string()
    } else if position >= 0.999 {
        "DOWN (NOT LOCKED)".to_string()
    } else if position <= 0.001 {
        "UP".to_string()
    } else {
        "TRANSIT".to_string()
    }
}

fn compute_airspeed(physics: &A320PhysicsState, state: &AircraftState, notes: &mut Vec<String>) -> AirspeedData {
    if physics.eas_m_s < 0.0 || physics.tas_m_s < 0.0 {
        notes.push("negative airspeed from physics; displayed as provided".to_string());
    }
    if physics.mach < 0.0 || physics.mach >= 1.0 {
        notes.push("mach outside subsonic range; IAS compressibility correction is extrapolated".to_string());
    }
    AirspeedData {
        ias_kt: m_s_to_kt(physics.eas_m_s * impact_pressure_ratio(physics.mach)),
        eas_kt: m_s_to_kt(physics.eas_m_s),
        tas_kt: m_s_to_kt(physics.tas_m_s),
        mach: physics.mach,
        ground_speed_kt: state.nav.ground_speed_kt,
    }
}

fn compute_altitude(physics: &A320PhysicsState, notes: &mut Vec<String>) -> AltitudeData {
    let geometric_m = physics.altitude_m();
    let pressure_altitude_m = match pressure_altitude_m(physics.pressure_pa) {
        Some(h) => h,
        None => {
            notes.push("invalid static pressure; pressure altitude fell back to geometric altitude from position_ned".to_string());
            geometric_m
        }
    };
    let radio_m = geometric_m - physics.ground_elevation_m;
    if radio_m < 0.0 {
        notes.push("radio altitude below terrain datum; clamped to 0 ft".to_string());
    }
    AltitudeData {
        pressure_altitude_ft: m_to_ft(pressure_altitude_m),
        radio_altitude_ft: (radio_m * M_TO_FT).max(0.0),
        geometric_altitude_m: geometric_m,
        vertical_speed_fpm: -physics.velocity_ned[2] * M_TO_FT * 60.0,
    }
}

fn compute_attitude(physics: &A320PhysicsState, state: &AircraftState, notes: &mut Vec<String>) -> AttitudeData {
    let (pitch_deg, roll_deg, quat_yaw_deg) = match quat_to_euler_deg(physics.quat) {
        Some(angles) => angles,
        None => {
            notes.push("degenerate quaternion; attitude fell back to 0 deg".to_string());
            (0.0, 0.0, 0.0)
        }
    };
    // Heading comes from navigation, not from the quaternion: nav owns the
    // heading/track solution. The quaternion yaw is exposed as a cross-check.
    AttitudeData {
        pitch_deg,
        roll_deg,
        heading_true_deg: state.nav.heading_true_deg,
        quat_yaw_deg,
        track_deg: state.nav.track_deg,
        load_factor_g: physics.g_load,
        alpha_deg: rad_to_deg(physics.alpha_rad),
        beta_deg: rad_to_deg(physics.beta_rad),
    }
}

fn compute_engines(state: &AircraftState) -> [EngineDisplay; 2] {
    let mut out: [EngineDisplay; 2] = std::array::from_fn(|_| EngineDisplay::default());
    for (i, engine) in state.engines.iter().enumerate() {
        out[i] = EngineDisplay {
            n1_percent: engine.n1,
            n2_percent: engine.n2,
            egt_c: engine.egt_c,
            fuel_flow_kg_s: engine.fuel_flow_kg_s,
            fuel_flow_kg_h: engine.fuel_flow_kg_s * 3600.0,
            thrust_n: engine.thrust_n,
            running: engine.running,
            fuel_on: engine.fuel_on,
        };
    }
    out
}

/// Compute the complete display snapshot. Deterministic and side-effect free.
pub fn compute_instruments(state: &AircraftState) -> InstrumentData {
    let mut notes: Vec<String> = Vec::new();
    let physics = &state.physics;

    let airspeed = compute_airspeed(physics, state, &mut notes);
    let altitude = compute_altitude(physics, &mut notes);
    let attitude = compute_attitude(physics, state, &mut notes);
    let fma = build_fma(
        &state.autoflight,
        attitude.heading_true_deg,
        altitude.pressure_altitude_ft,
        airspeed.ias_kt,
        altitude.vertical_speed_fpm,
    );

    let waypoint = waypoint_label(&state.nav.active_waypoint);
    if waypoint == "----" {
        notes.push("active waypoint unavailable; displayed as ----".to_string());
    }
    notes.push("magnetic variation not modelled; heading is true heading from nav".to_string());
    notes.push("FD command bars are derived from FCU selections, not a full Airbus guidance law".to_string());
    notes.push("warning bit assignments follow instruments::alerts::warning_bits (convention)".to_string());

    let alerts = build_alerts(state);
    let master_warning = alerts.iter().any(|a| a.severity == AlertSeverity::Warning);
    let master_caution = alerts.iter().any(|a| a.severity == AlertSeverity::Caution);

    InstrumentData {
        time_s: state.t,
        airspeed,
        altitude,
        attitude,
        fma,
        engines: compute_engines(state),
        fuel: FuelDisplay {
            total_kg: state.fuel.total_kg,
            total_lb: state.fuel.total_kg * sim_types::units::KG_TO_LB,
            outer_left_kg: state.fuel.outer_left_kg,
            inner_left_kg: state.fuel.inner_left_kg,
            center_kg: state.fuel.center_kg,
            inner_right_kg: state.fuel.inner_right_kg,
            outer_right_kg: state.fuel.outer_right_kg,
            pumps_on: state.fuel.pumps_on,
        },
        gear: GearDisplay {
            position: state.gear.position,
            doors_open: state.gear.doors_open,
            down_and_locked: state.gear.down_and_locked,
            brakes: state.gear.brakes,
            parking_brake: state.gear.parking_brake,
            status: gear_status(state.gear.position, &state.gear.down_and_locked),
        },
        electrical: ElectricalDisplay {
            battery_v: state.electrical.battery_v,
            battery_soc: state.electrical.battery_soc,
            ac_bus_1_v: state.electrical.ac_bus_1_v,
            ac_bus_2_v: state.electrical.ac_bus_2_v,
            dc_bus_1_v: state.electrical.dc_bus_1_v,
            dc_bus_2_v: state.electrical.dc_bus_2_v,
            apu_running: state.electrical.apu_running,
            apu_gen_on: state.electrical.apu_gen_on,
            external_power: state.electrical.external_power,
            gen_1_on: state.electrical.gen_1_on,
            gen_2_on: state.electrical.gen_2_on,
        },
        hydraulic: HydraulicDisplay {
            green_pa: state.hydraulic.pressure_pa[0],
            yellow_pa: state.hydraulic.pressure_pa[1],
            blue_pa: state.hydraulic.pressure_pa[2],
            green_psi: state.hydraulic.pressure_pa[0] / PA_PER_PSI,
            yellow_psi: state.hydraulic.pressure_pa[1] / PA_PER_PSI,
            blue_psi: state.hydraulic.pressure_pa[2] / PA_PER_PSI,
        },
        navigation: NavigationDisplay {
            latitude_deg: state.nav.latitude_deg,
            longitude_deg: state.nav.longitude_deg,
            active_waypoint: waypoint,
            route_len: state.nav.route_len,
            wind_direction_deg: state.weather.wind_direction_deg,
            wind_speed_kt: state.weather.wind_speed_kt,
            outside_air_temp_c: state.weather.temperature_c,
            visibility_m: state.weather.visibility_m,
            qnh_pa: state.weather.qnh_pa,
        },
        alerts,
        master_warning,
        master_caution,
        notes,
    }
}
