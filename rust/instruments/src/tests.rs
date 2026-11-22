//! Tests: every displayed value must track its source state field, and the
//! ASCII/structured views must expose those values.

use crate::*;
use sim_types::state::{AircraftState, ApState, A320PhysicsState, EngineSummary};
use sim_types::traits::Subsystem;
use sim_types::units::{deg_to_rad, rad_to_deg};

/// Build a quaternion (scalar-first, body->NED) from NED Euler angles.
fn euler_quat(roll_deg: f64, pitch_deg: f64, yaw_deg: f64) -> [f64; 4] {
    let (cr, sr) = ((deg_to_rad(roll_deg) / 2.0).cos(), (deg_to_rad(roll_deg) / 2.0).sin());
    let (cp, sp) = ((deg_to_rad(pitch_deg) / 2.0).cos(), (deg_to_rad(pitch_deg) / 2.0).sin());
    let (cy, sy) = ((deg_to_rad(yaw_deg) / 2.0).cos(), (deg_to_rad(yaw_deg) / 2.0).sin());
    [
        cr * cp * cy + sr * sp * sy,
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
    ]
}

fn baseline_state() -> AircraftState {
    let mut s = AircraftState::default();
    s.t = 12.5;

    let mut physics = A320PhysicsState::parked();
    physics.quat = euler_quat(-3.0, 5.0, 270.0);
    physics.position_ned = [100.0, -40.0, -3000.0];
    physics.velocity_ned = [80.0, 5.0, -5.0];
    physics.eas_m_s = 120.0;
    physics.tas_m_s = 132.0;
    physics.mach = 0.45;
    physics.pressure_pa = 80_000.0;
    physics.alpha_rad = 0.05;
    physics.beta_rad = -0.02;
    physics.g_load = 1.10;
    physics.ground_elevation_m = 100.0;
    s.physics = physics;

    s.engines = [
        EngineSummary {
            n1: 82.0,
            n2: 91.0,
            egt_c: 610.0,
            fuel_flow_kg_s: 0.45,
            thrust_n: 45_000.0,
            running: true,
            fuel_on: true,
            ..EngineSummary::default()
        },
        EngineSummary {
            n1: 83.5,
            n2: 92.0,
            egt_c: 615.0,
            fuel_flow_kg_s: 0.46,
            thrust_n: 46_000.0,
            running: true,
            fuel_on: true,
            ..EngineSummary::default()
        },
    ];

    s.electrical.ac_bus_1_v = 115.0;
    s.electrical.ac_bus_2_v = 114.0;
    s.electrical.dc_bus_1_v = 28.0;
    s.electrical.dc_bus_2_v = 27.5;
    s.electrical.battery_v = 26.0;
    s.electrical.battery_soc = 0.95;
    s.electrical.gen_1_on = true;
    s.electrical.gen_2_on = true;

    s.fuel.total_kg = 7_000.0;
    s.fuel.outer_left_kg = 800.0;
    s.fuel.inner_left_kg = 1_900.0;
    s.fuel.center_kg = 1_600.0;
    s.fuel.inner_right_kg = 1_900.0;
    s.fuel.outer_right_kg = 800.0;
    s.fuel.pumps_on = true;

    s.hydraulic.pressure_pa = [18e6, 17e6, 16e6];

    s.gear.position = 1.0;
    s.gear.doors_open = 0.0;
    s.gear.down_and_locked = [true, true, true];
    s.gear.brakes = [0.0, 0.0];
    s.gear.parking_brake = false;

    s.autoflight = ApState {
        engaged: true,
        flight_director_on: true,
        auto_thrust: false,
        selected_heading_deg: 280.0,
        selected_altitude_ft: 6500.0,
        selected_speed_kt: 130.0,
        active_lateral_mode: fma::LAT_HDG,
        active_vertical_mode: fma::VERT_ALT,
        armed_lateral_mode: fma::LAT_NAV,
        armed_vertical_mode: fma::VERT_GLIDE,
    };

    s.nav.heading_true_deg = 270.0;
    s.nav.track_deg = 268.0;
    s.nav.ground_speed_kt = 250.0;
    s.nav.latitude_deg = 45.0;
    s.nav.longitude_deg = 7.0;
    s.nav.active_waypoint = *b"ABCD\0\0\0\0";
    s.nav.route_len = 3;

    s.weather.wind_direction_deg = 240.0;
    s.weather.wind_speed_kt = 20.0;
    s.weather.temperature_c = -12.0;
    s.weather.visibility_m = 9_000.0;
    s.weather.qnh_pa = 101_000.0;

    s
}

fn perturbed_state() -> AircraftState {
    let mut s = baseline_state();
    s.t += 7.0;
    s.physics.quat = euler_quat(8.0, -6.0, 100.0);
    s.physics.position_ned = [200.0, 60.0, -4_500.0];
    s.physics.velocity_ned = [90.0, -5.0, -1.0];
    s.physics.eas_m_s = 145.0;
    s.physics.tas_m_s = 160.0;
    s.physics.mach = 0.58;
    s.physics.pressure_pa = 72_000.0;
    s.physics.alpha_rad = 0.09;
    s.physics.beta_rad = 0.04;
    s.physics.g_load = 1.45;
    s.physics.ground_elevation_m = 250.0;

    s.engines[0].n1 += 8.0;
    s.engines[0].egt_c += 40.0;
    s.engines[0].fuel_flow_kg_s += 0.10;
    s.engines[1].n1 += 7.0;
    s.engines[1].egt_c += 35.0;
    s.engines[1].fuel_flow_kg_s += 0.09;

    s.electrical.ac_bus_1_v = 118.0;
    s.electrical.dc_bus_1_v = 29.0;
    s.electrical.battery_v = 25.0;
    s.electrical.apu_gen_on = true;

    s.fuel.total_kg = 4_000.0;
    s.fuel.center_kg = 900.0;

    s.hydraulic.pressure_pa = [12e6, 14e6, 10e6];

    s.gear.position = 0.4;
    s.gear.doors_open = 0.8;
    s.gear.down_and_locked = [false, false, false];
    s.gear.brakes = [0.3, 0.3];
    s.gear.parking_brake = true;

    s.autoflight.engaged = false;
    s.autoflight.flight_director_on = false;
    s.autoflight.auto_thrust = true;
    s.autoflight.selected_heading_deg = 110.0;
    s.autoflight.selected_altitude_ft = 20_000.0;
    s.autoflight.selected_speed_kt = 180.0;
    s.autoflight.active_lateral_mode = fma::LAT_NAV;
    s.autoflight.active_vertical_mode = fma::VERT_VS;
    s.autoflight.armed_lateral_mode = fma::LAT_APPR;
    s.autoflight.armed_vertical_mode = fma::VERT_ALT_STAR;

    s.nav.heading_true_deg = 110.0;
    s.nav.track_deg = 112.0;
    s.nav.ground_speed_kt = 300.0;
    s.nav.latitude_deg = 46.5;
    s.nav.longitude_deg = 8.5;
    s.nav.active_waypoint = *b"EFGH\0\0\0\0";
    s.nav.route_len = 6;

    s.weather.wind_direction_deg = 300.0;
    s.weather.wind_speed_kt = 45.0;
    s.weather.temperature_c = -30.0;
    s.weather.visibility_m = 3_000.0;
    s.weather.qnh_pa = 99_000.0;

    s.warnings = alerts::warning_bits::ENG_FIRE | alerts::warning_bits::GEAR_UNSAFE;
    s.failure_active = true;
    s
}

fn assert_changed(name: &str, before: f64, after: f64) {
    assert!(
        (before - after).abs() > 1e-9,
        "{} did not change ({} vs {})",
        name,
        before,
        after
    );
}

#[test]
fn module_name_is_stable() {
    assert_eq!(module_name(), "instruments");
    assert_eq!(Instruments::new().name(), "instruments");
}

#[test]
fn ias_tracks_eas_and_mach() {
    let mut s = baseline_state();
    let before = compute_instruments(&s);
    s.physics.eas_m_s += 25.0;
    let after = compute_instruments(&s);
    assert_changed("IAS", before.airspeed.ias_kt, after.airspeed.ias_kt);
    assert_changed("EAS", before.airspeed.eas_kt, after.airspeed.eas_kt);

    let mut s2 = baseline_state();
    s2.physics.mach += 0.1;
    let after_mach = compute_instruments(&s2);
    assert_changed("IAS vs mach", before.airspeed.ias_kt, after_mach.airspeed.ias_kt);
    assert_changed("MACH", before.airspeed.mach, after_mach.airspeed.mach);
}

#[test]
fn tas_and_ground_speed_track_state() {
    let mut s = baseline_state();
    let before = compute_instruments(&s);
    s.physics.tas_m_s += 15.0;
    s.nav.ground_speed_kt += 30.0;
    let after = compute_instruments(&s);
    assert_changed("TAS", before.airspeed.tas_kt, after.airspeed.tas_kt);
    assert_changed("GS", before.airspeed.ground_speed_kt, after.airspeed.ground_speed_kt);
}

#[test]
fn altitudes_and_vertical_speed_track_state() {
    let mut s = baseline_state();
    let before = compute_instruments(&s);
    s.physics.pressure_pa -= 5_000.0;
    s.physics.position_ned[2] -= 500.0;
    s.physics.ground_elevation_m += 50.0;
    s.physics.velocity_ned[2] -= 3.0;
    let after = compute_instruments(&s);
    assert_changed("PRESS ALT", before.altitude.pressure_altitude_ft, after.altitude.pressure_altitude_ft);
    assert_changed("RADIO ALT", before.altitude.radio_altitude_ft, after.altitude.radio_altitude_ft);
    assert_changed("GEOM ALT", before.altitude.geometric_altitude_m, after.altitude.geometric_altitude_m);
    assert_changed("V/S", before.altitude.vertical_speed_fpm, after.altitude.vertical_speed_fpm);
}

#[test]
fn quaternion_extraction_matches_known_attitude() {
    let state = baseline_state();
    let data = compute_instruments(&state);
    assert!((data.attitude.pitch_deg - 5.0).abs() < 1e-6, "pitch {}", data.attitude.pitch_deg);
    assert!((data.attitude.roll_deg + 3.0).abs() < 1e-6, "roll {}", data.attitude.roll_deg);
    assert!((data.attitude.quat_yaw_deg - 270.0).abs() < 1e-6, "yaw {}", data.attitude.quat_yaw_deg);
}

#[test]
fn attitude_rate_and_angle_fields_track_state() {
    let mut s = baseline_state();
    let before = compute_instruments(&s);
    s.physics.quat = euler_quat(10.0, -4.0, 90.0);
    s.physics.alpha_rad += 0.03;
    s.physics.beta_rad += 0.03;
    s.physics.g_load += 0.2;
    let after = compute_instruments(&s);
    assert_changed("PITCH", before.attitude.pitch_deg, after.attitude.pitch_deg);
    assert_changed("ROLL", before.attitude.roll_deg, after.attitude.roll_deg);
    assert_changed("QUAT YAW", before.attitude.quat_yaw_deg, after.attitude.quat_yaw_deg);
    assert_changed("ALPHA", before.attitude.alpha_deg, after.attitude.alpha_deg);
    assert_changed("BETA", before.attitude.beta_deg, after.attitude.beta_deg);
    assert_changed("G", before.attitude.load_factor_g, after.attitude.load_factor_g);
    assert!((rad_to_deg(0.1) - 5.7295779513).abs() < 1e-6);
}

#[test]
fn heading_and_track_track_nav() {
    let mut s = baseline_state();
    let before = compute_instruments(&s);
    s.nav.heading_true_deg += 45.0;
    s.nav.track_deg -= 20.0;
    let after = compute_instruments(&s);
    assert_changed("HDG", before.attitude.heading_true_deg, after.attitude.heading_true_deg);
    assert_changed("TRACK", before.attitude.track_deg, after.attitude.track_deg);
}

#[test]
fn engine_fields_track_state() {
    let mut s = baseline_state();
    let before = compute_instruments(&s);
    s.engines[0].n1 += 5.0;
    s.engines[0].n2 += 3.0;
    s.engines[0].egt_c += 25.0;
    s.engines[0].fuel_flow_kg_s += 0.05;
    s.engines[0].thrust_n += 1_000.0;
    let after = compute_instruments(&s);
    assert_changed("N1", before.engines[0].n1_percent, after.engines[0].n1_percent);
    assert_changed("N2", before.engines[0].n2_percent, after.engines[0].n2_percent);
    assert_changed("EGT", before.engines[0].egt_c, after.engines[0].egt_c);
    assert_changed("FF", before.engines[0].fuel_flow_kg_s, after.engines[0].fuel_flow_kg_s);
    assert_changed("THRUST", before.engines[0].thrust_n, after.engines[0].thrust_n);
    assert_ne!(before.engines[1].n1_percent, after.engines[1].n1_percent + 5.0);
}

#[test]
fn fuel_electrical_hydraulic_track_state() {
    let mut s = baseline_state();
    let before = compute_instruments(&s);
    s.fuel.total_kg += 500.0;
    s.electrical.ac_bus_1_v += 3.0;
    s.hydraulic.pressure_pa[0] += 1e6;
    let after = compute_instruments(&s);
    assert_changed("FUEL", before.fuel.total_kg, after.fuel.total_kg);
    assert_changed("AC BUS 1", before.electrical.ac_bus_1_v, after.electrical.ac_bus_1_v);
    assert_changed("GREEN PSI", before.hydraulic.green_psi, after.hydraulic.green_psi);
}

#[test]
fn gear_tracks_state() {
    let mut s = baseline_state();
    let before = compute_instruments(&s);
    assert_eq!(before.gear.status, "DOWN");
    s.gear.position = 0.0;
    s.gear.down_and_locked = [false, false, false];
    let after = compute_instruments(&s);
    assert_changed("GEAR POS", before.gear.position, after.gear.position);
    assert_ne!(before.gear.status, after.gear.status);
    assert_eq!(after.gear.status, "UP");
    s.gear.position = 0.5;
    let transit = compute_instruments(&s);
    assert_eq!(transit.gear.status, "TRANSIT");
}

#[test]
fn fma_tracks_autoflight_state() {
    let mut s = baseline_state();
    let before = compute_instruments(&s);
    assert_eq!(before.fma.active_lateral, "HDG");
    assert_eq!(before.fma.active_vertical, "ALT");
    assert_eq!(before.fma.armed_lateral, "NAV:");
    s.autoflight.active_lateral_mode = fma::LAT_NAV;
    s.autoflight.active_vertical_mode = fma::VERT_GLIDE;
    s.autoflight.armed_lateral_mode = fma::LAT_APPR;
    s.autoflight.armed_vertical_mode = fma::VERT_FLARE;
    s.autoflight.engaged = false;
    s.autoflight.flight_director_on = false;
    s.autoflight.auto_thrust = true;
    s.autoflight.selected_heading_deg += 40.0;
    let after = compute_instruments(&s);
    assert_ne!(before.fma.active_lateral, after.fma.active_lateral);
    assert_ne!(before.fma.active_vertical, after.fma.active_vertical);
    assert_ne!(before.fma.armed_lateral, after.fma.armed_lateral);
    assert_ne!(before.fma.armed_vertical, after.fma.armed_vertical);
    assert_ne!(before.fma.autopilot_engaged, after.fma.autopilot_engaged);
    assert_ne!(before.fma.flight_director_on, after.fma.flight_director_on);
    assert_ne!(before.fma.auto_thrust, after.fma.auto_thrust);
    assert_changed("FD ROLL", before.fma.fd_roll_command_deg, after.fma.fd_roll_command_deg);
}

#[test]
fn fma_unknown_mode_is_not_a_constant() {
    let mut s = baseline_state();
    s.autoflight.active_lateral_mode = 42;
    let a = compute_instruments(&s);
    s.autoflight.active_lateral_mode = 43;
    let b = compute_instruments(&s);
    assert_ne!(a.fma.active_lateral, b.fma.active_lateral);
}

#[test]
fn warnings_track_bitmask_and_subsystem_state() {
    let mut s = baseline_state();
    let before = compute_instruments(&s);
    s.warnings = alerts::warning_bits::ENG_FIRE | alerts::warning_bits::GEAR_UNSAFE;
    s.failure_active = true;
    let after = compute_instruments(&s);
    assert!(after.alerts.len() > before.alerts.len());
    assert!(after.alerts.iter().any(|a| a.id == "ENG_FIRE"));
    assert!(after.alerts.iter().any(|a| a.id == "GEAR_UNSAFE"));
    assert!(after.master_warning);
    assert!(!before.master_warning);

    let mut s2 = baseline_state();
    s2.hydraulic.pressure_pa[0] = 1e6;
    s2.electrical.ac_bus_1_v = 50.0;
    s2.fuel.total_kg = 100.0;
    let subsystem_alerts = compute_instruments(&s2);
    assert!(subsystem_alerts.alerts.iter().any(|a| a.id == "HYD_GREEN_PRESS_LO"));
    assert!(subsystem_alerts.alerts.iter().any(|a| a.text.contains("AC BUS 1")));
    assert!(subsystem_alerts.alerts.iter().any(|a| a.text.contains("FUEL LOW")));
}

#[test]
fn warning_alert_ids_are_state_derived() {
    let mut s = baseline_state();
    s.warnings = 1u64 << 40;
    let d = compute_instruments(&s);
    assert!(d.alerts.iter().any(|a| a.id == "WARN_BIT_40"));
}

#[test]
fn no_displayed_numeric_value_is_a_literal_constant() {
    let a = compute_instruments(&baseline_state());
    let b = compute_instruments(&perturbed_state());
    let values = vec![
        ("time", a.time_s, b.time_s),
        ("ias", a.airspeed.ias_kt, b.airspeed.ias_kt),
        ("eas", a.airspeed.eas_kt, b.airspeed.eas_kt),
        ("tas", a.airspeed.tas_kt, b.airspeed.tas_kt),
        ("mach", a.airspeed.mach, b.airspeed.mach),
        ("gs", a.airspeed.ground_speed_kt, b.airspeed.ground_speed_kt),
        ("press_alt", a.altitude.pressure_altitude_ft, b.altitude.pressure_altitude_ft),
        ("radio_alt", a.altitude.radio_altitude_ft, b.altitude.radio_altitude_ft),
        ("geom_alt", a.altitude.geometric_altitude_m, b.altitude.geometric_altitude_m),
        ("vs", a.altitude.vertical_speed_fpm, b.altitude.vertical_speed_fpm),
        ("pitch", a.attitude.pitch_deg, b.attitude.pitch_deg),
        ("roll", a.attitude.roll_deg, b.attitude.roll_deg),
        ("quat_yaw", a.attitude.quat_yaw_deg, b.attitude.quat_yaw_deg),
        ("heading", a.attitude.heading_true_deg, b.attitude.heading_true_deg),
        ("track", a.attitude.track_deg, b.attitude.track_deg),
        ("g", a.attitude.load_factor_g, b.attitude.load_factor_g),
        ("alpha", a.attitude.alpha_deg, b.attitude.alpha_deg),
        ("beta", a.attitude.beta_deg, b.attitude.beta_deg),
        ("n1_1", a.engines[0].n1_percent, b.engines[0].n1_percent),
        ("n1_2", a.engines[1].n1_percent, b.engines[1].n1_percent),
        ("egt_1", a.engines[0].egt_c, b.engines[0].egt_c),
        ("ff_1", a.engines[0].fuel_flow_kg_s, b.engines[0].fuel_flow_kg_s),
        ("fuel", a.fuel.total_kg, b.fuel.total_kg),
        ("fuel_center", a.fuel.center_kg, b.fuel.center_kg),
        ("gear_pos", a.gear.position, b.gear.position),
        ("gear_doors", a.gear.doors_open, b.gear.doors_open),
        ("ac_bus_1", a.electrical.ac_bus_1_v, b.electrical.ac_bus_1_v),
        ("dc_bus_1", a.electrical.dc_bus_1_v, b.electrical.dc_bus_1_v),
        ("battery", a.electrical.battery_v, b.electrical.battery_v),
        ("hyd_green", a.hydraulic.green_psi, b.hydraulic.green_psi),
        ("hyd_blue", a.hydraulic.blue_psi, b.hydraulic.blue_psi),
        ("lat", a.navigation.latitude_deg, b.navigation.latitude_deg),
        ("lon", a.navigation.longitude_deg, b.navigation.longitude_deg),
        ("wind_dir", a.navigation.wind_direction_deg, b.navigation.wind_direction_deg),
        ("wind_spd", a.navigation.wind_speed_kt, b.navigation.wind_speed_kt),
        ("temp", a.navigation.outside_air_temp_c, b.navigation.outside_air_temp_c),
        ("qnh", a.navigation.qnh_pa, b.navigation.qnh_pa),
        ("sel_hdg", a.fma.selected_heading_deg, b.fma.selected_heading_deg),
        ("sel_alt", a.fma.selected_altitude_ft, b.fma.selected_altitude_ft),
        ("sel_spd", a.fma.selected_speed_kt, b.fma.selected_speed_kt),
        ("fd_roll", a.fma.fd_roll_command_deg, b.fma.fd_roll_command_deg),
        ("fd_pitch", a.fma.fd_pitch_command_deg, b.fma.fd_pitch_command_deg),
    ];
    for (name, before, after) in values {
        assert_changed(name, before, after);
    }
    assert_ne!(a.navigation.active_waypoint, b.navigation.active_waypoint);
    assert_ne!(a.gear.status, b.gear.status);
    assert_ne!(a.fma.active_lateral, b.fma.active_lateral);
    assert_ne!(a.fma.armed_vertical, b.fma.armed_vertical);
    assert!(a.alerts.len() != b.alerts.len());
}

#[test]
fn ascii_pfd_contains_expected_numbers() {
    let state = baseline_state();
    let d = compute_instruments(&state);
    let text = render_pfd_ascii(&d);

    assert!(text.contains("=== PFD (ASCII) ==="));
    assert!(text.contains(&format!("IAS {:>7.1} kt", d.airspeed.ias_kt)));
    assert!(text.contains(&format!("TAS {:>7.1} kt", d.airspeed.tas_kt)));
    assert!(text.contains(&format!("MACH {:.3}", d.airspeed.mach)));
    assert!(text.contains(&format!("PITCH {:+.1} deg", d.attitude.pitch_deg)));
    assert!(text.contains(&format!("ROLL {:+.1} deg", d.attitude.roll_deg)));
    assert!(text.contains(&format!("PRESS {:>6.0} ft", d.altitude.pressure_altitude_ft)));
    assert!(text.contains(&format!("RADIO {:>6.0} ft", d.altitude.radio_altitude_ft)));
    assert!(text.contains(&format!("TRUE {:>6.1} deg", d.attitude.heading_true_deg)));
    assert!(text.contains(&format!("TRACK {:>6.1} deg", d.attitude.track_deg)));

    // Changing state must change the ASCII text itself.
    let changed = compute_instruments(&perturbed_state());
    assert_ne!(text, render_pfd_ascii(&changed));
}

#[test]
fn structured_views_expose_the_same_values() {
    let d = compute_instruments(&baseline_state());

    let pfd = pfd_view(&d);
    assert_eq!(pfd.title, "PFD");
    let field = |view: &DisplayView, label: &str| -> ViewField {
        view.groups
            .iter()
            .flat_map(|g| g.fields.iter())
            .find(|f| f.label == label)
            .cloned()
            .unwrap_or_else(|| panic!("missing field {}", label))
    };
    assert_eq!(field(&pfd, "IAS").numeric, Some(d.airspeed.ias_kt));
    assert_eq!(field(&pfd, "PITCH").numeric, Some(d.attitude.pitch_deg));
    assert_eq!(field(&pfd, "PRESS ALT").numeric, Some(d.altitude.pressure_altitude_ft));
    assert_eq!(field(&pfd, "HDG TRUE").numeric, Some(d.attitude.heading_true_deg));
    assert_eq!(field(&pfd, "LATERAL").value, d.fma.active_lateral);

    let nd = nd_view(&d);
    assert_eq!(nd.title, "ND");
    assert_eq!(field(&nd, "TO WAYPOINT").value, d.navigation.active_waypoint);
    assert_eq!(field(&nd, "ROUTE LEN").numeric, Some(d.navigation.route_len as f64));

    let ecam = ecam_view(&d);
    assert_eq!(ecam.title, "ECAM");
    assert_eq!(field(&ecam, "N1 1").numeric, Some(d.engines[0].n1_percent));
    assert_eq!(field(&ecam, "TOTAL FUEL").numeric, Some(d.fuel.total_kg));
    assert_eq!(field(&ecam, "GREEN").numeric, Some(d.hydraulic.green_psi));

    let dumped = render_view_ascii(&ecam);
    assert!(dumped.contains("ECAM"));
    assert!(dumped.contains("N1 1"));
}

#[test]
fn subsystem_caches_snapshot_without_mutating_state() {
    let mut state = baseline_state();
    let original = state;
    let env = sim_types::state::Environment {
        dt: 1.0 / 120.0,
        time_of_day_s: 0.0,
        sea_level_pressure_pa: 101_325.0,
        sea_level_temperature_k: 288.15,
    };
    let mut instruments = Instruments::new();
    assert!(instruments.cached_snapshot().is_none());
    instruments.update(&mut state, &env).unwrap();
    assert_eq!(state, original);
    let cached = instruments.cached_snapshot().unwrap().clone();
    assert_eq!(cached, compute_instruments(&original));

    state.t += 1.0;
    instruments.refresh(&state);
    assert_ne!(instruments.cached_snapshot().unwrap(), &cached);
}

#[test]
fn computation_is_deterministic() {
    let state = baseline_state();
    assert_eq!(compute_instruments(&state), compute_instruments(&state));
}
