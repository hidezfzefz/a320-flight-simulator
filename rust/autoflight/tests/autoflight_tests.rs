//! Integration tests exercising the public autoflight API only.

use autoflight::{
    altitude_ft, electrical_available, module_name, vertical_speed_fpm, Autoflight, LateralMode,
    VerticalMode, MAX_BANK_RAD,
};
use sim_types::state::A320PhysicsState;
use sim_types::units::{deg_to_rad, ft_to_m, kt_to_m_s, M_TO_FT, P0_PA, T0_K};
use sim_types::{AircraftState, ElectricalState, Environment, Subsystem};

const DT: f64 = 1.0 / 120.0;

/// Local copy of the project's `euler_to_quat` (body->NED, wxyz) convention.
fn euler_to_quat(phi: f64, theta: f64, psi: f64) -> [f64; 4] {
    let (c1, s1) = ((phi * 0.5).cos(), (phi * 0.5).sin());
    let (c2, s2) = ((theta * 0.5).cos(), (theta * 0.5).sin());
    let (c3, s3) = ((psi * 0.5).cos(), (psi * 0.5).sin());
    [
        c1 * c2 * c3 + s1 * s2 * s3,
        s1 * c2 * c3 - c1 * s2 * s3,
        c1 * s2 * c3 + s1 * c2 * s3,
        c1 * c2 * s3 - s1 * s2 * c3,
    ]
}

fn env() -> Environment {
    Environment {
        dt: DT,
        time_of_day_s: 0.0,
        sea_level_pressure_pa: P0_PA,
        sea_level_temperature_k: T0_K,
    }
}

fn powered() -> ElectricalState {
    ElectricalState {
        battery_v: 28.0,
        battery_soc: 0.9,
        ac_bus_1_v: 115.0,
        ac_bus_2_v: 115.0,
        dc_bus_1_v: 28.0,
        dc_bus_2_v: 28.0,
        apu_running: false,
        apu_gen_on: false,
        external_power: false,
        gen_1_on: true,
        gen_2_on: true,
    }
}

/// Powered, airborne, wings-level, 130 m/s, climbing 1000 ft/min at 1750 ft.
fn flight_state() -> AircraftState {
    let mut s = AircraftState::default();
    s.physics = A320PhysicsState::parked();
    s.physics.on_ground = 0;
    s.physics.gear_position = 0.0;
    s.physics.position_ned[2] = -ft_to_m(1750.0);
    s.physics.velocity_ned = [130.0, 0.0, -ft_to_m(1000.0) / 60.0];
    s.physics.eas_m_s = 130.0;
    s.physics.tas_m_s = 130.0;
    s.physics.quat = euler_to_quat(0.0, 0.0, 0.0);
    s.physics.throttle = [0.6, 0.6];
    s.electrical = powered();
    s.nav.latitude_deg = 0.0;
    s.nav.longitude_deg = 0.0;
    s.nav.heading_true_deg = 0.0;
    s.nav.track_deg = 0.0;
    s
}

#[test]
fn module_name_is_stable() {
    assert_eq!(module_name(), "autoflight");
    assert_eq!(Autoflight::new().name(), "autoflight");
}

#[test]
fn ap_requires_electrical_power_valid_attitude_and_airborne_state() {
    let mut af = Autoflight::new();
    af.engage(); // request only: must not take effect until conditions are met

    // No electrical power -> neither AP nor FD.
    let mut unpowered = flight_state();
    unpowered.electrical = ElectricalState::default();
    assert!(!electrical_available(&unpowered.electrical));
    af.update(&mut unpowered, &env()).unwrap();
    assert!(!af.is_ap_engaged());
    assert!(!unpowered.autoflight.engaged);
    assert!(!af.is_fd_on());
    assert_eq!(
        unpowered.autoflight.active_lateral_mode,
        LateralMode::None.code()
    );

    // Powered but still on the ground -> AP inhibited, FD allowed.
    let mut ground = flight_state();
    ground.physics.on_ground = 1;
    af.update(&mut ground, &env()).unwrap();
    assert!(!ground.autoflight.engaged);
    assert!(ground.autoflight.flight_director_on);

    // Powered, airborne but invalid attitude -> AP inhibited.
    let mut bad_attitude = flight_state();
    bad_attitude.physics.quat = [f64::NAN, 0.0, 0.0, 0.0];
    af.update(&mut bad_attitude, &env()).unwrap();
    assert!(!bad_attitude.autoflight.engaged);

    // Powered, airborne, valid attitude -> engaged.
    let mut flight = flight_state();
    af.update(&mut flight, &env()).unwrap();
    assert!(af.is_ap_engaged());
    assert!(flight.autoflight.engaged);
    assert!(flight.autoflight.flight_director_on);

    // Removing power disengages immediately.
    flight.electrical = ElectricalState::default();
    af.update(&mut flight, &env()).unwrap();
    assert!(!flight.autoflight.engaged);
    assert!(!af.is_ap_engaged());
}

#[test]
fn altitude_capture_arms_alt_star_then_holds_alt() {
    let mut af = Autoflight::new();
    af.engage();
    af.set_selected_altitude_ft(2000.0).unwrap();
    af.set_selected_vs_fpm(1000.0).unwrap();
    af.select_vertical_speed();

    let mut s = flight_state(); // 1750 ft, +1000 ft/min
    let mut saw_alt_star = false;
    let mut previous_alt = altitude_ft(&s);
    let mut monotonic = true;

    for _ in 0..6000 {
        // 50 s at 1/120 s: simple first-order vertical response to the
        // commanded pitch (thrust assumed to hold speed constant).
        af.update(&mut s, &env()).unwrap();
        if af.active_vertical_mode() == VerticalMode::AltStar {
            saw_alt_star = true;
        }
        let (_, pitch, _) = af.guidance(&s);
        let vs_target_m_s = 130.0 * pitch.tan();
        let vs_m_s = vertical_speed_fpm(&s) / (M_TO_FT * 60.0);
        let vs_next = vs_m_s + (vs_target_m_s - vs_m_s) * (DT / 1.5);
        s.physics.velocity_ned[2] = -vs_next;
        s.physics.position_ned[2] -= vs_next * DT;

        let alt = altitude_ft(&s);
        if alt < previous_alt - 1e-9 {
            monotonic = false;
        }
        previous_alt = alt;
    }

    assert!(saw_alt_star, "ALT* capture was never entered");
    assert_eq!(af.active_vertical_mode(), VerticalMode::Alt);
    assert!(monotonic, "altitude overshot / descended during climb");
    assert!(
        (altitude_ft(&s) - 2000.0).abs() < 50.0,
        "final altitude {} ft",
        altitude_ft(&s)
    );
    assert!(af.fma().contains("ALT"));
}

#[test]
fn hdg_roll_command_sign_and_magnitude_are_bounded() {
    let mut af = Autoflight::new();
    af.engage();
    af.select_heading();
    let mut s = flight_state(); // heading 000

    af.set_selected_heading_deg(30.0).unwrap();
    af.update(&mut s, &env()).unwrap();
    let roll_right = af.guidance(&s).0;
    assert!(roll_right > 0.0, "right turn must command positive roll");

    af.set_selected_heading_deg(330.0).unwrap();
    af.update(&mut s, &env()).unwrap();
    let roll_left = af.guidance(&s).0;
    assert!(roll_left < 0.0, "left turn must command negative roll");
    assert!(
        (roll_right + roll_left).abs() < 1e-9,
        "symmetric errors should give symmetric rolls"
    );

    af.set_selected_heading_deg(10.0).unwrap();
    af.update(&mut s, &env()).unwrap();
    let expected = autoflight::K_BANK_HDG * deg_to_rad(10.0);
    assert!((af.guidance(&s).0 - expected).abs() < 1e-9);

    af.set_selected_heading_deg(120.0).unwrap();
    af.update(&mut s, &env()).unwrap();
    assert!(
        (af.guidance(&s).0 - MAX_BANK_RAD).abs() < 1e-9,
        "bank must clamp"
    );
}

#[test]
fn heading_tracking_converges_without_overshoot() {
    let mut af = Autoflight::new();
    af.engage();
    af.select_heading();
    af.set_selected_heading_deg(30.0).unwrap();
    let mut s = flight_state();
    s.physics.velocity_ned[0] = 100.0;
    s.physics.velocity_ned[2] = 0.0;

    let mut previous_err = 30.0;
    for _ in 0..3600 {
        af.update(&mut s, &env()).unwrap();
        let (roll, _, _) = af.guidance(&s);
        let turn_rate = 9.80665 / 100.0 * roll.tan();
        let heading = s.physics.quat; // updated below
        let current = autoflight::heading_deg(&heading).unwrap();
        let next = current + turn_rate * DT * (180.0 / std::f64::consts::PI);
        s.physics.quat = euler_to_quat(0.0, 0.0, deg_to_rad(next));
        let err = (30.0 - next).abs();
        assert!(
            err <= previous_err + 1e-9,
            "heading error grew at step {}",
            next
        );
        previous_err = err;
    }
    assert!(
        previous_err < 0.5,
        "final heading error {} deg",
        previous_err
    );
}

#[test]
fn autothrust_increases_throttle_below_target_and_respects_limit() {
    let mut af = Autoflight::new();
    af.set_auto_thrust(true);
    af.set_selected_speed_kt(250.0).unwrap();

    let mut slow = flight_state();
    slow.physics.eas_m_s = kt_to_m_s(200.0);
    let mut on_speed = flight_state();
    on_speed.physics.eas_m_s = kt_to_m_s(250.0);

    af.update(&mut slow, &env()).unwrap();
    assert!(af.auto_thrust_active());
    let slow_throttle = af.guidance(&slow).2;
    let on_speed_throttle = af.guidance(&on_speed).2;
    assert!(
        slow_throttle > on_speed_throttle,
        "A/THR must add thrust below target speed"
    );
    assert!(slow_throttle <= 1.0 && slow_throttle >= 0.0);

    af.set_thrust_limit(0.6).unwrap();
    af.update(&mut slow, &env()).unwrap();
    assert!(af.guidance(&slow).2 <= 0.6 + 1e-9);

    // Invalid selections are rejected without changing state.
    assert!(af.set_selected_speed_kt(f64::NAN).is_err());
    assert!(af.set_selected_altitude_ft(-1.0).is_err());
    assert!(af.set_selected_heading_deg(360.0).is_err());
    assert!(af.set_selected_vs_fpm(7000.0).is_err());
    assert!(af.set_thrust_limit(1.5).is_err());
    assert_eq!(af.selected_speed_kt(), 250.0);
}

#[test]
fn fma_strings_reflect_active_modes_and_arming() {
    let mut af = Autoflight::new();
    af.engage();
    af.select_heading();
    af.select_alt_hold();
    let mut s = flight_state();
    af.update(&mut s, &env()).unwrap();
    assert_eq!(af.fma(), "HDG ALT");
    assert_eq!(af.fma_parts(), ("HDG", "ALT"));
    assert_eq!(s.autoflight.active_lateral_mode, LateralMode::Hdg.code());
    assert_eq!(s.autoflight.active_vertical_mode, VerticalMode::Alt.code());

    // APPR arms LOC + G/S; with unfavourable geometry they stay armed.
    af.select_approach();
    assert_eq!(af.armed_lateral_mode(), LateralMode::Apr);
    assert_eq!(af.armed_vertical_mode(), VerticalMode::Glide);
    af.set_selected_heading_deg(90.0).unwrap();
    af.set_selected_altitude_ft(10_000.0).unwrap();
    af.update(&mut s, &env()).unwrap();
    assert_eq!(af.active_lateral_mode(), LateralMode::Hdg);
    assert_eq!(s.autoflight.armed_lateral_mode, LateralMode::Apr.code());
    assert_eq!(s.autoflight.armed_vertical_mode, VerticalMode::Glide.code());

    // Aligned with the course and close to the selected altitude while
    // descending: both armed modes capture on the next step.
    af.set_selected_heading_deg(0.0).unwrap();
    af.set_selected_altitude_ft(1800.0).unwrap();
    s.physics.velocity_ned[2] = ft_to_m(300.0) / 60.0; // 300 ft/min descent
    af.update(&mut s, &env()).unwrap();
    assert_eq!(af.active_lateral_mode(), LateralMode::Loc);
    assert_eq!(af.active_vertical_mode(), VerticalMode::Glide);
    assert_eq!(af.fma(), "LOC G/S");
    assert_eq!(s.autoflight.armed_lateral_mode, LateralMode::None.code());
    assert_eq!(s.autoflight.armed_vertical_mode, VerticalMode::None.code());

    // At 10 ft AGL, FLARE transitions from armed to active.
    s.physics.ground_elevation_m = 0.0;
    s.physics.position_ned[2] = -ft_to_m(10.0);
    af.update(&mut s, &env()).unwrap();
    assert_eq!(af.active_vertical_mode(), VerticalMode::Flare);
    assert_eq!(af.fma(), "LOC FLARE");
}

#[test]
fn approach_button_arming_is_idempotent_cancellable_and_loc_only_is_separate() {
    let mut af = Autoflight::new();
    af.engage();
    let mut s = flight_state();

    // APPR arms both axes while un-captured; repeated level calls are safe.
    af.select_approach();
    af.select_approach();
    assert_eq!(af.armed_lateral_mode(), LateralMode::Apr);
    assert_eq!(af.armed_vertical_mode(), VerticalMode::Glide);
    assert_eq!(af.active_lateral_mode(), LateralMode::None);

    // Pushing the button off cancels only the arms, not active modes.
    af.cancel_approach();
    assert_eq!(af.armed_lateral_mode(), LateralMode::None);
    assert_eq!(af.armed_vertical_mode(), VerticalMode::None);

    // LOC button arms lateral only; G/S stays unarmed.
    af.select_loc();
    assert_eq!(af.armed_lateral_mode(), LateralMode::Apr);
    assert_eq!(af.armed_vertical_mode(), VerticalMode::None);
    af.update(&mut s, &env()).unwrap();
    assert_eq!(af.active_lateral_mode(), LateralMode::Loc);
    assert_eq!(af.active_vertical_mode(), VerticalMode::None);

    // A held APPR latch must not re-arm a captured mode on later steps.
    af.select_approach();
    af.update(&mut s, &env()).unwrap();
    assert_eq!(af.armed_lateral_mode(), LateralMode::None);
    assert_eq!(af.active_lateral_mode(), LateralMode::Loc);
}

#[test]
fn nav_tracks_active_waypoint_bearing() {
    let mut af = Autoflight::new();
    af.engage();
    af.select_nav();
    af.set_route(&[autoflight::Waypoint::new(*b"WP000001", 0.0, 1.0).unwrap()])
        .unwrap();
    let mut s = flight_state(); // at (0, 0), heading 000; bearing east = 090
    s.nav.route_len = 1;
    s.nav.active_waypoint = *b"WP000001";
    af.update(&mut s, &env()).unwrap();
    assert_eq!(af.active_lateral_mode(), LateralMode::Nav);
    let (roll, _, _) = af.guidance(&s);
    assert!(roll > 0.0, "NAV should turn right toward an east waypoint");
}

#[test]
fn repeated_runs_are_bit_for_bit_deterministic() {
    fn run() -> Vec<(bool, u8, u8, String, f64, f64, f64)> {
        let mut af = Autoflight::new();
        af.engage();
        af.set_selected_heading_deg(250.0).unwrap();
        af.set_selected_altitude_ft(3000.0).unwrap();
        af.set_selected_speed_kt(220.0).unwrap();
        af.select_heading();
        af.select_vertical_speed();
        af.set_auto_thrust(true);
        let mut s = flight_state();

        let mut log = Vec::new();
        for i in 0..240 {
            if i == 40 {
                af.set_selected_heading_deg(90.0).unwrap();
            }
            if i == 80 {
                af.set_selected_altitude_ft(2000.0).unwrap();
            }
            af.update(&mut s, &env()).unwrap();
            let (r, p, t) = af.guidance(&s);
            log.push((
                s.autoflight.engaged,
                s.autoflight.active_lateral_mode,
                s.autoflight.active_vertical_mode,
                af.fma(),
                r,
                p,
                t,
            ));
        }
        log
    }

    assert_eq!(run(), run());
}
