//! Unit tests for the cockpit interaction model. Run with `cargo test -p cockpit`.

use super::*;
use sim_types::state::A320PhysicsState;
use sim_types::Subsystem;

fn cockpit() -> Cockpit {
    Cockpit::new()
}

fn state() -> AircraftState {
    AircraftState::default()
}

#[test]
fn module_name_and_subsystem_name_are_stable() {
    assert_eq!(module_name(), "cockpit");
    assert_eq!(cockpit().name(), "cockpit");
}

#[test]
fn update_is_deterministic_and_wraps() {
    let mut c = cockpit();
    let mut s = state();
    let env = Environment {
        dt: 1.0 / 120.0,
        time_of_day_s: 0.0,
        sea_level_pressure_pa: 101_325.0,
        sea_level_temperature_k: 288.15,
    };
    for _ in 0..5 {
        c.update(&mut s, &env).unwrap();
    }
    assert_eq!(c.tick(), 5);

    let mut other = cockpit();
    for _ in 0..5 {
        other.update(&mut s, &env).unwrap();
    }
    assert_eq!(c.tick(), other.tick());
}

#[test]
fn hit_test_returns_the_action_of_every_declared_switch() {
    for panel in PANELS {
        for sw in panel.switches {
            let hit = hit_test(panel.id, sw.x, sw.y);
            assert_eq!(
                hit,
                Some(sw.action),
                "panel {} switch {} should hit at its centre",
                panel.id,
                sw.id
            );
        }
    }
}

#[test]
fn hit_test_lookup_is_case_insensitive_and_tolerates_a_leading_slash() {
    assert_eq!(
        hit_test("/OVERHEAD", 0.12, 0.10),
        Some(CockpitAction::BatteryMaster(true))
    );
    assert!(panel_by_id("fcu").is_some());
    assert!(panel_by_id("nope").is_none());
}

#[test]
fn hit_test_rejects_invalid_coordinates_and_unknown_panels() {
    for x in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY, -0.01, 1.01] {
        assert_eq!(hit_test("fcu", x, 0.34), None);
    }
    for y in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY, -0.01, 1.01] {
        assert_eq!(hit_test("fcu", 0.12, y), None);
    }
    assert_eq!(hit_test("", 0.12, 0.34), None);
    assert_eq!(hit_test("no-such-panel", 0.12, 0.34), None);
    // A gap between overhead rows.
    assert_eq!(hit_test("overhead", 0.50, 0.45), None);
    assert_eq!(
        Switch::contains(OVERHEAD_PANEL.switches[0], f64::NAN, 0.1),
        false
    );
}

#[test]
fn panel_layout_data_is_well_formed() {
    let mut ids = std::collections::HashSet::new();
    for panel in PANELS {
        assert!(ids.insert(panel.id), "duplicate panel id {}", panel.id);
        let mut switch_ids = std::collections::HashSet::new();
        for sw in panel.switches {
            assert!(switch_ids.insert(sw.id), "duplicate switch id {}", sw.id);
            assert!((0.0..=1.0).contains(&sw.x));
            assert!((0.0..=1.0).contains(&sw.y));
            assert!(sw.width > 0.0 && sw.height > 0.0);
            assert!(!sw.label.is_empty());
        }
    }
    for required in ["pfd", "nd", "ecam", "fcu", "overhead", "pedestal"] {
        assert!(
            panel_by_id(required).is_some(),
            "missing panel {}",
            required
        );
    }
}

#[test]
fn apply_action_toggles_overhead_control_state() {
    let mut c = cockpit();
    let mut s = state();
    let mut ctrl = CockpitControls::new();
    assert!(!ctrl.switches.battery_master);

    c.apply_action(CockpitAction::BatteryMaster(true), &mut s, &mut ctrl)
        .unwrap();
    assert!(ctrl.switches.battery_master);
    c.apply_action(CockpitAction::BatteryMaster(false), &mut s, &mut ctrl)
        .unwrap();
    assert!(!ctrl.switches.battery_master);

    for action in [
        CockpitAction::ExternalPower(true),
        CockpitAction::ApuMaster(true),
        CockpitAction::ApuStart(true),
        CockpitAction::FuelPump(FuelPump::MainLeft, true),
        CockpitAction::HydraulicPump(HydraulicPump::BlueElectric, true),
        CockpitAction::AirConditioning(AirConditioning::Pack1, true),
        CockpitAction::Light(LightId::Landing, LightState::Bright),
        CockpitAction::ParkingBrake(true),
    ] {
        c.apply_action(action, &mut s, &mut ctrl).unwrap();
    }
    assert!(ctrl.switches.external_power);
    assert!(ctrl.switches.apu_master);
    assert!(ctrl.switches.apu_start);
    assert!(ctrl.switches.fuel_pump(FuelPump::MainLeft));
    assert!(ctrl.switches.hydraulic_pump(HydraulicPump::BlueElectric));
    assert!(ctrl.switches.air_conditioning(AirConditioning::Pack1));
    assert_eq!(ctrl.switches.light(LightId::Landing), LightState::Bright);
    assert!(ctrl.parking_brake_set);

    c.apply_action(CockpitAction::BatteryMaster(true), &mut s, &mut ctrl)
        .unwrap();
    assert_eq!(c.actions_applied(), 11);
    assert_eq!(c.last_action(), Some(CockpitAction::BatteryMaster(true)));
}

#[test]
fn engine_start_selectors_step_and_clamp() {
    let mut c = cockpit();
    let mut s = state();
    let mut ctrl = CockpitControls::new();
    assert_eq!(
        ctrl.switches.engine_start_mode(EngineId::One),
        EngineStartMode::Off
    );

    for expected in [
        EngineStartMode::Crank,
        EngineStartMode::Start,
        EngineStartMode::Ignition,
    ] {
        c.apply_action(
            CockpitAction::EngineStartSelector(EngineId::One, 1),
            &mut s,
            &mut ctrl,
        )
        .unwrap();
        assert_eq!(ctrl.switches.engine_start_mode(EngineId::One), expected);
    }
    c.apply_action(
        CockpitAction::EngineStartSelector(EngineId::One, 1),
        &mut s,
        &mut ctrl,
    )
    .unwrap();
    assert_eq!(
        ctrl.switches.engine_start_mode(EngineId::One),
        EngineStartMode::Ignition
    );
    c.apply_action(
        CockpitAction::EngineStartSelector(EngineId::One, -10),
        &mut s,
        &mut ctrl,
    )
    .unwrap();
    assert_eq!(
        ctrl.switches.engine_start_mode(EngineId::One),
        EngineStartMode::Off
    );
    assert_eq!(
        ctrl.switches.engine_start_mode(EngineId::Two),
        EngineStartMode::Off
    );
}

#[test]
fn flap_handle_only_allows_documented_detents() {
    for detent in FlapDetent::ALL {
        let mut c = cockpit();
        let mut s = state();
        let mut ctrl = CockpitControls::new();
        c.apply_action(CockpitAction::FlapHandle(detent), &mut s, &mut ctrl)
            .unwrap();
        assert_eq!(ctrl.flap_handle, detent);
        assert!(FlapDetent::ALL.contains(&ctrl.flap_handle));
    }

    assert_eq!(FlapDetent::D0.next(), FlapDetent::D1);
    assert_eq!(FlapDetent::D3.next(), FlapDetent::Full);
    assert_eq!(FlapDetent::Full.next(), FlapDetent::Full);
    assert_eq!(FlapDetent::D0.prev(), FlapDetent::D0);
    assert_eq!(FlapDetent::Full.prev(), FlapDetent::D3);
    assert_eq!(FlapDetent::from_index(99), FlapDetent::Full);
}

#[test]
fn gear_lever_transitions_between_up_and_down() {
    let mut c = cockpit();
    let mut s = state();
    let mut ctrl = CockpitControls::new();
    assert_eq!(ctrl.gear_lever, GearLeverPosition::Down);

    c.apply_action(
        CockpitAction::GearLever(GearLeverPosition::Up),
        &mut s,
        &mut ctrl,
    )
    .unwrap();
    assert_eq!(ctrl.gear_lever, GearLeverPosition::Up);
    c.apply_action(
        CockpitAction::GearLever(GearLeverPosition::Down),
        &mut s,
        &mut ctrl,
    )
    .unwrap();
    assert_eq!(ctrl.gear_lever, GearLeverPosition::Down);
    assert_eq!(ctrl.gear_lever.toggle(), GearLeverPosition::Up);
    assert_eq!(GearLeverPosition::Up.toggle(), GearLeverPosition::Down);
}

#[test]
fn fcu_knobs_clamp_to_valid_ranges() {
    let mut c = cockpit();
    let mut s = state();
    let mut ctrl = CockpitControls::new();

    c.apply_action(
        CockpitAction::FcuKnob(FcuKnob::Heading, 5),
        &mut s,
        &mut ctrl,
    )
    .unwrap();
    assert_eq!(ctrl.fcu.selected_heading_deg, FCU_HEADING_MIN_DEG + 5.0);
    c.apply_action(
        CockpitAction::FcuKnob(FcuKnob::Heading, i32::MAX),
        &mut s,
        &mut ctrl,
    )
    .unwrap();
    assert_eq!(ctrl.fcu.selected_heading_deg, FCU_HEADING_MAX_DEG);
    c.apply_action(
        CockpitAction::FcuKnob(FcuKnob::Heading, i32::MIN),
        &mut s,
        &mut ctrl,
    )
    .unwrap();
    assert_eq!(ctrl.fcu.selected_heading_deg, FCU_HEADING_MIN_DEG);

    c.apply_action(
        CockpitAction::FcuKnob(FcuKnob::Altitude, 3),
        &mut s,
        &mut ctrl,
    )
    .unwrap();
    assert_eq!(ctrl.fcu.selected_altitude_ft, 300.0);
    c.apply_action(
        CockpitAction::FcuKnob(FcuKnob::Altitude, i32::MAX),
        &mut s,
        &mut ctrl,
    )
    .unwrap();
    assert_eq!(ctrl.fcu.selected_altitude_ft, FCU_ALTITUDE_MAX_FT);

    c.apply_action(
        CockpitAction::FcuKnob(FcuKnob::Speed, -5),
        &mut s,
        &mut ctrl,
    )
    .unwrap();
    assert_eq!(ctrl.fcu.selected_speed_kt, FCU_SPEED_MIN_KT);
    c.apply_action(
        CockpitAction::FcuKnob(FcuKnob::Speed, 50),
        &mut s,
        &mut ctrl,
    )
    .unwrap();
    assert_eq!(
        ctrl.fcu.selected_speed_kt,
        FCU_SPEED_MIN_KT + 50.0 * FCU_SPEED_STEP_KT
    );
    c.apply_action(
        CockpitAction::FcuKnob(FcuKnob::Speed, i32::MAX),
        &mut s,
        &mut ctrl,
    )
    .unwrap();
    assert_eq!(ctrl.fcu.selected_speed_kt, FCU_SPEED_MAX_KT);

    // A non-finite pre-existing value is sanitised instead of panicking.
    ctrl.fcu.selected_heading_deg = f64::NAN;
    c.apply_action(
        CockpitAction::FcuKnob(FcuKnob::Heading, 1),
        &mut s,
        &mut ctrl,
    )
    .unwrap();
    // Non-finite inputs fall back to the documented minimum, never to NaN.
    assert_eq!(ctrl.fcu.selected_heading_deg, FCU_HEADING_MIN_DEG);
}

#[test]
fn fcu_buttons_toggle_and_autopilots_are_mutually_exclusive() {
    let mut c = cockpit();
    let mut s = state();
    let mut ctrl = CockpitControls::new();

    c.apply_action(CockpitAction::FcuButton(FcuButton::Ap1), &mut s, &mut ctrl)
        .unwrap();
    assert!(ctrl.fcu.ap1_engaged);
    c.apply_action(CockpitAction::FcuButton(FcuButton::Ap2), &mut s, &mut ctrl)
        .unwrap();
    assert!(ctrl.fcu.ap2_engaged);
    assert!(!ctrl.fcu.ap1_engaged);
    c.apply_action(CockpitAction::FcuButton(FcuButton::Ap1), &mut s, &mut ctrl)
        .unwrap();
    assert!(ctrl.fcu.ap1_engaged);
    assert!(!ctrl.fcu.ap2_engaged);

    let latches: [(FcuButton, fn(&CockpitFcuControls) -> bool); 10] = [
        (FcuButton::FlightDirector, |f| f.flight_director_on),
        (FcuButton::AutoThrust, |f| f.auto_thrust_armed),
        (FcuButton::Loc, |f| f.loc_armed),
        (FcuButton::Approach, |f| f.approach_armed),
        (FcuButton::Expedite, |f| f.expedite_active),
        (FcuButton::Nav, |f| f.nav_mode),
        (FcuButton::Heading, |f| f.heading_mode),
        (FcuButton::AltitudeHold, |f| f.altitude_hold),
        (FcuButton::VerticalSpeed, |f| f.vertical_speed_mode),
        (FcuButton::SpeedMach, |f| f.speed_mach_display),
    ];
    for (button, get) in latches {
        assert!(!get(&ctrl.fcu), "button should start off");
        c.apply_action(CockpitAction::FcuButton(button), &mut s, &mut ctrl)
            .unwrap();
        assert!(get(&ctrl.fcu), "button should latch on");
        c.apply_action(CockpitAction::FcuButton(button), &mut s, &mut ctrl)
            .unwrap();
        assert!(!get(&ctrl.fcu), "button should latch off");
    }
}

#[test]
fn mcdu_keys_update_scratchpad_and_page() {
    let mut c = cockpit();
    let mut s = state();
    let mut ctrl = CockpitControls::new();

    for key in [McduKey::Char('L'), McduKey::Char('A'), McduKey::Char('X')] {
        c.apply_action(CockpitAction::McduKey(key), &mut s, &mut ctrl)
            .unwrap();
    }
    assert_eq!(ctrl.mcdu.scratchpad, "LAX");
    c.apply_action(CockpitAction::McduKey(McduKey::Clear), &mut s, &mut ctrl)
        .unwrap();
    assert_eq!(ctrl.mcdu.scratchpad, "LA");
    c.apply_action(CockpitAction::McduKey(McduKey::Enter), &mut s, &mut ctrl)
        .unwrap();
    assert!(ctrl.mcdu.scratchpad.is_empty());

    c.apply_action(CockpitAction::McduKey(McduKey::Lsk(99)), &mut s, &mut ctrl)
        .unwrap();
    assert_eq!(ctrl.mcdu.last_lsk, Some(6));
    c.apply_action(
        CockpitAction::McduKey(McduKey::FlightPlan),
        &mut s,
        &mut ctrl,
    )
    .unwrap();
    assert_eq!(ctrl.mcdu.active_page, McduPage::FlightPlan);

    for _ in 0..30 {
        c.apply_action(
            CockpitAction::McduKey(McduKey::Char('Z')),
            &mut s,
            &mut ctrl,
        )
        .unwrap();
    }
    assert_eq!(
        ctrl.mcdu.scratchpad.chars().count(),
        CockpitMcduControls::SCRATCHPAD_MAX_CHARS
    );
}

#[test]
fn camera_switching_sets_active_camera() {
    let mut c = cockpit();
    let mut s = state();
    let mut ctrl = CockpitControls::new();
    assert_eq!(ctrl.active_camera, CameraId::Wide);

    c.apply_action(CockpitAction::Camera(CameraId::Pfd), &mut s, &mut ctrl)
        .unwrap();
    assert_eq!(ctrl.active_camera, CameraId::Pfd);
    c.apply_action(CockpitAction::Camera(CameraId::Exterior), &mut s, &mut ctrl)
        .unwrap();
    assert_eq!(ctrl.active_camera, CameraId::Exterior);
}

#[test]
fn speedbrake_and_direct_control_inputs_clamp() {
    let mut c = cockpit();
    let mut s = state();
    let mut ctrl = CockpitControls::new();

    c.apply_action(CockpitAction::SpeedbrakeArm(true), &mut s, &mut ctrl)
        .unwrap();
    assert!(ctrl.speedbrake_armed);
    c.apply_action(CockpitAction::SpeedbrakeExtension(0.5), &mut s, &mut ctrl)
        .unwrap();
    assert_eq!(ctrl.speedbrake_extension, 0.5);
    assert!(!ctrl.speedbrake_armed);
    c.apply_action(CockpitAction::SpeedbrakeExtension(25.0), &mut s, &mut ctrl)
        .unwrap();
    assert_eq!(ctrl.speedbrake_extension, 1.0);
    c.apply_action(CockpitAction::SpeedbrakeExtension(-25.0), &mut s, &mut ctrl)
        .unwrap();
    assert_eq!(ctrl.speedbrake_extension, 0.0);

    c.apply_action(
        CockpitAction::Sidestick {
            roll: 2.0,
            pitch: -2.0,
        },
        &mut s,
        &mut ctrl,
    )
    .unwrap();
    assert_eq!((ctrl.sidestick_roll, ctrl.sidestick_pitch), (1.0, -1.0));
    c.apply_action(CockpitAction::RudderPedal(f64::NAN), &mut s, &mut ctrl)
        .unwrap();
    assert_eq!(ctrl.rudder_pedal, 0.0);
    c.apply_action(
        CockpitAction::BrakePedals {
            left: f64::INFINITY,
            right: 0.4,
        },
        &mut s,
        &mut ctrl,
    )
    .unwrap();
    assert_eq!((ctrl.brake_pedal_left, ctrl.brake_pedal_right), (0.0, 0.4));
    c.apply_action(
        CockpitAction::ThrottleLever(EngineId::Two, 0.75),
        &mut s,
        &mut ctrl,
    )
    .unwrap();
    assert_eq!(ctrl.throttle_levers, [0.0, 0.75]);
}

#[test]
fn apply_action_never_writes_aircraft_state() {
    let mut c = cockpit();
    let mut s = state();
    s.physics = A320PhysicsState::parked();
    s.autoflight.selected_heading_deg = 123.0;
    s.electrical.battery_v = 28.0;
    s.gear.down_and_locked = [true; 3];
    let before = s;

    for action in [
        CockpitAction::BatteryMaster(true),
        CockpitAction::ExternalPower(true),
        CockpitAction::ApuMaster(true),
        CockpitAction::ApuStart(true),
        CockpitAction::EngineStartSelector(EngineId::One, 1),
        CockpitAction::FuelPump(FuelPump::MainLeft, true),
        CockpitAction::HydraulicPump(HydraulicPump::BlueElectric, true),
        CockpitAction::AirConditioning(AirConditioning::Pack1, true),
        CockpitAction::Light(LightId::Landing, LightState::Bright),
        CockpitAction::GearLever(GearLeverPosition::Up),
        CockpitAction::FlapHandle(FlapDetent::Full),
        CockpitAction::SpeedbrakeExtension(1.0),
        CockpitAction::ParkingBrake(true),
        CockpitAction::Sidestick {
            roll: 1.0,
            pitch: 1.0,
        },
        CockpitAction::ThrottleLever(EngineId::One, 1.0),
        CockpitAction::FcuKnob(FcuKnob::Altitude, 100),
        CockpitAction::FcuButton(FcuButton::Ap1),
        CockpitAction::McduKey(McduKey::Char('A')),
        CockpitAction::Camera(CameraId::Ecam),
    ] {
        let mut ctrl = CockpitControls::new();
        c.apply_action(action, &mut s, &mut ctrl).unwrap();
        assert_eq!(s, before, "state was modified by {:?}", action);
    }
}

#[test]
fn extreme_payloads_never_panic() {
    let mut c = cockpit();
    let mut s = state();
    let mut ctrl = CockpitControls::new();
    let extremes = [
        CockpitAction::SpeedbrakeExtension(f64::NAN),
        CockpitAction::SpeedbrakeExtension(f64::INFINITY),
        CockpitAction::Sidestick {
            roll: f64::NAN,
            pitch: f64::INFINITY,
        },
        CockpitAction::RudderPedal(f64::NEG_INFINITY),
        CockpitAction::BrakePedals {
            left: f64::NAN,
            right: f64::INFINITY,
        },
        CockpitAction::ThrottleLever(EngineId::One, f64::NAN),
        CockpitAction::EngineStartSelector(EngineId::Two, i32::MIN),
        CockpitAction::EngineStartSelector(EngineId::Two, i32::MAX),
        CockpitAction::FcuKnob(FcuKnob::Heading, i32::MIN),
        CockpitAction::FcuKnob(FcuKnob::Altitude, i32::MAX),
        CockpitAction::FcuKnob(FcuKnob::Speed, i32::MIN),
        CockpitAction::McduKey(McduKey::Lsk(0)),
    ];
    for action in extremes {
        c.apply_action(action, &mut s, &mut ctrl).unwrap();
    }
    assert!(ctrl.speedbrake_extension.is_finite());
    assert!(ctrl.fcu.selected_altitude_ft.is_finite());
}
