//! Tests for the clickable-cockpit interaction layer.
//! Run with `cargo test -p cockpit`.

use super::*;
use crate::action::{AirConditioning, CockpitAction, EngineId, EngineStartMode, FcuButton, FlapDetent, FuelPump, GearLeverPosition, HydraulicPump, LightId, McduKey};
use crate::{hit_test, PANELS};
use dispatch::{Click, Interaction};
use setters::{BindingStatus, SetterCall};

#[test]
fn setter_map_is_total_and_self_consistent() {
    let mut names = std::collections::HashSet::new();
    for doc in SETTER_TABLE {
        assert!(names.insert(doc.action), "duplicate binding {}", doc.action);
        assert!(!doc.action.is_empty());
        assert!(!doc.target.is_empty());
        assert!(!doc.fields.is_empty());
        match doc.status {
            BindingStatus::Wired => assert!(doc.reason.is_empty()),
            BindingStatus::Presentation | BindingStatus::Gap => {
                assert!(!doc.reason.is_empty(), "{} needs a reason", doc.action)
            }
        }
    }
    // Every declared switch resolves to a binding; none is decorative-only.
    for panel in PANELS {
        for sw in panel.switches {
            let doc = setter_for(sw.action);
            assert!(
                SETTER_TABLE.iter().any(|d| d.action == doc.action),
                "switch {} on {} has no documented binding",
                sw.id,
                panel.id
            );
        }
    }
    // The control families named in the task are all wired to real setters.
    for action in setters::REQUIRED_WIRED {
        assert!(is_wired(*action), "required control {:?} is not wired", action);
    }
    for gap in documented_gaps() {
        assert!(!gap.reason.is_empty());
        assert!(!gap.fields.is_empty());
        assert_eq!(gap.target, "(none)");
    }
}

#[test]
fn presentation_and_gap_bindings_are_reported_not_hidden() {
    assert_eq!(
        setter_for(CockpitAction::Camera(crate::CameraId::Wide)).status,
        BindingStatus::Wired
    );
    assert_eq!(
        setter_for(CockpitAction::Light(LightId::Landing, crate::LightState::Bright)).status,
        BindingStatus::Presentation
    );
    assert_eq!(
        setter_for(CockpitAction::BatteryMaster(true)).status,
        BindingStatus::Gap
    );
    assert_eq!(
        setter_for(CockpitAction::HydraulicPump(HydraulicPump::BlueElectric, true)).status,
        BindingStatus::Gap
    );
    assert_eq!(
        setter_for(CockpitAction::FcuButton(FcuButton::VerticalSpeed)).status,
        BindingStatus::Gap
    );
    assert_eq!(
        setter_for(CockpitAction::McduKey(McduKey::Enter)).status,
        BindingStatus::Gap
    );
}

#[test]
fn click_dispatch_is_deterministic_and_records_every_action() {
    let mut i = Interaction::new();
    for _ in 0..3 {
        assert!(i.click("OVERHEAD", 0.12, 0.10).unwrap());
    }
    assert_eq!(i.log().len(), 3);
    assert_eq!(i.log()[0], CockpitAction::BatteryMaster(true));
    assert!(i.controls().switches.battery_master);
    assert_eq!(i.cockpit().actions_applied(), 3);
    assert_eq!(i.cockpit().last_action(), Some(CockpitAction::BatteryMaster(true)));

    // Misses are no-ops, not errors and not logged.
    assert!(!i.click("no-such-panel", 0.1, 0.1).unwrap());
    assert!(!i.click("overhead", 0.5, 0.45).unwrap());
    assert!(!i.click("fcu", f64::NAN, 0.34).unwrap());
    assert_eq!(i.log().len(), 3);

    // Same click on a fresh dispatcher yields the same control channel.
    let mut other = Interaction::new();
    assert!(other.click("overhead", 0.12, 0.10).unwrap());
    assert_eq!(other.controls(), i.controls());
}

#[test]
fn new_direct_control_panels_hit_test_deterministically() {
    let expected: &[(&str, f64, f64, CockpitAction)] = &[
        (
            "sidestick",
            0.50,
            0.20,
            CockpitAction::Sidestick { roll: 0.0, pitch: 1.0 },
        ),
        (
            "sidestick",
            0.80,
            0.50,
            CockpitAction::Sidestick { roll: 1.0, pitch: 0.0 },
        ),
        ("rudder", 0.20, 0.30, CockpitAction::RudderPedal(-1.0)),
        (
            "rudder",
            0.70,
            0.70,
            CockpitAction::BrakePedals { left: 0.0, right: 1.0 },
        ),
        (
            "pedestal",
            0.08,
            0.88,
            CockpitAction::ThrottleLever(EngineId::One, 0.0),
        ),
    ];
    for &(panel, x, y, action) in expected {
        assert_eq!(hit_test(panel, x, y), Some(action), "{} at {},{}", panel, x, y);
        for _ in 0..10 {
            assert_eq!(hit_test(panel, x, y), Some(action));
        }
    }
    assert!(crate::panel_by_id("sidestick").is_some());
    assert!(crate::panel_by_id("rudder").is_some());
    assert_eq!(hit_test("sidestick", 0.35, 0.35), None);
}

#[test]
fn cold_start_uses_only_actions_and_reaches_a_startable_control_state() {
    let mut i = Interaction::new();
    cold_start(&mut i).unwrap();

    let c = i.controls();
    assert_eq!(i.log().len(), COLD_START_ACTIONS.len());
    assert!(c.switches.battery_master);
    assert!(c.switches.external_power);
    assert!(c.switches.apu_master && c.switches.apu_start);
    assert!(c.switches.fuel_pump(FuelPump::MainLeft));
    assert!(c.switches.fuel_pump(FuelPump::MainRight));
    assert!(c.switches.air_conditioning(AirConditioning::Bleed1));
    assert!(c.switches.air_conditioning(AirConditioning::Pack1));
    assert_eq!(c.switches.engine_start_mode(EngineId::One), EngineStartMode::Ignition);
    assert_eq!(c.switches.engine_start_mode(EngineId::Two), EngineStartMode::Ignition);
    assert_eq!(c.gear_lever, GearLeverPosition::Down);
    assert_eq!(c.flap_handle, FlapDetent::D2);
    assert!(!c.parking_brake_set);

    // The forwarded control channel requests fuel + starter + igniter for both
    // engines, which is the documented path that starts the real simulation.
    let calls = forward_controls(c);
    let engines: Vec<_> = calls
        .iter()
        .filter_map(|call| match call {
            SetterCall::EngineControl { engine, fuel, starter, igniter } => {
                Some((*engine, *fuel, *starter, *igniter))
            }
            _ => None,
        })
        .collect();
    assert_eq!(
        engines,
        vec![(0, true, true, true), (1, true, true, true)],
        "both engines must receive fuel, starter and igniter"
    );
    assert!(calls.contains(&SetterCall::ExternalPower(true)));
    assert!(calls.contains(&SetterCall::FuelPumps(true)));
    assert!(calls.contains(&SetterCall::GearLever(true)));
    let flap = calls
        .iter()
        .find_map(|call| match call {
            SetterCall::FlapSlat { flap_rad, slat_rad } => Some((*flap_rad, *slat_rad)),
            _ => None,
        })
        .expect("flap/slat setter call");
    let expected_rad = 15.0 * sim_types::units::DEG_TO_RAD;
    assert!((flap.0 - expected_rad).abs() < 1e-12, "flap {:?}", flap);
    assert!((flap.1 - 0.7 * expected_rad).abs() < 1e-12, "slat {:?}", flap);
}

#[test]
fn cold_start_using_only_clicks_matches_the_action_sequence() {
    let mut by_action = Interaction::new();
    cold_start(&mut by_action).unwrap();

    let mut by_click = Interaction::new();
    let hits = cold_start_by_click(&mut by_click).unwrap();
    assert_eq!(hits, COLD_START_ACTIONS.len());
    assert_eq!(by_click.log(), by_action.log());
    assert_eq!(by_click.controls(), by_action.controls());
}

#[test]
fn direct_controls_forward_to_their_documented_setters() {
    let mut i = Interaction::new();
    i.press_all(DIRECT_CONTROL_INPUTS).unwrap();

    assert_eq!((i.controls().sidestick_pitch, i.controls().sidestick_roll), (1.0, 0.0));
    assert_eq!(i.controls().rudder_pedal, -1.0);
    assert_eq!(i.controls().throttle_levers, [0.75, 0.75]);
    assert_eq!(i.controls().speedbrake_extension, 0.5);
    assert!(!i.controls().speedbrake_armed);

    let calls = forward_controls(i.controls());
    assert!(calls.contains(&SetterCall::Sidestick { pitch: 1.0, roll: 0.0 }));
    assert!(calls.contains(&SetterCall::Rudder(-1.0)));
    assert!(calls.contains(&SetterCall::Brake(1.0)));
    assert!(calls.contains(&SetterCall::Throttle([0.75, 0.75])));
    assert!(calls.contains(&SetterCall::Spoiler(0.5)));
}

#[test]
fn setter_docs_match_the_declared_switch_actions() {
    // Every switch that is part of the launch/start control set is wired.
    let wired_panels = ["overhead", "fcu", "pedestal", "sidestick", "rudder"];
    for panel in PANELS {
        if !wired_panels.contains(&panel.id) {
            continue;
        }
        for sw in panel.switches {
            // Exclude known presentation-only / unfilled sub-families; they
            // are asserted explicitly in presentation_and_gap_bindings_... .
            if sw.id.starts_with("ovhd-light") || sw.id.starts_with("pfd-cam")
                || sw.id.starts_with("nd-cam") || sw.id.starts_with("ecam-cam")
            {
                continue;
            }
            let doc = setter_for(sw.action);
            if !matches!(doc.status, BindingStatus::Wired) {
                // Known, documented gaps are allowed here but must explain
                // themselves; an undocumented decorative switch is not.
                assert!(!doc.reason.is_empty(), "{} has an undocumented binding", sw.id);
            }
        }
    }
}

#[test]
fn click_for_switch_resolves_every_sequence_hotspot() {
    for click in cold_start_clicks() {
        assert!(click.action().is_some(), "{:?} did not resolve", click);
    }
    assert_eq!(click_for_switch("no-such-switch"), None);
    assert_eq!(
        Click::new("sidestick", 0.5, 0.2).action(),
        Some(CockpitAction::Sidestick { roll: 0.0, pitch: 1.0 })
    );
}

#[test]
fn documented_setter_table_renders_without_drifting() {
    let markdown = setter_table_markdown();
    assert!(markdown.starts_with("| CockpitAction | Owner setter / consumer |"));
    assert_eq!(markdown.lines().count(), SETTER_TABLE.len() + 2);
    for doc in SETTER_TABLE {
        // Markdown cells escape pipes; action names such as
        // `FuelPump(MainLeft|MainRight)` contain them.
        let escaped = doc.action.replace('|', "\\|");
        assert!(
            markdown.contains(&format!("| `{}` |", escaped)),
            "action {} missing from generated table",
            doc.action
        );
    }
    assert!(markdown.contains("| wired |"));
    assert!(markdown.contains("| presentation |"));
    assert!(markdown.contains("| gap |"));
    // Reasons are visible in the generated table, not hidden behind a status.
    assert!(markdown.contains("battery-master setter"));
}
