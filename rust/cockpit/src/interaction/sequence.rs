//! Deterministic action sequences used to start and fly the aircraft.
//!
//! The cold-start sequence contains **only** `CockpitAction` values: no direct
//! field writes and no privileged setter calls. Applying it to a fresh
//! [`Interaction`] reproduces a cold-and-dark start through the same control
//! channel a real UI would use. A second, coordinate-only form proves that the
//! hotspots declared in `layout.rs` are sufficient to perform the same start
//! by clicking.

#![forbid(unsafe_code)]

use crate::action::{
    AirConditioning, CockpitAction, EngineId, FlapDetent, FuelPump, GearLeverPosition, HydraulicPump,
};
use super::dispatch::{Click, Interaction};
use crate::PANELS;
use sim_types::SimError;

/// Cold-and-dark start, expressed purely as cockpit actions.
///
/// The three `EngineStartSelector` steps per engine move the detent
/// `Off -> Crank -> Start -> Ignition`; no direct control-field mutation is used.
pub const COLD_START_ACTIONS: &[CockpitAction] = &[
    // Electrical and APU.
    CockpitAction::BatteryMaster(true),
    CockpitAction::ExternalPower(true),
    CockpitAction::ApuMaster(true),
    CockpitAction::ApuStart(true),
    CockpitAction::AirConditioning(AirConditioning::ApuBleed, true),
    // Fuel and pneumatics.
    CockpitAction::FuelPump(FuelPump::MainLeft, true),
    CockpitAction::FuelPump(FuelPump::MainRight, true),
    CockpitAction::AirConditioning(AirConditioning::Bleed1, true),
    CockpitAction::AirConditioning(AirConditioning::Pack1, true),
    // Hydraulics.
    CockpitAction::HydraulicPump(HydraulicPump::BlueElectric, true),
    CockpitAction::HydraulicPump(HydraulicPump::GreenEngineDriven, true),
    CockpitAction::HydraulicPump(HydraulicPump::YellowEngineDriven, true),
    // ENG 1: Off -> Crank -> Start -> Ignition.
    CockpitAction::EngineStartSelector(EngineId::One, 1),
    CockpitAction::EngineStartSelector(EngineId::One, 1),
    CockpitAction::EngineStartSelector(EngineId::One, 1),
    // ENG 2: Off -> Crank -> Start -> Ignition.
    CockpitAction::EngineStartSelector(EngineId::Two, 1),
    CockpitAction::EngineStartSelector(EngineId::Two, 1),
    CockpitAction::EngineStartSelector(EngineId::Two, 1),
    // Configuration for the start/taxi phase.
    CockpitAction::GearLever(GearLeverPosition::Down),
    CockpitAction::FlapHandle(FlapDetent::D2),
    CockpitAction::SpeedbrakeExtension(0.0),
    CockpitAction::ParkingBrake(false),
    CockpitAction::ThrottleLever(EngineId::One, 0.0),
    CockpitAction::ThrottleLever(EngineId::Two, 0.0),
];

/// Locate a declared hotspot by id and return a click at its centre.
///
/// Returns `None` for an unknown id. Using the layout table here rather than
/// hard-coded numbers means the sequence cannot drift from the rendered panel.
pub fn click_for_switch(id: &str) -> Option<Click> {
    PANELS.iter().find_map(|panel| {
        panel
            .find(id)
            .map(|sw| Click::new(panel.id, sw.x, sw.y))
    })
}

/// The cold-start sequence as pointer clicks on declared hotspots. Each id is
/// expected to exist; a `None` here is a layout/sequence mismatch bug.
pub fn cold_start_clicks() -> Vec<Click> {
    const IDS: &[&str] = &[
        "ovhd-bat",
        "ovhd-ext-pwr",
        "ovhd-apu-master",
        "ovhd-apu-start",
        "ovhd-apu-bleed",
        "ovhd-fuel-main-l",
        "ovhd-fuel-main-r",
        "ovhd-bleed-1",
        "ovhd-pack-1",
        "ovhd-hyd-blue",
        "ovhd-hyd-green",
        "ovhd-hyd-yellow-eng",
        "ovhd-eng1-start",
        "ovhd-eng1-start",
        "ovhd-eng1-start",
        "ovhd-eng2-start",
        "ovhd-eng2-start",
        "ovhd-eng2-start",
        "ped-gear-down",
        "ped-flap-2",
        "ped-spoiler-retract",
        "ped-park-brake-rel",
        "ped-thr1-idle",
        "ped-thr2-idle",
    ];
    IDS.iter()
        .map(|id| {
            click_for_switch(id)
                .unwrap_or_else(|| panic!("cold-start switch '{}' is not declared in PANELS", id))
        })
        .collect()
}

/// Apply the action-only cold start to a fresh interaction.
pub fn cold_start(i: &mut Interaction) -> Result<(), SimError> {
    i.press_all(COLD_START_ACTIONS)
}

/// Apply the coordinate-only cold start. Returns the number of successful
/// hotspot hits; it equals `COLD_START_ACTIONS.len()` on a well-formed layout.
pub fn cold_start_by_click(i: &mut Interaction) -> Result<usize, SimError> {
    i.click_all(&cold_start_clicks())
}

/// A short demonstration of the direct flight controls. Actions only: these
/// are the inputs the FBW and hydraulics setters consume on the next step.
pub const DIRECT_CONTROL_INPUTS: &[CockpitAction] = &[
    CockpitAction::Sidestick { roll: 0.0, pitch: 1.0 },
    CockpitAction::RudderPedal(-1.0),
    CockpitAction::BrakePedals { left: 1.0, right: 0.4 },
    CockpitAction::SpeedbrakeArm(true),
    CockpitAction::SpeedbrakeExtension(0.5),
    CockpitAction::ThrottleLever(EngineId::One, 0.75),
    CockpitAction::ThrottleLever(EngineId::Two, 0.75),
];
