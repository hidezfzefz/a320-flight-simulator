//! Renderer-facing panel layout data and normalised-coordinate hit testing.
//!
//! This module contains **data only**. It does not draw anything, does not
//! reference wgpu, and does not ship any mesh or texture assets. A rendering
//! agent consumes `PANELS` to place interactive hotspots over its own
//! geometry and calls `hit_test` to translate a pointer position into a
//! `CockpitAction`.
//!
//! The click-to-control wiring and the documented action-to-setter map live in
//! the [`interaction`] submodule. It is declared here (with an explicit
//! `#[path]`) so that all changes stay inside the `layout.rs` / `interaction/`
//! ownership boundary; no crate-root file has to be edited.

// `#[path]` keeps the new interaction module inside this file's ownership
// boundary while resolving to rust/cockpit/src/interaction/mod.rs.
#[path = "interaction/mod.rs"]
#[allow(dead_code)] // Awaiting the crate-root re-export by the final integrator.
pub mod interaction;

use crate::action::{
    AirConditioning, CameraId, CockpitAction, EngineId, FcuButton, FcuKnob, FlapDetent, FuelPump,
    GearLeverPosition, HydraulicPump, LightId, LightState, McduKey,
};

/// Visual class of a control. The renderer may use this to choose a widget;
/// the interaction model treats all four identically.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum SwitchKind {
    Switch,
    Knob,
    Lever,
    Button,
}

/// One interactive hotspot on a panel.
///
/// `x` and `y` are the centre of the hotspot in **normalised panel
/// coordinates**: `(0.0, 0.0)` is the top-left of the panel and `(1.0, 1.0)`
/// is the bottom-right, independent of the panel's pixel size. `width` and
/// `height` are the full extents of the hit rectangle in the same units.
#[derive(Copy, Clone, Debug, PartialEq)]
pub struct Switch {
    pub id: &'static str,
    pub label: &'static str,
    pub kind: SwitchKind,
    pub x: f64,
    pub y: f64,
    pub width: f64,
    pub height: f64,
    pub action: CockpitAction,
}

impl Switch {
    /// True if a finite normalised point falls inside this hotspot. NaNs and
    /// infinities never hit; degenerate extents hit only on an exact match.
    pub fn contains(self, x: f64, y: f64) -> bool {
        if !x.is_finite() || !y.is_finite() {
            return false;
        }
        let half_w = (self.width * 0.5).abs();
        let half_h = (self.height * 0.5).abs();
        x >= self.x - half_w && x <= self.x + half_w && y >= self.y - half_h && y <= self.y + half_h
    }
}

/// Constant constructor used to build the static layout tables.
pub const fn switch(
    id: &'static str,
    label: &'static str,
    kind: SwitchKind,
    x: f64,
    y: f64,
    action: CockpitAction,
) -> Switch {
    Switch {
        id,
        label,
        kind,
        x,
        y,
        width: 0.05,
        height: 0.06,
        action,
    }
}

/// A named panel and its interactive hotspots. The panel itself covers the
/// whole `[0, 1] x [0, 1]` normalised coordinate space.
#[derive(Copy, Clone, Debug, PartialEq)]
pub struct Panel {
    pub id: &'static str,
    pub label: &'static str,
    pub switches: &'static [Switch],
}

impl Panel {
    /// Looks up a hotspot by its stable id within this panel.
    pub fn find(self, id: &str) -> Option<&'static Switch> {
        self.switches.iter().find(|s| s.id == id)
    }
}

// ---------------------------------------------------------------------------
// Overhead panel
// ---------------------------------------------------------------------------

pub const OVERHEAD_PANEL: Panel = Panel {
    id: "overhead",
    label: "Overhead panel",
    switches: &[
        switch(
            "ovhd-bat",
            "BAT",
            SwitchKind::Switch,
            0.12,
            0.10,
            CockpitAction::BatteryMaster(true),
        ),
        switch(
            "ovhd-ext-pwr",
            "EXT PWR",
            SwitchKind::Switch,
            0.30,
            0.10,
            CockpitAction::ExternalPower(true),
        ),
        switch(
            "ovhd-apu-master",
            "APU MASTER",
            SwitchKind::Switch,
            0.52,
            0.10,
            CockpitAction::ApuMaster(true),
        ),
        switch(
            "ovhd-apu-start",
            "APU START",
            SwitchKind::Button,
            0.72,
            0.10,
            CockpitAction::ApuStart(true),
        ),
        switch(
            "ovhd-apu-bleed",
            "APU BLEED",
            SwitchKind::Switch,
            0.88,
            0.10,
            CockpitAction::AirConditioning(AirConditioning::ApuBleed, true),
        ),
        // Both start selectors step towards IGNITION when clicked so a
        // pointer-only sequence can start each engine from OFF identically.
        switch(
            "ovhd-eng1-start",
            "ENG 1 START",
            SwitchKind::Knob,
            0.25,
            0.24,
            CockpitAction::EngineStartSelector(EngineId::One, 1),
        ),
        switch(
            "ovhd-eng2-start",
            "ENG 2 START",
            SwitchKind::Knob,
            0.60,
            0.24,
            CockpitAction::EngineStartSelector(EngineId::Two, 1),
        ),
        switch(
            "ovhd-fuel-main-l",
            "MAIN L",
            SwitchKind::Switch,
            0.12,
            0.38,
            CockpitAction::FuelPump(FuelPump::MainLeft, true),
        ),
        switch(
            "ovhd-fuel-main-r",
            "MAIN R",
            SwitchKind::Switch,
            0.28,
            0.38,
            CockpitAction::FuelPump(FuelPump::MainRight, true),
        ),
        switch(
            "ovhd-fuel-ctr-l",
            "CTR L",
            SwitchKind::Switch,
            0.45,
            0.38,
            CockpitAction::FuelPump(FuelPump::CenterLeft, true),
        ),
        switch(
            "ovhd-fuel-ctr-r",
            "CTR R",
            SwitchKind::Switch,
            0.62,
            0.38,
            CockpitAction::FuelPump(FuelPump::CenterRight, true),
        ),
        switch(
            "ovhd-fuel-apu",
            "APU PUMP",
            SwitchKind::Switch,
            0.82,
            0.38,
            CockpitAction::FuelPump(FuelPump::Apu, true),
        ),
        switch(
            "ovhd-hyd-blue",
            "BLUE ELEC",
            SwitchKind::Switch,
            0.12,
            0.52,
            CockpitAction::HydraulicPump(HydraulicPump::BlueElectric, true),
        ),
        switch(
            "ovhd-hyd-green",
            "GREEN ENG",
            SwitchKind::Switch,
            0.30,
            0.52,
            CockpitAction::HydraulicPump(HydraulicPump::GreenEngineDriven, true),
        ),
        switch(
            "ovhd-hyd-yellow-eng",
            "YELLOW ENG",
            SwitchKind::Switch,
            0.52,
            0.52,
            CockpitAction::HydraulicPump(HydraulicPump::YellowEngineDriven, true),
        ),
        switch(
            "ovhd-hyd-yellow-elec",
            "YELLOW ELEC",
            SwitchKind::Switch,
            0.78,
            0.52,
            CockpitAction::HydraulicPump(HydraulicPump::YellowElectric, true),
        ),
        switch(
            "ovhd-pack-1",
            "PACK 1",
            SwitchKind::Switch,
            0.20,
            0.66,
            CockpitAction::AirConditioning(AirConditioning::Pack1, true),
        ),
        switch(
            "ovhd-pack-2",
            "PACK 2",
            SwitchKind::Switch,
            0.40,
            0.66,
            CockpitAction::AirConditioning(AirConditioning::Pack2, true),
        ),
        switch(
            "ovhd-recirc",
            "RECIRC FAN",
            SwitchKind::Switch,
            0.62,
            0.66,
            CockpitAction::AirConditioning(AirConditioning::RecirculationFan, true),
        ),
        switch(
            "ovhd-bleed-1",
            "BLEED 1",
            SwitchKind::Switch,
            0.80,
            0.66,
            CockpitAction::AirConditioning(AirConditioning::Bleed1, true),
        ),
        switch(
            "ovhd-bleed-2",
            "BLEED 2",
            SwitchKind::Switch,
            0.93,
            0.66,
            CockpitAction::AirConditioning(AirConditioning::Bleed2, true),
        ),
        switch(
            "ovhd-light-panel",
            "PANEL LT",
            SwitchKind::Switch,
            0.10,
            0.80,
            CockpitAction::Light(LightId::Overhead, LightState::Bright),
        ),
        switch(
            "ovhd-light-instr",
            "INST LT",
            SwitchKind::Switch,
            0.25,
            0.80,
            CockpitAction::Light(LightId::Instrument, LightState::Bright),
        ),
        switch(
            "ovhd-light-flood",
            "FLOOD LT",
            SwitchKind::Switch,
            0.40,
            0.80,
            CockpitAction::Light(LightId::Flood, LightState::Bright),
        ),
        switch(
            "ovhd-light-annun",
            "ANNUN LT",
            SwitchKind::Switch,
            0.55,
            0.80,
            CockpitAction::Light(LightId::Annunciator, LightState::Bright),
        ),
        switch(
            "ovhd-light-logo",
            "LOGO LT",
            SwitchKind::Switch,
            0.70,
            0.80,
            CockpitAction::Light(LightId::Logo, LightState::Bright),
        ),
        switch(
            "ovhd-light-nav",
            "NAV LT",
            SwitchKind::Switch,
            0.85,
            0.80,
            CockpitAction::Light(LightId::Navigation, LightState::Bright),
        ),
        switch(
            "ovhd-light-beacon",
            "BEACON",
            SwitchKind::Switch,
            0.10,
            0.93,
            CockpitAction::Light(LightId::Beacon, LightState::Bright),
        ),
        switch(
            "ovhd-light-strobe",
            "STROBE",
            SwitchKind::Switch,
            0.25,
            0.93,
            CockpitAction::Light(LightId::Strobe, LightState::Bright),
        ),
        switch(
            "ovhd-light-wing",
            "WING LT",
            SwitchKind::Switch,
            0.40,
            0.93,
            CockpitAction::Light(LightId::Wing, LightState::Bright),
        ),
        switch(
            "ovhd-light-landing",
            "LAND LT",
            SwitchKind::Switch,
            0.55,
            0.93,
            CockpitAction::Light(LightId::Landing, LightState::Bright),
        ),
        switch(
            "ovhd-light-taxi",
            "TAXI LT",
            SwitchKind::Switch,
            0.70,
            0.93,
            CockpitAction::Light(LightId::Taxi, LightState::Bright),
        ),
        switch(
            "ovhd-light-cabin",
            "CABIN LT",
            SwitchKind::Switch,
            0.85,
            0.93,
            CockpitAction::Light(LightId::Cabin, LightState::Bright),
        ),
    ],
};

// ---------------------------------------------------------------------------
// FCU
// ---------------------------------------------------------------------------

pub const FCU_PANEL: Panel = Panel {
    id: "fcu",
    label: "Flight Control Unit",
    switches: &[
        switch(
            "fcu-speed-knob",
            "SPD KNOB",
            SwitchKind::Knob,
            0.12,
            0.34,
            CockpitAction::FcuKnob(FcuKnob::Speed, 1),
        ),
        switch(
            "fcu-speed-push",
            "SPD/MACH",
            SwitchKind::Button,
            0.12,
            0.70,
            CockpitAction::FcuButton(FcuButton::SpeedMach),
        ),
        switch(
            "fcu-hdg-knob",
            "HDG KNOB",
            SwitchKind::Knob,
            0.34,
            0.34,
            CockpitAction::FcuKnob(FcuKnob::Heading, 1),
        ),
        switch(
            "fcu-hdg-push",
            "HDG MODE",
            SwitchKind::Button,
            0.34,
            0.70,
            CockpitAction::FcuButton(FcuButton::Heading),
        ),
        switch(
            "fcu-ap1",
            "AP1",
            SwitchKind::Button,
            0.50,
            0.22,
            CockpitAction::FcuButton(FcuButton::Ap1),
        ),
        switch(
            "fcu-ap2",
            "AP2",
            SwitchKind::Button,
            0.58,
            0.22,
            CockpitAction::FcuButton(FcuButton::Ap2),
        ),
        switch(
            "fcu-fd",
            "FD",
            SwitchKind::Button,
            0.66,
            0.22,
            CockpitAction::FcuButton(FcuButton::FlightDirector),
        ),
        switch(
            "fcu-athr",
            "A/THR",
            SwitchKind::Button,
            0.74,
            0.22,
            CockpitAction::FcuButton(FcuButton::AutoThrust),
        ),
        switch(
            "fcu-loc",
            "LOC",
            SwitchKind::Button,
            0.50,
            0.48,
            CockpitAction::FcuButton(FcuButton::Loc),
        ),
        switch(
            "fcu-appr",
            "APPR",
            SwitchKind::Button,
            0.58,
            0.48,
            CockpitAction::FcuButton(FcuButton::Approach),
        ),
        switch(
            "fcu-exped",
            "EXPED",
            SwitchKind::Button,
            0.66,
            0.48,
            CockpitAction::FcuButton(FcuButton::Expedite),
        ),
        switch(
            "fcu-nav",
            "NAV",
            SwitchKind::Button,
            0.74,
            0.48,
            CockpitAction::FcuButton(FcuButton::Nav),
        ),
        switch(
            "fcu-alt-knob",
            "ALT KNOB",
            SwitchKind::Knob,
            0.88,
            0.34,
            CockpitAction::FcuKnob(FcuKnob::Altitude, 1),
        ),
        switch(
            "fcu-alt-push",
            "ALT HOLD",
            SwitchKind::Button,
            0.88,
            0.70,
            CockpitAction::FcuButton(FcuButton::AltitudeHold),
        ),
        switch(
            "fcu-vs",
            "V/S",
            SwitchKind::Button,
            0.50,
            0.78,
            CockpitAction::FcuButton(FcuButton::VerticalSpeed),
        ),
    ],
};

// ---------------------------------------------------------------------------
// Pedestal
// ---------------------------------------------------------------------------

pub const PEDESTAL_PANEL: Panel = Panel {
    id: "pedestal",
    label: "Pedestal",
    switches: &[
        switch(
            "ped-gear-up",
            "GEAR UP",
            SwitchKind::Lever,
            0.12,
            0.25,
            CockpitAction::GearLever(GearLeverPosition::Up),
        ),
        switch(
            "ped-gear-down",
            "GEAR DN",
            SwitchKind::Lever,
            0.24,
            0.25,
            CockpitAction::GearLever(GearLeverPosition::Down),
        ),
        switch(
            "ped-flap-0",
            "FLAP 0",
            SwitchKind::Lever,
            0.12,
            0.50,
            CockpitAction::FlapHandle(FlapDetent::D0),
        ),
        switch(
            "ped-flap-1",
            "FLAP 1",
            SwitchKind::Lever,
            0.20,
            0.50,
            CockpitAction::FlapHandle(FlapDetent::D1),
        ),
        switch(
            "ped-flap-2",
            "FLAP 2",
            SwitchKind::Lever,
            0.28,
            0.50,
            CockpitAction::FlapHandle(FlapDetent::D2),
        ),
        switch(
            "ped-flap-3",
            "FLAP 3",
            SwitchKind::Lever,
            0.36,
            0.50,
            CockpitAction::FlapHandle(FlapDetent::D3),
        ),
        switch(
            "ped-flap-full",
            "FLAP FULL",
            SwitchKind::Lever,
            0.45,
            0.50,
            CockpitAction::FlapHandle(FlapDetent::Full),
        ),
        switch(
            "ped-spoiler-arm",
            "SPOILERS ARM",
            SwitchKind::Switch,
            0.60,
            0.30,
            CockpitAction::SpeedbrakeArm(true),
        ),
        switch(
            "ped-spoiler-disarm",
            "SPOILERS DISARM",
            SwitchKind::Switch,
            0.72,
            0.30,
            CockpitAction::SpeedbrakeArm(false),
        ),
        switch(
            "ped-spoiler-retract",
            "SPOILERS RET",
            SwitchKind::Lever,
            0.60,
            0.48,
            CockpitAction::SpeedbrakeExtension(0.0),
        ),
        switch(
            "ped-spoiler-deploy",
            "SPOILERS FULL",
            SwitchKind::Lever,
            0.72,
            0.48,
            CockpitAction::SpeedbrakeExtension(1.0),
        ),
        switch(
            "ped-park-brake-set",
            "PARK BRK SET",
            SwitchKind::Lever,
            0.78,
            0.70,
            CockpitAction::ParkingBrake(true),
        ),
        switch(
            "ped-park-brake-rel",
            "PARK BRK REL",
            SwitchKind::Lever,
            0.92,
            0.70,
            CockpitAction::ParkingBrake(false),
        ),
        // Throttle quadrant. Four detents per lever are exposed as explicit
        // hotspots so a click sets an absolute lever position: the underlying
        // `ThrottleLever` action is a setter, not a relative step. Positions
        // are approximations of the real quadrant geometry; the detent values
        // are the documented [0, 1] control range, not thrust settings.
        switch(
            "ped-thr1-idle",
            "THR 1 IDLE",
            SwitchKind::Lever,
            0.08,
            0.88,
            CockpitAction::ThrottleLever(EngineId::One, 0.0),
        ),
        switch(
            "ped-throttle-1",
            "THR 1 CLB",
            SwitchKind::Lever,
            0.18,
            0.88,
            CockpitAction::ThrottleLever(EngineId::One, 1.0),
        ),
        switch(
            "ped-thr1-toga",
            "THR 1 TOGA",
            SwitchKind::Lever,
            0.18,
            0.96,
            CockpitAction::ThrottleLever(EngineId::One, 1.0),
        ),
        switch(
            "ped-thr1-rev",
            "THR 1 REV",
            SwitchKind::Lever,
            0.08,
            0.96,
            CockpitAction::ThrottleLever(EngineId::One, 0.0),
        ),
        switch(
            "ped-thr2-idle",
            "THR 2 IDLE",
            SwitchKind::Lever,
            0.30,
            0.88,
            CockpitAction::ThrottleLever(EngineId::Two, 0.0),
        ),
        switch(
            "ped-throttle-2",
            "THR 2 CLB",
            SwitchKind::Lever,
            0.40,
            0.88,
            CockpitAction::ThrottleLever(EngineId::Two, 1.0),
        ),
        switch(
            "ped-thr2-toga",
            "THR 2 TOGA",
            SwitchKind::Lever,
            0.40,
            0.96,
            CockpitAction::ThrottleLever(EngineId::Two, 1.0),
        ),
        switch(
            "ped-thr2-rev",
            "THR 2 REV",
            SwitchKind::Lever,
            0.30,
            0.96,
            CockpitAction::ThrottleLever(EngineId::Two, 0.0),
        ),
    ],
};

// ---------------------------------------------------------------------------
// Direct flight controls. A real sidestick and rudder are analogue axes; the
// hotspots below are discrete *commands* (full deflection or recentre) that
// emit the same `CockpitAction` a continuous input device would. This is a
// documented approximation, not a claim of force-feedback fidelity.
// ---------------------------------------------------------------------------

/// Captain's sidestick. Positive pitch is nose-up and positive roll is
/// right-wing-down, matching the FBW `set_sidestick(pitch, roll)` contract.
pub const SIDESTICK_PANEL: Panel = Panel {
    id: "sidestick",
    label: "Sidestick (captain)",
    switches: &[
        switch(
            "stick-centre",
            "STICK CENTRE",
            SwitchKind::Button,
            0.50,
            0.50,
            CockpitAction::Sidestick { roll: 0.0, pitch: 0.0 },
        ),
        switch(
            "stick-pitch-up",
            "PITCH UP",
            SwitchKind::Lever,
            0.50,
            0.20,
            CockpitAction::Sidestick { roll: 0.0, pitch: 1.0 },
        ),
        switch(
            "stick-pitch-down",
            "PITCH DOWN",
            SwitchKind::Lever,
            0.50,
            0.80,
            CockpitAction::Sidestick { roll: 0.0, pitch: -1.0 },
        ),
        switch(
            "stick-roll-left",
            "ROLL LEFT",
            SwitchKind::Lever,
            0.20,
            0.50,
            CockpitAction::Sidestick { roll: -1.0, pitch: 0.0 },
        ),
        switch(
            "stick-roll-right",
            "ROLL RIGHT",
            SwitchKind::Lever,
            0.80,
            0.50,
            CockpitAction::Sidestick { roll: 1.0, pitch: 0.0 },
        ),
    ],
};

/// Rudder pedals and toe brakes. Brake hotspots emit absolute pressures; the
/// release hotspot zeroes both pedals so a click can always undo a brake input.
pub const RUDDER_PANEL: Panel = Panel {
    id: "rudder",
    label: "Rudder pedals / brakes",
    switches: &[
        switch(
            "rudder-centre",
            "RUDDER CENTRE",
            SwitchKind::Button,
            0.50,
            0.30,
            CockpitAction::RudderPedal(0.0),
        ),
        switch(
            "rudder-left",
            "RUDDER L",
            SwitchKind::Lever,
            0.20,
            0.30,
            CockpitAction::RudderPedal(-1.0),
        ),
        switch(
            "rudder-right",
            "RUDDER R",
            SwitchKind::Lever,
            0.80,
            0.30,
            CockpitAction::RudderPedal(1.0),
        ),
        switch(
            "brake-left",
            "BRAKE L",
            SwitchKind::Lever,
            0.30,
            0.70,
            CockpitAction::BrakePedals { left: 1.0, right: 0.0 },
        ),
        switch(
            "brake-right",
            "BRAKE R",
            SwitchKind::Lever,
            0.70,
            0.70,
            CockpitAction::BrakePedals { left: 0.0, right: 1.0 },
        ),
        switch(
            "brake-release",
            "BRAKE REL",
            SwitchKind::Button,
            0.50,
            0.90,
            CockpitAction::BrakePedals { left: 0.0, right: 0.0 },
        ),
    ],
};

// ---------------------------------------------------------------------------
// Display panels. These expose camera selection hotspots only; the displays
// themselves are rendered and updated by the instruments/rendering agents.
// ---------------------------------------------------------------------------

pub const PFD_PANEL: Panel = Panel {
    id: "pfd",
    label: "Primary Flight Display",
    switches: &[
        switch(
            "pfd-cam-wide",
            "CAM WIDE",
            SwitchKind::Button,
            0.10,
            0.90,
            CockpitAction::Camera(CameraId::Wide),
        ),
        switch(
            "pfd-cam-pfd",
            "CAM PFD",
            SwitchKind::Button,
            0.90,
            0.90,
            CockpitAction::Camera(CameraId::Pfd),
        ),
    ],
};

pub const ND_PANEL: Panel = Panel {
    id: "nd",
    label: "Navigation Display",
    switches: &[
        switch(
            "nd-cam-capt",
            "CAM CAPT",
            SwitchKind::Button,
            0.10,
            0.90,
            CockpitAction::Camera(CameraId::Captain),
        ),
        switch(
            "nd-cam-nd",
            "CAM ND",
            SwitchKind::Button,
            0.90,
            0.90,
            CockpitAction::Camera(CameraId::Nd),
        ),
    ],
};

pub const ECAM_PANEL: Panel = Panel {
    id: "ecam",
    label: "ECAM displays",
    switches: &[
        switch(
            "ecam-cam-overhead",
            "CAM OVHD",
            SwitchKind::Button,
            0.10,
            0.90,
            CockpitAction::Camera(CameraId::Overhead),
        ),
        switch(
            "ecam-cam-ecam",
            "CAM ECAM",
            SwitchKind::Button,
            0.90,
            0.90,
            CockpitAction::Camera(CameraId::Ecam),
        ),
    ],
};

// ---------------------------------------------------------------------------
// MCDU (extra panel so MCDU keys are reachable through hit testing too)
// ---------------------------------------------------------------------------

pub const MCDU_PANEL: Panel = Panel {
    id: "mcdu",
    label: "MCDU keyboard",
    switches: &[
        switch(
            "mcdu-lsk-1",
            "LSK 1",
            SwitchKind::Button,
            0.10,
            0.10,
            CockpitAction::McduKey(McduKey::Lsk(1)),
        ),
        switch(
            "mcdu-lsk-2",
            "LSK 2",
            SwitchKind::Button,
            0.10,
            0.20,
            CockpitAction::McduKey(McduKey::Lsk(2)),
        ),
        switch(
            "mcdu-lsk-3",
            "LSK 3",
            SwitchKind::Button,
            0.10,
            0.30,
            CockpitAction::McduKey(McduKey::Lsk(3)),
        ),
        switch(
            "mcdu-lsk-4",
            "LSK 4",
            SwitchKind::Button,
            0.10,
            0.40,
            CockpitAction::McduKey(McduKey::Lsk(4)),
        ),
        switch(
            "mcdu-lsk-5",
            "LSK 5",
            SwitchKind::Button,
            0.10,
            0.50,
            CockpitAction::McduKey(McduKey::Lsk(5)),
        ),
        switch(
            "mcdu-lsk-6",
            "LSK 6",
            SwitchKind::Button,
            0.10,
            0.60,
            CockpitAction::McduKey(McduKey::Lsk(6)),
        ),
        switch(
            "mcdu-clr",
            "CLR",
            SwitchKind::Button,
            0.35,
            0.10,
            CockpitAction::McduKey(McduKey::Clear),
        ),
        switch(
            "mcdu-del",
            "DEL",
            SwitchKind::Button,
            0.50,
            0.10,
            CockpitAction::McduKey(McduKey::Delete),
        ),
        switch(
            "mcdu-ent",
            "ENT",
            SwitchKind::Button,
            0.65,
            0.10,
            CockpitAction::McduKey(McduKey::Enter),
        ),
        switch(
            "mcdu-prev",
            "PREV PAGE",
            SwitchKind::Button,
            0.35,
            0.24,
            CockpitAction::McduKey(McduKey::PrevPage),
        ),
        switch(
            "mcdu-next",
            "NEXT PAGE",
            SwitchKind::Button,
            0.50,
            0.24,
            CockpitAction::McduKey(McduKey::NextPage),
        ),
        switch(
            "mcdu-menu",
            "MENU",
            SwitchKind::Button,
            0.65,
            0.24,
            CockpitAction::McduKey(McduKey::Menu),
        ),
        switch(
            "mcdu-fpln",
            "FPLN",
            SwitchKind::Button,
            0.35,
            0.38,
            CockpitAction::McduKey(McduKey::FlightPlan),
        ),
        switch(
            "mcdu-legs",
            "LEGS",
            SwitchKind::Button,
            0.50,
            0.38,
            CockpitAction::McduKey(McduKey::Legs),
        ),
        switch(
            "mcdu-perf",
            "PERF",
            SwitchKind::Button,
            0.65,
            0.38,
            CockpitAction::McduKey(McduKey::Perf),
        ),
        switch(
            "mcdu-init-ref",
            "INIT REF",
            SwitchKind::Button,
            0.35,
            0.52,
            CockpitAction::McduKey(McduKey::InitRef),
        ),
        switch(
            "mcdu-prog",
            "PROG",
            SwitchKind::Button,
            0.50,
            0.52,
            CockpitAction::McduKey(McduKey::Progress),
        ),
        switch(
            "mcdu-fuel-pred",
            "FUEL PRED",
            SwitchKind::Button,
            0.65,
            0.52,
            CockpitAction::McduKey(McduKey::FuelPred),
        ),
        switch(
            "mcdu-navrad",
            "NAVRAD",
            SwitchKind::Button,
            0.35,
            0.66,
            CockpitAction::McduKey(McduKey::NavRad),
        ),
        switch(
            "mcdu-sec-fpln",
            "SEC FPLN",
            SwitchKind::Button,
            0.50,
            0.66,
            CockpitAction::McduKey(McduKey::SecondaryFlightPlan),
        ),
        switch(
            "mcdu-atsu",
            "ATSU",
            SwitchKind::Button,
            0.65,
            0.66,
            CockpitAction::McduKey(McduKey::Atsu),
        ),
        switch(
            "mcdu-space",
            "SP",
            SwitchKind::Button,
            0.35,
            0.80,
            CockpitAction::McduKey(McduKey::Space),
        ),
        switch(
            "mcdu-plusminus",
            "+/-",
            SwitchKind::Button,
            0.50,
            0.80,
            CockpitAction::McduKey(McduKey::PlusMinus),
        ),
        switch(
            "mcdu-slash",
            "/",
            SwitchKind::Button,
            0.65,
            0.80,
            CockpitAction::McduKey(McduKey::Slash),
        ),
        switch(
            "mcdu-a",
            "A",
            SwitchKind::Button,
            0.35,
            0.92,
            CockpitAction::McduKey(McduKey::Char('A')),
        ),
        switch(
            "mcdu-i",
            "I",
            SwitchKind::Button,
            0.50,
            0.92,
            CockpitAction::McduKey(McduKey::Char('I')),
        ),
        switch(
            "mcdu-0",
            "0",
            SwitchKind::Button,
            0.65,
            0.92,
            CockpitAction::McduKey(McduKey::Char('0')),
        ),
    ],
};

/// All panels in stable order. Renderers may iterate this to register hotspots.
pub const PANELS: &[Panel] = &[
    PFD_PANEL,
    ND_PANEL,
    ECAM_PANEL,
    FCU_PANEL,
    OVERHEAD_PANEL,
    PEDESTAL_PANEL,
    SIDESTICK_PANEL,
    RUDDER_PANEL,
    MCDU_PANEL,
];

/// Looks up a panel by id, case-insensitively and tolerating a leading `/`.
pub fn panel_by_id(id: &str) -> Option<&'static Panel> {
    let normalized = id.trim().trim_start_matches('/');
    PANELS
        .iter()
        .find(|p| p.id.eq_ignore_ascii_case(normalized))
}

/// Translates a normalised point on the named panel into a cockpit action.
///
/// Returns `None` for unknown panels, out-of-range coordinates, non-finite
/// coordinates, or points outside every hotspot. Later-declared hotspots win
/// if rectangles overlap, matching topmost-wins painter order.
pub fn hit_test(panel: &str, x: f64, y: f64) -> Option<CockpitAction> {
    let panel = panel_by_id(panel)?;
    if !x.is_finite() || !y.is_finite() || !(0.0..=1.0).contains(&x) || !(0.0..=1.0).contains(&y) {
        return None;
    }
    panel
        .switches
        .iter()
        .rev()
        .find(|s| s.contains(x, y))
        .map(|s| s.action)
}
