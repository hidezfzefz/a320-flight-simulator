//! Documented `CockpitAction` -> `CockpitControls` -> subsystem-setter map.
//!
//! Every action in the cockpit vocabulary has exactly one binding here. A
//! binding is either **wired** (a real setter exists and is called by the
//! orchestrator), **presentation** (it changes only renderer/UI state, no
//! `AircraftState` field), or a documented **gap** (the request is latched in
//! `CockpitControls` but no owning setter consumes it yet).
//!
//! This module is deliberately *documentation as data*: it lets a test prove
//! that there are no undocumented decorative switches, and it keeps the
//! authoritative list of missing setters in one place. It does **not** create a
//! second control path. The single path that writes `AircraftState` remains
//! `rust/app/src/simulation.rs::Simulator::forward_controls`, which this crate
//! cannot edit (frozen integration boundary). [`forward_controls`] mirrors that
//! function from the control channel alone so the wiring can be tested here.
//!
//! The mirroring is intentionally limited to inputs derivable from
//! `CockpitControls`. The app additionally holds a timed 14 s starter hold and
//! an engine-fuel latch in private fields; those are noted in the relevant
//! binding rather than guessed here.

#![forbid(unsafe_code)]

use crate::action::{
    AirConditioning, CameraId, CockpitAction, EngineId, FcuButton, FcuKnob, FuelPump,
};
use crate::controls::CockpitControls;
use sim_types::units::DEG_TO_RAD;

/// Status of a documented binding.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum BindingStatus {
    /// A real setter (or an orchestrator write to an owned field) consumes the
    /// control value every fixed step.
    Wired,
    /// The value is read by the renderer/UI; it has no `AircraftState` field.
    Presentation,
    /// No setter consumes the value today. `SetterDoc::reason` explains why.
    Gap,
}

/// One entry of the action -> setter map.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct SetterDoc {
    /// Stable action name (the `CockpitAction` variant).
    pub action: &'static str,
    /// Owning subsystem and setter, or `(none)` for presentation/gap entries.
    pub target: &'static str,
    /// `AircraftState` field(s) the owner ultimately writes, if any.
    pub fields: &'static str,
    /// Whether this binding changes simulated state.
    pub status: BindingStatus,
    /// Explanation for `Presentation` / `Gap`, empty for `Wired`.
    pub reason: &'static str,
}

impl SetterDoc {
    pub const fn wired(
        action: &'static str,
        target: &'static str,
        fields: &'static str,
    ) -> Self {
        Self { action, target, fields, status: BindingStatus::Wired, reason: "" }
    }

    pub const fn presentation(
        action: &'static str,
        target: &'static str,
        reason: &'static str,
    ) -> Self {
        Self {
            action,
            target,
            fields: "(none)",
            status: BindingStatus::Presentation,
            reason,
        }
    }

    pub const fn gap(
        action: &'static str,
        target: &'static str,
        fields: &'static str,
        reason: &'static str,
    ) -> Self {
        Self {
            action,
            target,
            fields,
            status: BindingStatus::Gap,
            reason,
        }
    }
}

// --- Static binding documents ------------------------------------------------

const D_BATTERY: SetterDoc = SetterDoc::gap(
    "BatteryMaster",
    "(none)",
    "controls.switches.battery_master",
    "electrical exposes set_battery_soc but no battery-master setter; the \
     request is latched in CockpitControls and is not consumed by the app.",
);
const D_EXT_PWR: SetterDoc = SetterDoc::wired(
    "ExternalPower",
    "electrical::Electrical::set_external_power",
    "electrical.external_power",
);
const D_APU_MASTER: SetterDoc = SetterDoc::wired(
    "ApuMaster",
    "electrical::Electrical::set_apu_master",
    "electrical.apu_running (via APU state machine)",
);
const D_APU_START: SetterDoc = SetterDoc::wired(
    "ApuStart",
    "electrical::Electrical::set_apu_start",
    "electrical.apu_running / apu_gen_on",
);
const D_ENGINE_START: SetterDoc = SetterDoc::wired(
    "EngineStartSelector",
    "sim-core::PhysicsDriver::set_engine_control",
    "engines[].starter / igniter / fuel_on, physics.n1",
);
const D_FUEL_MAIN: SetterDoc = SetterDoc::wired(
    "FuelPump(MainLeft|MainRight)",
    "fuel-env::FuelEnv::set_pumps",
    "fuel.pumps_on",
);
const D_FUEL_CENTER: SetterDoc = SetterDoc::gap(
    "FuelPump(CenterLeft|CenterRight)",
    "(none)",
    "controls.switches.center_fuel_pumps",
    "the fuel model has one aggregate pumps_on flag; centre-tank pumps have \
     no separate setter or state field.",
);
const D_FUEL_APU: SetterDoc = SetterDoc::gap(
    "FuelPump(Apu)",
    "(none)",
    "controls.switches.apu_fuel_pump",
    "no apu fuel-pump setter is exposed by fuel-env.",
);
const D_HYD_PUMP: SetterDoc = SetterDoc::gap(
    "HydraulicPump",
    "(none)",
    "controls.switches.hydraulic_pumps[4]",
    "hydraulics exposes no pump setter; the four requests are latched but \
     unconsumed.",
);
const D_BLEED: SetterDoc = SetterDoc::wired(
    "AirConditioning(Bleed1|Bleed2)",
    "fuel-env::FuelEnv::set_bleed",
    "pneumatic bleed inputs to fuel/engine",
);
const D_PACK1: SetterDoc = SetterDoc::wired(
    "AirConditioning(Pack1)",
    "fuel-env::FuelEnv::set_pack",
    "environmental pack setting",
);
const D_PACK2: SetterDoc = SetterDoc::gap(
    "AirConditioning(Pack2)",
    "(none)",
    "controls.switches.air_conditioning[Pack2]",
    "fuel-env models a single pack setting; pack 2 has no setter.",
);
const D_RECIRC: SetterDoc = SetterDoc::gap(
    "AirConditioning(RecirculationFan)",
    "(none)",
    "controls.switches.air_conditioning[RecirculationFan]",
    "no recirculation-fan setter exists.",
);
const D_APU_BLEED: SetterDoc = SetterDoc::gap(
    "AirConditioning(ApuBleed)",
    "(none)",
    "controls.switches.air_conditioning[ApuBleed]",
    "the app derives APU bleed from electrical.apu_bleed_available(); the \
     overhead switch request is not forwarded.",
);
const D_LIGHT: SetterDoc = SetterDoc::presentation(
    "Light",
    "rendering/UI presentation (read-only)",
    "light switch positions are renderer inputs; there is no AircraftState \
     field for cockpit lighting.",
);
const D_GEAR: SetterDoc = SetterDoc::wired(
    "GearLever",
    "hydraulics::Hydraulics::set_gear_lever",
    "gear.position, gear.down_and_locked, physics.gear_position",
);
const D_FLAP: SetterDoc = SetterDoc::wired(
    "FlapHandle",
    "orchestrator write (sim-core owns physics)",
    "physics.flap_rad, physics.slat_rad",
);
const D_SPEEDBRAKE_ARM: SetterDoc = SetterDoc::gap(
    "SpeedbrakeArm",
    "(none)",
    "controls.speedbrake_armed",
    "arming is a UI latch; only the extension fraction is forwarded to \
     physics.spoiler.",
);
const D_SPEEDBRAKE_EXT: SetterDoc = SetterDoc::wired(
    "SpeedbrakeExtension",
    "orchestrator write (sim-core owns physics)",
    "physics.spoiler",
);
const D_PARK_BRAKE: SetterDoc = SetterDoc::wired(
    "ParkingBrake",
    "hydraulics::Hydraulics::set_parking_brake",
    "gear.parking_brake, physics.parking_brake",
);
const D_SIDESTICK: SetterDoc = SetterDoc::wired(
    "Sidestick",
    "fbw::FlyByWire::set_sidestick",
    "physics.elevator_rad, physics.aileron_rad",
);
const D_RUDDER: SetterDoc = SetterDoc::wired(
    "RudderPedal",
    "fbw::FlyByWire::set_rudder",
    "physics.rudder_rad",
);
const D_PITCH_TRIM: SetterDoc = SetterDoc::wired(
    "PitchTrim",
    "fbw::FlyByWire::set_pitch_trim",
    "physics.elevator_rad (trim feed-forward)",
);
const D_BRAKE_PEDALS: SetterDoc = SetterDoc::wired(
    "BrakePedals",
    "hydraulics::Hydraulics::set_brake",
    "gear.brakes, physics.brake[2]",
);
const D_THROTTLE: SetterDoc = SetterDoc::wired(
    "ThrottleLever",
    "orchestrator write (sim-core owns physics)",
    "physics.throttle[2], engines[].thrust_n",
);
const D_FCU_KNOB: SetterDoc = SetterDoc::wired(
    "FcuKnob",
    "autoflight::Autoflight::set_selected_{heading_deg,altitude_ft,speed_kt}",
    "autoflight.selected_heading_deg / selected_altitude_ft / selected_speed_kt",
);
const D_FCU_AP: SetterDoc = SetterDoc::wired(
    "FcuButton(Ap1|Ap2)",
    "autoflight::Autoflight::request_ap",
    "autoflight.engaged",
);
const D_FCU_FD: SetterDoc = SetterDoc::wired(
    "FcuButton(FlightDirector)",
    "autoflight::Autoflight::request_fd",
    "autoflight.flight_director_on",
);
const D_FCU_AT: SetterDoc = SetterDoc::wired(
    "FcuButton(AutoThrust)",
    "autoflight::Autoflight::set_auto_thrust",
    "autoflight.auto_thrust",
);
const D_FCU_NAV: SetterDoc = SetterDoc::wired(
    "FcuButton(Nav)",
    "autoflight::Autoflight::select_nav",
    "autoflight.active_lateral_mode",
);
const D_FCU_HDG: SetterDoc = SetterDoc::wired(
    "FcuButton(Heading)",
    "autoflight::Autoflight::select_heading",
    "autoflight.active_lateral_mode",
);
const D_FCU_ALT: SetterDoc = SetterDoc::wired(
    "FcuButton(AltitudeHold)",
    "autoflight::Autoflight::select_alt_hold",
    "autoflight.active_vertical_mode",
);
const D_FCU_APP: SetterDoc = SetterDoc::wired(
    "FcuButton(Approach)",
    "autoflight::Autoflight::select_approach",
    "autoflight.armed_lateral_mode / active_lateral_mode",
);
const D_FCU_VS: SetterDoc = SetterDoc::gap(
    "FcuButton(VerticalSpeed)",
    "(none)",
    "controls.fcu.vertical_speed_mode",
    "autoflight::select_vertical_speed exists, but the app does not forward \
     this latch.",
);
const D_FCU_EXPED: SetterDoc = SetterDoc::gap(
    "FcuButton(Expedite)",
    "(none)",
    "controls.fcu.expedite_active",
    "no expedite setter or mode in the autoflight model.",
);
const D_FCU_LOC: SetterDoc = SetterDoc::gap(
    "FcuButton(Loc)",
    "(none)",
    "controls.fcu.loc_armed",
    "LOC is latched as an armed state only; no select_loc setter exists.",
);
const D_FCU_SPD_MACH: SetterDoc = SetterDoc::presentation(
    "FcuButton(SpeedMach)",
    "instrument/UI display (read-only)",
    "the SPD/MACH toggle changes a display field, not simulated state.",
);
const D_MCDU: SetterDoc = SetterDoc::gap(
    "McduKey",
    "(none)",
    "controls.mcdu.scratchpad / active_page",
    "the MCDU is a UI buffer; Enter clears it but no FMS commit setter exists \
     in navigation/autoflight yet.",
);
const D_CAMERA: SetterDoc = SetterDoc::wired(
    "Camera",
    "rendering::CameraRig::set_mode",
    "(none: frame-rate presentation rig)",
);

/// The complete, stable action -> setter map. One row per binding document.
pub const SETTER_TABLE: &[SetterDoc] = &[
    D_BATTERY,
    D_EXT_PWR,
    D_APU_MASTER,
    D_APU_START,
    D_ENGINE_START,
    D_FUEL_MAIN,
    D_FUEL_CENTER,
    D_FUEL_APU,
    D_HYD_PUMP,
    D_BLEED,
    D_PACK1,
    D_PACK2,
    D_RECIRC,
    D_APU_BLEED,
    D_LIGHT,
    D_GEAR,
    D_FLAP,
    D_SPEEDBRAKE_ARM,
    D_SPEEDBRAKE_EXT,
    D_PARK_BRAKE,
    D_SIDESTICK,
    D_RUDDER,
    D_PITCH_TRIM,
    D_BRAKE_PEDALS,
    D_THROTTLE,
    D_FCU_KNOB,
    D_FCU_AP,
    D_FCU_FD,
    D_FCU_AT,
    D_FCU_NAV,
    D_FCU_HDG,
    D_FCU_ALT,
    D_FCU_APP,
    D_FCU_VS,
    D_FCU_EXPED,
    D_FCU_LOC,
    D_FCU_SPD_MACH,
    D_MCDU,
    D_CAMERA,
];

/// Returns the documented binding for an action. This function is total: every
/// `CockpitAction` variant and payload resolves to a row in [`SETTER_TABLE`].
pub fn setter_for(action: CockpitAction) -> &'static SetterDoc {
    match action {
        CockpitAction::BatteryMaster(_) => &D_BATTERY,
        CockpitAction::ExternalPower(_) => &D_EXT_PWR,
        CockpitAction::ApuMaster(_) => &D_APU_MASTER,
        CockpitAction::ApuStart(_) => &D_APU_START,
        CockpitAction::EngineStartSelector(_, _) => &D_ENGINE_START,
        CockpitAction::FuelPump(pump, _) => match pump {
            FuelPump::MainLeft | FuelPump::MainRight => &D_FUEL_MAIN,
            FuelPump::CenterLeft | FuelPump::CenterRight => &D_FUEL_CENTER,
            FuelPump::Apu => &D_FUEL_APU,
        },
        CockpitAction::HydraulicPump(_, _) => &D_HYD_PUMP,
        CockpitAction::AirConditioning(item, _) => match item {
            AirConditioning::Bleed1 | AirConditioning::Bleed2 => &D_BLEED,
            AirConditioning::Pack1 => &D_PACK1,
            AirConditioning::Pack2 => &D_PACK2,
            AirConditioning::RecirculationFan => &D_RECIRC,
            AirConditioning::ApuBleed => &D_APU_BLEED,
        },
        CockpitAction::Light(_, _) => &D_LIGHT,
        CockpitAction::GearLever(_) => &D_GEAR,
        CockpitAction::FlapHandle(_) => &D_FLAP,
        CockpitAction::SpeedbrakeArm(_) => &D_SPEEDBRAKE_ARM,
        CockpitAction::SpeedbrakeExtension(_) => &D_SPEEDBRAKE_EXT,
        CockpitAction::ParkingBrake(_) => &D_PARK_BRAKE,
        CockpitAction::Sidestick { .. } => &D_SIDESTICK,
        CockpitAction::RudderPedal(_) => &D_RUDDER,
        CockpitAction::PitchTrim(_) => &D_PITCH_TRIM,
        CockpitAction::BrakePedals { .. } => &D_BRAKE_PEDALS,
        CockpitAction::ThrottleLever(_, _) => &D_THROTTLE,
        CockpitAction::FcuKnob(_, _) => &D_FCU_KNOB,
        CockpitAction::FcuButton(button) => match button {
            FcuButton::Ap1 | FcuButton::Ap2 => &D_FCU_AP,
            FcuButton::FlightDirector => &D_FCU_FD,
            FcuButton::AutoThrust => &D_FCU_AT,
            FcuButton::Nav => &D_FCU_NAV,
            FcuButton::Heading => &D_FCU_HDG,
            FcuButton::AltitudeHold => &D_FCU_ALT,
            FcuButton::Approach => &D_FCU_APP,
            FcuButton::VerticalSpeed => &D_FCU_VS,
            FcuButton::Expedite => &D_FCU_EXPED,
            FcuButton::Loc => &D_FCU_LOC,
            FcuButton::SpeedMach => &D_FCU_SPD_MACH,
        },
        CockpitAction::McduKey(_) => &D_MCDU,
        CockpitAction::Camera(_) => &D_CAMERA,
    }
}

/// True if the action's request is consumed by a real setter each fixed step.
pub fn is_wired(action: CockpitAction) -> bool {
    setter_for(action).status == BindingStatus::Wired
}

/// All documented gaps, for reporting and for the no-undocumented-switch test.
pub fn documented_gaps() -> impl Iterator<Item = &'static SetterDoc> {
    SETTER_TABLE
        .iter()
        .filter(|doc| doc.status == BindingStatus::Gap)
}

/// Render [`SETTER_TABLE`] as a Markdown table.
///
/// This is the human-readable form of the documented action → setter map: it is
/// generated from the same constant the tests check, so documentation cannot
/// drift from the wiring. A GUI/tooling layer can print it verbatim; no
/// `AircraftState` is read or written.
pub fn setter_table_markdown() -> String {
    fn cell(text: &str) -> String {
        if text.is_empty() {
            "—".to_string()
        } else {
            text.replace('|', "\\|")
        }
    }
    let mut out = String::new();
    out.push_str("| CockpitAction | Owner setter / consumer | AircraftState field(s) | Status | Notes |\n");
    out.push_str("|---|---|---|---|---|\n");
    for doc in SETTER_TABLE {
        let status = match doc.status {
            BindingStatus::Wired => "wired",
            BindingStatus::Presentation => "presentation",
            BindingStatus::Gap => "gap",
        };
        out.push_str(&format!(
            "| `{}` | {} | `{}` | {} | {} |\n",
            cell(doc.action),
            cell(doc.target),
            cell(doc.fields),
            status,
            cell(doc.reason),
        ));
    }
    out
}

/// A setter invocation produced by forwarding the control channel. These are
/// data, not executed calls: the orchestrator performs the real calls.
#[derive(Clone, Debug, PartialEq)]
pub enum SetterCall {
    ExternalPower(bool),
    ApuMaster(bool),
    ApuStart(bool),
    EngineControl {
        engine: usize,
        fuel: bool,
        starter: bool,
        igniter: bool,
    },
    FuelPumps(bool),
    FuelBleed {
        index: usize,
        on: bool,
    },
    Pack(f64),
    GearLever(bool),
    Brake(f64),
    ParkingBrake(bool),
    Sidestick {
        pitch: f64,
        roll: f64,
    },
    Rudder(f64),
    PitchTrim(f64),
    Throttle([f64; 2]),
    Spoiler(f64),
    FlapSlat {
        flap_rad: f64,
        slat_rad: f64,
    },
    Ap(bool),
    Fd(bool),
    AutoThrust(bool),
    SelectedHeading(f64),
    SelectedAltitude(f64),
    SelectedSpeed(f64),
    FcuMode(FcuButton),
    Camera(CameraId),
}

/// Flap handle detents -> effective deflection. These are the *same engineering
/// estimates* used by the app's forwarding function; they are not Airbus data.
fn flap_deflection_deg(handle: crate::FlapDetent) -> f64 {
    match handle {
        crate::FlapDetent::D0 => 0.0,
        crate::FlapDetent::D1 => 10.0,
        crate::FlapDetent::D2 => 15.0,
        crate::FlapDetent::D3 => 20.0,
        crate::FlapDetent::Full => 35.0,
    }
}

/// Mirrors the control-derived part of
/// `rust/app/src/simulation.rs::Simulator::forward_controls`.
///
/// The app also holds a 14 s starter/igniter hold and an engine-fuel latch in
/// private fields; those are *not* reproducible from `CockpitControls` alone
/// and are omitted here. This function is a deterministic documentation and
/// test aid, never a second writer of `AircraftState`.
pub fn forward_controls(c: &CockpitControls) -> Vec<SetterCall> {
    use crate::EngineStartMode as Mode;

    let sw = c.switches;
    let mut calls = Vec::new();

    calls.push(SetterCall::ExternalPower(sw.external_power));
    calls.push(SetterCall::ApuMaster(sw.apu_master));
    calls.push(SetterCall::ApuStart(sw.apu_start));

    for engine in EngineId::ALL {
        let mode = sw.engine_start_mode(engine);
        // Control-derived portion only; see function docs for the timed hold.
        let fuel = matches!(mode, Mode::Start | Mode::Ignition);
        let starter = matches!(mode, Mode::Crank | Mode::Start | Mode::Ignition);
        calls.push(SetterCall::EngineControl {
            engine: engine.index(),
            fuel,
            starter,
            igniter: starter,
        });
    }

    let pumps = sw.fuel_pump(FuelPump::MainLeft) || sw.fuel_pump(FuelPump::MainRight);
    calls.push(SetterCall::FuelPumps(pumps));
    calls.push(SetterCall::FuelBleed {
        index: 0,
        on: sw.air_conditioning(AirConditioning::Bleed1),
    });
    calls.push(SetterCall::FuelBleed {
        index: 1,
        on: sw.air_conditioning(AirConditioning::Bleed2),
    });
    calls.push(SetterCall::Pack(if sw.air_conditioning(AirConditioning::Pack1) {
        1.0
    } else {
        0.0
    }));

    calls.push(SetterCall::GearLever(c.gear_lever == crate::GearLeverPosition::Down));
    calls.push(SetterCall::Brake(c.brake_pedal_left.max(c.brake_pedal_right)));
    calls.push(SetterCall::ParkingBrake(c.parking_brake_set));

    calls.push(SetterCall::Sidestick {
        pitch: c.sidestick_pitch,
        roll: c.sidestick_roll,
    });
    calls.push(SetterCall::Rudder(c.rudder_pedal));
    calls.push(SetterCall::PitchTrim(c.pitch_trim));
    calls.push(SetterCall::Throttle(c.throttle_levers));
    calls.push(SetterCall::Spoiler(c.speedbrake_extension));

    let flap_deg = flap_deflection_deg(c.flap_handle);
    let flap_rad = flap_deg * DEG_TO_RAD;
    let slat_rad = if flap_deg > 0.0 { 0.7 * flap_rad } else { 0.0 };
    calls.push(SetterCall::FlapSlat { flap_rad, slat_rad });

    calls.push(SetterCall::Ap(c.fcu.ap1_engaged || c.fcu.ap2_engaged));
    calls.push(SetterCall::Fd(c.fcu.flight_director_on));
    calls.push(SetterCall::AutoThrust(c.fcu.auto_thrust_armed));
    calls.push(SetterCall::SelectedHeading(c.fcu.selected_heading_deg));
    calls.push(SetterCall::SelectedAltitude(c.fcu.selected_altitude_ft));
    calls.push(SetterCall::SelectedSpeed(c.fcu.selected_speed_kt));

    if c.fcu.heading_mode {
        calls.push(SetterCall::FcuMode(FcuButton::Heading));
    }
    if c.fcu.altitude_hold {
        calls.push(SetterCall::FcuMode(FcuButton::AltitudeHold));
    }
    if c.fcu.nav_mode {
        calls.push(SetterCall::FcuMode(FcuButton::Nav));
    }
    if c.fcu.approach_armed {
        calls.push(SetterCall::FcuMode(FcuButton::Approach));
    }

    calls.push(SetterCall::Camera(c.active_camera));
    calls
}

/// Actions that must resolve to a real setter to satisfy the "no decorative
/// cockpit switches" rule for the control families named in the task.
pub const REQUIRED_WIRED: &[CockpitAction] = &[
    CockpitAction::ExternalPower(true),
    CockpitAction::ApuMaster(true),
    CockpitAction::ApuStart(true),
    CockpitAction::EngineStartSelector(EngineId::One, 1),
    CockpitAction::FuelPump(FuelPump::MainLeft, true),
    CockpitAction::AirConditioning(AirConditioning::Bleed1, true),
    CockpitAction::AirConditioning(AirConditioning::Pack1, true),
    CockpitAction::GearLever(crate::GearLeverPosition::Down),
    CockpitAction::FlapHandle(crate::FlapDetent::D2),
    CockpitAction::SpeedbrakeExtension(1.0),
    CockpitAction::ParkingBrake(true),
    CockpitAction::Sidestick { roll: 0.0, pitch: 1.0 },
    CockpitAction::RudderPedal(1.0),
    CockpitAction::BrakePedals { left: 1.0, right: 0.0 },
    CockpitAction::ThrottleLever(EngineId::One, 1.0),
    CockpitAction::FcuKnob(FcuKnob::Heading, 1),
    CockpitAction::FcuKnob(FcuKnob::Altitude, 1),
    CockpitAction::FcuKnob(FcuKnob::Speed, 1),
    CockpitAction::FcuButton(FcuButton::Ap1),
    CockpitAction::FcuButton(FcuButton::FlightDirector),
    CockpitAction::FcuButton(FcuButton::AutoThrust),
    CockpitAction::FcuButton(FcuButton::Heading),
    CockpitAction::FcuButton(FcuButton::AltitudeHold),
    CockpitAction::FcuButton(FcuButton::Nav),
    CockpitAction::FcuButton(FcuButton::Approach),
    CockpitAction::Camera(CameraId::Wide),
];
