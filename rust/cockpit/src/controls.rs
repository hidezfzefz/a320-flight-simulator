//! The cockpit control channel.
//!
//! `CockpitControls` is the **only** output of this crate. It holds the pilot's
//! raw inputs; it is not a mirror of `AircraftState`. The application copies
//! these values into the owning subsystems' setters at the start of a step
//! (INTERFACES.md §6). See `README.md` for the exact field -> setter contract.

use crate::action::{
    AirConditioning, CameraId, EngineId, EngineStartMode, FlapDetent, FuelPump, GearLeverPosition,
    HydraulicPump, LightId, LightState, McduKey,
};

/// FCU selected heading limits, in degrees. 360 is equivalent to 0 on the
/// real unit, so the clamped range is `[0, 359]`.
pub const FCU_HEADING_MIN_DEG: f64 = 0.0;
pub const FCU_HEADING_MAX_DEG: f64 = 359.0;
pub const FCU_HEADING_STEP_DEG: f64 = 1.0;

/// FCU selected altitude limits, in feet.
pub const FCU_ALTITUDE_MIN_FT: f64 = 0.0;
pub const FCU_ALTITUDE_MAX_FT: f64 = 41_000.0;
pub const FCU_ALTITUDE_STEP_FT: f64 = 100.0;

/// FCU selected IAS limits, in knots. Mach display is a separate toggle.
pub const FCU_SPEED_MIN_KT: f64 = 100.0;
pub const FCU_SPEED_MAX_KT: f64 = 400.0;
pub const FCU_SPEED_STEP_KT: f64 = 1.0;

/// Clamps a finite value to `[min, max]`, substituting `fallback` for NaN/inf.
/// Centralised so no action payload can trigger `f64::clamp`'s NaN panic.
pub(crate) fn clamp_or(value: f64, min: f64, max: f64, fallback: f64) -> f64 {
    if value.is_finite() {
        value.clamp(min, max)
    } else {
        fallback
    }
}

/// Discrete overhead switch positions. Arrays are indexed by the `*::index()`
/// helpers in `action.rs`; use the accessors rather than raw indices where
/// possible.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct CockpitSwitches {
    pub battery_master: bool,
    pub external_power: bool,
    pub apu_master: bool,
    pub apu_start: bool,
    pub main_fuel_pumps: [bool; 2],
    pub center_fuel_pumps: [bool; 2],
    pub apu_fuel_pump: bool,
    pub engine_start_modes: [EngineStartMode; 2],
    pub hydraulic_pumps: [bool; HydraulicPump::COUNT],
    pub air_conditioning: [bool; AirConditioning::COUNT],
    pub lights: [LightState; LightId::COUNT],
}

impl Default for CockpitSwitches {
    fn default() -> Self {
        Self {
            battery_master: false,
            external_power: false,
            apu_master: false,
            apu_start: false,
            main_fuel_pumps: [false; 2],
            center_fuel_pumps: [false; 2],
            apu_fuel_pump: false,
            engine_start_modes: [EngineStartMode::Off; 2],
            hydraulic_pumps: [false; HydraulicPump::COUNT],
            air_conditioning: [false; AirConditioning::COUNT],
            lights: [LightState::Off; LightId::COUNT],
        }
    }
}

impl CockpitSwitches {
    pub fn fuel_pump(self, pump: FuelPump) -> bool {
        match pump {
            FuelPump::MainLeft => self.main_fuel_pumps[0],
            FuelPump::MainRight => self.main_fuel_pumps[1],
            FuelPump::CenterLeft => self.center_fuel_pumps[0],
            FuelPump::CenterRight => self.center_fuel_pumps[1],
            FuelPump::Apu => self.apu_fuel_pump,
        }
    }

    pub fn set_fuel_pump(&mut self, pump: FuelPump, on: bool) {
        match pump {
            FuelPump::MainLeft => self.main_fuel_pumps[0] = on,
            FuelPump::MainRight => self.main_fuel_pumps[1] = on,
            FuelPump::CenterLeft => self.center_fuel_pumps[0] = on,
            FuelPump::CenterRight => self.center_fuel_pumps[1] = on,
            FuelPump::Apu => self.apu_fuel_pump = on,
        }
    }

    pub fn hydraulic_pump(self, pump: HydraulicPump) -> bool {
        self.hydraulic_pumps[pump.index()]
    }

    pub fn set_hydraulic_pump(&mut self, pump: HydraulicPump, on: bool) {
        self.hydraulic_pumps[pump.index()] = on;
    }

    pub fn air_conditioning(self, item: AirConditioning) -> bool {
        self.air_conditioning[item.index()]
    }

    pub fn set_air_conditioning(&mut self, item: AirConditioning, on: bool) {
        self.air_conditioning[item.index()] = on;
    }

    pub fn light(self, id: LightId) -> LightState {
        self.lights[id.index()]
    }

    pub fn set_light(&mut self, id: LightId, state: LightState) {
        self.lights[id.index()] = state;
    }

    pub fn engine_start_mode(self, engine: EngineId) -> EngineStartMode {
        self.engine_start_modes[engine.index()]
    }

    pub fn set_engine_start_mode(&mut self, engine: EngineId, mode: EngineStartMode) {
        self.engine_start_modes[engine.index()] = mode;
    }
}

/// FCU user inputs. These are *requests*; `state.autoflight.*` is owned by the
/// autoflight subsystem and is never written by this crate.
#[derive(Copy, Clone, Debug, PartialEq)]
pub struct CockpitFcuControls {
    pub selected_heading_deg: f64,
    pub selected_altitude_ft: f64,
    pub selected_speed_kt: f64,
    pub ap1_engaged: bool,
    pub ap2_engaged: bool,
    pub flight_director_on: bool,
    pub auto_thrust_armed: bool,
    pub loc_armed: bool,
    pub approach_armed: bool,
    pub expedite_active: bool,
    pub nav_mode: bool,
    pub heading_mode: bool,
    pub altitude_hold: bool,
    pub vertical_speed_mode: bool,
    pub speed_mach_display: bool,
}

impl Default for CockpitFcuControls {
    fn default() -> Self {
        Self {
            selected_heading_deg: FCU_HEADING_MIN_DEG,
            selected_altitude_ft: FCU_ALTITUDE_MIN_FT,
            selected_speed_kt: FCU_SPEED_MIN_KT,
            ap1_engaged: false,
            ap2_engaged: false,
            flight_director_on: false,
            auto_thrust_armed: false,
            loc_armed: false,
            approach_armed: false,
            expedite_active: false,
            nav_mode: false,
            heading_mode: false,
            altitude_hold: false,
            vertical_speed_mode: false,
            speed_mach_display: false,
        }
    }
}

/// Which MCDU page the renderer should display. Selected by the page keys.
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub enum McduPage {
    #[default]
    Menu,
    FlightPlan,
    NavRad,
    Perf,
    InitRef,
    Progress,
    FuelPred,
    Legs,
    SecondaryFlightPlan,
    Dcdus,
    Atsu,
}

/// MCDU user inputs. `scratchpad` is a UI buffer, not navigation state; the
/// app decides whether/how to commit it to the FMS.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct CockpitMcduControls {
    pub scratchpad: String,
    pub active_page: McduPage,
    pub last_key: Option<McduKey>,
    pub last_lsk: Option<usize>,
    pub pending_delete: bool,
}

impl Default for CockpitMcduControls {
    fn default() -> Self {
        Self {
            scratchpad: String::new(),
            active_page: McduPage::Menu,
            last_key: None,
            last_lsk: None,
            pending_delete: false,
        }
    }
}

impl CockpitMcduControls {
    /// MCDU scratchpads hold at most 24 characters on the real unit.
    pub const SCRATCHPAD_MAX_CHARS: usize = 24;

    fn push_char(&mut self, c: char) {
        if self.scratchpad.chars().count() < Self::SCRATCHPAD_MAX_CHARS {
            self.scratchpad.push(c);
        }
    }
}

/// Everything the pilot can change. This is the complete hand-off surface
/// between the cockpit interaction model and the rest of the simulator.
#[derive(Clone, Debug, PartialEq)]
pub struct CockpitControls {
    // Direct flight-control inputs (to fbw / sim-core physics inputs).
    pub sidestick_roll: f64,
    pub sidestick_pitch: f64,
    pub rudder_pedal: f64,
    /// Pitch trim wheel, in `[-1, 1]`; forwarded to FBW by the app.
    pub pitch_trim: f64,
    pub brake_pedal_left: f64,
    pub brake_pedal_right: f64,
    pub throttle_levers: [f64; 2],

    // Pedestal controls (to hydraulics / fbw / sim-core).
    pub gear_lever: GearLeverPosition,
    pub flap_handle: FlapDetent,
    pub speedbrake_armed: bool,
    pub speedbrake_extension: f64,
    pub parking_brake_set: bool,

    // Overhead, FCU, MCDU and presentation inputs.
    pub switches: CockpitSwitches,
    pub fcu: CockpitFcuControls,
    pub mcdu: CockpitMcduControls,
    pub active_camera: CameraId,
}

impl Default for CockpitControls {
    fn default() -> Self {
        Self {
            sidestick_roll: 0.0,
            sidestick_pitch: 0.0,
            rudder_pedal: 0.0,
            pitch_trim: 0.0,
            brake_pedal_left: 0.0,
            brake_pedal_right: 0.0,
            throttle_levers: [0.0; 2],
            gear_lever: GearLeverPosition::Down,
            flap_handle: FlapDetent::D0,
            speedbrake_armed: false,
            speedbrake_extension: 0.0,
            parking_brake_set: false,
            switches: CockpitSwitches::default(),
            fcu: CockpitFcuControls::default(),
            mcdu: CockpitMcduControls::default(),
            active_camera: CameraId::Wide,
        }
    }
}

impl CockpitControls {
    pub fn new() -> Self {
        Self::default()
    }

    /// Sanitises and applies the given action to these controls. Never writes
    /// `AircraftState`; non-finite / out-of-range inputs are clamped rather
    /// than rejected so input handling can never panic.
    pub(crate) fn apply(&mut self, action: crate::action::CockpitAction) {
        use crate::action::{CockpitAction, FcuButton, FcuKnob};

        match action {
            CockpitAction::BatteryMaster(on) => self.switches.battery_master = on,
            CockpitAction::ExternalPower(on) => self.switches.external_power = on,
            CockpitAction::ApuMaster(on) => self.switches.apu_master = on,
            CockpitAction::ApuStart(on) => self.switches.apu_start = on,

            CockpitAction::EngineStartSelector(engine, delta) => {
                let current = self.switches.engine_start_mode(engine);
                self.switches
                    .set_engine_start_mode(engine, current.stepped(delta));
            }

            CockpitAction::FuelPump(pump, on) => self.switches.set_fuel_pump(pump, on),
            CockpitAction::HydraulicPump(pump, on) => self.switches.set_hydraulic_pump(pump, on),
            CockpitAction::AirConditioning(item, on) => {
                self.switches.set_air_conditioning(item, on)
            }
            CockpitAction::Light(id, state) => self.switches.set_light(id, state),

            CockpitAction::GearLever(pos) => self.gear_lever = pos,
            CockpitAction::FlapHandle(detent) => self.flap_handle = detent,
            CockpitAction::SpeedbrakeArm(armed) => self.speedbrake_armed = armed,
            CockpitAction::SpeedbrakeExtension(fraction) => {
                let f = clamp_or(fraction, 0.0, 1.0, 0.0);
                self.speedbrake_extension = f;
                if f > 0.0 {
                    self.speedbrake_armed = false;
                }
            }
            CockpitAction::ParkingBrake(set) => self.parking_brake_set = set,

            CockpitAction::Sidestick { roll, pitch } => {
                self.sidestick_roll = clamp_or(roll, -1.0, 1.0, 0.0);
                self.sidestick_pitch = clamp_or(pitch, -1.0, 1.0, 0.0);
            }
            CockpitAction::RudderPedal(value) => {
                self.rudder_pedal = clamp_or(value, -1.0, 1.0, 0.0);
            }
            CockpitAction::PitchTrim(value) => {
                self.pitch_trim = clamp_or(value, -1.0, 1.0, 0.0);
            }
            CockpitAction::BrakePedals { left, right } => {
                self.brake_pedal_left = clamp_or(left, 0.0, 1.0, 0.0);
                self.brake_pedal_right = clamp_or(right, 0.0, 1.0, 0.0);
            }
            CockpitAction::ThrottleLever(engine, value) => {
                self.throttle_levers[engine.index()] = clamp_or(value, 0.0, 1.0, 0.0);
            }

            CockpitAction::FcuKnob(knob, delta) => {
                let steps = delta as f64;
                match knob {
                    FcuKnob::Heading => {
                        let v = self.fcu.selected_heading_deg + steps * FCU_HEADING_STEP_DEG;
                        self.fcu.selected_heading_deg = clamp_or(
                            v,
                            FCU_HEADING_MIN_DEG,
                            FCU_HEADING_MAX_DEG,
                            FCU_HEADING_MIN_DEG,
                        );
                    }
                    FcuKnob::Altitude => {
                        let v = self.fcu.selected_altitude_ft + steps * FCU_ALTITUDE_STEP_FT;
                        self.fcu.selected_altitude_ft = clamp_or(
                            v,
                            FCU_ALTITUDE_MIN_FT,
                            FCU_ALTITUDE_MAX_FT,
                            FCU_ALTITUDE_MIN_FT,
                        );
                    }
                    FcuKnob::Speed => {
                        let v = self.fcu.selected_speed_kt + steps * FCU_SPEED_STEP_KT;
                        self.fcu.selected_speed_kt =
                            clamp_or(v, FCU_SPEED_MIN_KT, FCU_SPEED_MAX_KT, FCU_SPEED_MIN_KT);
                    }
                }
            }

            CockpitAction::FcuButton(button) => match button {
                FcuButton::Ap1 => {
                    self.fcu.ap1_engaged = !self.fcu.ap1_engaged;
                    if self.fcu.ap1_engaged {
                        self.fcu.ap2_engaged = false;
                    }
                }
                FcuButton::Ap2 => {
                    self.fcu.ap2_engaged = !self.fcu.ap2_engaged;
                    if self.fcu.ap2_engaged {
                        self.fcu.ap1_engaged = false;
                    }
                }
                FcuButton::FlightDirector => {
                    self.fcu.flight_director_on = !self.fcu.flight_director_on;
                }
                FcuButton::AutoThrust => {
                    self.fcu.auto_thrust_armed = !self.fcu.auto_thrust_armed;
                }
                FcuButton::Loc => self.fcu.loc_armed = !self.fcu.loc_armed,
                FcuButton::Approach => self.fcu.approach_armed = !self.fcu.approach_armed,
                FcuButton::Expedite => self.fcu.expedite_active = !self.fcu.expedite_active,
                FcuButton::Nav => self.fcu.nav_mode = !self.fcu.nav_mode,
                FcuButton::Heading => self.fcu.heading_mode = !self.fcu.heading_mode,
                FcuButton::AltitudeHold => self.fcu.altitude_hold = !self.fcu.altitude_hold,
                FcuButton::VerticalSpeed => {
                    self.fcu.vertical_speed_mode = !self.fcu.vertical_speed_mode
                }
                FcuButton::SpeedMach => self.fcu.speed_mach_display = !self.fcu.speed_mach_display,
            },

            CockpitAction::McduKey(key) => self.apply_mcdu_key(key),
            CockpitAction::Camera(id) => self.active_camera = id,
        }
    }

    fn apply_mcdu_key(&mut self, key: McduKey) {
        let mcdu = &mut self.mcdu;
        mcdu.last_key = Some(key);
        match key {
            McduKey::Lsk(line) => mcdu.last_lsk = Some(line.clamp(1, 6)),
            McduKey::Clear => {
                if mcdu.scratchpad.is_empty() {
                    mcdu.pending_delete = false;
                } else {
                    mcdu.scratchpad.pop();
                }
            }
            McduKey::Delete => mcdu.pending_delete = true,
            McduKey::Enter => {
                // Commit is a no-op in this crate: the navigation/autoflight
                // subsystem owns the FMS. We only clear the UI scratchpad.
                mcdu.scratchpad.clear();
                mcdu.pending_delete = false;
            }
            McduKey::NextPage | McduKey::PrevPage => {
                // Page stepping is intentionally left to the app/FMS; the
                // selected page is exposed for the renderer to drive.
            }
            McduKey::Menu => mcdu.active_page = crate::controls::McduPage::Menu,
            McduKey::FlightPlan => mcdu.active_page = crate::controls::McduPage::FlightPlan,
            McduKey::Legs => mcdu.active_page = crate::controls::McduPage::Legs,
            McduKey::Perf => mcdu.active_page = crate::controls::McduPage::Perf,
            McduKey::InitRef => mcdu.active_page = crate::controls::McduPage::InitRef,
            McduKey::Progress => mcdu.active_page = crate::controls::McduPage::Progress,
            McduKey::FuelPred => mcdu.active_page = crate::controls::McduPage::FuelPred,
            McduKey::NavRad => mcdu.active_page = crate::controls::McduPage::NavRad,
            McduKey::SecondaryFlightPlan => {
                mcdu.active_page = crate::controls::McduPage::SecondaryFlightPlan
            }
            McduKey::Dcdus => mcdu.active_page = crate::controls::McduPage::Dcdus,
            McduKey::Atsu => mcdu.active_page = crate::controls::McduPage::Atsu,
            McduKey::Space => mcdu.push_char(' '),
            McduKey::PlusMinus => mcdu.push_char('+'),
            McduKey::Slash => mcdu.push_char('/'),
            McduKey::Char(c) => mcdu.push_char(c),
        }
    }
}
