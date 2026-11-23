//! hydraulics -- Green/Yellow/Blue hydraulic power, landing gear and brakes.
//!
//! Owner: AGENT 08. Contract: `docs/architecture/INTERFACES.md`.
//!
//! This crate owns `state.hydraulic.*`, `state.gear.*` and exactly four
//! physics input fields (`gear_position`, `brake[2]`, `steering_rad`,
//! `parking_brake`). Every other field is read-only here.
//!
//! All timing, pressure and friction constants below are **engineering
//! estimates** chosen for stable, plausible behaviour. They are not verified
//! A320 type-design data. See `rust/hydraulics/README.md`.

#![forbid(unsafe_code)]

use sim_types::state::{AircraftState, Environment};
use sim_types::traits::{SimError, Subsystem};

/// Physical landing-sequence guidance (approach, flare, touchdown, braking,
/// rollout). The guidance computes commands from observables only; the C++
/// flight/ground models remain the sole source of motion.
pub mod landing;

/// Stable module name used by telemetry and error messages.
pub fn module_name() -> &'static str { "hydraulics" }

// ---------------------------------------------------------------------------
// Constants (all approximate; see README)
// ---------------------------------------------------------------------------

const PSI_TO_PA: f64 = 6894.757293168;
/// Nominal system pressure, 3000 psi (typical transport-category value).
const SYS_NOMINAL_PA: f64 = 3000.0 * PSI_TO_PA;
/// Pressure at which a system is considered available for gear/brakes.
const SYS_AVAILABLE_PA: f64 = 1500.0 * PSI_TO_PA;
/// An accumulator can supply at most this fraction of nominal pressure.
const ACC_MAX_FRACTION: f64 = 0.75;
/// Minimum AC bus voltage for the electric pumps to run.
const AC_BUS_MIN_V: f64 = 110.0;
/// Electric pump drive when the AC bus is live (relative to full EDP drive).
const ELECTRIC_PUMP_DRIVE: f64 = 0.75;
/// APU pump drive on the Yellow system.
const APU_PUMP_DRIVE: f64 = 0.60;
/// Pressure-rise / pressure-decay time constants for a pump.
const PUMP_TAU_UP_S: f64 = 0.40;
const PUMP_TAU_DOWN_S: f64 = 1.20;
/// Accumulator charge / discharge time constants.
const ACC_CHARGE_TAU_S: f64 = 2.0;
const ACC_DISCHARGE_TAU_S: f64 = 12.0;
/// PTU only acts when the Green/Yellow differential exceeds this value.
const PTU_THRESHOLD_PA: f64 = 400.0 * PSI_TO_PA;
/// PTU gain: drive added to the low-pressure side per unit excess differential.
/// A value > 1 lets the low side nearly equalise with the high side, which is
/// why it is not called a "fraction" any more.
const PTU_GAIN: f64 = 2.0;

/// Gear door travel time (one way), estimate.
const DOOR_TIME_S: f64 = 2.0;
/// Gear leg transit time (one way), estimate.
const GEAR_TIME_S: f64 = 6.0;

/// Nosewheel steering authority limit (~40 deg), estimate.
const NWS_MAX_RAD: f64 = 0.70;
/// Main-wheel rolling radius used by the anti-skid slip calculation.
const WHEEL_RADIUS_MAIN_M: f64 = 0.55;
/// Slip ratio above which anti-skid starts to reduce brake command.
const ANTISKID_SLIP_THRESHOLD: f64 = 0.12;
/// Anti-skid reduction gain.
const ANTISKID_GAIN: f64 = 1.5;
/// Anti-skid never reduces brake below this fraction of pedal command.
const ANTISKID_MIN_BRAKE: f64 = 0.25;
/// Ground speed below which slip is defined as zero (m/s).
const SLIP_MIN_SPEED_M_S: f64 = 1.0;

// ---------------------------------------------------------------------------
// Internal detailed state
// ---------------------------------------------------------------------------

#[derive(Copy, Clone, Debug)]
struct System {
    pressure_pa: f64,
    pump_drive: f64,
    accumulator: f64,
    failed: bool,
}

impl Default for System {
    fn default() -> Self {
        System { pressure_pa: 0.0, pump_drive: 0.0, accumulator: 0.0, failed: false }
    }
}

/// Read-only snapshot of one hydraulic system for telemetry/displays.
#[derive(Copy, Clone, Debug, PartialEq)]
pub struct SystemStatus {
    pub pressure_pa: f64,
    /// Requested pump drive, 0..1 (including PTU assist).
    pub pump_drive: f64,
    /// Accumulator charge, 0..1.
    pub accumulator: f64,
    pub failed: bool,
}

/// Fluid-power, landing-gear and braking subsystem.
///
/// Construct with `Hydraulics::new()` / `Default::default()`. Deterministic:
/// no RNG, no wall-clock reads and no global state in `update`.
#[derive(Clone, Debug)]
pub struct Hydraulics {
    systems: [System; 3], // 0 Green, 1 Yellow, 2 Blue
    gear_lever_down: bool,
    gear_pos: f64,
    doors_pos: f64,
    brake_cmd: f64,
    parking_brake: bool,
    steering_cmd: f64,
    antiskid_active: [bool; 2],
    brake_out: [f64; 2],
    initialized: bool,
    time_s: f64,
}

impl Default for Hydraulics {
    fn default() -> Self { Self::new() }
}

impl Hydraulics {
    pub fn new() -> Self {
        Hydraulics {
            systems: [System::default(), System::default(), System::default()],
            // Gear starts UP unless the caller changes the lever; the first
            // update seeds the internal position from physics.gear_position.
            gear_lever_down: false,
            gear_pos: 0.0,
            doors_pos: 0.0,
            brake_cmd: 0.0,
            parking_brake: false,
            steering_cmd: 0.0,
            antiskid_active: [false; 2],
            brake_out: [0.0; 2],
            initialized: false,
            time_s: 0.0,
        }
    }

    // ---- Public command setters ------------------------------------------

    /// Command the landing gear lever down (`true`) or up (`false`).
    pub fn set_gear_lever(&mut self, down: bool) { self.gear_lever_down = down; }

    /// Command the brake pedal axis, 0..1. Applied to both main wheel groups.
    /// Anti-skid modulation is applied later, in `update`.
    pub fn set_brake(&mut self, axis: f64) {
        self.brake_cmd = if axis.is_finite() { axis.clamp(0.0, 1.0) } else { 0.0 };
    }

    /// Engage (`true`) or release the parking brake. Uses the Yellow system
    /// and bypasses anti-skid, like the real alternate/parking brake.
    pub fn set_parking_brake(&mut self, engaged: bool) { self.parking_brake = engaged; }

    /// Command nosewheel steering angle in radians (clamped to +/- NWS_MAX_RAD).
    pub fn set_steering(&mut self, rad: f64) {
        self.steering_cmd = if rad.is_finite() { rad.clamp(-NWS_MAX_RAD, NWS_MAX_RAD) } else { 0.0 };
    }

    /// Fail (`true`) or clear (`false`) a hydraulic system: 0 Green,
    /// 1 Yellow, 2 Blue. Out-of-range indices are ignored.
    pub fn set_failure(&mut self, system: usize, failed: bool) {
        if let Some(s) = self.systems.get_mut(system) { s.failed = failed; }
    }

    // ---- Read-only accessors ---------------------------------------------

    /// Pressure in Pa for system 0 Green, 1 Yellow, 2 Blue (0 if out of range).
    pub fn pressure_pa(&self, system: usize) -> f64 {
        self.systems.get(system).map_or(0.0, |s| s.pressure_pa)
    }

    /// Detailed status of one system, or `None` for an invalid index.
    pub fn system_status(&self, system: usize) -> Option<SystemStatus> {
        self.systems.get(system).map(|s| SystemStatus {
            pressure_pa: s.pressure_pa,
            pump_drive: s.pump_drive,
            accumulator: s.accumulator,
            failed: s.failed,
        })
    }

    pub fn is_failed(&self, system: usize) -> bool {
        self.systems.get(system).map_or(false, |s| s.failed)
    }

    pub fn gear_lever_down(&self) -> bool { self.gear_lever_down }
    pub fn gear_position(&self) -> f64 { self.gear_pos }
    pub fn door_position(&self) -> f64 { self.doors_pos }
    pub fn brake_command(&self) -> f64 { self.brake_cmd }
    pub fn brakes(&self) -> [f64; 2] { self.brake_out }
    pub fn steering_command_rad(&self) -> f64 { self.steering_cmd }
    pub fn parking_brake(&self) -> bool { self.parking_brake }
    pub fn antiskid_active(&self) -> [bool; 2] { self.antiskid_active }

    // ---- Internal helpers ------------------------------------------------

    /// First-order approach with time constant `tau`; stable for dt > 0.
    fn approach(current: f64, target: f64, tau: f64, dt: f64) -> f64 {
        if tau <= 0.0 { return target; }
        let alpha = (1.0 - (-dt / tau).exp()).clamp(0.0, 1.0);
        current + (target - current) * alpha
    }

    fn initialize(&mut self, state: &AircraftState) {
        self.gear_pos = state.physics.gear_position.clamp(0.0, 1.0);
        self.doors_pos = if self.gear_pos > 0.001 && self.gear_pos < 0.999 { 1.0 } else { 0.0 };
        self.gear_lever_down = self.gear_pos > 0.5;
        self.initialized = true;
    }

    /// Advance hydraulic pressures, including pump sources, PTU and accumulators.
    fn update_pressures(&mut self, state: &AircraftState, dt: f64) {
        let ac_ok = state.electrical.ac_bus_1_v > AC_BUS_MIN_V;
        let apu_ok = state.electrical.apu_running;
        let eng = [state.engines[0].running, state.engines[1].running];

        // Primary pump drives: Green = EDP1, Yellow = EDP2 + electric + APU,
        // Blue = electric. Same AC bus drives both electric pumps (see README).
        let mut drive: [f64; 3] = [0.0; 3];
        if eng[0] { drive[0] = 1.0; }
        if eng[1] { drive[1] = 1.0; }
        if ac_ok {
            drive[1] = drive[1].max(ELECTRIC_PUMP_DRIVE);
            drive[2] = ELECTRIC_PUMP_DRIVE;
        }
        if apu_ok { drive[1] = drive[1].max(APU_PUMP_DRIVE); }

        // PTU crossflow between Green and Yellow. It assists the low-pressure
        // side when a differential exists. High-side depletion is not modelled
        // (documented approximation). A failed system neither drives nor
        // receives PTU flow.
        let p_prev = [self.systems[0].pressure_pa, self.systems[1].pressure_pa];
        let diff = p_prev[0] - p_prev[1];
        if !self.systems[0].failed && !self.systems[1].failed
            && diff.abs() > PTU_THRESHOLD_PA {
            let excess = (diff.abs() - PTU_THRESHOLD_PA) / SYS_NOMINAL_PA;
            let transfer = excess.clamp(0.0, 1.0) * PTU_GAIN;
            if diff > 0.0 { drive[1] = (drive[1] + transfer).min(1.0); }
            else { drive[0] = (drive[0] + transfer).min(1.0); }
        }

        for i in 0..3 {
            let sys = &mut self.systems[i];
            if sys.failed {
                // Total system loss: leak drains pressure and accumulator.
                sys.pressure_pa = 0.0;
                sys.pump_drive = 0.0;
                sys.accumulator = 0.0;
                continue;
            }
            let target = drive[i] * SYS_NOMINAL_PA;
            let tau = if target > sys.pressure_pa { PUMP_TAU_UP_S } else { PUMP_TAU_DOWN_S };
            sys.pressure_pa = Self::approach(sys.pressure_pa, target, tau, dt);
            sys.pump_drive = drive[i];

            if sys.pressure_pa > 0.8 * SYS_NOMINAL_PA {
                sys.accumulator = Self::approach(sys.accumulator, 1.0, ACC_CHARGE_TAU_S, dt);
            } else {
                sys.accumulator = Self::approach(sys.accumulator, 0.0, ACC_DISCHARGE_TAU_S, dt);
            }

            let acc_pressure = sys.accumulator * ACC_MAX_FRACTION * SYS_NOMINAL_PA;
            sys.pressure_pa = sys.pressure_pa.max(acc_pressure);
        }
    }

    /// Advance door and gear leg positions. Hydraulic power is required;
    /// without it motion stalls (no free-fall / gravity extension modelled).
    fn update_gear(&mut self, state: &mut AircraftState, dt: f64) {
        let powered = self.systems[0].pressure_pa > SYS_AVAILABLE_PA
            || self.systems[2].pressure_pa > SYS_AVAILABLE_PA;

        if powered {
            if self.gear_lever_down {
                if self.gear_pos < 1.0 {
                    // Extension: doors first, then leg, then doors close.
                    if self.doors_pos < 1.0 { self.doors_pos += dt / DOOR_TIME_S; }
                    else { self.gear_pos += dt / GEAR_TIME_S; }
                } else if self.doors_pos > 0.0 {
                    self.doors_pos -= dt / DOOR_TIME_S;
                }
            } else if self.gear_pos > 0.0 {
                // Retraction: doors first, then leg, then doors close.
                if self.doors_pos < 1.0 { self.doors_pos += dt / DOOR_TIME_S; }
                else { self.gear_pos -= dt / GEAR_TIME_S; }
            } else if self.doors_pos > 0.0 {
                self.doors_pos -= dt / DOOR_TIME_S;
            }
        }

        self.doors_pos = self.doors_pos.clamp(0.0, 1.0);
        self.gear_pos = self.gear_pos.clamp(0.0, 1.0);
        let locked = self.gear_pos >= 0.999;
        let down_and_locked = [locked; 3];

        state.gear.position = self.gear_pos;
        state.gear.doors_open = self.doors_pos;
        state.gear.down_and_locked = down_and_locked;
        state.physics.gear_position = self.gear_pos;
    }

    /// Compute brake outputs. Anti-skid modulation uses the wheel speeds
    /// written by the C++ ground model during the *previous* step.
    fn update_brakes(&mut self, state: &mut AircraftState, dt: f64) {
        let on_ground = state.physics.on_ground != 0;
        let gear_down = self.gear_pos >= 0.999;
        let green = self.systems[0].pressure_pa;
        let yellow = self.systems[1].pressure_pa;
        // Normal brakes use Green; Yellow is an alternate path at reduced
        // authority. Parking brake is supplied by Yellow/its accumulator.
        let brake_pressure = green.max(yellow * 0.6);
        let availability = (brake_pressure / SYS_NOMINAL_PA).clamp(0.0, 1.0);
        let yellow_available = yellow > SYS_AVAILABLE_PA
            || self.systems[1].accumulator > 0.1;
        let ground_speed = state.physics.uvw[0].max(0.0);

        for i in 0..2 {
            // wheel_speed[0] is the nose wheel, [1]/[2] the main wheels.
            let omega = state.physics.wheel_speed[i + 1].max(0.0);
            let surface_speed = omega * WHEEL_RADIUS_MAIN_M;
            let slip = if ground_speed > SLIP_MIN_SPEED_M_S {
                ((ground_speed - surface_speed) / ground_speed).clamp(0.0, 1.0)
            } else { 0.0 };

            let mut antiskid = false;
            let mut cmd = self.brake_cmd;
            if self.parking_brake {
                // Parking brake is a mechanical/direct application: no anti-skid.
                cmd = if yellow_available && gear_down { 1.0 } else { 0.0 };
            } else if on_ground && gear_down && slip > ANTISKID_SLIP_THRESHOLD {
                let factor = (1.0 - ANTISKID_GAIN * (slip - ANTISKID_SLIP_THRESHOLD))
                    .clamp(ANTISKID_MIN_BRAKE, 1.0);
                cmd *= factor;
                antiskid = true;
            }
            self.antiskid_active[i] = antiskid;

            let out = if gear_down && (on_ground || self.parking_brake) {
                (cmd * availability).clamp(0.0, 1.0)
            } else { 0.0 };

            state.gear.brakes[i] = out;
            state.physics.brake[i] = out;
            self.brake_out[i] = out;
        }
        // dt is not needed here yet; kept in the signature for symmetry and
        // later expansion of brake thermal/anti-skid dynamics.
        let _ = dt;
    }

    /// Steering authority follows Green system pressure; the command is
    /// clamped to the modelled NWS travel limit.
    fn update_steering(&mut self, state: &mut AircraftState) {
        let available = if self.systems[0].pressure_pa > SYS_AVAILABLE_PA { 1.0 } else { 0.0 };
        let out = (self.steering_cmd * available).clamp(-NWS_MAX_RAD, NWS_MAX_RAD);
        state.gear.steering_rad = out;
        state.physics.steering_rad = out;
    }
}

impl Subsystem for Hydraulics {
    fn name(&self) -> &'static str { "hydraulics" }

    fn update(&mut self, state: &mut AircraftState, env: &Environment)
        -> Result<(), SimError>
    {
        if !env.dt.is_finite() || env.dt <= 0.0 || env.dt > 0.1 {
            return Err(SimError::InvalidConfiguration(
                "hydraulics: dt must be in (0, 0.1]".into()));
        }
        if !self.initialized { self.initialize(state); }
        let dt = env.dt;
        self.time_s += dt;

        self.update_pressures(state, dt);
        self.update_gear(state, dt);
        self.update_brakes(state, dt);
        self.update_steering(state);

        state.hydraulic.pressure_pa = [
            self.systems[0].pressure_pa,
            self.systems[1].pressure_pa,
            self.systems[2].pressure_pa,
        ];
        state.gear.parking_brake = self.parking_brake;
        state.physics.parking_brake = if self.parking_brake { 1 } else { 0 };

        // Defensive finiteness check: never publish non-finite physics inputs.
        let finite = state.hydraulic.pressure_pa.iter().all(|p| p.is_finite())
            && state.gear.brakes.iter().all(|b| b.is_finite())
            && self.gear_pos.is_finite() && self.doors_pos.is_finite()
            && state.gear.steering_rad.is_finite();
        if !finite {
            return Err(SimError::NumericalFailure("hydraulics: non-finite output".into()));
        }
        Ok(())
    }
}

// ---------------------------------------------------------------------------
// Unit tests
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;
    use sim_types::units::{P0_PA, T0_K};

    const DT: f64 = 1.0 / 120.0;

    fn env() -> Environment {
        Environment {
            dt: DT,
            time_of_day_s: 0.0,
            sea_level_pressure_pa: P0_PA,
            sea_level_temperature_k: T0_K,
        }
    }

    fn step(h: &mut Hydraulics, s: &mut AircraftState, seconds: f64) {
        let n = (seconds / DT).round() as usize;
        for _ in 0..n { h.update(s, &env()).expect("update failed"); }
    }

    fn powered_state() -> AircraftState {
        let mut s = AircraftState::default();
        s.engines[0].running = true;
        s.engines[1].running = true;
        s.electrical.ac_bus_1_v = 115.0;
        s.physics.on_ground = 1;
        s.physics.gear_position = 1.0;
        s.physics.uvw[0] = 30.0;
        s.physics.wheel_speed = [0.0, 30.0 / 0.55, 30.0 / 0.55];
        s
    }

    fn unpowered_state() -> AircraftState {
        let mut s = AircraftState::default();
        s.electrical.ac_bus_1_v = 0.0;
        s.electrical.ac_bus_2_v = 0.0;
        s
    }

    #[test]
    fn pressure_available_with_engines() {
        let mut h = Hydraulics::new();
        let mut s = powered_state();
        step(&mut h, &mut s, 3.0);
        assert!(h.pressure_pa(0) > SYS_AVAILABLE_PA, "Green: {}", h.pressure_pa(0));
        assert!(h.pressure_pa(1) > SYS_AVAILABLE_PA, "Yellow: {}", h.pressure_pa(1));
        assert!(h.pressure_pa(2) > SYS_AVAILABLE_PA, "Blue: {}", h.pressure_pa(2));
        assert!((h.pressure_pa(0) - SYS_NOMINAL_PA).abs() < 0.02 * SYS_NOMINAL_PA);
    }

    #[test]
    fn pressure_unavailable_without_engines() {
        let mut h = Hydraulics::new();
        let mut s = unpowered_state();
        step(&mut h, &mut s, 5.0);
        for i in 0..3 {
            assert!(h.pressure_pa(i) < SYS_AVAILABLE_PA,
                "system {} unexpectedly available: {}", i, h.pressure_pa(i));
        }
    }

    #[test]
    fn electric_pump_dependency() {
        let mut h = Hydraulics::new();
        let mut s = unpowered_state(); // engines off, APU off
        s.electrical.ac_bus_1_v = 115.0;
        step(&mut h, &mut s, 3.0);
        assert!(h.pressure_pa(1) > SYS_AVAILABLE_PA, "Yellow electric pump");
        assert!(h.pressure_pa(2) > SYS_AVAILABLE_PA, "Blue electric pump");
        assert!(h.pressure_pa(0) < SYS_AVAILABLE_PA, "Green should stay unpressurised");

        s.electrical.ac_bus_1_v = 0.0;
        step(&mut h, &mut s, 30.0);
        assert!(h.pressure_pa(1) < SYS_AVAILABLE_PA);
        assert!(h.pressure_pa(2) < SYS_AVAILABLE_PA);
    }

    #[test]
    fn apu_pump_pressurizes_yellow_only() {
        let mut h = Hydraulics::new();
        let mut s = unpowered_state();
        s.electrical.apu_running = true;
        step(&mut h, &mut s, 4.0);
        assert!(h.pressure_pa(1) > SYS_AVAILABLE_PA);
        assert!(h.pressure_pa(0) < SYS_AVAILABLE_PA);
        assert!(h.pressure_pa(2) < SYS_AVAILABLE_PA);
    }

    #[test]
    fn ptu_transfers_pressure_to_green() {
        let mut h = Hydraulics::new();
        let mut s = unpowered_state();
        s.engines[1].running = true; // Yellow EDP only
        step(&mut h, &mut s, 6.0);
        assert!(h.pressure_pa(1) > SYS_AVAILABLE_PA);
        assert!(h.pressure_pa(0) > SYS_AVAILABLE_PA,
            "PTU should pressurise Green from Yellow: {}", h.pressure_pa(0));
    }

    #[test]
    fn gear_extension_timing() {
        let mut h = Hydraulics::new();
        let mut s = unpowered_state();
        s.engines[0].running = true;
        // Pressurise first so timing is measured from full hydraulic power.
        step(&mut h, &mut s, 3.0);
        h.set_gear_lever(true);
        h.update(&mut s, &env()).unwrap();
        step(&mut h, &mut s, 1.5);
        assert!(h.gear_position() < 0.05, "gear moved before doors opened");
        assert!(h.door_position() > 0.6, "doors should be opening");
        step(&mut h, &mut s, 0.5);
        assert!(h.door_position() >= 0.999, "doors should be fully open at 2 s");
        step(&mut h, &mut s, 5.9);
        assert!(h.gear_position() < 0.999, "gear too fast");
        step(&mut h, &mut s, 0.2);
        assert!(h.gear_position() >= 0.999, "gear should be down at ~8 s");
        assert!(s.gear.down_and_locked.iter().all(|x| *x));
        step(&mut h, &mut s, 2.1);
        assert!(h.door_position() < 0.01, "doors should be closed again");
    }

    #[test]
    fn gear_retraction_timing() {
        let mut h = Hydraulics::new();
        let mut s = unpowered_state();
        s.engines[0].running = true;
        s.physics.gear_position = 1.0; // start down-and-locked
        h.set_gear_lever(true);        // hold it down while pressurising
        step(&mut h, &mut s, 3.0);
        h.set_gear_lever(false);
        h.update(&mut s, &env()).unwrap();
        assert!(s.gear.down_and_locked.iter().all(|x| *x));
        step(&mut h, &mut s, 8.1);
        assert!(h.gear_position() < 0.001, "gear should be up at ~8 s");
        assert!(!s.gear.down_and_locked.iter().any(|x| *x));
        step(&mut h, &mut s, 2.1);
        assert!(h.door_position() < 0.01);
    }

    #[test]
    fn gear_stalls_without_hydraulic_pressure() {
        let mut h = Hydraulics::new();
        let mut s = unpowered_state();
        h.set_gear_lever(true);
        step(&mut h, &mut s, 12.0);
        assert!(h.gear_position() < 0.001);
        assert!(!s.gear.down_and_locked.iter().any(|x| *x));
    }

    #[test]
    fn antiskid_reduces_brake_under_slip() {
        let mut h = Hydraulics::new();
        let mut s = powered_state();
        step(&mut h, &mut s, 3.0); // establish brake pressure
        h.set_brake(1.0);
        // Locked main wheels: large slip.
        s.physics.wheel_speed = [0.0, 5.0, 5.0];
        h.update(&mut s, &env()).unwrap();
        assert!(h.antiskid_active().iter().any(|x| *x));
        assert!(s.gear.brakes[0] < 0.5, "anti-skid should reduce brake: {}", s.gear.brakes[0]);
        assert!((s.physics.brake[0] - s.gear.brakes[0]).abs() < 1e-12);

        // Free-rolling wheels: no slip, full pedal command passes through.
        s.physics.wheel_speed = [0.0, 30.0 / 0.55, 30.0 / 0.55];
        h.update(&mut s, &env()).unwrap();
        assert!(!h.antiskid_active().iter().any(|x| *x));
        assert!(s.gear.brakes[0] > 0.99, "{}", s.gear.brakes[0]);
    }

    #[test]
    fn parking_brake_overrides_antiskid() {
        let mut h = Hydraulics::new();
        let mut s = powered_state();
        step(&mut h, &mut s, 3.0); // charge Yellow system / accumulator
        s.physics.wheel_speed = [0.0, 0.0, 0.0];
        h.set_parking_brake(true);
        h.update(&mut s, &env()).unwrap();
        assert_eq!(s.physics.parking_brake, 1);
        assert!(s.gear.parking_brake);
        assert!(s.gear.brakes[0] > 0.99, "{}", s.gear.brakes[0]);
        assert!(s.gear.brakes[1] > 0.99, "{}", s.gear.brakes[1]);
        assert!(!h.antiskid_active().iter().any(|x| *x));
    }

    #[test]
    fn failure_propagates_through_systems_and_ptu() {
        let mut h = Hydraulics::new();
        let mut s = powered_state();
        h.set_failure(0, true);
        step(&mut h, &mut s, 3.0);
        assert_eq!(h.pressure_pa(0), 0.0);
        assert!(h.pressure_pa(1) > SYS_AVAILABLE_PA);
        assert!(h.pressure_pa(2) > SYS_AVAILABLE_PA);
        assert!(h.is_failed(0));
        h.set_failure(0, false);
        step(&mut h, &mut s, 3.0);
        assert!(h.pressure_pa(0) > SYS_AVAILABLE_PA);

        // Green supplied only by PTU from Yellow: failing Yellow removes it.
        let mut h2 = Hydraulics::new();
        let mut s2 = unpowered_state();
        s2.engines[1].running = true;
        step(&mut h2, &mut s2, 6.0);
        assert!(h2.pressure_pa(0) > SYS_AVAILABLE_PA);
        h2.set_failure(1, true);
        step(&mut h2, &mut s2, 15.0);
        assert!(h2.pressure_pa(0) < SYS_AVAILABLE_PA,
            "Green should lose PTU supply: {}", h2.pressure_pa(0));
        assert_eq!(h2.pressure_pa(1), 0.0);
    }

    #[test]
    fn steering_is_limited_and_needs_pressure() {
        let mut h = Hydraulics::new();
        let mut s = unpowered_state();
        h.set_steering(10.0);
        h.update(&mut s, &env()).unwrap();
        assert_eq!(s.physics.steering_rad, 0.0); // no Green pressure

        s.engines[0].running = true;
        step(&mut h, &mut s, 3.0);
        assert!((s.physics.steering_rad - NWS_MAX_RAD).abs() < 1e-12);
    }

    #[test]
    fn invalid_dt_is_rejected() {
        let mut h = Hydraulics::new();
        let mut s = AircraftState::default();
        let bad = Environment { dt: 0.0, ..env() };
        assert!(h.update(&mut s, &bad).is_err());
        let bad = Environment { dt: 0.5, ..env() };
        assert!(h.update(&mut s, &bad).is_err());
    }
}
