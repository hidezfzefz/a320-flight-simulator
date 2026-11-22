//! A320-like electrical system (Agent 09).
//!
//! Owns every field of `AircraftState::electrical` and nothing else.
//! Reads `state.engines[*].running` to decide whether the engine IDGs can
//! deliver power. All integration uses `env.dt`; there is no wall clock, no
//! RNG and no global mutable state, so a given control/input sequence always
//! produces the same result.
//!
//! The model is a deliberately simplified but dependency-correct
//! representation of the A320 AC/DC distribution network. See README.md for
//! fidelity notes and explicit approximations.

#![forbid(unsafe_code)]

use sim_types::{AircraftState, Environment, SimError, Subsystem};

/// Stable module identifier used by the orchestrator/telemetry.
pub fn module_name() -> &'static str {
    "electrical"
}

// ---------------------------------------------------------------------------
// Model constants (all values are estimates chosen for plausible behaviour,
// not verified Airbus maintenance data -- see README.md).
// ---------------------------------------------------------------------------

/// Nominal AC bus voltage (V RMS, 400 Hz equivalent).
const AC_NOMINAL_V: f64 = 115.0;
/// AC bus considered "powered" above this voltage.
const AC_MIN_V: f64 = 100.0;
/// Nominal DC bus / TRU output voltage.
const DC_NOMINAL_V: f64 = 28.0;
/// DC bus considered "powered" above this voltage.
const DC_MIN_V: f64 = 15.0;

/// Aggregate capacity of the two Ni-Cd batteries (Ah).
const BATTERY_CAPACITY_AH: f64 = 46.0;
/// Open-circuit battery voltage at SOC = 0 (heavily discharged).
const BATTERY_EMPTY_V: f64 = 20.0;
/// Open-circuit battery voltage at SOC = 1 (fully charged).
const BATTERY_FULL_V: f64 = 28.0;
/// Effective internal resistance for terminal-voltage sag (ohm).
const BATTERY_INTERNAL_R_OHM: f64 = 0.015;
/// Effective resistance used while charging (ohm).
const BATTERY_CHARGE_R_OHM: f64 = 0.010;
/// Maximum terminal voltage while on charge (V).
const BATTERY_CHARGE_MAX_V: f64 = 28.5;
/// Normal DC load when running on battery alone (A).
const BATTERY_DISCHARGE_LOAD_A: f64 = 28.0;
/// Reduced load after non-essential shedding (A).
const BATTERY_SHED_LOAD_A: f64 = 10.0;
/// Charging current when an AC source is available (A).
const BATTERY_CHARGE_A: f64 = 20.0;
/// Battery terminal voltage below which shedding is triggered (V).
const LOAD_SHED_ON_V: f64 = 23.5;
/// Hysteresis: shed loads are restored only above this voltage (V).
const LOAD_SHED_OFF_V: f64 = 24.5;
/// Minimum battery terminal voltage that can still energise a DC bus (V).
const BATTERY_MIN_POWER_V: f64 = 19.0;
/// Diode drop from battery terminal to DC bus (V).
const BATTERY_DIODE_DROP_V: f64 = 0.3;

/// High-current APU starter phase (s).
const APU_CRANK_S: f64 = 12.0;
/// Starter current during crank (A).
const APU_STARTER_CURRENT_A: f64 = 220.0;
/// Reduced starter/sustainer current after crank (A).
const APU_STARTER_SUSTAIN_A: f64 = 40.0;
/// Start-command to APU-generator-available time (s).
const APU_SPOOL_S: f64 = 45.0;
/// Extra run time before APU bleed is announced available (s).
const APU_BLEED_DELAY_S: f64 = 5.0;
/// Ambient temperature used for the EGT proxy (deg C).
const APU_AMBIENT_C: f64 = 15.0;
/// Peak EGT proxy during start (deg C).
const APU_START_PEAK_C: f64 = 550.0;
/// Stabilised EGT proxy while running (deg C).
const APU_RUN_EGT_C: f64 = 420.0;

// ---------------------------------------------------------------------------
// Internal failure flags. Unknown failure names passed to `set_failure` are
// ignored (documented in README.md).
// ---------------------------------------------------------------------------

#[derive(Clone, Copy, Debug, Default)]
struct Failures {
    gen1: bool,
    gen2: bool,
    apu_gen: bool,
    external_power: bool,
    battery: bool,
    apu: bool,
    tru1: bool,
    tru2: bool,
    bus_tie: bool,
    ac_bus1: bool,
    ac_bus2: bool,
    dc_bus1: bool,
    dc_bus2: bool,
    ess_bus: bool,
    /// Forces the battery voltage near empty (depleted-battery simulation).
    battery_low: bool,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum ApuPhase {
    Off,
    Starting,
    Running,
}

// ---------------------------------------------------------------------------
// Public subsystem
// ---------------------------------------------------------------------------

/// Deterministic A320-like electrical system.
#[derive(Clone, Debug)]
pub struct Electrical {
    // --- controls (latched setters) ---
    ext_pwr_switch: bool,
    apu_master: bool,
    apu_start_pending: bool,
    bus_tie_switch: bool,
    gen_switch: [bool; 2],

    // --- failures ---
    failures: Failures,

    // --- energy state ---
    soc: f64,

    // --- APU state machine ---
    apu_phase: ApuPhase,
    apu_start_timer_s: f64,
    apu_run_timer_s: f64,
    apu_egt_c: f64,

    // --- last solved network state (for read-only accessors) ---
    sim_time_s: f64,
    ac1_v: f64,
    ac2_v: f64,
    dc1_v: f64,
    dc2_v: f64,
    ac_ess_v: f64,
    dc_ess_v: f64,
    battery_v: f64,
    load_shed: bool,
}

impl Default for Electrical {
    fn default() -> Self {
        Self::new()
    }
}

impl Electrical {
    /// Cold-and-dark start: batteries charged, everything else off.
    pub fn new() -> Self {
        Self {
            ext_pwr_switch: false,
            apu_master: false,
            apu_start_pending: false,
            bus_tie_switch: false,
            gen_switch: [false; 2],
            failures: Failures::default(),
            soc: 1.0,
            apu_phase: ApuPhase::Off,
            apu_start_timer_s: 0.0,
            apu_run_timer_s: 0.0,
            apu_egt_c: APU_AMBIENT_C,
            sim_time_s: 0.0,
            ac1_v: 0.0,
            ac2_v: 0.0,
            dc1_v: 0.0,
            dc2_v: 0.0,
            ac_ess_v: 0.0,
            dc_ess_v: 0.0,
            battery_v: BATTERY_FULL_V,
            load_shed: false,
        }
    }

    // ---------------------------- control setters ---------------------------

    /// External power (GPU) contactor request.
    pub fn set_external_power(&mut self, on: bool) {
        self.ext_pwr_switch = on;
    }

    /// APU master switch. Switching off shuts the APU down immediately.
    pub fn set_apu_master(&mut self, on: bool) {
        self.apu_master = on;
        if !on {
            self.shutdown_apu();
        }
    }

    /// Momentary APU start command. Only a rising `false -> true` request
    /// while the master switch is on initiates a start sequence.
    pub fn set_apu_start(&mut self, pressed: bool) {
        if pressed && self.apu_master && self.apu_phase == ApuPhase::Off {
            self.apu_start_pending = true;
        }
    }

    /// AC/DC bus-tie request. When closed, either live side can feed the other.
    pub fn set_bus_tie(&mut self, closed: bool) {
        self.bus_tie_switch = closed;
    }

    /// Engine IDG generator switch for engine `i` (0 or 1). Out-of-range
    /// indices are ignored.
    pub fn set_gen(&mut self, i: usize, on: bool) {
        if let Some(g) = self.gen_switch.get_mut(i) {
            *g = on;
        }
    }

    /// Insert/clear a failure. Recognised names (case-insensitive):
    /// `gen1`/`idg1`, `gen2`/`idg2`, `apu_gen`, `ext_pwr`/`external_power`/
    /// `gpu`, `battery`, `battery_low` (depleted battery), `apu`, `tru1`,
    /// `tru2`, `bus_tie`, `ac_bus_1`, `ac_bus_2`, `dc_bus_1`, `dc_bus_2`,
    /// `ess_bus`. Unknown names are ignored.
    pub fn set_failure(&mut self, kind: &str, active: bool) {
        let k = kind.to_ascii_lowercase();
        let f = &mut self.failures;
        match k.as_str() {
            "gen1" | "gen_1" | "idg1" => f.gen1 = active,
            "gen2" | "gen_2" | "idg2" => f.gen2 = active,
            "apu_gen" | "apugen" => f.apu_gen = active,
            "ext_pwr" | "external_power" | "gpu" => f.external_power = active,
            "battery" | "bat" => f.battery = active,
            "battery_low" | "low_battery" | "low_bat" => f.battery_low = active,
            "apu" => {
                f.apu = active;
                if active {
                    self.shutdown_apu();
                }
            }
            "tru1" => f.tru1 = active,
            "tru2" => f.tru2 = active,
            "bus_tie" | "btb" => f.bus_tie = active,
            "ac_bus_1" | "ac1" => f.ac_bus1 = active,
            "ac_bus_2" | "ac2" => f.ac_bus2 = active,
            "dc_bus_1" | "dc1" => f.dc_bus1 = active,
            "dc_bus_2" | "dc2" => f.dc_bus2 = active,
            "ess_bus" | "ess" => f.ess_bus = active,
            _ => {} // unknown failure kinds are ignored by design
        }
    }

    /// Diagnostic setter for battery state of charge in [0, 1]. Useful to
    /// exercise low-voltage load shedding without waiting for a full drain.
    /// This does not touch `AircraftState` directly; `update` publishes it.
    pub fn set_battery_soc(&mut self, soc: f64) {
        self.soc = soc.clamp(0.0, 1.0);
    }

    // --------------------------- read-only queries --------------------------

    /// True when at least one main or essential bus has usable voltage.
    /// Other systems may call this, or read `state.electrical.*_v` directly.
    pub fn is_powered(&self) -> bool {
        self.ac1_v > AC_MIN_V
            || self.ac2_v > AC_MIN_V
            || self.dc1_v > DC_MIN_V
            || self.dc2_v > DC_MIN_V
            || self.ac_ess_v > AC_MIN_V
            || self.dc_ess_v > DC_MIN_V
    }

    /// APU bleed air is available once the APU has run for a short delay.
    pub fn apu_bleed_available(&self) -> bool {
        // Small epsilon: dt accumulation at 0.1 s steps can land a few
        // ulps short of the exact delay.
        self.apu_phase == ApuPhase::Running
            && self.apu_run_timer_s + 1e-9 >= APU_BLEED_DELAY_S
    }

    /// Battery state of charge in [0, 1].
    pub fn battery_soc(&self) -> f64 {
        self.soc
    }

    /// Last computed battery terminal voltage (V DC).
    pub fn battery_voltage_v(&self) -> f64 {
        self.battery_v
    }

    /// APU EGT proxy in degrees C (an approximation, not certified data).
    pub fn apu_egt_c(&self) -> f64 {
        self.apu_egt_c
    }

    /// True while non-essential DC loads are shed because of low voltage.
    pub fn load_shedding(&self) -> bool {
        self.load_shed
    }

    /// True while the APU starter is drawing current.
    pub fn apu_starting(&self) -> bool {
        self.apu_phase == ApuPhase::Starting
    }

    /// Elapsed deterministic simulation time (s) seen by this subsystem.
    pub fn sim_time_s(&self) -> f64 {
        self.sim_time_s
    }

    /// AC essential bus voltage (V).
    pub fn ac_essential_v(&self) -> f64 {
        self.ac_ess_v
    }

    /// DC essential bus voltage (V).
    pub fn dc_essential_v(&self) -> f64 {
        self.dc_ess_v
    }

    // ------------------------------ helpers --------------------------------

    fn shutdown_apu(&mut self) {
        self.apu_phase = ApuPhase::Off;
        self.apu_start_timer_s = 0.0;
        self.apu_run_timer_s = 0.0;
        self.apu_start_pending = false;
        self.apu_egt_c = APU_AMBIENT_C;
    }

    fn battery_ok(&self) -> bool {
        !self.failures.battery && self.soc > 0.0
    }

    /// Open-circuit voltage plus terminal sag/charge rise.
    fn battery_terminal_v(&self, current_a: f64) -> f64 {
        if self.failures.battery_low {
            return BATTERY_EMPTY_V * 0.9;
        }
        if !self.battery_ok() {
            return 0.0;
        }
        let ocv = BATTERY_EMPTY_V + (BATTERY_FULL_V - BATTERY_EMPTY_V) * self.soc;
        let v = if current_a > 0.0 {
            ocv - current_a * BATTERY_INTERNAL_R_OHM
        } else if current_a < 0.0 {
            (ocv + (-current_a) * BATTERY_CHARGE_R_OHM).min(BATTERY_CHARGE_MAX_V)
        } else {
            ocv
        };
        v.max(0.0)
    }

    fn update_soc(&mut self, current_a: f64, dt: f64) {
        if !self.battery_ok() {
            return;
        }
        // Positive current discharges, negative current charges.
        let delta_soc = -(current_a * dt) / (BATTERY_CAPACITY_AH * 3600.0);
        self.soc = (self.soc + delta_soc).clamp(0.0, 1.0);
    }

    fn update_apu(&mut self, dt: f64) {
        if !self.apu_master || self.failures.apu {
            if self.apu_phase != ApuPhase::Off {
                self.shutdown_apu();
            }
            return;
        }

        if self.apu_phase == ApuPhase::Off && self.apu_start_pending {
            // An APU start needs electrical power. With no AC source this
            // means the battery must still have usable charge.
            if self.battery_ok() && self.soc > 0.01 {
                self.apu_phase = ApuPhase::Starting;
                self.apu_start_timer_s = 0.0;
                self.apu_run_timer_s = 0.0;
                self.apu_start_pending = false;
            }
        }

        match self.apu_phase {
            ApuPhase::Off => {}
            ApuPhase::Starting => {
                self.apu_start_timer_s += dt;
                let x = (self.apu_start_timer_s / APU_SPOOL_S).clamp(0.0, 1.0);
                // Smooth acceleration proxy for the EGT indication.
                let s = x * x * (3.0 - 2.0 * x);
                self.apu_egt_c = APU_AMBIENT_C + (APU_START_PEAK_C - APU_AMBIENT_C) * s;
                if self.apu_start_timer_s >= APU_SPOOL_S {
                    self.apu_phase = ApuPhase::Running;
                    self.apu_run_timer_s = 0.0;
                    self.apu_egt_c = APU_RUN_EGT_C;
                }
            }
            ApuPhase::Running => {
                self.apu_run_timer_s += dt;
                self.apu_egt_c = APU_RUN_EGT_C;
            }
        }
    }

    fn ac_voltages(&self, gen_avail: [bool; 2], ext: bool, apu_gen: bool) -> (f64, f64) {
        let (mut v1, mut v2) = (0.0, 0.0);
        if ext {
            v1 = AC_NOMINAL_V;
            v2 = AC_NOMINAL_V;
        } else if apu_gen {
            v1 = AC_NOMINAL_V;
            v2 = AC_NOMINAL_V;
        } else {
            if gen_avail[0] {
                v1 = AC_NOMINAL_V;
            }
            if gen_avail[1] {
                v2 = AC_NOMINAL_V;
            }
            if self.bus_tie_switch && !self.failures.bus_tie {
                if v1 > 0.0 && v2 == 0.0 {
                    v2 = v1;
                } else if v2 > 0.0 && v1 == 0.0 {
                    v1 = v2;
                }
            }
        }
        if self.failures.ac_bus1 {
            v1 = 0.0;
        }
        if self.failures.ac_bus2 {
            v2 = 0.0;
        }
        (v1, v2)
    }

    fn dc_voltages(
        &self,
        ac1: f64,
        ac2: f64,
        batt_v: f64,
        shedding: bool,
        battery_ok: bool,
    ) -> (f64, f64) {
        let (mut d1, mut d2) = (0.0, 0.0);
        if !self.failures.tru1 && ac1 > AC_MIN_V {
            d1 = DC_NOMINAL_V;
        }
        if !self.failures.tru2 && ac2 > AC_MIN_V {
            d2 = DC_NOMINAL_V;
        }
        if self.bus_tie_switch && !self.failures.bus_tie {
            if d1 > 0.0 && d2 == 0.0 {
                d2 = d1;
            } else if d2 > 0.0 && d1 == 0.0 {
                d1 = d2;
            }
        }
        if battery_ok && batt_v > BATTERY_MIN_POWER_V {
            if !self.failures.dc_bus1 && d1 == 0.0 {
                d1 = (batt_v - BATTERY_DIODE_DROP_V).max(0.0);
            }
            // Under low voltage the non-essential DC bus is the first load shed.
            if !self.failures.dc_bus2 && d2 == 0.0 && !shedding {
                d2 = (batt_v - BATTERY_DIODE_DROP_V).max(0.0);
            }
        }
        if self.failures.dc_bus1 {
            d1 = 0.0;
        }
        if self.failures.dc_bus2 {
            d2 = 0.0;
        }
        (d1, d2)
    }
}

impl Subsystem for Electrical {
    fn name(&self) -> &'static str {
        "electrical"
    }

    fn update(&mut self, state: &mut AircraftState, env: &Environment) -> Result<(), SimError> {
        let dt = if env.dt.is_finite() && env.dt > 0.0 {
            env.dt
        } else {
            0.0
        };
        self.sim_time_s += dt;

        // 1. Advance APU state machine.
        self.update_apu(dt);

        // 2. Source availability. Engine IDGs are gated by engine running.
        let gen_avail = [
            self.gen_switch[0] && state.engines[0].running && !self.failures.gen1,
            self.gen_switch[1] && state.engines[1].running && !self.failures.gen2,
        ];
        let ext_avail = self.ext_pwr_switch && !self.failures.external_power;
        let apu_gen_avail =
            self.apu_phase == ApuPhase::Running && !self.failures.apu_gen && !self.failures.apu;
        let battery_ok = self.battery_ok();

        // 3. AC network.
        let (ac1, ac2) = self.ac_voltages(gen_avail, ext_avail, apu_gen_avail);
        let ac_any = ac1 > AC_MIN_V || ac2 > AC_MIN_V;

        // 4. Battery current estimate: charge from an AC source, otherwise
        //    supply the DC loads; APU starter adds a large transient.
        let mut base_current_a = if !battery_ok {
            0.0
        } else if ac_any {
            -BATTERY_CHARGE_A
        } else {
            BATTERY_DISCHARGE_LOAD_A
        };
        let mut starter_current_a = 0.0;
        if battery_ok && self.apu_phase == ApuPhase::Starting {
            starter_current_a = if self.apu_start_timer_s < APU_CRANK_S {
                APU_STARTER_CURRENT_A
            } else {
                APU_STARTER_SUSTAIN_A
            };
        }

        let shedding = if !ac_any && battery_ok {
            let provisional_v = self.battery_terminal_v(base_current_a + starter_current_a);
            if self.load_shed {
                provisional_v < LOAD_SHED_OFF_V
            } else {
                provisional_v < LOAD_SHED_ON_V
            }
        } else {
            false
        };
        self.load_shed = shedding;
        if shedding && base_current_a > 0.0 {
            base_current_a = BATTERY_SHED_LOAD_A;
        }
        let total_current_a = base_current_a + starter_current_a;

        // 5. Integrate SOC and recompute terminal voltage with the new SOC.
        self.update_soc(total_current_a, dt);
        let batt_v = self.battery_terminal_v(total_current_a);

        // 6. DC network (TRUs + battery backup + shedding).
        let (dc1, dc2) = self.dc_voltages(ac1, ac2, batt_v, shedding, battery_ok);

        // 7. Essential buses (AC ESS prefers AC BUS 1, with static-inverter
        //    backup from the battery; DC ESS prefers DC BUS 1).
        let (ac_ess, dc_ess) = if self.failures.ess_bus {
            (0.0, 0.0)
        } else {
            let ac_ess = if ac1 > AC_MIN_V {
                ac1
            } else if ac2 > AC_MIN_V {
                ac2
            } else if battery_ok && batt_v > BATTERY_MIN_POWER_V {
                AC_NOMINAL_V // static inverter approximation
            } else {
                0.0
            };
            let dc_ess = if dc1 > DC_MIN_V {
                dc1
            } else if dc2 > DC_MIN_V {
                dc2
            } else if battery_ok && batt_v > BATTERY_MIN_POWER_V {
                (batt_v - BATTERY_DIODE_DROP_V).max(0.0)
            } else {
                0.0
            };
            (ac_ess, dc_ess)
        };

        // 8. Cache for read-only accessors.
        self.ac1_v = ac1;
        self.ac2_v = ac2;
        self.dc1_v = dc1;
        self.dc2_v = dc2;
        self.ac_ess_v = ac_ess;
        self.dc_ess_v = dc_ess;
        self.battery_v = batt_v;

        // 9. Publish only the electrical fields we own.
        let e = &mut state.electrical;
        e.battery_v = batt_v;
        e.battery_soc = self.soc;
        e.ac_bus_1_v = ac1;
        e.ac_bus_2_v = ac2;
        e.dc_bus_1_v = dc1;
        e.dc_bus_2_v = dc2;
        e.apu_running = self.apu_phase == ApuPhase::Running;
        e.apu_gen_on = apu_gen_avail;
        e.external_power = ext_avail;
        e.gen_1_on = gen_avail[0];
        e.gen_2_on = gen_avail[1];

        Ok(())
    }
}

#[cfg(test)]
mod tests;
