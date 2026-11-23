//! The fly-by-wire command path.
//!
//! The model here is an **Airbus-style functional approximation**, not a
//! reproduction of proprietary Airbus control laws. See `README.md` for the
//! complete list of documented approximations.

use sim_types::state::{AircraftState, Environment};
use sim_types::traits::{SimError, Subsystem};
use sim_types::units::G0;

use crate::law::{ControlLaw, DemandedRates, ProtectionFlags, SurfaceCommands};
use crate::limits::*;

/// Airbus-style fly-by-wire subsystem.
///
/// The caller feeds pilot inputs through [`FlyByWire::set_sidestick`],
/// [`FlyByWire::set_rudder`] and [`FlyByWire::set_pitch_trim`]. Each
/// [`Subsystem::update`] selects a control law from electrical and hydraulic
/// availability, resolves envelope protections, computes body-axis rate
/// demands and converts them into bounded, rate-limited surface deflections
/// written into `state.physics`.
#[derive(Clone, Debug)]
pub struct FlyByWire {
    // ---- raw pilot inputs, held between steps ----------------------------
    /// Normalised pitch command; +1 = full aft (nose-up).
    pitch_input: f64,
    /// Normalised roll command; +1 = full right stick (right wing down).
    roll_input: f64,
    /// Normalised rudder pedal command; +1 = full right pedal (nose right).
    rudder_input: f64,
    /// Normalised pitch trim command.
    pitch_trim_input: f64,

    // ---- filtered signals -------------------------------------------------
    filt_pitch: f64,
    filt_roll: f64,
    filt_rudder: f64,
    filt_trim: f64,
    filt_q_demand: f64,
    filt_p_demand: f64,
    filt_r_demand: f64,

    // ---- current outputs --------------------------------------------------
    elevator_rad: f64,
    aileron_rad: f64,
    rudder_rad: f64,

    // ---- public read-only snapshot ---------------------------------------
    law: ControlLaw,
    protections: ProtectionFlags,
    demanded: DemandedRates,
    /// Bank angle from the most recent update, in radians.
    bank_angle_rad_value: f64,
}

impl Default for FlyByWire {
    fn default() -> Self {
        Self::new()
    }
}

impl FlyByWire {
    /// Construct with centred inputs and neutral surfaces.
    pub fn new() -> Self {
        Self {
            pitch_input: 0.0,
            roll_input: 0.0,
            rudder_input: 0.0,
            pitch_trim_input: 0.0,
            filt_pitch: 0.0,
            filt_roll: 0.0,
            filt_rudder: 0.0,
            filt_trim: 0.0,
            filt_q_demand: 0.0,
            filt_p_demand: 0.0,
            filt_r_demand: 0.0,
            elevator_rad: 0.0,
            aileron_rad: 0.0,
            rudder_rad: 0.0,
            law: ControlLaw::Direct,
            protections: ProtectionFlags::default(),
            demanded: DemandedRates::default(),
            bank_angle_rad_value: 0.0,
        }
    }

    /// Set the sidestick command. Both axes are finite-checked and clamped to
    /// `[-1, 1]`; `pitch` is +1 nose-up, `roll` is +1 right wing down.
    pub fn set_sidestick(&mut self, pitch: f64, roll: f64) {
        self.pitch_input = unit_input(pitch);
        self.roll_input = unit_input(roll);
    }

    /// Set the rudder pedal command (`+1` = nose right), clamped to `[-1, 1]`.
    pub fn set_rudder(&mut self, value: f64) {
        self.rudder_input = unit_input(value);
    }

    /// Set pitch trim (`+1` = full nose-up trim), clamped to `[-1, 1]`.
    pub fn set_pitch_trim(&mut self, value: f64) {
        self.pitch_trim_input = unit_input(value);
    }

    /// Currently selected control law (read-only).
    pub fn law(&self) -> ControlLaw { self.law }

    /// Active envelope-protection flags (read-only).
    pub fn protection_flags(&self) -> ProtectionFlags { self.protections }

    /// Filtered body-axis rate demands in rad/s (read-only).
    pub fn demanded_rates(&self) -> DemandedRates { self.demanded }

    /// Effective surface commands actually written to `state.physics`.
    pub fn surface_commands(&self) -> SurfaceCommands {
        SurfaceCommands {
            elevator_rad: self.elevator_rad,
            aileron_rad: self.aileron_rad,
            rudder_rad: self.rudder_rad,
        }
    }

    /// Bank angle in degrees derived from the last state quaternion.
    /// Positive is right wing down.
    pub fn bank_angle_deg(&self) -> f64 { self.bank_angle_rad_value * (180.0 / std::f64::consts::PI) }

    /// Centre all inputs and reset the command path (surfaces and filters).
    /// The control law is reselected on the next update.
    pub fn reset(&mut self) {
        *self = Self::new();
    }

    /// Select the law from bus power and hydraulic pressure availability.
    ///
    /// Availability model (all thresholds are estimates, see README):
    /// - Electrical: at least one AC bus >= 100 V and one DC bus >= 20 V is
    ///   "normal"; DC only (battery) is "degraded"; nothing is "lost".
    /// - Hydraulics: green/yellow/blue pressure >= 10 MPa counts as available.
    ///
    /// Mapping:
    /// - normal electrical + at least two hydraulic systems -> Normal;
    /// - degraded electrical, or exactly one hydraulic system -> Alternate;
    /// - lost electrical, or no hydraulic system -> Direct.
    fn select_law(state: &AircraftState) -> ControlLaw {
        let e = &state.electrical;
        let ac_ok = e.ac_bus_1_v >= MIN_AC_BUS_V || e.ac_bus_2_v >= MIN_AC_BUS_V;
        let dc_ok = e.dc_bus_1_v >= MIN_DC_BUS_V || e.dc_bus_2_v >= MIN_DC_BUS_V;
        let h = &state.hydraulic.pressure_pa;
        let hyd_count = h.iter().filter(|p| p.is_finite() && **p >= MIN_HYD_PA).count();

        if !ac_ok && !dc_ok {
            ControlLaw::Direct
        } else if ac_ok && hyd_count >= 2 {
            ControlLaw::Normal
        } else if hyd_count >= 1 {
            ControlLaw::Alternate
        } else {
            ControlLaw::Direct
        }
    }

    /// Compute filtered rate demands and protection flags for this step.
    fn rate_demands(
        &mut self,
        state: &AircraftState,
        dt: f64,
        bank_rad: f64,
    ) {
        let mut flags = ProtectionFlags::default();
        let (mut q_dem, mut p_dem, r_dem);

        if self.law == ControlLaw::Direct {
            q_dem = 0.0;
            p_dem = 0.0;
            r_dem = 0.0;
            self.protections = flags;
            self.filt_q_demand = first_order(self.filt_q_demand, q_dem, RATE_TAU_S, dt);
            self.filt_p_demand = first_order(self.filt_p_demand, p_dem, RATE_TAU_S, dt);
            self.filt_r_demand = first_order(self.filt_r_demand, r_dem, RATE_TAU_S, dt);
            self.demanded = DemandedRates {
                pitch_rate_rad_s: self.filt_q_demand,
                roll_rate_rad_s: self.filt_p_demand,
                yaw_rate_rad_s: self.filt_r_demand,
            };
            return;
        }

        let normal = self.law == ControlLaw::Normal;
        let q_max = if normal { NORMAL_PITCH_RATE_RAD_S } else { ALTERNATE_PITCH_RATE_RAD_S };
        let p_max = if normal { NORMAL_ROLL_RATE_RAD_S } else { ALTERNATE_ROLL_RATE_RAD_S };

        q_dem = self.filt_pitch * q_max;
        p_dem = self.filt_roll * p_max;

        // Load-factor protection. The seed integrator reports an unsigned
        // `g_load`, so a signed estimate is reconstructed from body-z specific
        // force: n ~= 1 - az_body/g. Fall back to 1.0 if the signal is bad.
        // Retained in Normal and Alternate law (approximate A320 behaviour).
        let n_est = 1.0 - state.physics.accel_body[2] / G0;
        let n = if n_est.is_finite() { n_est.clamp(-4.0, 6.0) } else { 1.0 };
        flags.load_factor = n > N_POS_SOFT || n < N_NEG_SOFT;
        let n_gain = if q_dem >= 0.0 {
            smooth_decay(n, N_POS_SOFT, N_POS_MAX)
        } else {
            smooth_decay(-n, -N_NEG_SOFT, -N_NEG_MAX)
        };
        q_dem *= n_gain;

        // Angle-of-attack protection: fade out nose-up demand as alpha
        // approaches alpha-max. Nose-down demand is never limited.
        if normal {
            let alpha = finite_or_zero(state.physics.alpha_rad);
            flags.angle_of_attack = alpha > ALPHA_PROT_ON_RAD;
            if q_dem > 0.0 {
                q_dem *= smooth_decay(alpha, ALPHA_PROT_ON_RAD, ALPHA_MAX_RAD);
            }
        }

        // Bank-angle protection: only oppose *further* bank increase in the
        // direction of the current bank; recovery is always fully available.
        if normal {
            flags.bank_angle = bank_rad.abs() > BANK_PROT_ON_RAD;
            if p_dem * bank_rad > 0.0 {
                p_dem *= smooth_decay(bank_rad.abs(), BANK_PROT_ON_RAD, BANK_LIMIT_RAD);
            }
        }

        // Yaw demand: rudder pedal plus a mild turn-coordination feed-forward
        // from bank angle (approximation; no real Airbus turn-coordination
        // data is available).
        let eas = finite_or_zero(state.physics.eas_m_s).max(30.0);
        let turn_feed = (G0 * bank_rad.tan() / eas).clamp(-0.3, 0.3);
        r_dem = self.filt_rudder * YAW_RATE_RAD_S + turn_feed;

        self.filt_q_demand = first_order(self.filt_q_demand, q_dem, RATE_TAU_S, dt);
        self.filt_p_demand = first_order(self.filt_p_demand, p_dem, RATE_TAU_S, dt);
        self.filt_r_demand = first_order(self.filt_r_demand, r_dem, RATE_TAU_S, dt);

        self.protections = flags;
        self.demanded = DemandedRates {
            pitch_rate_rad_s: self.filt_q_demand,
            roll_rate_rad_s: self.filt_p_demand,
            yaw_rate_rad_s: self.filt_r_demand,
        };
    }

    /// Convert filtered rate demands (or raw inputs in Direct law) into
    /// bounded targets, then apply smoothing and slew limiting.
    fn surface_targets(&self, state: &AircraftState) -> SurfaceCommands {
        let trim = self.filt_trim * TRIM_ELEVATOR_RAD;

        if self.law == ControlLaw::Direct {
            return SurfaceCommands {
                elevator_rad: robust_clamp(
                    self.filt_pitch * ELEVATOR_LIMIT_RAD + trim,
                    -ELEVATOR_LIMIT_RAD,
                    ELEVATOR_LIMIT_RAD,
                ),
                aileron_rad: robust_clamp(
                    -self.filt_roll * AILERON_LIMIT_RAD,
                    -AILERON_LIMIT_RAD,
                    AILERON_LIMIT_RAD,
                ),
                rudder_rad: robust_clamp(
                    self.filt_rudder * RUDDER_LIMIT_RAD,
                    -RUDDER_LIMIT_RAD,
                    RUDDER_LIMIT_RAD,
                ),
            };
        }

        let gain = if self.law == ControlLaw::Normal { 1.0 } else { ALTERNATE_GAIN_SCALE };
        let q_err = self.filt_q_demand - finite_or_zero(state.physics.pqr[1]);
        let p_err = self.filt_p_demand - finite_or_zero(state.physics.pqr[0]);
        let r_err = self.filt_r_demand - finite_or_zero(state.physics.pqr[2]);
        let beta = finite_or_zero(state.physics.beta_rad);

        SurfaceCommands {
            elevator_rad: robust_clamp(
                gain * K_PITCH_RATE * q_err + trim,
                -ELEVATOR_LIMIT_RAD,
                ELEVATOR_LIMIT_RAD,
            ),
            // Aileron sign is inverted: in the aero model a positive aileron
            // deflection produces a negative roll moment (right wing up).
            aileron_rad: robust_clamp(
                -gain * K_ROLL_RATE * p_err,
                -AILERON_LIMIT_RAD,
                AILERON_LIMIT_RAD,
            ),
            rudder_rad: robust_clamp(
                // Sign corrected by TEAM C/ROLE 2 diagnosis: the C++ model
                // has CN_BETA > 0 (weathervane) and CN_RUDDER > 0, so
                // positive beta must demand POSITIVE rudder. The old
                // `- K_BETA * beta` reversed yaw stiffness and caused the
                // dutch-roll divergence. See
                // docs/development/ROLL_YAW_DIAGNOSIS.md.
                gain * (K_YAW_RATE * r_err + K_BETA * beta),
                -RUDDER_LIMIT_RAD,
                RUDDER_LIMIT_RAD,
            ),
        }
    }
}

// Aliases for callers that prefer a shorter or more explicit name.
/// Alias for [`FlyByWire`].
pub type Fbw = FlyByWire;
/// Alias for [`FlyByWire`].
pub type FbwSystem = FlyByWire;

impl Subsystem for FlyByWire {
    fn name(&self) -> &'static str { "fbw" }

    fn update(&mut self, state: &mut AircraftState, env: &Environment) -> Result<(), SimError> {
        let dt = env.dt;
        if !dt.is_finite() || dt <= 0.0 || dt > 0.1 {
            return Err(SimError::InvalidConfiguration(
                "fbw: env.dt must be in (0, 0.1]".to_string(),
            ));
        }

        self.law = Self::select_law(state);
        let bank_rad = bank_angle_rad(state.physics.quat);
        self.bank_angle_rad_value = bank_rad;

        // Smooth all externally-supplied inputs; setters may be called at any
        // time and a step change here would otherwise reach the integrator.
        self.filt_pitch = first_order(self.filt_pitch, self.pitch_input, INPUT_TAU_S, dt);
        self.filt_roll = first_order(self.filt_roll, self.roll_input, INPUT_TAU_S, dt);
        self.filt_rudder = first_order(self.filt_rudder, self.rudder_input, INPUT_TAU_S, dt);
        self.filt_trim = first_order(self.filt_trim, self.pitch_trim_input, TRIM_TAU_S, dt);

        self.rate_demands(state, dt, bank_rad);

        let target = self.surface_targets(state);
        self.elevator_rad = slew_limit(
            self.elevator_rad,
            first_order(self.elevator_rad, target.elevator_rad, SURFACE_TAU_S, dt),
            ELEVATOR_RATE_RAD_S,
            dt,
        );
        self.aileron_rad = slew_limit(
            self.aileron_rad,
            first_order(self.aileron_rad, target.aileron_rad, SURFACE_TAU_S, dt),
            AILERON_RATE_RAD_S,
            dt,
        );
        self.rudder_rad = slew_limit(
            self.rudder_rad,
            first_order(self.rudder_rad, target.rudder_rad, SURFACE_TAU_S, dt),
            RUDDER_RATE_RAD_S,
            dt,
        );

        // §4/§5 of INTERFACES.md authorises FBW to write exactly these three
        // physics input fields. No other state field is touched.
        state.physics.elevator_rad = self.elevator_rad;
        state.physics.aileron_rad = self.aileron_rad;
        state.physics.rudder_rad = self.rudder_rad;

        Ok(())
    }
}
