//! Public, read-only descriptions of the fly-by-wire operating mode.
//!
//! These types are returned by the accessors on [`crate::FlyByWire`] so that
//! instruments and telemetry can display the current law and which
//! protections are active without being able to mutate the command path.

/// Control law currently selected by the availability logic.
///
/// The ordering in the enum follows the normal -> alternate -> direct
/// degradation sequence; it is also used as a coarse severity indicator by
/// telemetry.
#[derive(Copy, Clone, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum ControlLaw {
    /// Full rate-demand path with load-factor, angle-of-attack and bank-angle
    /// protections. Approximate model, see crate README.
    Normal,
    /// Rate-demand path with reduced protections (load factor only) and
    /// reduced roll/pitch authority.
    Alternate,
    /// Surface deflection directly proportional to sidestick/pedal input, with
    /// no rate demands or envelope protections.
    Direct,
}

impl ControlLaw {
    /// Stable short name suitable for a telemetry field or an ECAM line.
    pub fn as_str(&self) -> &'static str {
        match self {
            ControlLaw::Normal => "NORMAL",
            ControlLaw::Alternate => "ALTERNATE",
            ControlLaw::Direct => "DIRECT",
        }
    }
}

impl std::fmt::Display for ControlLaw {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(self.as_str())
    }
}

/// Which envelope protections are active during the current step.
///
/// A flag means "the protection is participating in the command path", not
/// necessarily "the aircraft is outside the envelope": a protection begins to
/// fade in slightly before its hard limit so that the response is continuous.
#[derive(Copy, Clone, Debug, Default, PartialEq)]
pub struct ProtectionFlags {
    /// Normal and Alternate law: positive/negative load factor limiting.
    pub load_factor: bool,
    /// Normal law only: high angle-of-attack limiting of nose-up demand.
    pub angle_of_attack: bool,
    /// Normal law only: bank-angle limiting of further bank increase.
    pub bank_angle: bool,
}

/// Rate demands produced by the selected law, before surface conversion.
///
/// Units are radians per second in the aircraft body axes (p, q, r). In
/// [`ControlLaw::Direct`] there is no rate-demand inner loop, so all three
/// values are zero; the surfaces are commanded directly from the inputs.
#[derive(Copy, Clone, Debug, Default, PartialEq)]
pub struct DemandedRates {
    pub pitch_rate_rad_s: f64,
    pub roll_rate_rad_s: f64,
    pub yaw_rate_rad_s: f64,
}

/// Effective surface deflection commands produced by the FBW path.
///
/// These mirror the values written into `AircraftState::physics` and are
/// exposed so a caller can inspect the command path before autoflight
/// overrides it. Units are radians.
#[derive(Copy, Clone, Debug, Default, PartialEq)]
pub struct SurfaceCommands {
    pub elevator_rad: f64,
    pub aileron_rad: f64,
    pub rudder_rad: f64,
}
