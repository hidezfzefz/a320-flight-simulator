//! Airbus-style fly-by-wire command path (AGENT 07).
//!
//! This crate converts sidestick, rudder-pedal and pitch-trim commands into
//! effective elevator, aileron and rudder deflections. It implements three
//! control laws (Normal / Alternate / Direct) selected from electrical bus
//! power and hydraulic pressure availability, with approximate load-factor,
//! angle-of-attack and bank-angle protections in the augmented laws.
//!
//! **Fidelity note:** this is a functional, deterministic approximation of
//! Airbus control-law behaviour. No proprietary Airbus control-law data was
//! available. See `README.md` for the full list of approximations.
//!
//! Contract: `docs/architecture/INTERFACES.md`.

#![forbid(unsafe_code)]

mod fbw;
mod law;
mod limits;

pub use fbw::{Fbw, FbwSystem, FlyByWire};
pub use law::{ControlLaw, DemandedRates, ProtectionFlags, SurfaceCommands};

/// Stable telemetry name for this subsystem.
pub fn module_name() -> &'static str { "fbw" }
