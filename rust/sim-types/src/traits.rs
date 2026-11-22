//! Common subsystem trait and error type.

use crate::state::{AircraftState, Environment};

/// Errors reported by subsystems. Never silently swallowed by the engine.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum SimError {
    InvalidConfiguration(String),
    DependencyUnavailable(&'static str),
    NumericalFailure(String),
    NotImplemented(&'static str),
    Io(String),
}

impl std::fmt::Display for SimError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            SimError::InvalidConfiguration(s) => write!(f, "invalid configuration: {}", s),
            SimError::DependencyUnavailable(s) => write!(f, "dependency unavailable: {}", s),
            SimError::NumericalFailure(s) => write!(f, "numerical failure: {}", s),
            SimError::NotImplemented(s) => write!(f, "not implemented: {}", s),
            SimError::Io(s) => write!(f, "I/O error: {}", s),
        }
    }
}

impl std::error::Error for SimError {}

/// Every Rust subsystem implements this. The engine calls `update` once per
/// fixed physics step in a deterministic order (see INTERFACES.md).
pub trait Subsystem {
    /// Stable name used in telemetry and error messages.
    fn name(&self) -> &'static str;
    /// Advance the subsystem by `env.dt` seconds.
    fn update(&mut self, state: &mut AircraftState, env: &Environment) -> Result<(), SimError>;
}
