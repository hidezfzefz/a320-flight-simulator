//! # sim-types
//!
//! Canonical shared types for the A320 simulator. This crate is owned by the
//! principal architect and is the contract every subsystem crate builds on.
//! It is dependency-free (`std` only) so it always compiles.
//!
//! Design rules:
//! - SI units internally. Explicit conversion helpers at the boundary.
//! - `A320PhysicsState` is a byte-for-byte mirror of the C `A320PhysicsState`
//!   in `cpp/include/a320_ffi.h`. Do NOT reorder or change field types.
//! - No global mutable state. All state is passed explicitly.

#![forbid(unsafe_code)]

pub mod units;
pub mod state;
pub mod traits;

pub use state::{
    AircraftState, ApState, ElectricalState, EngineSummary, Environment, FuelSummary,
    GearSummary, HydraulicSummary, NavState, WeatherState,
};
pub use traits::{SimError, Subsystem};
