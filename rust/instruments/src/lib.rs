//! # instruments
//!
//! Pure computation layer that turns an `AircraftState` snapshot into display
//! data for the A320 cockpit: PFD, ND, ECAM and a CLI ASCII PFD.
//!
//! Owned by AGENT 12. Contract: `docs/architecture/INTERFACES.md`.
//! This crate never mutates `AircraftState`, performs I/O or reads the clock.

#![forbid(unsafe_code)]

pub mod alerts;
pub mod ascii;
pub mod compute;
pub mod data;
pub mod fma;
pub mod subsystem;
pub mod views;

pub use ascii::{render_pfd_ascii, render_view_ascii};
pub use compute::compute_instruments;
pub use data::*;
pub use subsystem::Instruments;
pub use views::{ecam_view, nd_view, pfd_view, DisplayView, ViewGroup, ViewField};

#[cfg(test)]
mod tests;

/// Stable subsystem name used in telemetry and error messages.
pub fn module_name() -> &'static str {
    "instruments"
}
