//! Clickable cockpit interaction: deterministic dispatch, documented setters
//! and action-only sequences.
//!
//! This module owns three concerns:
//!
//! 1. [`dispatch`] — pointer/action input to `CockpitControls`, deterministically
//!    and with an append-only action log.
//! 2. [`setters`] — the total `CockpitAction` -> owner-setter map, including
//!    honest documentation of presentation-only controls and unfilled gaps.
//! 3. [`sequence`] — an action-only cold start and its coordinate-only
//!    equivalent, used by the tests to prove the cockpit can be started purely
//!    through documented interactions.
//!
//! **Fidelity:** this is an interaction/documentation layer, not aircraft
//! physics. It never writes `AircraftState`; the application's frozen
//! orchestrator remains the single control-to-state forwarding path. See
//! `README.md` in this directory for the full contract, approximations and
//! ownership statement.

#![forbid(unsafe_code)]

pub mod dispatch;
pub mod sequence;
pub mod setters;

#[cfg(test)]
mod tests;

// Re-exports are the intended public surface once the final integrator adds a
// crate-root `pub use`; until then they read as unused inside this crate.
#[allow(unused_imports)]
pub use dispatch::{Click, Interaction};
#[allow(unused_imports)]
pub use sequence::{
    click_for_switch, cold_start, cold_start_by_click, cold_start_clicks, COLD_START_ACTIONS,
    DIRECT_CONTROL_INPUTS,
};
#[allow(unused_imports)]
pub use setters::{
    forward_controls, is_wired, setter_for, setter_table_markdown, documented_gaps, BindingStatus,
    SetterCall, SetterDoc, SETTER_TABLE,
};
