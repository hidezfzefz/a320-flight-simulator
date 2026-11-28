//! # cockpit
//!
//! Interaction model and renderer-facing panel layout data for the A320
//! simulator (owned by AGENT 14). See `docs/architecture/INTERFACES.md`.
//!
//! **Scope:** this crate defines the action vocabulary, the raw pilot-input
//! channel ([`CockpitControls`]), normalised panel layout data ([`PANELS`])
//! and hit testing ([`hit_test`]). It contains **no 3D mesh assets and no
//! wgpu code**, and therefore does not provide a rendered 3D cockpit. A
//! rendering agent consumes this data. For the electronic screens it also
//! provides a dependency-free software rasteriser ([`raster`]) that maps the
//! PFD/ND/ECAM [`DisplayList`](pfd::display_list::DisplayList) values onto
//! opaque RGBA8 textures.
//!
//! [`apply_action`](Cockpit::apply_action) deliberately never writes
//! [`AircraftState`]. All effects flow through [`CockpitControls`], which the
//! application forwards to the owning subsystems; see `README.md` for the
//! precise control-channel contract.

#![forbid(unsafe_code)]

mod action;
mod controls;
mod layout;

// Interactive cockpit display renderers (TEAM B / ROLE 1). They consume the
// read-only instruments snapshot and never mutate AircraftState.
pub mod ecam;
pub mod nd;
pub mod pfd;
pub mod raster;

#[cfg(test)]
mod tests;

pub use action::{
    AirConditioning, CameraId, CockpitAction, EngineId, EngineStartMode, FcuButton, FcuKnob,
    FlapDetent, FuelPump, GearLeverPosition, HydraulicPump, LightId, LightState, McduKey,
};
pub use controls::{
    CockpitControls, CockpitFcuControls, CockpitMcduControls, CockpitSwitches, McduPage,
    FCU_ALTITUDE_MAX_FT, FCU_ALTITUDE_MIN_FT, FCU_ALTITUDE_STEP_FT, FCU_HEADING_MAX_DEG,
    FCU_HEADING_MIN_DEG, FCU_HEADING_STEP_DEG, FCU_SPEED_MAX_KT, FCU_SPEED_MIN_KT,
    FCU_SPEED_STEP_KT,
};
pub use layout::{
    hit_test, panel_by_id, switch, Panel, Switch, SwitchKind, ECAM_PANEL, FCU_PANEL, MCDU_PANEL,
    ND_PANEL, OVERHEAD_PANEL, PANELS, PEDESTAL_PANEL, PFD_PANEL,
};
/// Public cockpit interaction model (action -> setter documentation, click
/// dispatcher and launch flow mirror). Exposed per TEAM B / ROLE 2 request.
pub use layout::interaction;

use sim_types::{AircraftState, Environment, SimError, Subsystem};

/// The cockpit interaction subsystem. It owns no `AircraftState` fields; its
/// internal data is limited to deterministic telemetry about received input.
#[derive(Clone, Debug, Default)]
pub struct Cockpit {
    tick: u64,
    actions_applied: u64,
    last_action: Option<CockpitAction>,
}

impl Cockpit {
    pub fn new() -> Self {
        Self::default()
    }

    /// Applies one user action to the supplied control channel.
    ///
    /// `state` is accepted for interface symmetry and read-only context only:
    /// this method **never** writes any `AircraftState` field, because every
    /// summary field has a different owner (INTERFACES.md §5). All effects are
    /// recorded in `controls`, which the app forwards to the owning subsystem
    /// setters at the start of the next fixed step.
    ///
    /// Invalid payloads (NaN, infinities, out-of-range values) are sanitised
    /// by clamping; the `Result` is reserved for future validation and is
    /// currently always `Ok`.
    pub fn apply_action(
        &mut self,
        action: CockpitAction,
        _state: &mut AircraftState,
        controls: &mut CockpitControls,
    ) -> Result<(), SimError> {
        controls.apply(action);
        self.actions_applied = self.actions_applied.wrapping_add(1);
        self.last_action = Some(action);
        Ok(())
    }

    /// Convenience wrapper around the free [`hit_test`] function.
    pub fn hit_test(&self, panel: &str, x: f64, y: f64) -> Option<CockpitAction> {
        hit_test(panel, x, y)
    }

    /// Number of actions applied since construction (wrapping counter).
    pub fn actions_applied(&self) -> u64 {
        self.actions_applied
    }

    /// Most recently applied action, for telemetry/debug only.
    pub fn last_action(&self) -> Option<CockpitAction> {
        self.last_action
    }

    /// Number of deterministic `update` ticks observed.
    pub fn tick(&self) -> u64 {
        self.tick
    }
}

impl Subsystem for Cockpit {
    fn name(&self) -> &'static str {
        module_name()
    }

    /// The cockpit is an input source: at frame rate it only bookkeeps. It
    /// reads no wall clock, uses no randomness and never mutates the state.
    fn update(&mut self, _state: &mut AircraftState, _env: &Environment) -> Result<(), SimError> {
        self.tick = self.tick.wrapping_add(1);
        Ok(())
    }
}

/// Stable module name used by the application and telemetry.
pub fn module_name() -> &'static str {
    "cockpit"
}
