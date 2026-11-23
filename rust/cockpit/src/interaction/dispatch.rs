//! Deterministic pointer/action dispatcher for clickable cockpit controls.
//!
//! A UI or renderer calls [`Interaction::click`] with a panel id and a
//! normalised `(x, y)` point. The hit test is deterministic (no clock, no
//! randomness, no hidden state) and the resulting action is applied through
//! `Cockpit::apply_action`, so every click changes `CockpitControls` and is
//! recorded in an append-only action log.
//!
//! [`Interaction::press`] is the equivalent entry point for keyboard or scripted
//! input: it applies an action without a pointer position. Both paths end in
//! the same `CockpitControls` channel, which the application forwards to the
//! owning subsystem setters at the start of the next fixed step.

#![forbid(unsafe_code)]

use crate::action::CockpitAction;
use crate::controls::CockpitControls;
use crate::{hit_test, Cockpit};
use sim_types::SimError;

/// A single pointer event on a named panel, in normalised panel coordinates.
#[derive(Copy, Clone, Debug, PartialEq)]
pub struct Click {
    pub panel: &'static str,
    pub x: f64,
    pub y: f64,
}

impl Click {
    pub const fn new(panel: &'static str, x: f64, y: f64) -> Self {
        Self { panel, x, y }
    }

    /// Resolve this click to an action using the deterministic layout table.
    pub fn action(self) -> Option<CockpitAction> {
        hit_test(self.panel, self.x, self.y)
    }
}

/// Owns the cockpit interaction model and the control channel it writes.
#[derive(Clone, Debug)]
pub struct Interaction {
    cockpit: Cockpit,
    controls: CockpitControls,
    log: Vec<CockpitAction>,
}

impl Default for Interaction {
    fn default() -> Self {
        Self::new()
    }
}

impl Interaction {
    pub fn new() -> Self {
        Self {
            cockpit: Cockpit::new(),
            controls: CockpitControls::new(),
            log: Vec::new(),
        }
    }

    /// Click a panel at normalised coordinates. Returns `true` when a hotspot
    /// was hit and the action was applied, `false` when the click landed in
    /// empty space or on an unknown panel. Invalid (non-finite/out-of-range)
    /// coordinates are a miss, never a panic.
    pub fn click(&mut self, panel: &str, x: f64, y: f64) -> Result<bool, SimError> {
        let Some(action) = hit_test(panel, x, y) else {
            return Ok(false);
        };
        self.press(action)?;
        Ok(true)
    }

    /// Apply one action directly (keyboard, scripted sequence or test driver).
    pub fn press(&mut self, action: CockpitAction) -> Result<(), SimError> {
        // A scratch state is unnecessary: `apply_action` never writes state.
        let mut unused = sim_types::AircraftState::default();
        self.cockpit
            .apply_action(action, &mut unused, &mut self.controls)?;
        self.log.push(action);
        Ok(())
    }

    /// Apply a sequence of actions in order.
    pub fn press_all(&mut self, actions: &[CockpitAction]) -> Result<(), SimError> {
        for &action in actions {
            self.press(action)?;
        }
        Ok(())
    }

    /// Apply a sequence of pointer clicks in order. Returns the number that hit
    /// a hotspot; misses are skipped (a renderer click in dead space is a
    /// no-op, not an error).
    pub fn click_all(&mut self, clicks: &[Click]) -> Result<usize, SimError> {
        let mut hits = 0;
        for click in clicks {
            if self.click(click.panel, click.x, click.y)? {
                hits += 1;
            }
        }
        Ok(hits)
    }

    pub fn controls(&self) -> &CockpitControls {
        &self.controls
    }

    pub fn cockpit(&self) -> &Cockpit {
        &self.cockpit
    }

    /// Every applied action in order. Deterministic and bounded only by the
    /// number of calls a client makes.
    pub fn log(&self) -> &[CockpitAction] {
        &self.log
    }
}
