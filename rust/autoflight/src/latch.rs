//! FCU mode-latch contract (C2 integration adapter).
//!
//! # Why this module exists
//!
//! `CockpitControls::fcu` stores the FCU mode buttons as **level latches**: a
//! held button reads `true` on every fixed step. Calling a mode selector on
//! every step is therefore *not* the same as pressing the button once. If an
//! integrator forwards held `heading_mode` / `altitude_hold` latches directly to
//! `Autoflight::select_heading` / `select_alt_hold`, a captured `LOC` / `G/S`
//! mode is silently kicked out on the next step.
//!
//! This module makes the intended contract explicit and enforceable:
//!
//! 1. **Edge semantics only.** FCU mode buttons are applied on their *rising*
//!    edge by [`Autoflight::apply_fcu_latches`]; a held latch is a no-op.
//! 2. **Captured approach modes are sticky.** A rising HDG latch cannot
//!    replace a captured `LOC`, and a rising ALT latch cannot replace captured
//!    `G/S` or `FLARE`. The helper reports
//!    [`LatchOutcome::SuppressedByApproachCapture`] instead.
//! 3. **Leaving approach is deliberate.** [`Autoflight::release_approach`]
//!    releases a capture; only then may a subsequent FCU rising edge select
//!    HDG / ALT. This is a simulator rule (the real FCU has richer logic), and
//!    it is documented here and in `README.md`.
//! 4. **Defence in depth.** The raw selectors
//!    [`Autoflight::select_heading`] / [`Autoflight::select_alt_hold`] also
//!    refuse to override a captured approach axis and return `false`. Passing
//!    a level latch to them repeatedly can therefore never undo capture,
//!    even in an integrator that does not use this helper.
//!
//! No state outside `Autoflight` is required: the previous latch word is kept
//! in the subsystem itself, so the contract is deterministic and needs no
//! global or wall-clock state.

#![forbid(unsafe_code)]

use crate::Autoflight;

/// Level state of the FCU mode buttons for one step.
///
/// These are the exact booleans held by `cockpit::CockpitControls::fcu`. The
/// type is defined here (rather than importing `cockpit`) so `autoflight`
/// keeps its dependency on `sim-types` only; the principal maps the fields in
/// `forward_controls`.
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct FcuModeLatches {
    pub heading_mode: bool,
    pub altitude_hold: bool,
    pub nav_mode: bool,
    pub approach_armed: bool,
    pub loc_armed: bool,
}

/// Result of one [`Autoflight::apply_fcu_latches`] call (telemetry / tests).
///
/// `NoEdge` is the normal case while a pilot holds a button down. A suppressed
/// edge is *not* an error: it is the contract protecting a captured approach.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum LatchOutcome {
    /// No button changed state since the previous step.
    NoEdge,
    HeadingSelected,
    AltHoldSelected,
    NavArmed,
    ApproachArmed,
    ApproachCancelled,
    LocArmed,
    /// A rising HDG/ALT edge was ignored because the corresponding approach
    /// axis (LOC or G/S/FLARE) is captured. Call `release_approach()` first
    /// if the pilot deliberately wants to leave the approach.
    SuppressedByApproachCapture,
}

impl Autoflight {
    /// Forward the FCU mode-button **levels** for this step.
    ///
    /// Only rising edges are applied; falling `approach_armed` / `loc_armed`
    /// edges cancel an un-captured arm exactly as `cancel_approach()` does.
    /// Active captured modes are never released by this method.
    ///
    /// The call is idempotent and safe on every fixed step, including while
    /// the approach is captured: a held HDG/ALT latch produces `NoEdge`, and a
    /// newly raised HDG/ALT latch produces
    /// [`LatchOutcome::SuppressedByApproachCapture`] until
    /// [`Autoflight::release_approach`] is called.
    pub fn apply_fcu_latches(&mut self, now: FcuModeLatches) -> LatchOutcome {
        let prev = self.fcu_latches;
        self.fcu_latches = now;

        // HDG/ALT edges are applied first. Approach arming is applied last so
        // that a simultaneous HDG/ALT press cannot clear the fresh APPR arm
        // (`select_heading` clears the other lateral arm by design). Captures
        // still happen later, in `update_modes`.
        let mut outcome = LatchOutcome::NoEdge;
        if now.heading_mode && !prev.heading_mode {
            if self.select_heading() {
                outcome = LatchOutcome::HeadingSelected;
            } else {
                outcome = LatchOutcome::SuppressedByApproachCapture;
            }
        }
        if now.altitude_hold && !prev.altitude_hold {
            if self.select_alt_hold() {
                if outcome == LatchOutcome::NoEdge {
                    outcome = LatchOutcome::AltHoldSelected;
                }
            } else if outcome == LatchOutcome::NoEdge {
                outcome = LatchOutcome::SuppressedByApproachCapture;
            }
        }
        if now.approach_armed && !prev.approach_armed {
            self.select_approach();
            if outcome == LatchOutcome::NoEdge {
                outcome = LatchOutcome::ApproachArmed;
            }
        }
        if now.loc_armed && !prev.loc_armed {
            self.select_loc();
            if outcome == LatchOutcome::NoEdge {
                outcome = LatchOutcome::LocArmed;
            }
        }
        if now.nav_mode && !prev.nav_mode {
            self.select_nav();
            if outcome == LatchOutcome::NoEdge {
                outcome = LatchOutcome::NavArmed;
            }
        }
        if (!now.approach_armed && prev.approach_armed) || (!now.loc_armed && prev.loc_armed) {
            // `cancel_approach` only clears arms, never captured modes.
            self.cancel_approach();
            if outcome == LatchOutcome::NoEdge {
                outcome = LatchOutcome::ApproachCancelled;
            }
        }
        outcome
    }

    /// Last FCU latch word passed to [`Autoflight::apply_fcu_latches`].
    ///
    /// Read-only; useful for telemetry and for checking that the integrator
    /// really uses the contract path.
    pub fn fcu_latches(&self) -> FcuModeLatches {
        self.fcu_latches
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{LateralMode, VerticalMode, Waypoint};
    use sim_types::state::A320PhysicsState;
    use sim_types::units::{ft_to_m, kt_to_m_s, P0_PA, T0_K};
    use sim_types::{AircraftState, ElectricalState, Environment, Subsystem};

    const DT: f64 = 1.0 / 120.0;

    fn env() -> Environment {
        Environment {
            dt: DT,
            time_of_day_s: 0.0,
            sea_level_pressure_pa: P0_PA,
            sea_level_temperature_k: T0_K,
        }
    }

    /// Powered, airborne, on the surrogate 3 deg path 5 NM out, descending.
    fn approach_state() -> AircraftState {
        let mut s = AircraftState::default();
        s.physics = A320PhysicsState::parked();
        s.physics.on_ground = 0;
        s.physics.gear_position = 0.0;
        s.physics.quat = [1.0, 0.0, 0.0, 0.0];
        s.physics.position_ned = [0.0, 0.0, -ft_to_m(1592.0)];
        s.physics.velocity_ned = [kt_to_m_s(250.0), 0.0, ft_to_m(600.0) / 60.0];
        s.physics.eas_m_s = kt_to_m_s(250.0);
        s.physics.tas_m_s = kt_to_m_s(250.0);
        s.physics.throttle = [0.6, 0.6];
        s.physics.rho_kg_m3 = sim_types::units::RHO0_KG_M3;
        s.physics.temperature_k = T0_K;
        s.physics.pressure_pa = P0_PA;
        s.physics.speed_of_sound = 340.29;
        s.electrical = ElectricalState {
            battery_v: 28.0,
            ac_bus_1_v: 115.0,
            ac_bus_2_v: 115.0,
            dc_bus_1_v: 28.0,
            dc_bus_2_v: 28.0,
            gen_1_on: true,
            gen_2_on: true,
            ..Default::default()
        };
        s.nav.latitude_deg = -5.0 / 60.0;
        s.nav.longitude_deg = 0.0;
        s.nav.route_len = 1;
        s.nav.active_waypoint = *b"THR00001";
        s.nav.track_deg = 0.0;
        s.nav.heading_true_deg = 0.0;
        s.nav.ground_speed_kt = 250.0;
        s
    }

    fn armed_autoflight() -> Autoflight {
        let mut af = Autoflight::new();
        af.engage();
        af.set_selected_heading_deg(0.0).unwrap();
        af.set_selected_altitude_ft(1500.0).unwrap();
        af.set_route(&[Waypoint::new(*b"THR00001", 0.0, 0.0).unwrap()])
            .unwrap();
        af
    }

    #[test]
    fn held_hdg_alt_latches_cannot_override_captured_loc_gs() {
        let mut af = armed_autoflight();
        let mut s = approach_state();

        // APPR rises first; HDG/ALT latches are still off.
        let mut latches = FcuModeLatches {
            approach_armed: true,
            ..Default::default()
        };
        assert_eq!(af.apply_fcu_latches(latches), LatchOutcome::ApproachArmed);
        af.update(&mut s, &env()).unwrap();
        assert_eq!(af.active_lateral_mode(), LateralMode::Loc);
        assert_eq!(af.active_vertical_mode(), VerticalMode::Glide);

        // Cruise HDG/ALT latches are still physically on: raising them now,
        // then holding them for 240 steps, must not undo the capture.
        latches.heading_mode = true;
        latches.altitude_hold = true;
        assert_eq!(
            af.apply_fcu_latches(latches),
            LatchOutcome::SuppressedByApproachCapture
        );
        for _ in 0..240 {
            assert_eq!(af.apply_fcu_latches(latches), LatchOutcome::NoEdge);
            af.update(&mut s, &env()).unwrap();
            assert_eq!(af.active_lateral_mode(), LateralMode::Loc);
            assert_eq!(af.active_vertical_mode(), VerticalMode::Glide);
        }
        assert_eq!(af.fcu_latches(), latches);
    }

    #[test]
    fn raw_selectors_also_refuse_to_override_a_captured_approach_axis() {
        let mut af = armed_autoflight();
        let mut s = approach_state();
        af.apply_fcu_latches(FcuModeLatches {
            approach_armed: true,
            ..Default::default()
        });
        af.update(&mut s, &env()).unwrap();
        assert_eq!(af.active_lateral_mode(), LateralMode::Loc);
        assert_eq!(af.active_vertical_mode(), VerticalMode::Glide);

        assert!(!af.select_heading());
        assert!(!af.select_alt_hold());
        assert_eq!(af.active_lateral_mode(), LateralMode::Loc);
        assert_eq!(af.active_vertical_mode(), VerticalMode::Glide);
        // Other selectors are unaffected by the guard.
        af.select_vertical_speed();
        assert_eq!(af.active_vertical_mode(), VerticalMode::Vs);
    }

    #[test]
    fn release_allows_a_deliberate_hdg_alt_reselection() {
        let mut af = armed_autoflight();
        let mut s = approach_state();
        let latches = FcuModeLatches {
            approach_armed: true,
            ..Default::default()
        };
        af.apply_fcu_latches(latches);
        af.update(&mut s, &env()).unwrap();
        assert_eq!(af.active_lateral_mode(), LateralMode::Loc);

        // The pilot releases the approach and cycles the FCU buttons. A held
        // latch has no rising edge, so the mode change needs the false->true
        // transition after release.
        assert!(af.release_approach());
        assert_eq!(af.active_lateral_mode(), LateralMode::None);
        assert_eq!(af.active_vertical_mode(), VerticalMode::None);
        let cleared = FcuModeLatches::default();
        assert_eq!(
            af.apply_fcu_latches(cleared),
            LatchOutcome::ApproachCancelled
        );
        let reselected = FcuModeLatches {
            heading_mode: true,
            altitude_hold: true,
            ..Default::default()
        };
        assert_eq!(
            af.apply_fcu_latches(reselected),
            LatchOutcome::HeadingSelected
        );
        assert_eq!(af.active_lateral_mode(), LateralMode::Hdg);
        assert_eq!(af.active_vertical_mode(), VerticalMode::Alt);
    }

    #[test]
    fn edges_before_capture_are_applied_and_falling_edges_cancel_only_arms() {
        let mut af = Autoflight::new();
        af.engage();
        let latches = FcuModeLatches {
            heading_mode: true,
            altitude_hold: true,
            nav_mode: true,
            approach_armed: true,
            ..Default::default()
        };
        // Several buttons rise on the same step: the first (HDG) is reported;
        // the last lateral arm applied (NAV) wins, G/S still arms vertically.
        assert_eq!(af.apply_fcu_latches(latches), LatchOutcome::HeadingSelected);
        assert_eq!(af.active_lateral_mode(), LateralMode::Hdg);
        assert_eq!(af.armed_lateral_mode(), LateralMode::Nav);
        assert_eq!(af.armed_vertical_mode(), VerticalMode::Glide);
        assert_eq!(af.active_vertical_mode(), VerticalMode::Alt);

        let released = FcuModeLatches::default();
        assert_eq!(
            af.apply_fcu_latches(released),
            LatchOutcome::ApproachCancelled
        );
        // Falling APPR/LOC cancels their arms only; NAV arm is untouched.
        assert_eq!(af.armed_lateral_mode(), LateralMode::Nav);
        assert_eq!(af.armed_vertical_mode(), VerticalMode::None);
        // Active HDG/ALT are deliberately kept: a falling latch cannot drop
        // an already active mode.
        assert_eq!(af.active_vertical_mode(), VerticalMode::Alt);
    }

    #[test]
    fn latch_forwarding_is_bit_for_bit_deterministic() {
        fn run() -> Vec<(LatchOutcome, u8, u8, u8, u8)> {
            let mut af = armed_autoflight();
            let mut s = approach_state();
            let mut log = Vec::new();
            for i in 0..30 {
                let latches = FcuModeLatches {
                    approach_armed: i < 25,
                    heading_mode: i >= 5,
                    altitude_hold: i >= 10,
                    ..Default::default()
                };
                let outcome = af.apply_fcu_latches(latches);
                af.update(&mut s, &env()).unwrap();
                log.push((
                    outcome,
                    af.active_lateral_mode().code(),
                    af.active_vertical_mode().code(),
                    af.armed_lateral_mode().code(),
                    af.armed_vertical_mode().code(),
                ));
            }
            log
        }
        assert_eq!(run(), run());
    }
}
