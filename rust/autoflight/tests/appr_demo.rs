//! **EXPERIMENTAL APPR DEMO** — five-minute captured LOC/G-S test.
//!
//! This test exercises the documented APPR demo entry point
//! (`Autoflight::approach_summary`) and the existing capture surrogate for
//! 300 s of simulated time (36 000 fixed steps). It is a *mode/telemetry*
//! demonstrator, not a flight test and not a certified approach:
//!
//! - The **only** plant is a deterministic, test-only kinematic surrogate:
//!   ground speed is held constant, altitude follows the AP's pitch target
//!   through a first-order lag, and the `NavState` fields are kept consistent
//!   with that motion. No C++ integrator and no FBW surface writes are used.
//! - 100 kt and a 15 NM start are demo parameters chosen so the 3 deg surrogate
//!   path keeps the aircraft airborne for the whole five minutes. They are
//!   **not** A320 performance figures.
//! - Mode changes enter through `CockpitAction` -> `CockpitControls` ->
//!   `apply_fcu_latches`, and the FCU HDG/ALT latches stay held throughout to
//!   re-check the mode-latch contract over a long run.
//!
//! Per `PHASE4_INTERFACES.md` §3 this demonstrator is named as experimental in
//! its test name, these comments and the telemetry label
//! (`APPR_DEMO_LABEL`). No direct control law is changed or hidden.

use autoflight::{
    attitude_to_fbw_stick, ApproachSummary, Autoflight, FcuModeLatches, LatchOutcome, LateralMode,
    VerticalMode, Waypoint, APPR_DEMO_LABEL,
};
use cockpit::{Cockpit, CockpitAction, CockpitControls, FcuButton, FcuKnob};
use sim_types::state::A320PhysicsState;
use sim_types::units::{ft_to_m, kt_to_m_s, M_TO_FT, P0_PA, T0_K};
use sim_types::{AircraftState, ElectricalState, Environment, SimError, Subsystem};

const DT: f64 = 1.0 / 120.0;
const STEPS: usize = 36_000; // 300 s at 1/120 s
const RANGE_NM: f64 = 14.0; // just inside GS_MAX_RANGE_NM after haversine rounding
const SPEED_KT: f64 = 100.0;
/// Demo plant vertical-speed response time (s), documented approximation.
const VS_TAU_S: f64 = 2.0;

/// Powered, airborne, on the surrogate 3 deg path at `RANGE_NM`, descending.
fn on_path_state() -> AircraftState {
    let altitude_ft = RANGE_NM * 6076.115_5 * (3.0_f64.to_radians().tan());
    let mut s = AircraftState::default();
    s.physics = A320PhysicsState::parked();
    s.physics.on_ground = 0;
    s.physics.gear_position = 0.0;
    s.physics.quat = [1.0, 0.0, 0.0, 0.0];
    s.physics.position_ned = [0.0, 0.0, -ft_to_m(altitude_ft)];
    s.physics.velocity_ned = [0.0, kt_to_m_s(SPEED_KT), 600.0 / (M_TO_FT * 60.0)];
    s.physics.eas_m_s = kt_to_m_s(SPEED_KT);
    s.physics.tas_m_s = kt_to_m_s(SPEED_KT);
    s.physics.throttle = [0.7, 0.7];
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
    s.hydraulic.pressure_pa = [3.0e7; 3];
    s.nav.route_len = 1;
    s.nav.active_waypoint = *b"THR00001";
    s.nav.latitude_deg = 0.0;
    s.nav.longitude_deg = 0.0;
    s.nav.track_deg = 0.0;
    s.nav.heading_true_deg = 0.0;
    s.nav.ground_speed_kt = SPEED_KT;
    s
}

fn env() -> Environment {
    Environment {
        dt: DT,
        time_of_day_s: 0.0,
        sea_level_pressure_pa: P0_PA,
        sea_level_temperature_k: T0_K,
    }
}

/// Demo plant step: advance the co-moving surrogate geometry from the AP's
/// pitch target. Writes only the quantities a flight/setup would seed; it is
/// deliberately not the C++ integrator.
fn advance_demo_plant(
    state: &mut AircraftState,
    target_pitch_rad: f64,
    vs_fpm: &mut f64,
    north_m: &mut f64,
) {
    let ground_speed_m_s = kt_to_m_s(SPEED_KT);
    let target_vs_fpm = target_pitch_rad.tan() * ground_speed_m_s * M_TO_FT * 60.0;
    *vs_fpm += (target_vs_fpm - *vs_fpm) * (DT / VS_TAU_S);
    *north_m += ground_speed_m_s * DT;
    let altitude_ft = -state.physics.position_ned[2] * M_TO_FT + *vs_fpm * (DT / 60.0);

    state.physics.position_ned = [0.0, *north_m, -ft_to_m(altitude_ft)];
    state.physics.velocity_ned = [0.0, ground_speed_m_s, -(*vs_fpm / (M_TO_FT * 60.0))];
    state.physics.eas_m_s = ground_speed_m_s;
    state.physics.tas_m_s = ground_speed_m_s;

    // NavState is a surrogate of the real navigation subsystem: 1 deg latitude
    // ~ 60 NM, threshold fixed at RANGE_NM north of the start.
    state.nav.latitude_deg = (*north_m / 1852.0) / 60.0;
    state.nav.longitude_deg = 0.0;
    state.nav.track_deg = 0.0;
    state.nav.heading_true_deg = 0.0;
    state.nav.ground_speed_kt = SPEED_KT;
}

#[test]
fn experimental_appr_demo_holds_captured_loc_gs_for_five_minutes() -> Result<(), SimError> {
    let mut state = on_path_state();
    let mut af = Autoflight::new();
    af.engage();
    af.set_selected_heading_deg(0.0)?;
    af.set_selected_altitude_ft(4500.0)?;
    af.set_route(&[Waypoint::new(*b"THR00001", RANGE_NM / 60.0, 0.0).unwrap()])?;

    let env = env();
    af.update(&mut state, &env)?;

    let mut cockpit = Cockpit::new();
    let mut controls = CockpitControls::new();
    // All mode latches rise before the first demo step and stay held: HDG/ALT
    // must not break the capture, APPR must arm it.
    for action in [
        CockpitAction::FcuButton(FcuButton::Ap1),
        CockpitAction::FcuButton(FcuButton::FlightDirector),
        CockpitAction::FcuButton(FcuButton::Heading),
        CockpitAction::FcuButton(FcuButton::AltitudeHold),
        CockpitAction::FcuButton(FcuButton::Approach),
    ] {
        let before = state;
        let mut scratch = state;
        cockpit.apply_action(action, &mut scratch, &mut controls)?;
        assert_eq!(scratch, before, "cockpit action wrote AircraftState");
    }
    // FCU altitude knobs: 4500 ft selected via 100 ft increments (45 clicks).
    for _ in 0..45 {
        cockpit.apply_action(
            CockpitAction::FcuKnob(FcuKnob::Altitude, 1),
            &mut state,
            &mut controls,
        )?;
    }

    let mut vs_fpm = -600.0;
    let mut north_m = 0.0;
    let mut saw_capture = false;

    for step in 0..STEPS {
        let fcu = controls.fcu;
        af.request_ap(fcu.ap1_engaged || fcu.ap2_engaged);
        af.request_fd(fcu.flight_director_on);
        af.set_selected_heading_deg(fcu.selected_heading_deg)?;
        af.set_selected_altitude_ft(fcu.selected_altitude_ft)?;
        af.set_selected_speed_kt(fcu.selected_speed_kt)?;
        let outcome = af.apply_fcu_latches(FcuModeLatches {
            heading_mode: fcu.heading_mode,
            altitude_hold: fcu.altitude_hold,
            approach_armed: fcu.approach_armed,
            ..Default::default()
        });
        if step == 0 {
            // First step consumes the rising edges of all five buttons.
            assert_eq!(outcome, LatchOutcome::HeadingSelected);
        } else {
            assert!(
                matches!(outcome, LatchOutcome::NoEdge),
                "a held latch was re-applied at step {step}: {outcome:?}"
            );
        }

        af.update(&mut state, &env)?;
        let (target_roll, target_pitch, _throttle) = af.guidance(&state);

        // Read-only demo telemetry: one snapshot per step, no state writes.
        let before = state;
        let summary: ApproachSummary = af.approach_summary(&state);
        assert_eq!(state, before, "approach_summary wrote state at step {step}");
        assert_eq!(summary.label, APPR_DEMO_LABEL);
        assert!(summary.is_experimental_demo());
        assert!(summary.ap_engaged, "AP dropped at step {step}");
        assert_eq!(
            summary.active_lateral,
            LateralMode::Loc,
            "HDG won at step {step}"
        );
        assert!(
            matches!(
                summary.active_vertical,
                VerticalMode::Glide | VerticalMode::Flare
            ),
            "ALT won at step {step}: {:?}",
            summary.active_vertical
        );
        assert!(summary.captured(), "capture lost at step {step}");
        assert!(
            summary.surrogate.glide.is_geometric(),
            "route surrogate lost at {step}"
        );
        assert!(summary.target_roll_rad.is_finite() && summary.target_pitch_rad.is_finite());
        assert!((0.0..=1.0).contains(&summary.target_throttle));
        saw_capture = true;

        // The disclosed adapter is exercised as the integration boundary even
        // though this demo plant consumes the target attitude directly.
        let (pitch_stick, roll_stick) = attitude_to_fbw_stick(&state, target_roll, target_pitch);
        assert!(pitch_stick.abs() <= autoflight::AP_STICK_LIMIT);
        assert!(roll_stick.abs() <= autoflight::AP_STICK_LIMIT);

        advance_demo_plant(&mut state, target_pitch, &mut vs_fpm, &mut north_m);
        assert!(
            state.physics.altitude_m() > 0.0,
            "aircraft below datum at step {step}"
        );
        assert_eq!(
            state.physics.on_ground, 0,
            "aircraft landed during demo at {step}"
        );
    }

    assert!(saw_capture);
    assert_eq!(af.active_lateral_mode(), LateralMode::Loc);
    assert_eq!(af.active_vertical_mode(), VerticalMode::Glide);
    let summary = af.approach_summary(&state);
    assert_eq!(summary.fma_parts(), ("LOC", "G/S"));
    assert!((STEPS as f64 * DT - 300.0).abs() < 1e-9);
    // 100 kt for 300 s covers 8.33 NM of the 14 NM initial range.
    let final_range_nm = RANGE_NM - north_m / 1852.0;
    assert!(
        (final_range_nm - 5.67).abs() < 0.1,
        "final range {final_range_nm}"
    );
    assert!(
        state.physics.altitude_m() > ft_to_m(1000.0),
        "demo aircraft too low"
    );
    Ok(())
}
