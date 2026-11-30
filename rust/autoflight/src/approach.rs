//! APPR / LOC / G-S capture surrogate built from `sim_types::NavState`.
//!
//! **No ILS state exists** in the frozen `AircraftState` contract
//! (`docs/architecture/INTERFACES.md` §5): there is no localizer deviation, no
//! glideslope deviation, no radio altimeter and no ILS frequency/ident. This
//! module therefore defines an *explicit, documented surrogate* solely for
//! arming/capture decisions:
//!
//! 1. **LOC course surrogate** — the FCU selected heading is the approach
//!    course. Alignment is measured against `NavState::track_deg` (ground
//!    track, when moving), else `NavState::heading_true_deg`, else the
//!    quaternion heading. It is NOT an ILS localizer signal.
//! 2. **G/S geometry surrogate** — the active waypoint of this module's tiny
//!    FMS route (selected by `NavState::active_waypoint` / `route_len`) stands
//!    in for the runway threshold. `NavState::latitude_deg` / `longitude_deg`
//!    give the range; `physics.ground_elevation_m` gives a surrogate threshold
//!    datum for AGL height. The geometric path angle `atan(height/range)` is
//!    compared with the documented 3° `GLIDE_PATH_DEG`. It is NOT an ILS
//!    glideslope signal and has no intercept geometry.
//! 3. **Fallback** — when no active waypoint exists (the current integrated
//!    app does not load a route into autoflight), G/S capture falls back to the
//!    older, weaker surrogate: descending toward the FCU selected altitude.
//!    This keeps the existing HDG/ALT AP behaviour unchanged.
//!
//! All thresholds below are simulator-specific engineering choices, not
//! certified A320 values. No value is tuned against flight-test data.

#![forbid(unsafe_code)]

use sim_types::units::RAD_TO_DEG;
use sim_types::AircraftState;

use crate::fms::{bearing_to_active, distance_nm, Waypoint};
use crate::guidance::{agl_ft, altitude_ft, heading_deg, wrap_deg, GLIDE_PATH_DEG};
use crate::{LateralMode, VerticalMode};

/// Course error at or below which LOC is considered captured (deg).
pub const LOC_CAPTURE_DEG: f64 = 15.0;
/// Altitude error at or below which the *fallback* G/S surrogate can capture (ft).
pub const GLIDE_CAPTURE_FT: f64 = 1500.0;
/// Path-angle error at or below which the geometric G/S surrogate can capture (deg).
pub const GS_CAPTURE_ANGLE_DEG: f64 = 2.0;
/// Closest range at which the geometric surrogate may capture (NM).
pub const GS_MIN_RANGE_NM: f64 = 0.5;
/// Furthest range at which the geometric surrogate may capture (NM).
pub const GS_MAX_RANGE_NM: f64 = 15.0;
/// Maximum bearing error to the surrogate threshold for G/S capture (deg).
pub const GS_MAX_BEARING_ERROR_DEG: f64 = 45.0;
/// Feet per nautical mile (used only to turn range into a path angle).
pub const FT_PER_NM: f64 = 6076.115_5;

/// Ground speed below which NavState track is treated as unreliable (kt).
pub(crate) const MIN_TRACK_KT: f64 = 30.0;

/// Which glideslope surrogate is available on this step.
#[derive(Copy, Clone, Debug, PartialEq)]
pub enum GlideSurrogate {
    /// Geometric 3° path to the active FMS waypoint (preferred).
    Geometric {
        /// Range to the surrogate threshold (NM), from `NavState` lat/lon.
        range_nm: f64,
        /// Bearing error to the surrogate threshold (deg), signed.
        bearing_error_deg: f64,
        /// Geometric path angle from AGL height and range (deg).
        path_angle_deg: f64,
        /// Path angle minus [`GLIDE_PATH_DEG`] (deg); positive = above path.
        error_deg: f64,
    },
    /// No route leg is active: compare with the FCU selected altitude (ft).
    FcuAltitude { alt_error_ft: f64 },
    /// Not enough finite data to make even the fallback comparison.
    Unavailable,
}

impl GlideSurrogate {
    /// True when this step has a usable geometric (route-based) surrogate.
    pub fn is_geometric(self) -> bool {
        matches!(self, Self::Geometric { .. })
    }
}

/// Complete, read-only snapshot of the surrogate used by the mode state machine.
#[derive(Copy, Clone, Debug, PartialEq)]
pub struct ApproachSurrogate {
    /// FCU selected heading used as the localizer course surrogate (deg).
    pub course_deg: f64,
    /// Course minus observed track/heading (deg), wrapped to (-180, 180].
    pub course_error_deg: f64,
    /// Which heading source produced `course_error_deg`, for telemetry.
    pub course_source: &'static str,
    /// Glideslope surrogate available on this step.
    pub glide: GlideSurrogate,
}

impl ApproachSurrogate {
    /// Deterministically evaluate the surrogate from state the AP is allowed
    /// to read (`nav`, `physics`, the module's route and FCU selections).
    pub fn evaluate(
        state: &AircraftState,
        route: &[Waypoint],
        course_deg: f64,
        selected_alt_ft: f64,
    ) -> Self {
        let (observed, course_source) = if state.nav.ground_speed_kt.is_finite()
            && state.nav.ground_speed_kt > MIN_TRACK_KT
            && state.nav.track_deg.is_finite()
        {
            (state.nav.track_deg, "nav.track_deg")
        } else if state.nav.heading_true_deg.is_finite() {
            (state.nav.heading_true_deg, "nav.heading_true_deg")
        } else {
            (heading_deg(&state.physics.quat).unwrap_or(course_deg), "physics.quat")
        };

        let course_error_deg = wrap_deg(course_deg - observed);

        let glide = match bearing_to_active(route, &state.nav) {
            Some((bearing, wp)) => {
                let range_nm = distance_nm(
                    state.nav.latitude_deg,
                    state.nav.longitude_deg,
                    wp.latitude_deg,
                    wp.longitude_deg,
                );
                let height_ft = agl_ft(state);
                if range_nm.is_finite()
                    && range_nm > 0.0
                    && height_ft.is_finite()
                    && bearing.is_finite()
                {
                    let path_angle_deg =
                        (height_ft / (range_nm * FT_PER_NM)).atan() * RAD_TO_DEG;
                    GlideSurrogate::Geometric {
                        range_nm,
                        bearing_error_deg: wrap_deg(bearing - course_deg),
                        path_angle_deg,
                        error_deg: path_angle_deg - GLIDE_PATH_DEG,
                    }
                } else {
                    Self::fcu_altitude_glide(state, selected_alt_ft)
                }
            }
            // No route leg active: the geometric surrogate is unavailable,
            // so use the documented FCU-altitude fallback.
            None => Self::fcu_altitude_glide(state, selected_alt_ft),
        };

        Self {
            course_deg,
            course_error_deg,
            course_source,
            glide,
        }
    }

    fn fcu_altitude_glide(state: &AircraftState, selected_alt_ft: f64) -> GlideSurrogate {
        let alt = altitude_ft(state);
        if alt.is_finite() && selected_alt_ft.is_finite() {
            GlideSurrogate::FcuAltitude {
                alt_error_ft: selected_alt_ft - alt,
            }
        } else {
            GlideSurrogate::Unavailable
        }
    }

    /// Whether the LOC surrogate is aligned enough to capture.
    pub fn loc_capturable(&self) -> bool {
        self.course_error_deg.is_finite()
            && self.course_error_deg.abs() <= LOC_CAPTURE_DEG
    }

    /// Whether the G/S surrogate is established enough to capture.
    ///
    /// A descent is always required. The geometric path additionally needs a
    /// plausible range/bearing and a path angle near the nominal 3°; the
    /// fallback only needs proximity to the FCU selected altitude.
    pub fn glide_capturable(&self, vs_fpm: f64) -> bool {
        if !vs_fpm.is_finite() || vs_fpm >= 0.0 {
            return false;
        }
        match self.glide {
            GlideSurrogate::Geometric {
                range_nm,
                bearing_error_deg,
                path_angle_deg,
                ..
            } => {
                range_nm.is_finite()
                    && (GS_MIN_RANGE_NM..=GS_MAX_RANGE_NM).contains(&range_nm)
                    && bearing_error_deg.abs() <= GS_MAX_BEARING_ERROR_DEG
                    && (path_angle_deg - GLIDE_PATH_DEG).abs() <= GS_CAPTURE_ANGLE_DEG
            }
            GlideSurrogate::FcuAltitude { alt_error_ft } => {
                alt_error_ft.is_finite() && alt_error_ft.abs() <= GLIDE_CAPTURE_FT
            }
            GlideSurrogate::Unavailable => false,
        }
    }
}

/// Read-only telemetry for the **experimental APPR demo** path.
///
/// This is a snapshot for displays, CLI output and closed-loop tests. It
/// contains no commands and never mutates the subsystem or `AircraftState`.
/// `label` must be shown wherever the data is displayed so the surrogate is
/// never mistaken for a certified ILS approach (PHASE4_INTERFACES.md §3).
///
/// Obtain it with [`crate::Autoflight::approach_summary`]. Numeric fields carry
/// units in their names (`_deg`, `_ft`, `_fpm`, `_kt`, `_rad`) per
/// `INTERFACES.md` §7.
#[derive(Copy, Clone, Debug, PartialEq)]
pub struct ApproachSummary {
    /// Mandatory display tag: this is a surrogate demo, not an ILS approach.
    pub label: &'static str,
    pub ap_engaged: bool,
    pub active_lateral: LateralMode,
    pub active_vertical: VerticalMode,
    pub armed_lateral: LateralMode,
    pub armed_vertical: VerticalMode,
    /// `LOC` is the active lateral mode (captured, not merely armed).
    pub loc_captured: bool,
    /// `G/S` or `FLARE` is the active vertical mode (captured).
    pub gs_captured: bool,
    /// Whether the surrogate would capture LOC on this step.
    pub loc_capturable: bool,
    /// Whether the surrogate would capture G/S on this step.
    pub glide_capturable: bool,
    /// The exact surrogate inputs used by the mode state machine this step.
    pub surrogate: ApproachSurrogate,
    pub altitude_ft: f64,
    pub agl_ft: f64,
    pub vertical_speed_fpm: f64,
    pub ground_speed_kt: f64,
    /// Last computed AP targets, in radians / throttle fraction.
    pub target_roll_rad: f64,
    pub target_pitch_rad: f64,
    pub target_throttle: f64,
    /// Number of waypoints in the module's lightweight route.
    pub route_legs: usize,
}

impl ApproachSummary {
    /// True while both approach axes are captured.
    pub fn captured(&self) -> bool {
        self.loc_captured && self.gs_captured
    }

    /// FMA components `(lateral, vertical)` for display.
    pub fn fma_parts(&self) -> (&'static str, &'static str) {
        (self.active_lateral.fma(), self.active_vertical.fma())
    }

    /// True for every snapshot produced by this crate (documentation aid).
    pub const fn is_experimental_demo(&self) -> bool {
        true
    }
}

/// Display tag shared by every [`ApproachSummary`].
pub const APPR_DEMO_LABEL: &str = "EXPERIMENTAL APPR DEMO (surrogate; no ILS/RA)";

#[cfg(test)]
mod tests {
    use super::*;
    use crate::guidance::M_S_TO_FPM;
    use sim_types::state::A320PhysicsState;
    use sim_types::units::ft_to_m;

    fn state_at(height_ft: f64, range_nm: f64, vs_fpm: f64) -> AircraftState {
        let mut s = AircraftState::default();
        s.physics = A320PhysicsState::parked();
        s.physics.on_ground = 0;
        s.physics.quat[0] = 1.0;
        // South of the origin on a northbound approach: 1 deg lat ~ 60 NM.
        s.nav.latitude_deg = -range_nm / 60.0;
        s.nav.longitude_deg = 0.0;
        s.nav.track_deg = 0.0;
        s.nav.heading_true_deg = 0.0;
        s.nav.ground_speed_kt = 140.0;
        s.nav.route_len = 1;
        s.nav.active_waypoint = *b"THR00001";
        s.physics.position_ned[2] = -ft_to_m(height_ft);
        s.physics.velocity_ned[2] = -(vs_fpm / M_S_TO_FPM);
        s
    }

    fn route() -> [Waypoint; 1] {
        [Waypoint::new(*b"THR00001", 0.0, 0.0).unwrap()]
    }

    #[test]
    fn geometric_surrogate_uses_nav_range_and_agl_height() {
        // 3 deg path at 5 NM: 5 * 6076 * tan(3 deg) ~ 1592 ft AGL.
        let height_ft = 5.0 * FT_PER_NM * GLIDE_PATH_DEG.to_radians().tan();
        let s = state_at(height_ft, 5.0, -600.0);
        let g = ApproachSurrogate::evaluate(&s, &route(), 0.0, s.autoflight.selected_altitude_ft);
        let GlideSurrogate::Geometric {
            range_nm,
            path_angle_deg,
            error_deg,
            ..
        } = g.glide
        else {
            panic!("expected geometric surrogate");
        };
        assert!((range_nm - 5.0).abs() < 0.05, "{range_nm}");
        assert!((path_angle_deg - GLIDE_PATH_DEG).abs() < 0.1, "{path_angle_deg}");
        assert!(error_deg.abs() < 0.1);
        assert!(g.loc_capturable());
        assert!(g.glide_capturable(-600.0));
        // Climbing never captures G/S, even on a perfect path.
        assert!(!g.glide_capturable(600.0));
    }

    #[test]
    fn far_from_the_nominal_path_the_geometric_surrogate_does_not_capture() {
        let s = state_at(3000.0, 5.0, -600.0); // ~10 deg path, not 3 deg
        let g = ApproachSurrogate::evaluate(&s, &route(), 0.0, s.autoflight.selected_altitude_ft);
        assert!(g.glide.is_geometric());
        assert!(!g.glide_capturable(-600.0));

        // Heading south away from a threshold to the north: the course
        // surrogate points away from the waypoint, so G/S must not capture.
        let behind = state_at(1592.0, 5.0, -600.0);
        let g = ApproachSurrogate::evaluate(&behind, &route(), 180.0, 0.0);
        let GlideSurrogate::Geometric { bearing_error_deg, .. } = g.glide else {
            panic!("expected geometric surrogate");
        };
        assert!((bearing_error_deg.abs() - 180.0).abs() < 1e-6, "{bearing_error_deg}");
        assert!(!g.glide_capturable(-600.0));
    }

    #[test]
    fn approach_summary_is_a_read_only_experimental_capture_telemetry_snapshot() {
        use crate::Autoflight;
        use sim_types::{ElectricalState, Environment, Subsystem};

        let mut af = Autoflight::new();
        af.engage();
        af.set_selected_heading_deg(0.0).unwrap();
        af.set_selected_altitude_ft(1500.0).unwrap();
        af.set_route(&route()).unwrap();
        af.select_approach();

        let mut s = state_at(1592.0, 5.0, -600.0);
        // `state_at` uses the opposite NED-z sign convention; make this a
        // descent so the G/S surrogate captures in `update`.
        s.physics.velocity_ned[2] = 600.0 / (sim_types::units::M_TO_FT * 60.0);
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
        let env = Environment {
            dt: 1.0 / 120.0,
            time_of_day_s: 0.0,
            sea_level_pressure_pa: sim_types::units::P0_PA,
            sea_level_temperature_k: sim_types::units::T0_K,
        };
        af.update(&mut s, &env).unwrap();

        let before = s;
        let sum = af.approach_summary(&s);
        assert_eq!(s, before, "approach_summary wrote AircraftState");
        assert_eq!(sum.label, APPR_DEMO_LABEL);
        assert!(sum.is_experimental_demo());
        assert!(sum.ap_engaged);
        assert!(sum.captured());
        assert_eq!(sum.fma_parts(), ("LOC", "G/S"));
        assert!(sum.loc_capturable && sum.glide_capturable);
        assert!(sum.surrogate.glide.is_geometric());
        assert_eq!(sum.route_legs, 1);
        assert!(
            (sum.altitude_ft - 1592.0).abs() < 1.0,
            "{}",
            sum.altitude_ft
        );
        assert!((sum.agl_ft - 1592.0).abs() < 1.0, "{}", sum.agl_ft);
        assert!((sum.vertical_speed_fpm + 600.0).abs() < 1e-6);
        assert!(sum.target_roll_rad.is_finite() && sum.target_pitch_rad.is_finite());
        assert!((0.0..=1.0).contains(&sum.target_throttle));
    }

    #[test]
    fn approach_summary_without_a_route_reports_the_fallback_surrogate() {
        use crate::Autoflight;
        use sim_types::{ElectricalState, Environment, Subsystem};

        let mut af = Autoflight::new();
        af.engage();
        af.set_selected_altitude_ft(1500.0).unwrap();
        let mut s = state_at(1200.0, 5.0, -600.0);
        s.nav.route_len = 0;
        s.electrical = ElectricalState {
            battery_v: 28.0,
            ac_bus_1_v: 115.0,
            ..Default::default()
        };
        let env = Environment {
            dt: 1.0 / 120.0,
            time_of_day_s: 0.0,
            sea_level_pressure_pa: sim_types::units::P0_PA,
            sea_level_temperature_k: sim_types::units::T0_K,
        };
        af.update(&mut s, &env).unwrap();
        let sum = af.approach_summary(&s);
        assert!(matches!(
            sum.surrogate.glide,
            GlideSurrogate::FcuAltitude { .. }
        ));
        assert_eq!(sum.route_legs, 0);
        assert!(!sum.captured());
        assert!(sum.glide_capturable);
    }

    #[test]
    fn missing_route_falls_back_to_fcu_altitude_surrogate() {
        let mut s = state_at(1200.0, 5.0, -600.0);
        s.nav.route_len = 0;
        s.autoflight.selected_altitude_ft = 1000.0;
        let g = ApproachSurrogate::evaluate(&s, &route(), 0.0, s.autoflight.selected_altitude_ft);
        let GlideSurrogate::FcuAltitude { alt_error_ft } = g.glide else {
            panic!("expected FCU-altitude fallback");
        };
        assert!((alt_error_ft + 200.0).abs() < 1e-6, "{alt_error_ft}");
        assert!(g.glide_capturable(-600.0));
    }
}
