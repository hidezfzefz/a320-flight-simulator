//! The `navigation` subsystem. Writes only `AircraftState::nav` and reads
//! `physics.position_ned`, `physics.velocity_ned` and `physics.quat`.

use sim_types::units::{M_S_TO_KT, RAD_TO_DEG};
use sim_types::{AircraftState, Environment, SimError, Subsystem};

use crate::data::{ident_to_nav_bytes, NavigationDatabase, Waypoint};
use crate::geo::cross_track_error_m;
use crate::local::LocalFrame;
use crate::route::Route;

/// Navigation subsystem: local geodetic position, true heading/track, ground
/// speed and route state.
#[derive(Clone, Debug)]
pub struct Navigation {
    origin: LocalFrame,
    route: Route,
    database: NavigationDatabase,
    last_track_deg: f64,
}

impl Navigation {
    /// Default origin is (0°N, 0°E, 0 m); call [`Navigation::set_origin`]
    /// with the actual runway threshold before running a scenario.
    pub fn new() -> Self {
        Self {
            origin: LocalFrame::from_origin(0.0, 0.0, 0.0)
                .expect("the WGS84 equator/prime-meridian origin is valid"),
            route: Route::new(),
            database: NavigationDatabase::default(),
            last_track_deg: 0.0,
        }
    }

    /// Construct with a specific geodetic reference origin.
    pub fn with_origin(
        latitude_deg: f64,
        longitude_deg: f64,
        altitude_m: f64,
    ) -> Result<Self, SimError> {
        let mut nav = Self::new();
        nav.set_origin(latitude_deg, longitude_deg, altitude_m)?;
        Ok(nav)
    }

    /// Set the NED reference origin, normally a runway threshold.
    /// Existing NED positions are reinterpreted relative to the new origin
    /// on the next [`Subsystem::update`].
    pub fn set_origin(
        &mut self,
        latitude_deg: f64,
        longitude_deg: f64,
        altitude_m: f64,
    ) -> Result<(), SimError> {
        self.origin = LocalFrame::from_origin(latitude_deg, longitude_deg, altitude_m)?;
        Ok(())
    }

    pub fn origin(&self) -> &LocalFrame {
        &self.origin
    }

    /// Replace the active route and activate its first leg.
    pub fn set_route(&mut self, waypoints: &[Waypoint]) -> Result<(), SimError> {
        self.route.set_waypoints(waypoints)
    }

    pub fn route(&self) -> &Route {
        &self.route
    }
    pub fn route_mut(&mut self) -> &mut Route {
        &mut self.route
    }

    /// Advance to the next leg; returns `true` when the active leg changed.
    pub fn activate_next(&mut self) -> bool {
        self.route.activate_next()
    }

    pub fn database(&self) -> &NavigationDatabase {
        &self.database
    }
    pub fn database_mut(&mut self) -> &mut NavigationDatabase {
        &mut self.database
    }

    pub fn load_database_from_file(
        &mut self,
        path: impl AsRef<std::path::Path>,
    ) -> Result<(), SimError> {
        self.database = NavigationDatabase::from_file(path)?;
        Ok(())
    }

    /// Load the bundled demonstration-only sample dataset (no runtime file).
    pub fn load_sample_database(&mut self) -> Result<(), SimError> {
        self.database = NavigationDatabase::sample()?;
        Ok(())
    }

    pub fn active_waypoint(&self) -> Option<&Waypoint> {
        self.route.active_waypoint()
    }

    /// Signed cross-track error of the current physics NED position relative
    /// to the active leg. For the first leg the leg start is the reference
    /// origin. Positive = right of the leg (aviation convention).
    pub fn cross_track_error_m(&self, latitude_deg: f64, longitude_deg: f64) -> Option<f64> {
        let active = self.route.active_waypoint()?;
        let (from_lat, from_lon) = match self.route.previous_waypoint() {
            Some(wp) => (wp.latitude_deg, wp.longitude_deg),
            None => (
                self.origin.origin().latitude_deg,
                self.origin.origin().longitude_deg,
            ),
        };
        Some(cross_track_error_m(
            from_lat,
            from_lon,
            active.latitude_deg,
            active.longitude_deg,
            latitude_deg,
            longitude_deg,
        ))
    }

    /// Geodetic position `(lat_deg, lon_deg, height_m)` implied by the
    /// physics NED position in `state` and the current origin.
    pub fn geodetic_position(&self, state: &AircraftState) -> (f64, f64, f64) {
        let p = &state.physics.position_ned;
        self.origin.to_geodetic(p[0], p[1], p[2])
    }

    /// True heading (degrees) from a body-to-NED quaternion `[w, x, y, z]`.
    ///
    /// Convention: the quaternion rotates a body vector into the NED frame,
    /// matching `A320PhysicsState::quat` (identity = nose pointing north).
    /// Heading is `atan2(east_component, north_component)` of the rotated
    /// body forward axis `[1, 0, 0]`. Returns `None` for a zero-length
    /// quaternion or when the nose is within ~1° of vertical (heading is
    /// then ill-defined).
    pub fn heading_true_deg_from_quaternion(q: &[f64; 4]) -> Option<f64> {
        let norm = (q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]).sqrt();
        if !norm.is_finite() || norm < 1e-12 {
            return None;
        }
        let (w, x, y, z) = (q[0] / norm, q[1] / norm, q[2] / norm, q[3] / norm);
        let north = 1.0 - 2.0 * (y * y + z * z);
        let east = 2.0 * (x * y + w * z);
        if north * north + east * east < 1e-8 {
            return None;
        }
        // Wrap AFTER converting to degrees; wrapping radians with 360.0
        // produced absurd values for negative headings (diagnosed by
        // TEAM C/ROLE 2, docs/development/ROLL_YAW_DIAGNOSIS.md).
        Some((east.atan2(north) * RAD_TO_DEG).rem_euclid(360.0))
    }
}

impl Default for Navigation {
    fn default() -> Self {
        Self::new()
    }
}

impl Subsystem for Navigation {
    fn name(&self) -> &'static str {
        "navigation"
    }

    fn update(&mut self, state: &mut AircraftState, _env: &Environment) -> Result<(), SimError> {
        let p = &state.physics.position_ned;
        if !p.iter().all(|v| v.is_finite()) {
            return Err(SimError::NumericalFailure(
                "navigation: non-finite physics position_ned".to_string(),
            ));
        }
        let v = &state.physics.velocity_ned;
        if !v.iter().all(|value| value.is_finite()) {
            return Err(SimError::NumericalFailure(
                "navigation: non-finite physics velocity_ned".to_string(),
            ));
        }

        let (latitude_deg, longitude_deg, _height_m) = self.origin.to_geodetic(p[0], p[1], p[2]);
        if !latitude_deg.is_finite() || !longitude_deg.is_finite() {
            return Err(SimError::NumericalFailure(
                "navigation: geodetic conversion failed".to_string(),
            ));
        }

        // Ground speed and track from the NED ground velocity (wind already
        // included by the flight dynamics; no wind correction applied here).
        let horizontal_speed_m_s = (v[0] * v[0] + v[1] * v[1]).sqrt();
        let track_deg = if horizontal_speed_m_s > 1e-3 {
            v[1].atan2(v[0]).rem_euclid(360.0) * RAD_TO_DEG
        } else {
            // Stationary: hold the last valid track instead of jittering.
            self.last_track_deg
        };
        self.last_track_deg = track_deg;
        let heading_true_deg =
            Self::heading_true_deg_from_quaternion(&state.physics.quat).unwrap_or(track_deg);

        // Arrival detection uses the just-computed geodetic position.
        self.route.update_arrival(latitude_deg, longitude_deg);

        let nav = &mut state.nav; // the only field this subsystem owns
        nav.latitude_deg = latitude_deg;
        nav.longitude_deg = longitude_deg;
        nav.heading_true_deg = heading_true_deg;
        nav.track_deg = track_deg;
        nav.ground_speed_kt = horizontal_speed_m_s * M_S_TO_KT;
        nav.active_waypoint = self
            .route
            .active_waypoint()
            .map(|wp| ident_to_nav_bytes(&wp.ident))
            .unwrap_or([0u8; 8]);
        nav.route_len = self.route.len();
        Ok(())
    }
}
