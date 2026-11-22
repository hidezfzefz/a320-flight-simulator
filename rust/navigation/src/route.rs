//! Deterministic route management: waypoint storage, active leg and
//! sequencing on arrival.

use sim_types::SimError;

use crate::data::Waypoint;
use crate::geo::{great_circle_distance_m, initial_bearing_deg};

/// An ordered list of waypoints with one active leg.
#[derive(Clone, Debug)]
pub struct Route {
    waypoints: Vec<Waypoint>,
    active_index: Option<usize>,
    arrival_threshold_m: f64,
}

impl Route {
    /// Default arrival threshold: 0.5 nautical mile (926 m).
    pub const DEFAULT_ARRIVAL_THRESHOLD_M: f64 = 926.0;

    pub fn new() -> Self {
        Self {
            waypoints: Vec::new(),
            active_index: None,
            arrival_threshold_m: Self::DEFAULT_ARRIVAL_THRESHOLD_M,
        }
    }

    pub fn with_arrival_threshold_m(arrival_threshold_m: f64) -> Result<Self, SimError> {
        let mut route = Self::new();
        route.set_arrival_threshold_m(arrival_threshold_m)?;
        Ok(route)
    }

    /// Radius (metres) around the active waypoint at which the leg advances.
    pub fn set_arrival_threshold_m(&mut self, threshold_m: f64) -> Result<(), SimError> {
        if !threshold_m.is_finite() || threshold_m <= 0.0 {
            return Err(SimError::InvalidConfiguration(
                "arrival threshold must be finite and positive".to_string(),
            ));
        }
        self.arrival_threshold_m = threshold_m;
        Ok(())
    }

    pub fn arrival_threshold_m(&self) -> f64 {
        self.arrival_threshold_m
    }

    /// Replace the whole route and activate its first leg.
    pub fn set_waypoints(&mut self, waypoints: &[Waypoint]) -> Result<(), SimError> {
        for wp in waypoints {
            wp.validate()?;
        }
        self.waypoints = waypoints.to_vec();
        self.active_index = if self.waypoints.is_empty() {
            None
        } else {
            Some(0)
        };
        Ok(())
    }

    /// Insert a waypoint before `index` (`index == len()` appends).
    pub fn insert_waypoint(&mut self, index: usize, waypoint: Waypoint) -> Result<(), SimError> {
        waypoint.validate()?;
        if index > self.waypoints.len() {
            return Err(SimError::InvalidConfiguration(format!(
                "waypoint insert index {} out of range (len {})",
                index,
                self.waypoints.len()
            )));
        }
        self.waypoints.insert(index, waypoint);
        // The waypoint that was active keeps its index, so activating a leg
        // inserted before it requires an explicit activate_leg/set_waypoints.
        Ok(())
    }

    pub fn push_waypoint(&mut self, waypoint: Waypoint) -> Result<(), SimError> {
        let index = self.waypoints.len();
        self.insert_waypoint(index, waypoint)
    }

    /// Remove a waypoint, returning it. The active leg is adjusted to keep
    /// pointing at the same waypoint where possible.
    pub fn delete_waypoint(&mut self, index: usize) -> Result<Waypoint, SimError> {
        if index >= self.waypoints.len() {
            return Err(SimError::InvalidConfiguration(format!(
                "waypoint delete index {} out of range (len {})",
                index,
                self.waypoints.len()
            )));
        }
        let removed = self.waypoints.remove(index);
        if self.waypoints.is_empty() {
            self.active_index = None;
        } else if let Some(active) = self.active_index {
            if index < active {
                self.active_index = Some(active - 1);
            } else if index == active {
                self.active_index = Some(index.min(self.waypoints.len() - 1));
            }
            // index > active: the active leg is unchanged.
        }
        Ok(removed)
    }

    pub fn len(&self) -> usize {
        self.waypoints.len()
    }
    pub fn is_empty(&self) -> bool {
        self.waypoints.is_empty()
    }
    pub fn waypoints(&self) -> &[Waypoint] {
        &self.waypoints
    }
    pub fn active_index(&self) -> Option<usize> {
        self.active_index
    }

    pub fn active_waypoint(&self) -> Option<&Waypoint> {
        self.active_index.and_then(|i| self.waypoints.get(i))
    }

    /// Waypoint immediately before the active one (start of the active leg).
    /// Returns `None` when the first leg is active or the route is empty.
    pub fn previous_waypoint(&self) -> Option<&Waypoint> {
        self.active_index
            .and_then(|i| i.checked_sub(1))
            .and_then(|i| self.waypoints.get(i))
    }

    /// Make `index` the active leg. The last leg stays active if already at
    /// the end (there is no wrap-around).
    pub fn activate_leg(&mut self, index: usize) -> Result<(), SimError> {
        if index >= self.waypoints.len() {
            return Err(SimError::InvalidConfiguration(format!(
                "cannot activate waypoint {} (len {})",
                index,
                self.waypoints.len()
            )));
        }
        self.active_index = Some(index);
        Ok(())
    }

    /// Advance to the next leg. Returns `true` if a new leg was activated,
    /// `false` if there was no active leg or the last leg was already active.
    pub fn activate_next(&mut self) -> bool {
        match self.active_index {
            Some(i) if i + 1 < self.waypoints.len() => {
                self.active_index = Some(i + 1);
                true
            }
            _ => false,
        }
    }

    /// True bearing (degrees) from a position to the active waypoint.
    pub fn bearing_to_active_deg(&self, latitude_deg: f64, longitude_deg: f64) -> Option<f64> {
        self.active_waypoint().map(|wp| {
            initial_bearing_deg(
                latitude_deg,
                longitude_deg,
                wp.latitude_deg,
                wp.longitude_deg,
            )
        })
    }

    /// Great-circle distance (metres) from a position to the active waypoint.
    pub fn distance_to_active_m(&self, latitude_deg: f64, longitude_deg: f64) -> Option<f64> {
        self.active_waypoint().map(|wp| {
            great_circle_distance_m(
                latitude_deg,
                longitude_deg,
                wp.latitude_deg,
                wp.longitude_deg,
            )
        })
    }

    /// Advance past every active waypoint within the arrival threshold.
    /// Returns `true` if at least one leg was advanced. Stops at the last
    /// waypoint (never wraps), and each call inspects at most `len` legs.
    pub fn update_arrival(&mut self, latitude_deg: f64, longitude_deg: f64) -> bool {
        let mut advanced = false;
        while self.active_waypoint().map_or(false, |wp| {
            great_circle_distance_m(
                latitude_deg,
                longitude_deg,
                wp.latitude_deg,
                wp.longitude_deg,
            ) <= self.arrival_threshold_m
        }) {
            if !self.activate_next() {
                break;
            }
            advanced = true;
        }
        advanced
    }
}

impl Default for Route {
    fn default() -> Self {
        Self::new()
    }
}
