//! Very small FMS: an ordered list of waypoints and bearing/navigation to the
//! waypoint selected by `sim_types::NavState`.
//!
//! Approximation: the canonical `NavState` carries only the active waypoint
//! identifier (`[u8; 8]`) and a route length, not the waypoint coordinates.
//! The autoflight crate therefore keeps its own lightweight route (set by the
//! cockpit/orchestrator through `Autoflight::set_route`) and uses the nav
//! fields to decide which entry is active. No ARINC 424 leg types, no lateral
//! offsets, no fly-by/fly-over transitions are modelled.

#![forbid(unsafe_code)]

use sim_types::units::{deg_to_rad, rad_to_deg};

/// One simplified waypoint. `id` matches `NavState::active_waypoint` (8 bytes,
/// normally a zero-padded name such as `*WPT0001`).
#[derive(Copy, Clone, Debug, Default, PartialEq)]
pub struct Waypoint {
    pub id: [u8; 8],
    pub latitude_deg: f64,
    pub longitude_deg: f64,
}

impl Waypoint {
    /// Create a waypoint with a decimal-degree position.
    pub fn new(id: [u8; 8], latitude_deg: f64, longitude_deg: f64) -> Option<Self> {
        if !latitude_deg.is_finite()
            || !longitude_deg.is_finite()
            || latitude_deg.abs() > 90.0
            || longitude_deg.abs() > 180.0
        {
            return None;
        }
        Some(Self {
            id,
            latitude_deg,
            longitude_deg,
        })
    }
}

/// Initial great-circle bearing (true, degrees 0..360) from one lat/lon to
/// another. Equirectangular positions are assumed; this is a spherical-Earth
/// approximation good enough for guidance within a local area.
pub fn initial_bearing_deg(lat1: f64, lon1: f64, lat2: f64, lon2: f64) -> f64 {
    let (p1, p2) = (deg_to_rad(lat1), deg_to_rad(lat2));
    let dl = deg_to_rad(lon2 - lon1);
    let y = dl.sin() * p2.cos();
    let x = p1.cos() * p2.sin() - p1.sin() * p2.cos() * dl.cos();
    let b = rad_to_deg(y.atan2(x));
    if b < 0.0 {
        b + 360.0
    } else {
        b
    }
}

/// Great-circle distance in nautical miles (haversine, mean Earth radius).
pub fn distance_nm(lat1: f64, lon1: f64, lat2: f64, lon2: f64) -> f64 {
    const R_NM: f64 = 3440.065;
    let (p1, p2) = (deg_to_rad(lat1), deg_to_rad(lat2));
    let dp = p2 - p1;
    let dl = deg_to_rad(lon2 - lon1);
    let a = (dp * 0.5).sin().powi(2) + p1.cos() * p2.cos() * (dl * 0.5).sin().powi(2);
    if !a.is_finite() {
        return f64::INFINITY;
    }
    2.0 * a.sqrt().asin() * R_NM
}

/// Select the active waypoint from the module's route using `NavState`.
///
/// `active_waypoint[0]` is treated as a zero-based index when it is in range;
/// otherwise the 8-byte id is matched against the route. `None` when the route
/// is empty or nav reports no active leg.
pub fn active_waypoint<'a>(
    route: &'a [Waypoint],
    nav: &sim_types::NavState,
) -> Option<&'a Waypoint> {
    if nav.route_len == 0 || route.is_empty() {
        return None;
    }
    let index = nav.active_waypoint[0] as usize;
    if index < route.len() && index < nav.route_len {
        return Some(&route[index]);
    }
    route.iter().find(|w| w.id == nav.active_waypoint)
}

/// True bearing to the active waypoint (degrees 0..360), if available.
pub fn bearing_to_active<'a>(
    route: &'a [Waypoint],
    nav: &sim_types::NavState,
) -> Option<(f64, &'a Waypoint)> {
    let wp = active_waypoint(route, nav)?;
    if !nav.latitude_deg.is_finite() || !nav.longitude_deg.is_finite() {
        return None;
    }
    Some((
        initial_bearing_deg(
            nav.latitude_deg,
            nav.longitude_deg,
            wp.latitude_deg,
            wp.longitude_deg,
        ),
        wp,
    ))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn bearing_cardinals_and_waypoint_selection() {
        assert!((initial_bearing_deg(0.0, 0.0, 1.0, 0.0) - 0.0).abs() < 1e-9);
        assert!((initial_bearing_deg(0.0, 0.0, 0.0, 1.0) - 90.0).abs() < 1e-9);
        assert!((initial_bearing_deg(0.0, 0.0, -1.0, 0.0) - 180.0).abs() < 1e-9);

        let mut nav = sim_types::NavState::default();
        nav.route_len = 2;
        nav.active_waypoint[0] = 1;
        let route = [
            Waypoint::new(*b"WP000001", 10.0, 20.0).unwrap(),
            Waypoint::new(*b"WP000002", 11.0, 21.0).unwrap(),
        ];
        assert_eq!(active_waypoint(&route, &nav), Some(&route[1]));
        nav.active_waypoint = *b"WP000001";
        assert_eq!(active_waypoint(&route, &nav), Some(&route[0]));
        assert!((distance_nm(0.0, 0.0, 0.0, 1.0) - 60.04).abs() < 0.1);
    }
}
