//! # navigation
//!
//! Geodetic navigation, local NED conversion, route management and a small
//! openly licensed sample database for the A320 simulator.
//!
//! Contract: `docs/architecture/INTERFACES.md`. This subsystem writes only
//! `AircraftState::nav`; it never mutates physics or other subsystems' state.
//! Everything is deterministic and `#![forbid(unsafe_code)]`.
//!
//! See `README.md` for fidelity notes and `data/navigation/PROVENANCE.md`
//! for the licence and status of the sample dataset (**demonstration only**).

#![forbid(unsafe_code)]

pub mod data;
pub mod geo;
pub mod json;
pub mod local;
pub mod route;
mod subsystem;

pub use data::{
    ident_to_nav_bytes, Airport, Navaid, NavaidKind, NavigationDatabase, Runway, RunwayEnd,
    Waypoint, SAMPLE_DATABASE_JSON, SCHEMA_VERSION,
};
pub use geo::{
    along_track_distance_m, cross_track_error_m, destination_point_m, ecef_to_wgs84,
    great_circle_distance_m, initial_bearing_deg, normalize_bearing_deg, wgs84_to_ecef,
    wrap_longitude_deg, MEAN_EARTH_RADIUS_M, WGS84_A_M, WGS84_E2, WGS84_F,
};
pub use local::{geodetic_to_ned, ned_to_geodetic, GeoOrigin, LocalFrame};
pub use route::Route;
pub use subsystem::Navigation;

/// Stable subsystem name ("navigation").
pub fn module_name() -> &'static str {
    "navigation"
}
