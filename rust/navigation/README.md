# `navigation` — AGENT 11

Geodetic navigation, local NED conversion, route management and an openly
licensed demonstration dataset for the A320 simulator. Contract:
`docs/architecture/INTERFACES.md`. `#![forbid(unsafe_code)]`, no global
mutable state, no wall-clock reads, no RNG: `update` is deterministic.

## Files

| Path | Contents |
|---|---|
| `src/geo.rs` | WGS84 geodetic <-> ECEF; spherical great-circle distance, initial bearing, destination point, cross-track error, along-track distance |
| `src/local.rs` | Local NED tangent plane <-> geodetic, with configurable reference origin (normally a runway threshold) |
| `src/data.rs` | `Waypoint`, `Airport`, `Runway`, `Navaid` and `schema_version: 1` JSON loader/validator |
| `src/json.rs` | Minimal strict std-only JSON reader (no external crates) |
| `src/route.rs` | Route insert/delete, active leg, bearing/distance to active waypoint, arrival sequencing |
| `src/subsystem.rs` | `Navigation` implementing `Subsystem` + all control methods |
| `tests/navigation_tests.rs` | 12 integration tests |
| `../../data/navigation/sample_navigation_database.json` | Demonstration-only sample data (OurAirports public domain) |
| `../../data/navigation/PROVENANCE.md` | Source, licence, transformations, status |

## What `update` does

Reads `state.physics.position_ned`, `velocity_ned`, `quat`; writes **only**
`state.nav`:

* `latitude_deg` / `longitude_deg` — from NED offsets via the local tangent
  frame. Ellipsoidal height is computed internally but not written (no field
  exists in `NavState`).
* `heading_true_deg` — true nose heading from the body-to-NED quaternion
  `[w, x, y, z]` (identity = nose north). Falls back to ground track for a
  zero-length quaternion or a near-vertical nose.
* `track_deg` — `atan2(v_e, v_n)` of the NED ground velocity; held at its last
  valid value when horizontal speed <= 1e-3 m/s.
* `ground_speed_kt` — horizontal NED speed converted with `M_S_TO_KT`.
* `active_waypoint` — the active waypoint's ASCII ident in the `[u8; 8]` field
  (NUL-padded); all zeros when no leg is active.
* `route_len` — number of waypoints.

Arrival sequencing runs every update: while the active waypoint lies within
`arrival_threshold_m` (default 926 m = 0.5 NM) the leg advances; it never
wraps past the last waypoint.

## Controls

```rust
use navigation::{GeoOrigin, Navigation, Route, Waypoint};

let mut nav = Navigation::with_origin(48.99570083618164, 2.5527400970458984, 103.0224)?;
nav.set_route(&[Waypoint::new("CDG", 49.00896, 2.554117),
                Waypoint::new("TNF", 48.7519, 2.10619)])?;
nav.activate_next();                       // move to the next leg
nav.set_origin(lat_deg, lon_deg, alt_m)?;  // change reference (runway threshold)
nav.load_sample_database()?;               // demonstration data, embedded at compile time
nav.load_database_from_file(path)?;        // or load a schema-v1 JSON file
nav.route_mut().insert_waypoint(1, wp)?;   // insert/delete/activate_leg
```

`NavigationDatabase::from_json_str` / `from_file` / `sample` parse and
validate the database; every numeric JSON key carries a unit suffix
(`_deg`, `_m`, `_khz`, ...). `schema_version` other than 1 is rejected.

## Fidelity and explicit approximations

1. **ECEF <-> geodetic:** WGS84 ellipsoid, Bowring fixed-point iteration for
   latitude (7 iterations, sub-nanometre height accuracy across the aviation
   domain). Validated by round-trip tests with < 1e-6 deg latitude/longitude
   and < 0.01 m height error. At the poles longitude is conventionally 0.
2. **Great-circle maths is spherical**, radius 6 371 008.8 m (IUGG mean
   radius). It is *not* an ellipsoidal geodesic solution; expect up to ~0.5 %
   distance error over very long legs. This is the standard aviation
   great-circle approximation and is deterministic.
3. **Bearing convention:** all bearings/tracks are **true**. No magnetic
   variation model is applied — `Navaid::magnetic_variation_deg` is stored as
   informational source data only.
4. **Cross-track sign:** positive = point right of the leg (aviation
   convention). The value is distance to the *infinite* great circle;
   `along_track_distance_m` is provided to reason about finite legs.
5. **NED tangent plane:** the ECEF transform is exact, but a single tangent
   plane is only locally representative. Use within a few tens of km of the
   origin; heights are ellipsoidal, not MSL, and no geoid model is included.
6. **Heading from quaternion:** assumes a normalised-ish body-to-NED
   quaternion in `[w, x, y, z]` order, matching `A320PhysicsState::quat`.
7. **Arrival sequencing** is pure distance-threshold based; there is no FMS
   guidance law, turn prediction, capture criteria or missed-approach logic.
8. **Weather/wind** is not used: ground speed/track come straight from the
   integrated NED velocity.

### Test tolerances and why they are justified

* Geodetic round-trip: 1e-6 deg (~0.11 m) and 0.01 m height — far looser than
  the observed sub-nanometre error, chosen to catch any regression that
  breaks the ellipsoid model while staying robust across platforms.
* NED round-trip: 1e-6 m. Originally 4 Bowring iterations left ~1.5 µm of
  error (convergence factor ~ e² ≈ 0.0067 per iteration); increasing to 7
  iterations removed the error rather than loosening the tolerance.
* Great-circle references: 1e-6 m / 1e-6 deg against values computed
  independently in Python with the haversine formula. Reciprocal course is
  checked against the correct convergence-adjusted bearing
  (265.2051235274293° for the 20 km test leg, not 265°): great-circle
  bearings are not exactly 180° apart away from the equator. The negative-
  distance inverse is tested on the equator, where the great circle is
  identical in both directions.
* Cross-track magnitude: 50 m against R·sin(1°) (~111 km), absorbing the
  small difference between the spherical perpendicular and the meridian arc
  at 5° longitude offset.

## Data licence and status

The bundled dataset is copied from **OurAirports** (Public Domain, no accuracy
guarantee), with exact feet-to-metre conversions. It is **demonstration
only**: not current, not verified, not for operational use. No ILS records
are supplied because the cited open dataset does not contain them; the
schema supports ILS and the loader is tested with a clearly synthetic test
record. Details: `../../data/navigation/PROVENANCE.md`.

## Verification

`cargo test -p navigation` — 12 integration tests, all passing.
`cargo build --workspace` — succeeds.
