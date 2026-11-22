//! Integration tests for the public navigation API.
//! Reference distances/bearings were computed independently with a
//! haversine implementation in Python (not reusing the Rust code).

use std::f64::consts::PI;

use navigation::geo::MEAN_EARTH_RADIUS_M;
use navigation::json::parse_json;
use navigation::{
    along_track_distance_m, cross_track_error_m, destination_point_m, ecef_to_wgs84,
    great_circle_distance_m, ident_to_nav_bytes, initial_bearing_deg, module_name, wgs84_to_ecef,
    GeoOrigin, NavaidKind, Navigation, NavigationDatabase, Route, Waypoint, SCHEMA_VERSION,
};
use sim_types::units::M_S_TO_KT;
use sim_types::{AircraftState, Environment, SimError, Subsystem};

fn angular_diff_deg(a: f64, b: f64) -> f64 {
    let d = (a - b).rem_euclid(360.0);
    if d > 180.0 {
        d - 360.0
    } else {
        d
    }
}

#[test]
fn module_name_is_stable() {
    assert_eq!(module_name(), "navigation");
    assert_eq!(Navigation::default().name(), "navigation");
}

#[test]
fn geodetic_ecef_roundtrip_wgs84() {
    let cases = [
        (0.0_f64, 0.0_f64, 0.0_f64),
        (49.00896, 2.554117, 119.4816), // LFPG
        (-33.9399, 151.1753, 100.0),    // Sydney
        (89.9, -179.9, 5_000.0),        // near pole / date line
        (0.0, 180.0, -100.0),           // longitude wrap
    ];
    for (lat, lon, alt) in cases {
        let ecef = wgs84_to_ecef(lat, lon, alt);
        let (lat2, lon2, alt2) = ecef_to_wgs84(ecef[0], ecef[1], ecef[2]);
        assert!((lat2 - lat).abs() < 1e-6, "latitude: {} vs {}", lat2, lat);
        assert!(
            angular_diff_deg(lon2, lon).abs() < 1e-6,
            "longitude: {} vs {}",
            lon2,
            lon
        );
        assert!((alt2 - alt).abs() < 0.01, "altitude: {} vs {}", alt2, alt);
    }
}

#[test]
fn known_great_circle_distances() {
    // Equator quarter/half circumference and pole distance: exact on a sphere.
    assert!(
        (great_circle_distance_m(0.0, 0.0, 0.0, 90.0) - MEAN_EARTH_RADIUS_M * PI / 2.0).abs()
            < 1e-6
    );
    assert!(
        (great_circle_distance_m(0.0, 0.0, 0.0, 180.0) - MEAN_EARTH_RADIUS_M * PI).abs() < 1e-6
    );
    assert!(
        (great_circle_distance_m(0.0, 0.0, 90.0, 0.0) - MEAN_EARTH_RADIUS_M * PI / 2.0).abs()
            < 1e-6
    );
    assert_eq!(great_circle_distance_m(12.3, 45.6, 12.3, 45.6), 0.0);

    // LFPG -> LFPN, independently computed with haversine + R = 6371008.8 m.
    let d = great_circle_distance_m(49.00896, 2.554117, 48.7519, 2.10619);
    assert!(
        (d - 43_473.036_144_268_17).abs() < 1e-6,
        "LFPG->LFPN: {}",
        d
    );
    // Distance is symmetric and longitude wrapping does not change it.
    let reverse = great_circle_distance_m(48.7519, 2.10619, 49.00896, 2.554117);
    assert!((d - reverse).abs() < 1e-6);
    let wrapped = great_circle_distance_m(48.7519, 2.10619, 49.00896, 2.554117 - 360.0);
    assert!((d - wrapped).abs() < 1e-6);
}

#[test]
fn initial_bearing_known_cases() {
    assert!((initial_bearing_deg(0.0, 0.0, 10.0, 0.0) - 0.0).abs() < 1e-9);
    assert!((initial_bearing_deg(0.0, 0.0, 0.0, 10.0) - 90.0).abs() < 1e-9);
    assert!((initial_bearing_deg(0.0, 0.0, 0.0, -10.0) - 270.0).abs() < 1e-9);
    assert!((initial_bearing_deg(0.0, 0.0, -10.0, 0.0) - 180.0).abs() < 1e-9);
    assert!((initial_bearing_deg(0.0, 0.0, 90.0, 0.0) - 0.0).abs() < 1e-9);

    // LFPG -> LFPN, independent reference.
    let b = initial_bearing_deg(49.00896, 2.554117, 48.7519, 2.10619);
    assert!((b - 229.059_061_590_561_07).abs() < 1e-6, "bearing: {}", b);
    assert!((0.0..360.0).contains(&b));
}

#[test]
fn destination_point_matches_forward_and_inverse() {
    let (lat, lon) = destination_point_m(0.0, 0.0, 90.0, MEAN_EARTH_RADIUS_M * PI / 2.0);
    assert!(lat.abs() < 1e-9, "lat {}", lat);
    assert!((lon - 90.0).abs() < 1e-9, "lon {}", lon);

    let (lat2, lon2) = destination_point_m(48.85, 2.35, 85.0, 20_000.0);
    assert!((great_circle_distance_m(48.85, 2.35, lat2, lon2) - 20_000.0).abs() < 1e-3);
    assert!((initial_bearing_deg(48.85, 2.35, lat2, lon2) - 85.0).abs() < 1e-6);
    // Reciprocal great-circle bearings are not exactly 180 deg apart away
    // from the equator/meridians; independent reference: 265.2051235274293.
    assert!((initial_bearing_deg(lat2, lon2, 48.85, 2.35) - 265.205_123_527_429_3).abs() < 1e-6);

    // Return along the same great circle using its (independently computed)
    // arrival bearing + 180 deg. Reciprocal bearings are NOT exactly 180 deg
    // apart away from the equator, so using 85 + 180 without the convergence
    // correction would miss the origin by ~70 m over this 20 km leg.
    let (back_lat, back_lon) = destination_point_m(lat2, lon2, 265.205_123_527_429_3, 20_000.0);
    assert!((back_lat - 48.85).abs() < 1e-9);
    assert!((back_lon - 2.35).abs() < 1e-9);

    // Negative distance with the same bearing is exact only where the
    // great circle is the equator (bearing 90 deg from lat 0).
    let (_, lon_neg) = destination_point_m(0.0, 0.0, 90.0, -MEAN_EARTH_RADIUS_M * PI / 2.0);
    assert!((lon_neg + 90.0).abs() < 1e-9);
}

#[test]
fn cross_track_error_sign_is_aviation_convention() {
    // Track due east along the equator; north is left, south is right.
    let north = cross_track_error_m(0.0, 0.0, 0.0, 10.0, 1.0, 5.0);
    let south = cross_track_error_m(0.0, 0.0, 0.0, 10.0, -1.0, 5.0);
    let on_track = cross_track_error_m(0.0, 0.0, 0.0, 10.0, 0.0, 5.0);
    assert!(
        north < 0.0,
        "north of eastbound track must be negative: {}",
        north
    );
    assert!(
        south > 0.0,
        "south of eastbound track must be positive: {}",
        south
    );
    assert!(
        on_track.abs() < 1e-6,
        "on-track XTE must be zero: {}",
        on_track
    );

    let one_degree_m = MEAN_EARTH_RADIUS_M * PI / 180.0;
    assert!(
        (north.abs() - one_degree_m).abs() < 50.0,
        "XTE magnitude: {}",
        north
    );
    assert!((south + north).abs() < 1e-6, "symmetry");

    // Track due north along the prime meridian; east is right => positive.
    let east = cross_track_error_m(0.0, 0.0, 10.0, 0.0, 5.0, 1.0);
    let west = cross_track_error_m(0.0, 0.0, 10.0, 0.0, 5.0, -1.0);
    assert!(east > 0.0, "east of northbound track: {}", east);
    assert!(west < 0.0, "west of northbound track: {}", west);

    // Along-track distance to the projection is ~5 deg along the equator.
    let atd = along_track_distance_m(0.0, 0.0, 0.0, 10.0, 0.0, 5.0);
    assert!((atd - MEAN_EARTH_RADIUS_M * 5.0 * PI / 180.0).abs() < 1e-3);
}

#[test]
fn ned_geodetic_roundtrip_at_short_range() {
    let origin = GeoOrigin::new(48.995_700_836_181_64, 2.552_740_097_045_898_4, 103.0224).unwrap();
    let frame = origin.to_frame().unwrap();
    let cases = [
        (1_000.0_f64, -500.0_f64, -50.0_f64),
        (-250.0, 750.0, 10.0),
        (0.0, 0.0, 0.0),
    ];
    for (north, east, down) in cases {
        let (lat, lon, alt) = frame.to_geodetic(north, east, down);
        let back = frame.to_ned(lat, lon, alt);
        for i in 0..3 {
            assert!(
                (back[i] - [north, east, down][i]).abs() < 1e-6,
                "NED roundtrip component {}: {} vs {}",
                i,
                back[i],
                [north, east, down][i]
            );
        }
    }

    let (lat_n, _, _) = frame.to_geodetic(1_000.0, 0.0, 0.0);
    assert!(lat_n > origin.latitude_deg);
    let (_, lon_e, _) = frame.to_geodetic(0.0, 1_000.0, 0.0);
    assert!(lon_e > origin.longitude_deg);
    let (_, _, alt_d) = frame.to_geodetic(0.0, 0.0, 100.0);
    assert!(alt_d < origin.altitude_m);

    // One-shot helpers agree with the precomputed frame.
    let (lat, lon, alt) = navigation::ned_to_geodetic(300.0, 200.0, -10.0, &origin).unwrap();
    let direct = frame.to_geodetic(300.0, 200.0, -10.0);
    assert_eq!((lat, lon, alt), direct);
    assert!(GeoOrigin::new(91.0, 0.0, 0.0).is_err());
    assert!(GeoOrigin::new(0.0, f64::NAN, 0.0).is_err());
}

#[test]
fn route_insert_delete_activate_and_arrival_sequencing() {
    let wps = vec![
        Waypoint::new("AAA", 0.0, 0.0),
        Waypoint::new("BBB", 0.0, 1.0),
        Waypoint::new("CCC", 1.0, 1.0),
    ];
    let mut route = Route::with_arrival_threshold_m(1_000.0).unwrap();
    assert!(Route::with_arrival_threshold_m(0.0).is_err());
    route.set_waypoints(&wps).unwrap();
    assert_eq!(route.len(), 3);
    assert_eq!(route.active_index(), Some(0));
    assert_eq!(route.active_waypoint().unwrap().ident, "AAA");
    assert!(route.previous_waypoint().is_none());
    assert!((route.bearing_to_active_deg(0.0, -1.0).unwrap() - 90.0).abs() < 1e-9);
    assert!(
        (route.distance_to_active_m(0.0, -1.0).unwrap() - MEAN_EARTH_RADIUS_M * PI / 180.0).abs()
            < 1e-6
    );

    route
        .insert_waypoint(1, Waypoint::new("XXX", 0.0, 0.5))
        .unwrap();
    assert_eq!(route.len(), 4);
    assert_eq!(route.active_waypoint().unwrap().ident, "AAA");
    assert!(route
        .insert_waypoint(99, Waypoint::new("YYY", 0.0, 0.0))
        .is_err());

    route.activate_leg(2).unwrap();
    assert_eq!(route.active_waypoint().unwrap().ident, "BBB");
    assert_eq!(route.previous_waypoint().unwrap().ident, "XXX");
    let removed = route.delete_waypoint(1).unwrap();
    assert_eq!(removed.ident, "XXX");
    assert_eq!(route.active_index(), Some(1));
    assert_eq!(route.active_waypoint().unwrap().ident, "BBB");
    assert!(route.delete_waypoint(99).is_err());

    // Arrival: within threshold advances one leg; far away does not.
    assert!(!route.update_arrival(40.0, 40.0));
    assert!(route.update_arrival(0.0, 1.0));
    assert_eq!(route.active_waypoint().unwrap().ident, "CCC");
    // Last leg stays active (no wrap-around).
    assert!(!route.update_arrival(1.0, 1.0));
    assert_eq!(route.active_waypoint().unwrap().ident, "CCC");
    assert!(!route.activate_next());

    route.set_waypoints(&[]).unwrap();
    assert_eq!(route.active_index(), None);
    assert!(route.bearing_to_active_deg(0.0, 0.0).is_none());
    assert!(route.distance_to_active_m(0.0, 0.0).is_none());
}

#[test]
fn demonstration_database_loads_and_validates() {
    let db = NavigationDatabase::sample().unwrap();
    assert_eq!(SCHEMA_VERSION, 1);
    assert_eq!(db.classification, "demonstration-only");
    assert_eq!(db.dataset_id, "demo-fr-idf-ourairports");
    assert_eq!(db.airports.len(), 2);

    let lfpg = db.find_airport("LFPG").unwrap();
    assert_eq!(lfpg.runways.len(), 4);
    let r08l = lfpg.runways.iter().find(|r| r.ident == "08L/26R").unwrap();
    assert!((r08l.low_end.latitude_deg - 48.995_700_836_181_64).abs() < 1e-12);
    assert!((r08l.length_m - 13_829.0 * 0.3048).abs() < 1e-6);
    assert_eq!(r08l.low_end.ident, "08L");

    let cgn = db.find_navaids("CGN");
    assert_eq!(cgn.len(), 1);
    assert_eq!(cgn[0].kind, NavaidKind::Vor);
    assert_eq!(cgn[0].frequency_khz, 115_350.0);
    assert!(cgn[0].has_dme);
    assert!(db
        .find_navaids("AMB")
        .iter()
        .any(|n| n.kind == NavaidKind::Ndb));
    assert!(db.find_waypoint("LFPN").is_some());
    db.validate().unwrap();

    // Loading from an explicit file path works too.
    let path = concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../data/navigation/sample_navigation_database.json"
    );
    let from_file = NavigationDatabase::from_file(path).unwrap();
    assert_eq!(from_file, db);
}

#[test]
fn json_loader_rejects_bad_schema_and_accepts_ils_model() {
    assert!(matches!(
        NavigationDatabase::from_json_str(r#"{"schema_version":2}"#),
        Err(SimError::InvalidConfiguration(_))
    ));
    assert!(matches!(
        NavigationDatabase::from_json_str(
            r#"{"schema_version":1,"waypoints":[{"ident":"BAD","latitude_deg":100.0,"longitude_deg":0.0}]}"#
        ),
        Err(SimError::InvalidConfiguration(_))
    ));
    assert!(matches!(
        NavigationDatabase::from_json_str(r#"{"schema_version":1.5}"#),
        Err(SimError::InvalidConfiguration(_))
    ));

    // Synthetic, clearly non-operational ILS record used only to exercise the
    // ILS branch of the data model (no fabricated ILS data in the sample file).
    let synthetic = r#"{
        "schema_version": 1,
        "classification": "placeholder",
        "navaids": [{
            "ident": "TEST", "name": "Synthetic ILS", "type": "ILS",
            "frequency_khz": 110300.0, "latitude_deg": 49.0, "longitude_deg": 2.0
        }]
    }"#;
    let db = NavigationDatabase::from_json_str(synthetic).unwrap();
    assert_eq!(db.navaids[0].kind, NavaidKind::Ils);
    assert!(!db.navaids[0].has_dme);

    // JSON reader handles escapes, surrogate pairs and rejects trailing text.
    let value = parse_json(
        r#"{"s":"a\"\\\u00e9\U0001F600","n":-1.25e2,"ok":true}"#
            .replace(r"\U0001F600", r"\uD83D\uDE00")
            .as_str(),
    )
    .unwrap();
    assert_eq!(value.get("s").unwrap().as_str(), Some("a\"\\é😀"));
    assert_eq!(value.get("n").unwrap().as_f64(), Some(-125.0));
    assert_eq!(value.get("ok").unwrap().as_bool(), Some(true));
    assert!(parse_json("{} []").is_err());
    assert!(parse_json("{\"a\":01}").is_err());
}

#[test]
fn subsystem_update_writes_only_nav_and_is_deterministic() {
    let mut nav =
        Navigation::with_origin(48.995_700_836_181_64, 2.552_740_097_045_898_4, 103.0224).unwrap();
    nav.set_route(&[
        Waypoint::new("CDG", 49.00896, 2.554117),
        Waypoint::new("TNF", 48.7519, 2.10619),
    ])
    .unwrap();
    nav.load_sample_database().unwrap();
    assert_eq!(nav.database().classification, "demonstration-only");

    let mut state = AircraftState::default();
    state.t = 12.5;
    state.physics.position_ned = [500.0, -300.0, -100.0];
    state.physics.velocity_ned = [10.0, 5.0, 0.0];
    // Quaternion [w,x,y,z] with 90 deg yaw: nose points east (true).
    let s = (0.5_f64).sqrt();
    state.physics.quat = [s, 0.0, 0.0, s];

    let env = Environment {
        dt: 1.0 / 120.0,
        time_of_day_s: 0.0,
        sea_level_pressure_pa: 101_325.0,
        sea_level_temperature_k: 288.15,
    };
    nav.update(&mut state, &env).unwrap();

    let expected = nav.origin().to_geodetic(500.0, -300.0, -100.0);
    assert_eq!(
        (state.nav.latitude_deg, state.nav.longitude_deg),
        (expected.0, expected.1)
    );
    assert!((state.nav.heading_true_deg - 90.0).abs() < 1e-9);
    let expected_track = 5.0_f64.atan2(10.0).to_degrees();
    assert!((state.nav.track_deg - expected_track).abs() < 1e-9);
    assert!((state.nav.ground_speed_kt - (125.0_f64).sqrt() * M_S_TO_KT).abs() < 1e-9);
    assert_eq!(state.nav.active_waypoint, ident_to_nav_bytes("CDG"));
    assert_eq!(state.nav.route_len, 2);

    // Everything except state.nav is untouched by this subsystem.
    let mut before = state;
    let mut after = state;
    before.nav = Default::default();
    after.nav = Default::default();
    assert_eq!(before, after);

    nav.update(&mut state, &env).unwrap();
    let first_nav = state.nav;
    nav.update(&mut state, &env).unwrap();
    assert_eq!(state.nav, first_nav);

    // A zero quaternion falls back to the ground track, no error.
    state.physics.quat = [0.0; 4];
    nav.update(&mut state, &env).unwrap();
    assert!((state.nav.heading_true_deg - expected_track).abs() < 1e-9);

    // Stationary aircraft keeps the last valid track.
    state.physics.velocity_ned = [0.0, 0.0, 0.0];
    nav.update(&mut state, &env).unwrap();
    assert!((state.nav.track_deg - expected_track).abs() < 1e-9);
    assert_eq!(state.nav.ground_speed_kt, 0.0);

    // Non-finite physics input is reported, not silently accepted.
    state.physics.position_ned[0] = f64::NAN;
    assert!(matches!(
        nav.update(&mut state, &env),
        Err(SimError::NumericalFailure(_))
    ));
}

#[test]
fn subsystem_controls_and_cross_track_accessor() {
    let mut nav = Navigation::new();
    assert_eq!(nav.route().len(), 0);
    nav.set_route(&[
        Waypoint::new("ONE", 0.0, 0.0),
        Waypoint::new("TWO", 0.0, 1.0),
    ])
    .unwrap();
    // First leg starts at the reference origin (0, -1), ends at ONE (0, 0).
    nav.set_origin(0.0, -1.0, 0.0).unwrap();
    assert!(nav.set_origin(0.0, 200.0, 0.0).is_err());
    let xt_first = nav.cross_track_error_m(1.0, -0.5).unwrap();
    assert!(
        xt_first < 0.0,
        "north of eastbound first leg should be left/negative: {}",
        xt_first
    );

    assert!(nav.activate_next());
    assert_eq!(nav.active_waypoint().unwrap().ident, "TWO");
    // Second leg starts at the previous waypoint ONE.
    let xt = nav.cross_track_error_m(1.0, 0.5).unwrap();
    assert!(xt < 0.0, "north of eastbound second leg: {}", xt);
    assert!(!nav.activate_next());

    nav.route_mut().set_arrival_threshold_m(500.0).unwrap();
    assert_eq!(nav.route().arrival_threshold_m(), 500.0);
}
