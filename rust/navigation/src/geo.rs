//! Geodesic primitives used by the navigation subsystem.
//!
//! All angles are **degrees**, all distances and altitudes are **metres**,
//! all arithmetic is `f64`. Two different Earth models are used deliberately:
//!
//! * [`wgs84_to_ecef`] / [`ecef_to_wgs84`] use the **WGS84 ellipsoid** and are
//!   suitable for relating the local tangent plane to geodetic coordinates.
//! * The great-circle helpers use a **sphere** of radius
//!   [`MEAN_EARTH_RADIUS_M`]. This is the standard aviation great-circle
//!   approximation; it is *not* an ellipsoidal geodesic solution and can be
//!   off by up to ~0.5 % over very long distances.
//!
//! No function here reads a clock or uses randomness: all results are pure
//! functions of their arguments.

use sim_types::units::{DEG_TO_RAD, RAD_TO_DEG};

/// WGS84 semi-major axis (metres).
pub const WGS84_A_M: f64 = 6_378_137.0;
/// WGS84 flattening (dimensionless).
pub const WGS84_F: f64 = 1.0 / 298.257_223_563;
/// WGS84 first eccentricity squared: `f (2 - f)`.
pub const WGS84_E2: f64 = WGS84_F * (2.0 - WGS84_F);
/// IUGG mean Earth radius (metres), used for all spherical great-circle maths.
pub const MEAN_EARTH_RADIUS_M: f64 = 6_371_008.8;

/// Wrap a longitude in degrees into `[-180, 180)`.
#[inline]
pub fn wrap_longitude_deg(longitude_deg: f64) -> f64 {
    let x = longitude_deg.rem_euclid(360.0);
    if x >= 180.0 {
        x - 360.0
    } else {
        x
    }
}

/// Normalise a compass bearing in degrees into `[0, 360)`.
#[inline]
pub fn normalize_bearing_deg(bearing_deg: f64) -> f64 {
    bearing_deg.rem_euclid(360.0)
}

/// Convert WGS84 geodetic coordinates to Earth-Centred Earth-Fixed (ECEF).
///
/// `altitude_m` is the height above the WGS84 ellipsoid (not MSL).
/// Returns `[x, y, z]` in metres; `x` points to lat=0/lon=0, `z` to the
/// north pole. Standard closed-form ellipsoid computation.
pub fn wgs84_to_ecef(latitude_deg: f64, longitude_deg: f64, altitude_m: f64) -> [f64; 3] {
    let phi = latitude_deg * DEG_TO_RAD;
    let lambda = longitude_deg * DEG_TO_RAD;
    let sin_phi = phi.sin();
    let cos_phi = phi.cos();
    let sin_lambda = lambda.sin();
    let cos_lambda = lambda.cos();

    // Radius of curvature in the prime vertical.
    let n = WGS84_A_M / (1.0 - WGS84_E2 * sin_phi * sin_phi).sqrt();
    let x = (n + altitude_m) * cos_phi * cos_lambda;
    let y = (n + altitude_m) * cos_phi * sin_lambda;
    let z = (n * (1.0 - WGS84_E2) + altitude_m) * sin_phi;
    [x, y, z]
}

/// Convert ECEF `[x, y, z]` (metres) to WGS84 geodetic
/// `(latitude_deg, longitude_deg, altitude_m)`.
///
/// Uses Bowring's iterative fixed-point solution for geodetic latitude.
/// Three iterations reach sub-millimetre height accuracy for altitudes up to
/// roughly 10 km, i.e. the whole aviation domain. The iteration also works
/// for moderate altitudes (hundreds of km), but accuracy was not validated
/// outside the atmosphere. Longitude is wrapped to `[-180, 180)`.
pub fn ecef_to_wgs84(x_m: f64, y_m: f64, z_m: f64) -> (f64, f64, f64) {
    // Bowring converges linearly with a factor of roughly e^2 (~0.0067);
    // seven iterations give sub-nanometre height accuracy in the aviation
    // domain, making NED <-> geodetic round trips exact to floating point.
    const ITERATIONS: usize = 7;
    let p = (x_m * x_m + y_m * y_m).sqrt();
    let longitude_deg = wrap_longitude_deg(y_m.atan2(x_m) * RAD_TO_DEG);

    if p < 1e-9 {
        // Degenerate meridian line. At the poles longitude is arbitrary;
        // return 0 and the geometrically correct latitude/height.
        let sign = if z_m >= 0.0 { 1.0 } else { -1.0 };
        let b = WGS84_A_M * (1.0 - WGS84_F);
        let latitude_deg = sign * 90.0;
        let altitude_m = z_m.abs() - b;
        return (latitude_deg, 0.0, altitude_m);
    }

    // Start with the geocentric latitude; iterate on geodetic latitude.
    let mut phi = z_m.atan2(p);
    for _ in 0..ITERATIONS {
        let sin_phi = phi.sin();
        let n = WGS84_A_M / (1.0 - WGS84_E2 * sin_phi * sin_phi).sqrt();
        phi = (z_m + WGS84_E2 * n * sin_phi).atan2(p);
    }

    let sin_phi = phi.sin();
    let n = WGS84_A_M / (1.0 - WGS84_E2 * sin_phi * sin_phi).sqrt();
    let altitude_m = p / phi.cos() - n;
    (phi * RAD_TO_DEG, longitude_deg, altitude_m)
}

/// Great-circle (spherical) distance in metres between two lat/lon points.
///
/// Haversine formulation, numerically stable for short and antipodal cases.
/// Uses [`MEAN_EARTH_RADIUS_M`]; see the module note about ellipsoidal error.
pub fn great_circle_distance_m(lat1_deg: f64, lon1_deg: f64, lat2_deg: f64, lon2_deg: f64) -> f64 {
    let phi1 = lat1_deg * DEG_TO_RAD;
    let phi2 = lat2_deg * DEG_TO_RAD;
    let d_phi = phi2 - phi1;
    let d_lambda = (lon2_deg - lon1_deg) * DEG_TO_RAD;

    let s_phi = (d_phi * 0.5).sin();
    let s_lambda = (d_lambda * 0.5).sin();
    let a = (s_phi * s_phi + phi1.cos() * phi2.cos() * s_lambda * s_lambda).clamp(0.0, 1.0);
    2.0 * MEAN_EARTH_RADIUS_M * a.sqrt().asin()
}

/// Initial great-circle bearing (true, degrees clockwise from north) when
/// travelling from point 1 to point 2.
///
/// For coincident points the formula is indeterminate; `0.0` is returned.
pub fn initial_bearing_deg(lat1_deg: f64, lon1_deg: f64, lat2_deg: f64, lon2_deg: f64) -> f64 {
    let phi1 = lat1_deg * DEG_TO_RAD;
    let phi2 = lat2_deg * DEG_TO_RAD;
    let d_lambda = (lon2_deg - lon1_deg) * DEG_TO_RAD;

    let y = d_lambda.sin() * phi2.cos();
    let x = phi1.cos() * phi2.sin() - phi1.sin() * phi2.cos() * d_lambda.cos();
    normalize_bearing_deg(y.atan2(x) * RAD_TO_DEG)
}

/// Point reached by travelling `distance_m` along the initial great circle
/// `bearing_deg` (true) from `(latitude_deg, longitude_deg)`.
///
/// Negative distances travel in the reciprocal direction. Longitude of the
/// result is wrapped to `[-180, 180)`.
pub fn destination_point_m(
    latitude_deg: f64,
    longitude_deg: f64,
    bearing_deg: f64,
    distance_m: f64,
) -> (f64, f64) {
    let phi1 = latitude_deg * DEG_TO_RAD;
    let lambda1 = longitude_deg * DEG_TO_RAD;
    let theta = bearing_deg * DEG_TO_RAD;
    let delta = distance_m / MEAN_EARTH_RADIUS_M; // angular distance (rad)

    let sin_phi1 = phi1.sin();
    let cos_phi1 = phi1.cos();
    let cos_delta = delta.cos();
    let sin_delta = delta.sin();

    let phi2 = (sin_phi1 * cos_delta + cos_phi1 * sin_delta * theta.cos()).asin();
    let lambda2 =
        lambda1 + (theta.sin() * sin_delta * cos_phi1).atan2(cos_delta - sin_phi1 * phi2.sin());

    (phi2 * RAD_TO_DEG, wrap_longitude_deg(lambda2 * RAD_TO_DEG))
}

/// Signed cross-track error (metres) of `point` relative to the great circle
/// through `start` and `end`.
///
/// **Sign convention (aviation):** positive means the point lies to the
/// **right** of the path from `start` to `end` (so a left correction is
/// needed), negative means it lies to the left. Zero means on the great
/// circle. This follows directly from `sin(bearing_to_point - bearing_of_track)`.
///
/// The result is the perpendicular distance to the infinite great circle,
/// not to the finite segment; use [`along_track_distance_m`] to detect
/// points past either end.
pub fn cross_track_error_m(
    start_lat_deg: f64,
    start_lon_deg: f64,
    end_lat_deg: f64,
    end_lon_deg: f64,
    point_lat_deg: f64,
    point_lon_deg: f64,
) -> f64 {
    let angular_13 =
        great_circle_distance_m(start_lat_deg, start_lon_deg, point_lat_deg, point_lon_deg)
            / MEAN_EARTH_RADIUS_M;
    let bearing_13 =
        initial_bearing_deg(start_lat_deg, start_lon_deg, point_lat_deg, point_lon_deg)
            * DEG_TO_RAD;
    let bearing_12 =
        initial_bearing_deg(start_lat_deg, start_lon_deg, end_lat_deg, end_lon_deg) * DEG_TO_RAD;

    let angular_xt = (angular_13.sin() * (bearing_13 - bearing_12).sin()).asin();
    MEAN_EARTH_RADIUS_M * angular_xt
}

/// Non-negative along-track distance (metres) from `start` to the point's
/// projection on the great circle through `start` and `end`.
///
/// Complement to [`cross_track_error_m`]. Because the projection is onto the
/// great circle, the returned value saturates at half the Earth circumference
/// and does not indicate whether the point is beyond `end`.
pub fn along_track_distance_m(
    start_lat_deg: f64,
    start_lon_deg: f64,
    end_lat_deg: f64,
    end_lon_deg: f64,
    point_lat_deg: f64,
    point_lon_deg: f64,
) -> f64 {
    let angular_13 =
        great_circle_distance_m(start_lat_deg, start_lon_deg, point_lat_deg, point_lon_deg)
            / MEAN_EARTH_RADIUS_M;
    let angular_xt = cross_track_error_m(
        start_lat_deg,
        start_lon_deg,
        end_lat_deg,
        end_lon_deg,
        point_lat_deg,
        point_lon_deg,
    ) / MEAN_EARTH_RADIUS_M;
    let ratio = (angular_13.cos() / angular_xt.cos()).clamp(-1.0, 1.0);
    MEAN_EARTH_RADIUS_M * ratio.acos()
}
