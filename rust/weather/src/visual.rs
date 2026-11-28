//! Renderer-facing weather inputs (D2).
//!
//! The frozen `sim_types::WeatherState` and the frozen C FFI cannot be
//! changed. This module therefore defines a **separate, read-only snapshot**
//! that the weather subsystem publishes for the rendering pipeline: sun
//! position (angles and a unit direction vector in NED), reported and
//! effective visibility, and heuristic cloud layers.
//!
//! All values are deterministic functions of configuration; no wall clock,
//! no unseeded RNG, no global state. The solar model is an intentionally
//! simplified, documented approximation — **not** an ephemeris.

use std::f64::consts::PI;

use crate::CloudLayer;

/// Seconds in one solar day (time-of-day input is seconds since midnight).
const SECONDS_PER_DAY: f64 = 86_400.0;
/// Mean obliquity used by Cooper's declination approximation (degrees).
const OBLIQUITY_DEG: f64 = 23.44;
/// Degrees of solar hour angle per hour.
const DEG_PER_HOUR: f64 = 15.0;
/// Civil-twilight half-width used to fade daylight (degrees).
const TWILIGHT_HALF_WIDTH_RAD: f64 = 6.0 * PI / 180.0;

/// Sun position, expressed for a renderer that lights a NED-world scene.
#[derive(Copy, Clone, Debug, Default, PartialEq)]
pub struct SunState {
    /// Solar elevation above the horizon, radians (−π/2 .. +π/2).
    pub elevation_rad: f64,
    /// Solar azimuth clockwise from true north, radians [0, 2π).
    pub azimuth_rad: f64,
    /// Unit vector **toward** the sun in NED axes `[north, east, down]`.
    /// `down` is negative when the sun is above the horizon.
    pub direction_ned: [f64; 3],
    /// Visual daylight fade, 0 (night) .. 1 (day), from a smoothstep over
    /// solar elevation ±6°. Renderer hint, not a photometric quantity.
    pub daylight_factor: f64,
}

/// Complete renderer-facing weather snapshot. Separate from the frozen
/// `sim_types::WeatherState`; no `AircraftState` field is added or changed.
#[derive(Copy, Clone, Debug, Default, PartialEq)]
pub struct RenderWeatherState {
    pub sun: SunState,
    /// Reported meteorological visibility, metres (exact `set_visibility`).
    pub visibility_m: f64,
    /// Visibility reduced by precipitation and darkness, metres.
    pub effective_visibility_m: f64,
    /// Lowest heuristic cloud base, metres MSL.
    pub cloud_base_m: f64,
    /// Three heuristic cloud layers (low / mid / high).
    pub cloud_layers: [CloudLayer; 3],
    /// Ambient sky brightness hint, 0..1 (currently the sun daylight factor).
    pub sky_ambient_factor: f64,
    pub precipitation_mm_h: f64,
}

fn finite_or(v: f64, fallback: f64) -> f64 {
    if v.is_finite() {
        v
    } else {
        fallback
    }
}

/// Simplified solar position for a local observer.
///
/// - Declination: Cooper's approximation `δ = 23.44°·sin(2π(284+N)/365)`
///   (`N` = day of year). **Estimated**, accurate to roughly ±1–2°.
/// - Hour angle: `H = 15°·(local_solar_hours − 12)`; solar time is taken
///   directly from the time-of-day input. No longitude, equation of time or
///   refraction is modelled (documented approximation).
/// - Elevation: `asin(sinφ·sinδ + cosφ·cosδ·cosH)`.
/// - Azimuth: `atan2(sinH, cosH·sinφ − tanδ·cosφ) + π`, clockwise from north.
/// - `daylight_factor`: smoothstep over elevation in [−6°, +6°] (visual hint).
///
/// Default inputs (`latitude = 0`, `day_of_year = 81`) give an equinox at the
/// equator: sunrise 06:00, zenith 12:00, sunset 18:00. Inputs are clamped /
/// wrapped so the result is always finite.
pub fn solar_position(time_of_day_s: f64, latitude_deg: f64, day_of_year: f64) -> SunState {
    let t = finite_or(time_of_day_s, 0.0).rem_euclid(SECONDS_PER_DAY);
    // Avoid the poles where tan(declination) becomes ill-conditioned.
    let lat_deg = finite_or(latitude_deg, 0.0).clamp(-89.0, 89.0);
    let day = finite_or(day_of_year, 81.0).rem_euclid(365.0);
    let phi = lat_deg * PI / 180.0;
    let decl = OBLIQUITY_DEG * PI / 180.0 * (2.0 * PI * (284.0 + day) / 365.0).sin();

    // Local solar noon is 12:00; no longitude or equation-of-time correction.
    let hour_angle = DEG_PER_HOUR * PI / 180.0 * (t / 3600.0 - 12.0);

    let sin_elev = phi.sin() * decl.sin() + phi.cos() * decl.cos() * hour_angle.cos();
    let elevation_rad = sin_elev.clamp(-1.0, 1.0).asin();

    let az_raw = hour_angle
        .sin()
        .atan2(hour_angle.cos() * phi.sin() - decl.tan() * phi.cos())
        + PI;
    let azimuth_rad = az_raw.rem_euclid(2.0 * PI);

    let cos_elev = elevation_rad.cos();
    let direction_ned = [
        cos_elev * azimuth_rad.cos(),
        cos_elev * azimuth_rad.sin(),
        -elevation_rad.sin(),
    ];

    let twilight_t = ((elevation_rad + TWILIGHT_HALF_WIDTH_RAD) / (2.0 * TWILIGHT_HALF_WIDTH_RAD))
        .clamp(0.0, 1.0);
    let daylight_factor = twilight_t * twilight_t * (3.0 - 2.0 * twilight_t);

    SunState {
        elevation_rad,
        azimuth_rad,
        direction_ned,
        daylight_factor,
    }
}

/// Ambient daylight fraction implied by a solar elevation (radians).
pub fn daylight_from_elevation(elevation_rad: f64) -> f64 {
    let t = ((elevation_rad + TWILIGHT_HALF_WIDTH_RAD) / (2.0 * TWILIGHT_HALF_WIDTH_RAD))
        .clamp(0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::FRAC_PI_2;

    const NOON: f64 = 12.0 * 3600.0;

    #[test]
    fn equinox_cardinal_times_match_the_documented_sanity_points() {
        let sunrise = solar_position(6.0 * 3600.0, 0.0, 81.0);
        let noon = solar_position(NOON, 0.0, 81.0);
        let sunset = solar_position(18.0 * 3600.0, 0.0, 81.0);
        let midnight = solar_position(0.0, 0.0, 81.0);
        assert!(sunrise.elevation_rad.abs() < 1e-6);
        assert!((noon.elevation_rad - FRAC_PI_2).abs() < 1e-6);
        assert!(sunset.elevation_rad.abs() < 1e-6);
        assert!((midnight.elevation_rad + FRAC_PI_2).abs() < 1e-6);
        assert!((sunrise.azimuth_rad - PI / 2.0).abs() < 1e-6);
        assert!((sunset.azimuth_rad - 3.0 * PI / 2.0).abs() < 1e-6);
        // At the equator/equinox zenith the azimuth is degenerate; only the
        // direction (straight up) is meaningful there.
        assert!(noon.direction_ned[0].abs() < 1e-6);
        assert!(noon.direction_ned[1].abs() < 1e-6);
        assert!((noon.direction_ned[2] + 1.0).abs() < 1e-6);
    }

    #[test]
    fn direction_is_unit_and_consistent_with_elevation() {
        for (t, lat, day) in [
            (NOON, 37.619806, 81.0),
            (6.0 * 3600.0, 37.619806, 172.0),
            (21.0 * 3600.0, -33.0, 355.0),
            (0.0, 0.0, 81.0),
        ] {
            let s = solar_position(t, lat, day);
            let norm = s.direction_ned.iter().map(|x| x * x).sum::<f64>().sqrt();
            assert!((norm - 1.0).abs() < 1e-12, "not a unit vector: {s:?}");
            assert!((s.direction_ned[2] + s.elevation_rad.sin()).abs() < 1e-12);
            assert!((0.0..2.0 * PI).contains(&s.azimuth_rad));
            assert!(s.direction_ned.iter().all(|x| x.is_finite()));
        }
    }

    #[test]
    fn seasonal_and_latitude_effects_have_the_expected_sign() {
        let lat = 37.619806; // KSFO
        let summer = solar_position(NOON, lat, 172.0).elevation_rad;
        let equinox = solar_position(NOON, lat, 81.0).elevation_rad;
        let winter = solar_position(NOON, lat, 355.0).elevation_rad;
        assert!(
            summer > equinox && equinox > winter,
            "{summer} {equinox} {winter}"
        );
        // KSFO noon sun is to the south in all three seasons.
        for day in [81.0, 172.0, 355.0] {
            let s = solar_position(NOON, lat, day);
            assert!(s.direction_ned[0] < 0.0, "noon sun should be south: {s:?}");
        }
    }

    #[test]
    fn daylight_factor_is_bounded_and_monotone_at_dawn() {
        let night = solar_position(0.0, 37.619806, 81.0);
        let dawn = solar_position(6.0 * 3600.0, 37.619806, 81.0);
        let day = solar_position(NOON, 37.619806, 81.0);
        assert_eq!(night.daylight_factor, 0.0);
        assert!((dawn.daylight_factor - 0.5).abs() < 1e-9);
        assert_eq!(day.daylight_factor, 1.0);
        assert_eq!(
            daylight_from_elevation(night.elevation_rad),
            night.daylight_factor
        );
    }

    #[test]
    fn ksfo_reference_values_are_pinned_for_cpp_parity() {
        // The same two points are asserted in
        // cpp/atmosphere/tests/atmosphere_visual_test.cpp.
        let noon = solar_position(NOON, 37.619806, 172.0);
        assert!((noon.elevation_rad - 1.3233082364).abs() < 1e-9);
        assert!((noon.azimuth_rad - PI).abs() < 1e-9);
        assert!((noon.direction_ned[0] + 0.2449693609).abs() < 1e-8);
        assert!((noon.direction_ned[2] + 0.9695308207).abs() < 1e-8);

        let pre_dawn = solar_position(2.0 * 3600.0, 37.619806, 172.0);
        assert!((pre_dawn.elevation_rad + 0.3968752360).abs() < 1e-9);
        assert!((pre_dawn.azimuth_rad - 0.5205998552).abs() < 1e-9);
        assert!((pre_dawn.direction_ned[0] - 0.8000914564).abs() < 1e-8);
        assert!((pre_dawn.direction_ned[1] - 0.4587393238).abs() < 1e-8);
        assert!((pre_dawn.direction_ned[2] - 0.3865383476).abs() < 1e-8);
    }

    #[test]
    fn sun_is_site_specific_for_both_shipped_airports() {
        // KSFO (37.619806 N) and EGLL (51.470748 N) must light a scene
        // differently at the same time of year. Longitude is deliberately not
        // modelled (documented approximation); callers only need to forward
        // the selected airport's latitude via `Weather::set_sun_location`.
        let ksfo = solar_position(NOON, 37.619806, 172.0);
        let egll = solar_position(NOON, 51.470748, 172.0);
        assert!(egll.elevation_rad < ksfo.elevation_rad);
        assert_ne!(egll.direction_ned, ksfo.direction_ned);
        assert!((ksfo.elevation_rad - 1.3233082364).abs() < 1e-9);
        assert!(egll.daylight_factor == 1.0);
        assert_eq!(egll, solar_position(NOON, 51.470748, 172.0));
    }

    #[test]
    fn solar_inputs_are_finite_guarded_and_repeatable() {
        let a = solar_position(f64::NAN, f64::INFINITY, f64::NEG_INFINITY);
        let b = solar_position(0.0, 0.0, 81.0);
        assert_eq!(a, b);
        let c = solar_position(NOON + 86_400.0, 37.0, 81.0); // wraps by one day
        let d = solar_position(NOON, 37.0, 81.0);
        assert_eq!(c, d);
    }
}
