// Module-local visual/diagnostic helpers for the atmosphere module (D2).
//
// These functions are NOT part of the frozen C ABI or the frozen internal
// contract (cpp/include/*): they are header-only utilities in the owned
// cpp/atmosphere directory, used by diagnostics / rendering to compute a
// time-of-day sun direction. The ISA functions remain in atmosphere.cpp and
// their signatures are unchanged.
#pragma once
#include "a320_internal.hpp"

#include <algorithm>
#include <cmath>

namespace a320 {
namespace atmosphere_visual {

constexpr double kPi = 3.141592653589793238462643383279502884;
constexpr double kObliquityDeg = 23.44;
constexpr double kDegPerHour = 15.0;
constexpr double kTwilightHalfWidthRad = 6.0 * kPi / 180.0;
constexpr double kSecondsPerDay = 86400.0;

inline double finite_or(double v, double fallback) {
    return std::isfinite(v) ? v : fallback;
}

/* Renderer-only ambient daylight hint: smoothstep over elevation +/- 6 deg.
 * Not a photometric quantity and not part of any flight-model input. */
inline double daylight_factor(double elevation_rad) {
    const double t = std::clamp(
        (elevation_rad + kTwilightHalfWidthRad) / (2.0 * kTwilightHalfWidthRad),
        0.0, 1.0);
    return t * t * (3.0 - 2.0 * t);
}

/* Simplified solar position for a local observer, mirroring
 * rust/weather/src/visual.rs::solar_position exactly (same constants and
 * formulas, so C++ diagnostics and Rust renderer inputs agree).
 *
 *   declination = 23.44 deg * sin(2*pi*(284 + N)/365)     (Cooper, estimated)
 *   hour angle  = 15 deg * (local_solar_hours - 12)
 *   elevation   = asin(sin(phi)*sin(dec) + cos(phi)*cos(dec)*cos(H))
 *   azimuth     = atan2(sin(H), cos(H)*sin(phi) - tan(dec)*cos(phi)) + pi
 *   direction   = unit vector TOWARD the sun in NED axes [N, E, D]
 *
 * Defaults (latitude = 0, day = 81) are the equator at the spring equinox.
 * No longitude, equation of time, refraction or terrain shading is modelled.
 */
struct SunPosition {
    double elevation_rad;
    double azimuth_rad;
    double direction_ned[3];
    double daylight_factor;
};

inline SunPosition sun_position(double time_of_day_s,
                                double latitude_deg,
                                double day_of_year) {
    const double t = std::fmod(finite_or(time_of_day_s, 0.0), kSecondsPerDay);
    const double local_time = t < 0.0 ? t + kSecondsPerDay : t;
    const double phi = std::clamp(finite_or(latitude_deg, 0.0), -89.0, 89.0)
                       * kPi / 180.0;
    double day = std::fmod(finite_or(day_of_year, 81.0), 365.0);
    if (day < 0.0) { day += 365.0; } // match Rust f64::rem_euclid
    const double decl = kObliquityDeg * kPi / 180.0
                        * std::sin(2.0 * kPi * (284.0 + day) / 365.0);
    const double hour = kDegPerHour * kPi / 180.0
                        * (local_time / 3600.0 - 12.0);

    const double sin_elev = std::sin(phi) * std::sin(decl)
                            + std::cos(phi) * std::cos(decl) * std::cos(hour);
    const double elevation = std::asin(std::clamp(sin_elev, -1.0, 1.0));
    const double az_raw = std::atan2(std::sin(hour),
                                     std::cos(hour) * std::sin(phi)
                                     - std::tan(decl) * std::cos(phi)) + kPi;
    const double azimuth = std::fmod(az_raw, 2.0 * kPi) < 0.0
                           ? std::fmod(az_raw, 2.0 * kPi) + 2.0 * kPi
                           : std::fmod(az_raw, 2.0 * kPi);
    const double cos_elev = std::cos(elevation);

    SunPosition s;
    s.elevation_rad = elevation;
    s.azimuth_rad = azimuth;
    s.direction_ned[0] = cos_elev * std::cos(azimuth);
    s.direction_ned[1] = cos_elev * std::sin(azimuth);
    s.direction_ned[2] = -std::sin(elevation);
    s.daylight_factor = daylight_factor(elevation);
    return s;
}

} // namespace atmosphere_visual
} // namespace a320
