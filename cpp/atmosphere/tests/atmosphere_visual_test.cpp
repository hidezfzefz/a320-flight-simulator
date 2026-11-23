/*
 * Standalone self-test for the D2 visual solar helper in
 * cpp/atmosphere/include/atmosphere_math.hpp (header-only, not part of the
 * frozen C ABI and not compiled into the CTest suite by CMake).
 *
 * Build and run from the repository root:
 *   g++ -std=c++17 -O2 -Icpp/atmosphere/include -Icpp/include \
 *       cpp/atmosphere/tests/atmosphere_visual_test.cpp \
 *       -o /tmp/atmosphere_visual_test && /tmp/atmosphere_visual_test
 *
 * Proves the C++ helper mirrors rust/weather/src/visual.rs for the documented
 * reference points, is deterministic, and is finite-guarded.
 */
#include "atmosphere_math.hpp"

#include <cmath>
#include <cstdio>
#include <limits>

using a320::atmosphere_visual::sun_position;

static int failures = 0;
static void check(bool ok, const char* what) {
    if (!ok) {
        std::fprintf(stderr, "FAIL: %s\n", what);
        ++failures;
    }
}
static void near(double actual, double expected, double tol, const char* what) {
    const bool ok = std::isfinite(actual) && std::fabs(actual - expected) <= tol;
    if (!ok) {
        std::fprintf(stderr, "FAIL: %s (got %.12g, expected %.12g)\n",
                     what, actual, expected);
        ++failures;
    }
}

int main() {
    const double noon = 12.0 * 3600.0;

    // Equator / equinox sanity points, shared with the Rust sun_angle_sanity
    // test: sunrise 06:00, zenith 12:00, sunset 18:00, nadir 00:00.
    const auto sunrise = sun_position(6.0 * 3600.0, 0.0, 81.0);
    const auto zenith = sun_position(noon, 0.0, 81.0);
    const auto sunset = sun_position(18.0 * 3600.0, 0.0, 81.0);
    const auto night = sun_position(0.0, 0.0, 81.0);
    near(sunrise.elevation_rad, 0.0, 1e-9, "equator equinox sunrise elevation");
    near(zenith.elevation_rad, 1.5707963267948966, 1e-9, "zenith elevation");
    near(sunset.elevation_rad, 0.0, 1e-9, "equator equinox sunset elevation");
    near(night.elevation_rad, -1.5707963267948966, 1e-9, "night nadir elevation");
    near(sunrise.azimuth_rad, 1.5707963267948966, 1e-9, "sunrise azimuth (east)");
    near(sunset.azimuth_rad, 4.7123889803846897, 1e-9, "sunset azimuth (west)");

    // KSFO, northern summer, solar noon: reference values from the Rust model.
    const auto ksfo = sun_position(noon, 37.619806, 172.0);
    near(ksfo.elevation_rad, 1.3233082364, 1e-8, "KSFO summer noon elevation");
    near(ksfo.azimuth_rad, 3.1415926536, 1e-8, "KSFO noon azimuth (south)");
    near(ksfo.direction_ned[0], -0.2449693609, 1e-8, "KSFO noon direction north");
    near(ksfo.direction_ned[2], -0.9695308207, 1e-8, "KSFO noon direction down");
    check(ksfo.daylight_factor == 1.0, "KSFO noon daylight factor");

    // A second, non-degenerate reference point shared with the Rust test.
    const auto pre_dawn = sun_position(2.0 * 3600.0, 37.619806, 172.0);
    near(pre_dawn.elevation_rad, -0.3968752360, 1e-8, "pre-dawn elevation");
    near(pre_dawn.azimuth_rad, 0.5205998552, 1e-8, "pre-dawn azimuth");
    near(pre_dawn.direction_ned[0], 0.8000914564, 1e-8, "pre-dawn direction north");
    near(pre_dawn.direction_ned[1], 0.4587393238, 1e-8, "pre-dawn direction east");
    near(pre_dawn.direction_ned[2], 0.3865383476, 1e-8, "pre-dawn direction down");

    // Unit length and the down/elevation relationship.
    const double norm = std::sqrt(ksfo.direction_ned[0] * ksfo.direction_ned[0]
                                  + ksfo.direction_ned[1] * ksfo.direction_ned[1]
                                  + ksfo.direction_ned[2] * ksfo.direction_ned[2]);
    near(norm, 1.0, 1e-12, "direction is a unit vector");
    near(ksfo.direction_ned[2], -std::sin(ksfo.elevation_rad), 1e-12,
         "down component is -sin(elevation)");

    // Determinism and guarded inputs.
    const auto again = sun_position(noon, 37.619806, 172.0);
    check(again.elevation_rad == ksfo.elevation_rad
          && again.azimuth_rad == ksfo.azimuth_rad
          && again.direction_ned[0] == ksfo.direction_ned[0],
          "repeated calls are bit-identical");
    const auto guarded = sun_position(std::numeric_limits<double>::quiet_NaN(),
                                      std::numeric_limits<double>::infinity(),
                                      std::numeric_limits<double>::quiet_NaN());
    for (double v : guarded.direction_ned) { check(std::isfinite(v), "guarded direction finite"); }
    check(std::isfinite(guarded.elevation_rad) && std::isfinite(guarded.azimuth_rad),
          "guarded angles finite");

    if (failures == 0) {
        std::printf("atmosphere_visual_test: all checks passed\n");
        return 0;
    }
    std::fprintf(stderr, "atmosphere_visual_test: %d check(s) failed\n", failures);
    return 1;
}
