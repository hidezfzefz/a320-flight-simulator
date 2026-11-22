/*
 * Native tests for the ISA atmosphere model (cpp/atmosphere).
 *
 * Proves: sea-level and 10 km ISA values, dynamic pressure, and the
 * pressure<->altitude inverse relationship. These are standard-atmosphere
 * reference numbers, not invented aircraft performance data.
 */
#include "a320_internal.hpp"
#include "test_support.hpp"

#include <cmath>

using namespace a320;

int main() {
    // ---- ISA at sea level -------------------------------------------------
    const AtmosphereSample sl = isa_atmosphere(0.0);
    CHECK_NEAR(sl.temperature, 288.15, 1e-6);
    CHECK_NEAR(sl.pressure, 101325.0, 0.5);
    CHECK_NEAR(sl.density, 1.225, 1e-3);
    CHECK_NEAR(sl.speed_of_sound, 340.29, 0.05);

    // ---- ISA at 10 000 m (troposphere) -----------------------------------
    const AtmosphereSample h10 = isa_atmosphere(10000.0);
    CHECK_NEAR(h10.temperature, 223.15, 1e-6);
    CHECK_NEAR(h10.pressure, 26436.0, 60.0);
    CHECK_NEAR(h10.density, 0.4135, 5e-3);
    CHECK_NEAR(h10.speed_of_sound, 299.5, 0.5);

    // Monotone decrease of pressure/density with altitude in the troposphere.
    CHECK(isa_atmosphere(1000.0).pressure < sl.pressure);
    CHECK(isa_atmosphere(1000.0).density < sl.density);
    CHECK(isa_atmosphere(9000.0).pressure > h10.pressure);

    // Above the tropopause the ISA temperature is constant (isothermal).
    CHECK_NEAR(isa_atmosphere(12000.0).temperature,
               isa_atmosphere(11000.0).temperature, 1e-9);
    CHECK(isa_atmosphere(12000.0).pressure < isa_atmosphere(11000.0).pressure);

    // ---- Dynamic pressure -------------------------------------------------
    CHECK_NEAR(dynamic_pressure(1.225, 0.0), 0.0, 1e-12);
    CHECK_NEAR(dynamic_pressure(1.225, 100.0), 6125.0, 1e-6);
    CHECK(dynamic_pressure(1.225, 200.0) > dynamic_pressure(1.225, 100.0));
    CHECK(dynamic_pressure(0.5, 100.0) < dynamic_pressure(1.225, 100.0));

    // ---- Pressure altitude round trip ------------------------------------
    CHECK_NEAR(pressure_altitude_m(sl.pressure), 0.0, 0.5);
    CHECK_NEAR(pressure_altitude_m(isa_atmosphere(5000.0).pressure), 5000.0, 1.0);
    CHECK_NEAR(pressure_altitude_m(h10.pressure), 10000.0, 1.0);
    CHECK_NEAR(pressure_altitude_m(-1.0), 0.0, 1e-12);

    // ---- Caller-supplied sea-level reference is honoured -----------------
    const AtmosphereSample hot = isa_atmosphere(0.0, 100000.0, 300.0);
    CHECK_NEAR(hot.pressure, 100000.0, 1e-6);
    CHECK_NEAR(hot.temperature, 300.0, 1e-9);

    return a320test::finish("atmosphere");
}
