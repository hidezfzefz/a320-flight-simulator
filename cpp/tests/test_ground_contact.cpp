/*
 * Native tests for apply_ground_contact (cpp/ground_physics).
 *
 * Proves: penetration of the runway is corrected to the static contact height,
 * descent rate is cancelled, the contact mask / compression are set, gear-up
 * is airborne, and wheel braking removes forward speed.
 *
 * NED convention: z is positive DOWN and `ground_elevation_m` is height above
 * the datum (positive up), so the runway plane in NED z is -ground_elevation
 * and a resting CG sits at
 *   contact_z = -ground_elevation - gear_height + static_sag
 * i.e. above the runway (smaller z). Strut travel beyond static sag is
 * 0.35 - 0.12 m. These are documented estimates in ground.cpp, not type data.
 */
#include "a320_internal.hpp"
#include "test_support.hpp"

#include <cmath>

using namespace a320;

namespace {
constexpr double kStaticSagM = 0.12;
constexpr double kMaxStrokeM = 0.35;

A320Config config() {
    A320Config cfg{};
    a320_config_default(&cfg);
    return cfg;
}

double contact_z(const A320Config &cfg, double elevation) {
    return -elevation - cfg.gear_height_m + kStaticSagM;
}

A320PhysicsState on_runway(const A320Config &cfg, double forward_speed,
                           double sink_rate, double elevation = 0.0) {
    A320PhysicsState s{};
    s.quat[0] = 1.0;
    s.gear_position = 1.0;
    s.ground_elevation_m = elevation;
    s.mass_kg = 64000.0;
    s.position_ned[0] = 0.0;
    s.position_ned[2] = contact_z(cfg, elevation) + 3.0; // 3 m penetration
    s.velocity_ned[0] = forward_speed;
    s.velocity_ned[2] = sink_rate; // positive = descending
    s.on_ground = 1;
    return s;
}
} // namespace

int main() {
    const A320Config cfg = config();
    const double rest_z = contact_z(cfg, 0.0);
    const double max_pen = kMaxStrokeM - kStaticSagM;

    // ---- Penetration is corrected and descent is arrested ----------------
    A320PhysicsState s = on_runway(cfg, 10.0, 4.0);
    apply_ground_contact(s, cfg, 1.0 / 120.0);
    CHECK_NEAR(s.position_ned[2], rest_z + max_pen, 1e-9);
    CHECK(s.velocity_ned[2] < 0.0);        // descent cancelled, small rebound
    CHECK(s.velocity_ned[2] > -2.0);
    CHECK(s.on_ground == 1);
    CHECK(s.contact == 7);                 // nose + both main gear
    CHECK(s.gear_compression[0] > 0.0);
    CHECK(s.gear_compression[1] > 0.0);
    CHECK(s.gear_compression[2] > 0.0);
    CHECK(s.wheel_speed[1] > 0.0);
    CHECK(s.accel_body[0] < 0.0);          // rolling resistance
    CHECK(s.g_load >= 1.0 && s.g_load < 12.0); // landing impact load

    // Horizontal motion is retained apart from friction.
    CHECK(s.velocity_ned[0] > 9.5 && s.velocity_ned[0] <= 10.0);

    // ---- Resting on the static contact height stays in contact -----------
    s = on_runway(cfg, 0.0, 0.0);
    s.position_ned[2] = rest_z;
    apply_ground_contact(s, cfg, 1.0 / 120.0);
    CHECK(s.on_ground == 1);
    CHECK(std::abs(s.position_ned[2] - rest_z) < 1e-6);
    CHECK(std::abs(s.velocity_ned[2]) < 0.5); // small rebound only

    // ---- Gear up is not in contact ---------------------------------------
    s = on_runway(cfg, 0.0, 0.0);
    s.gear_position = 0.0;
    apply_ground_contact(s, cfg, 1.0 / 120.0);
    CHECK(s.on_ground == 0);
    CHECK(s.contact == 0);

    // ---- Runway elevation shifts the contact height ----------------------
    s = on_runway(cfg, 0.0, 2.0, 150.0);
    apply_ground_contact(s, cfg, 1.0 / 120.0);
    CHECK_NEAR(s.position_ned[2], contact_z(cfg, 150.0) + max_pen, 1e-9);
    CHECK(s.on_ground == 1);
    CHECK(s.velocity_ned[2] <= 0.0);

    // ---- Brakes remove forward speed -------------------------------------
    s = on_runway(cfg, 20.0, 0.0);
    s.position_ned[2] = rest_z;
    s.parking_brake = 1;
    for (int i = 0; i < 1000; ++i) {
        apply_ground_contact(s, cfg, 1.0 / 120.0);
        CHECK_FINITE(s.velocity_ned[0]);
    }
    CHECK_NEAR(s.velocity_ned[0], 0.0, 1e-6);
    CHECK_NEAR(s.wheel_speed[0], 0.0, 1e-6);

    // Without brakes the aircraft keeps rolling (friction only ~0.02 g).
    s = on_runway(cfg, 20.0, 0.0);
    s.position_ned[2] = rest_z;
    for (int i = 0; i < 10; ++i) apply_ground_contact(s, cfg, 1.0 / 120.0);
    CHECK(s.velocity_ned[0] > 19.0 && s.velocity_ned[0] < 20.0);

    return a320test::finish("ground_contact");
}
