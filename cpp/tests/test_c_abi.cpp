/*
 * Native tests for the frozen C ABI itself (cpp/include/a320_ffi.h).
 *
 * Proves: version/config accessors, null and invalid-argument handling,
 * the reset-before-step requirement, and that a step from a parked state
 * returns finite derived outputs. This locks down the Rust<->C++ contract
 * independently of the Rust wrapper.
 */
#include "a320_internal.hpp"
#include "test_support.hpp"

#include <cmath>
#include <cstring>

using namespace a320;

int main() {
    // ---- Frozen ABI layout ------------------------------------------------
    CHECK(sizeof(A320PhysicsState) == 688);
    CHECK(sizeof(A320Config) == 168);
    CHECK(A320_FFI_API_VERSION == 1);

    // ---- Library metadata -------------------------------------------------
    CHECK(a320_api_version() == A320_FFI_API_VERSION);
    CHECK(a320_version_string() != nullptr);
    CHECK(std::strlen(a320_version_string()) > 0);

    // ---- Config default accessor -----------------------------------------
    A320Config cfg{};
    CHECK(a320_config_default(&cfg) == A320_OK);
    CHECK(a320_config_default(nullptr) == A320_ERR_NULL_POINTER);
    CHECK(cfg.mass_empty_kg > 0.0);
    CHECK(cfg.wing_area_m2 > 0.0);
    CHECK(cfg.thrust_max_per_engine_n > 0.0);
    CHECK(cfg.cl_max_landing > cfg.cl_max_clean);

    // ---- Handle lifecycle and argument validation ------------------------
    A320Handle *h = a320_create(&cfg);
    CHECK(h != nullptr);
    a320_destroy(nullptr); // documented as safe

    A320PhysicsState s{};
    std::memset(&s, 0, sizeof(s));
    s.quat[0] = 1.0;
    s.gear_position = 1.0;
    s.on_ground = 1;
    s.mass_kg = 64000.0;
    s.inertia[0] = 1.4e6;
    s.inertia[1] = 3.1e6;
    s.inertia[2] = 4.1e6;
    s.rho_kg_m3 = 1.225;
    s.temperature_k = 288.15;
    s.pressure_pa = 101325.0;
    s.speed_of_sound = 340.29;

    CHECK(a320_step(h, &s, 1.0 / 120.0) == A320_ERR_NOT_INITIALIZED);
    CHECK(a320_reset(h, &s) == A320_OK);
    CHECK(a320_reset(nullptr, &s) == A320_ERR_NULL_POINTER);
    CHECK(a320_reset(h, nullptr) == A320_ERR_NULL_POINTER);

    CHECK(a320_step(nullptr, &s, 1.0 / 120.0) == A320_ERR_NULL_POINTER);
    CHECK(a320_step(h, nullptr, 1.0 / 120.0) == A320_ERR_NULL_POINTER);
    CHECK(a320_step(h, &s, 0.0) == A320_ERR_INVALID_ARG);
    CHECK(a320_step(h, &s, -0.01) == A320_ERR_INVALID_ARG);
    CHECK(a320_step(h, &s, 0.1001) == A320_ERR_INVALID_ARG);

    CHECK(a320_set_engine_control(h, -1, 1, 1, 1) == A320_ERR_INVALID_ARG);
    CHECK(a320_set_engine_control(h, 2, 1, 1, 1) == A320_ERR_INVALID_ARG);
    CHECK(a320_set_engine_control(h, 0, 1, 1, 1) == A320_OK);
    CHECK(a320_set_engine_control(h, 1, 1, 1, 1) == A320_OK);

    // ---- A real step returns finite outputs ------------------------------
    CHECK(a320_step(h, &s, 1.0 / 120.0) == A320_OK);
    CHECK(std::isfinite(s.qbar_pa));
    CHECK(std::isfinite(s.lift_n));
    CHECK(std::isfinite(s.tas_m_s));
    CHECK(s.position_ned[0] == s.position_ned[0]); // not NaN
    for (int i = 0; i < 2; ++i) {
        CHECK(std::isfinite(s.n1[i]));
        CHECK(std::isfinite(s.thrust_n[i]));
    }

    a320_destroy(h);
    return a320test::finish("c_abi");
}
