/*
 * Native tests for the quaternion helpers in a320_internal.hpp (implemented
 * in cpp/flight_dynamics/src/flight_model.cpp).
 *
 * Proves: normalization, identity behaviour, body<->NED rotation round trip,
 * Euler round trip and rate integration.
 */
#include "a320_internal.hpp"
#include "test_support.hpp"

#include <cmath>

using namespace a320;

static double norm(const Quat &q) {
    return std::sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
}

static bool same_vec(const Vec3 &a, const Vec3 &b, double tol) {
    return a320test::near(a.x, b.x, tol) &&
           a320test::near(a.y, b.y, tol) &&
           a320test::near(a.z, b.z, tol);
}

int main() {
    // ---- Identity ---------------------------------------------------------
    const Vec3 v{1.2, -3.4, 5.6};
    CHECK(same_vec(quat_rotate(Quat{}, v), v, 1e-12));
    CHECK(same_vec(quat_conjugate_rotate(Quat{}, v), v, 1e-12));

    const Quat id = euler_to_quat(0.0, 0.0, 0.0);
    CHECK_NEAR(id.w, 1.0, 1e-12);
    CHECK_NEAR(norm(id), 1.0, 1e-12);

    // ---- Normalization ----------------------------------------------------
    const Quat scaled{2.0, -4.0, 6.0, -8.0}; // norm = sqrt(120)
    const Quat unit = quat_normalize(scaled);
    CHECK_NEAR(norm(unit), 1.0, 1e-12);
    CHECK_NEAR(unit.w, scaled.w / std::sqrt(120.0), 1e-12);
    CHECK_NEAR(quat_normalize(Quat{0.0, 0.0, 0.0, 0.0}).w, 1.0, 1e-12);

    // ---- Body -> NED -> body round trip ----------------------------------
    const Quat q = euler_to_quat(0.30, -0.20, 1.10); // roll, pitch, yaw rad
    CHECK_NEAR(norm(q), 1.0, 1e-12);
    const Vec3 ned = quat_rotate(q, v);
    CHECK(!same_vec(ned, v, 1e-6)); // the chosen attitude is non-trivial
    CHECK(same_vec(quat_conjugate_rotate(q, ned), v, 1e-12));
    CHECK(same_vec(quat_rotate(quat_multiply(q, Quat{1.0, 0.0, 0.0, 0.0}), v),
                   ned, 1e-12));

    // Rotation preserves vector length.
    const double len = std::sqrt(v.x * v.x + v.y * v.y + v.z * v.z);
    CHECK_NEAR(std::sqrt(ned.x * ned.x + ned.y * ned.y + ned.z * ned.z), len, 1e-12);

    // ---- Euler round trip -------------------------------------------------
    double phi = 0.0, theta = 0.0, psi = 0.0;
    quat_to_euler(q, phi, theta, psi);
    CHECK_NEAR(phi, 0.30, 1e-9);
    CHECK_NEAR(theta, -0.20, 1e-9);
    CHECK_NEAR(psi, 1.10, 1e-9);

    // ---- Rate integration -------------------------------------------------
    const Vec3 zero_rate{0.0, 0.0, 0.0};
    CHECK(same_vec(quat_rotate(integrate_quaternion(q, zero_rate, 1.0), v),
                   ned, 1e-12));
    const Quat spun = integrate_quaternion(Quat{}, Vec3{0.0, 0.0, 1.0}, 0.5);
    CHECK_NEAR(norm(spun), 1.0, 1e-12);
    CHECK_NEAR(spun.w, std::cos(0.25), 1e-12);
    CHECK_NEAR(spun.z, std::sin(0.25), 1e-12);

    return a320test::finish("quaternion");
}
