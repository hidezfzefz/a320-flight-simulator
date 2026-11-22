/*
 * test_support.hpp -- tiny dependency-free assertion helper for native C++
 * tests. Each C++ test source file becomes its own CTest executable via
 * cpp/CMakeLists.txt, so this header is intentionally header-only.
 */
#ifndef A320_TEST_SUPPORT_HPP
#define A320_TEST_SUPPORT_HPP

#include <cmath>
#include <cstdio>
#include <string>

namespace a320test {

inline int checks = 0;
inline int failures = 0;

inline void report(bool ok, const char *file, int line, const std::string &what) {
    ++checks;
    if (!ok) {
        ++failures;
        std::fprintf(stderr, "  FAIL %s:%d: %s\n", file, line, what.c_str());
    }
}

inline bool near(double a, double b, double tol) {
    if (std::isnan(a) || std::isnan(b)) return false;
    return std::fabs(a - b) <= tol;
}

inline int finish(const char *name) {
    if (failures == 0) {
        std::printf("PASS %s (%d checks)\n", name, checks);
        return 0;
    }
    std::fprintf(stderr, "FAIL %s (%d/%d checks failed)\n", name, failures, checks);
    return 1;
}

} // namespace a320test

#define CHECK(cond) \
    ::a320test::report(static_cast<bool>(cond), __FILE__, __LINE__, #cond)

#define CHECK_NEAR(a, b, tol) do { \
    const double _a = (a); \
    const double _b = (b); \
    const double _t = (tol); \
    ::a320test::report(::a320test::near(_a, _b, _t), __FILE__, __LINE__, \
        std::string(#a " ~= " #b " (tol=" #tol ") got ") + \
        std::to_string(_a) + ", expected " + std::to_string(_b)); \
} while (0)

#define CHECK_FINITE(x) \
    ::a320test::report(std::isfinite(static_cast<double>(x)), __FILE__, __LINE__, \
                       std::string(#x " is finite (got ") + std::to_string(static_cast<double>(x)) + ")")

#endif // A320_TEST_SUPPORT_HPP
