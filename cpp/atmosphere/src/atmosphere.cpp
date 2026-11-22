// ISA atmosphere model. Owner: AGENT 17 (Weather & Atmosphere).
//
// Layered ISA (geopotential altitude), identical constants and layer layout to
// rust/weather/src/lib.rs so Rust physics inputs and C++ diagnostics agree:
//   0 - 11 km  : troposphere, lapse -0.0065 K/m
//   11- 20 km  : lower stratosphere (tropopause), isothermal
//   20- 32 km  : lapse +0.001 K/m
//   32- 47 km  : lapse +0.0028 K/m
//   > 47 km    : isothermal (extrapolated)
// Signatures are frozen in cpp/include/a320_internal.hpp.
#include "a320_internal.hpp"

#include <algorithm>
#include <cmath>

namespace a320 {
namespace {

constexpr double GAMMA_AIR = 1.4; /* cp/cv for dry air */
constexpr double EPS_LAPSE = 1e-12;

/* Geopotential base altitudes and temperature lapse rates dT/dh per layer. */
constexpr double H_BOUNDARIES[5] = {0.0, 11000.0, 20000.0, 32000.0, 47000.0};
constexpr double H_LAPSE[5] = {-LAPSE, 0.0, 0.001, 0.0028, 0.0};

/* Clamp to a finite, physically useful range, substituting `fallback` when
 * the input is NaN/Inf so no non-finite value can propagate into physics. */
double clamp_finite(double v, double lo, double hi, double fallback) {
    return std::isfinite(v) ? std::clamp(v, lo, hi) : fallback;
}

/* Integrate hydrostatic pressure through one constant-lapse layer:
 *   lapse != 0: p = p_b * (T/T_b)^(-g/(R*lapse))
 *   lapse == 0: p = p_b * exp(-g*dh/(R*T_b))               */
double layer_pressure(double p_base, double t_base, double lapse, double dh) {
    if (std::abs(lapse) < EPS_LAPSE) {
        return p_base * std::exp(-G0 * dh / (R_AIR * t_base));
    }
    const double t_top = t_base + lapse * dh;
    if (t_top <= 0.0 || t_base <= 0.0) {
        /* Defensive fallback. Inputs are clamped before reaching here. */
        return p_base * std::exp(-G0 * dh / (R_AIR * std::max(t_base, 1.0)));
    }
    return p_base * std::pow(t_top / t_base, -G0 / (R_AIR * lapse));
}

struct LayerBases {
    double t[5] = {0.0, 0.0, 0.0, 0.0, 0.0};
    double p[5] = {0.0, 0.0, 0.0, 0.0, 0.0};
};

/* Integrate layer base temperatures and pressures up from sea level. */
LayerBases build_layers(double p0, double t0) {
    LayerBases layers;
    layers.t[0] = t0;
    layers.p[0] = p0;
    for (int i = 1; i < 5; ++i) {
        const double dh = H_BOUNDARIES[i] - H_BOUNDARIES[i - 1];
        layers.t[i] = layers.t[i - 1] + H_LAPSE[i - 1] * dh;
        layers.p[i] = layer_pressure(layers.p[i - 1], layers.t[i - 1], H_LAPSE[i - 1], dh);
    }
    return layers;
}

} // namespace

AtmosphereSample isa_atmosphere(double altitude_m, double p0_in, double t0_in) {
    const double p0 = clamp_finite(p0_in, 100.0, 200000.0, P0_DEFAULT);
    const double t0 = clamp_finite(t0_in, 150.0, 400.0, T0_DEFAULT);
    const double h = clamp_finite(altitude_m, -5000.0, 100000.0, 0.0);

    const LayerBases layers = build_layers(p0, t0);
    int layer = 0;
    while (layer < 4 && h >= H_BOUNDARIES[layer + 1]) {
        ++layer;
    }
    const double dh = h - H_BOUNDARIES[layer];

    double temperature = layers.t[layer] + H_LAPSE[layer] * dh;
    double pressure = layer_pressure(layers.p[layer], layers.t[layer], H_LAPSE[layer], dh);
    if (!std::isfinite(temperature) || temperature <= 1.0) {
        temperature = 1.0;
    }
    if (!std::isfinite(pressure) || pressure <= 0.0) {
        pressure = p0;
    }

    AtmosphereSample s;
    s.temperature = temperature;
    s.pressure = pressure;
    s.density = pressure / (R_AIR * temperature);
    s.speed_of_sound = std::sqrt(GAMMA_AIR * R_AIR * temperature);
    return s;
}

double dynamic_pressure(double rho, double speed) {
    if (!std::isfinite(rho) || !std::isfinite(speed)) {
        return 0.0;
    }
    const double q = 0.5 * rho * speed * speed;
    return (std::isfinite(q) && q > 0.0) ? q : 0.0;
}

double pressure_altitude_m(double static_pressure_pa) {
    if (!std::isfinite(static_pressure_pa) || static_pressure_pa <= 0.0) {
        return 0.0;
    }
    const LayerBases layers = build_layers(P0_DEFAULT, T0_DEFAULT);
    int layer = 0;
    while (layer < 4 && static_pressure_pa < layers.p[layer + 1]) {
        ++layer;
    }
    const double lapse = H_LAPSE[layer];
    const double t_base = layers.t[layer];
    const double p_base = layers.p[layer];
    const double ratio = static_pressure_pa / p_base;

    double altitude = 0.0;
    if (std::abs(lapse) < EPS_LAPSE) {
        altitude = H_BOUNDARIES[layer] - (R_AIR * t_base / G0) * std::log(ratio);
    } else {
        /* Invert p/p_b = (T/T_b)^(-g/(R*lapse)). */
        const double t = t_base * std::pow(ratio, -R_AIR * lapse / G0);
        altitude = H_BOUNDARIES[layer] + (t - t_base) / lapse;
    }
    return std::isfinite(altitude) ? altitude : 0.0;
}

} // namespace a320
