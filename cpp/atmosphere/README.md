# `cpp/atmosphere` — ISA atmosphere (AGENT 17)

Implements the frozen declarations in `cpp/include/a320_internal.hpp`:

- `AtmosphereSample isa_atmosphere(altitude_m, sea_level_pressure_pa, sea_level_temperature_k)`
- `double dynamic_pressure(rho, speed)`
- `double pressure_altitude_m(static_pressure_pa)`

Signatures are **not** changed. All units SI, C++17, `double` precision, no
exceptions. `atmosphere.hpp` is a thin module header; the shared declarations
live in the frozen internal header. `atmosphere_math.hpp` additionally hosts
a **module-local, header-only** visual/diagnostic solar helper (D2) that is
not part of the frozen contract:

```cpp
#include "atmosphere_math.hpp"
a320::atmosphere_visual::SunPosition s =
    a320::atmosphere_visual::sun_position(time_of_day_s, latitude_deg, day_of_year);
// s.elevation_rad, s.azimuth_rad, s.direction_ned[3] (toward sun, NED),
// s.daylight_factor (0..1 visual hint)
```

It mirrors `rust/weather::solar_position` exactly (same constants/formulas) and
is deterministic and finite-guarded. It is compiled into no library and adds
no ABI surface; only rendering/diagnostics may call it. See
`tests/README.md` for the standalone self-test command.

## Model (fidelity: standard atmosphere, verified)

Layered ISA in geopotential altitude with hydrostatic integration per layer:

| Layer | Lapse dT/dh | Base temperature |
|---|---|---|
| 0–11 km troposphere | −0.0065 K/m | 288.15 K (or configured `t0`) |
| 11–20 km lower stratosphere | 0 (isothermal) | 216.65 K |
| 20–32 km | +0.001 K/m | 216.65 K |
| 32–47 km | +0.0028 K/m | 228.65 K |
| > 47 km | 0 (extrapolated) | 270.65 K |

Within a layer with lapse `L`:

```
T    = T_b + L·(h − h_b)
p    = p_b·(T/T_b)^(−g/(R·L))      L != 0
p    = p_b·exp(−g·(h−h_b)/(R·T_b)) L == 0
rho  = p/(R·T)
a    = sqrt(1.4·R·T)
```

Layer base temperatures and pressures are integrated from sea level, so
pressure and temperature are continuous across the tropopause and higher
boundaries. `pressure_altitude_m` is the analytic inverse of the same profile
relative to standard sea level (101325 Pa / 288.15 K). `dynamic_pressure` is
`½·rho·V²`.

These formulas and constants match `rust/weather::isa_atmosphere` exactly.

## Finite guards

- NaN/Inf altitude → 0 m; NaN/Inf or non-positive `p0` → 101325 Pa;
  NaN/Inf or non-positive `t0` → 288.15 K.
- Inputs clamped: altitude to [−5000, 100000] m, `p0` to [100, 200000] Pa,
  `t0` to [150, 400] K. Temperature is floored at 1 K and pressure at a
  positive value before computing density/sound speed.
- `dynamic_pressure` returns 0.0 for non-finite inputs and clamps negative
  results to 0.0. `pressure_altitude_m` returns 0.0 for non-positive or
  non-finite pressure, and for any non-finite inversion result.

## Limitations / approximations

- Geopotential altitude is assumed; geometric altitude from the integrator is
  used directly (negligible difference below ~20 km).
- The tropopause and layer boundaries are fixed at standard altitudes even
  for non-standard `t0` (the temperature offset is carried through all
  layers). This is a deliberate simplification of ISA deviation handling.
- Above 47 km the isothermal extrapolation is not physical (no mesosphere
 temperature inversion) but stays finite and monotonic in pressure.
- Humidity, icing and real-gas effects are not modelled.

## Solar helper limitations (estimated, visual only)

The header-only `sun_position` uses Cooper's declination approximation
(`23.44°·sin(2π(284+N)/365)`, roughly ±1–2°), a local-solar-time hour angle
with **no longitude, equation of time or refraction**, and a ±6° smoothstep
daylight hint. Default inputs (0° latitude, day 81) are the equator at the
spring equinox. It is **not** an ephemeris and must not be used for
navigation, lighting certification or any safety-critical purpose.
