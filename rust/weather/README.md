# `rust/weather` — Weather & Atmosphere (AGENT 17)

Deterministic weather and ISA atmosphere subsystem. Owns `state.weather` and
**only** the authorized physics input fields in `state.physics`:
`rho_kg_m3`, `temperature_k`, `pressure_pa`, `speed_of_sound`, `wind_ned`,
`turbulence_ned` (INTERFACES.md §4). The app copies these into the C++ flight
model before each step. No other state field is written.

## Public API

- `Weather::new()`, `Weather::new_with_seed(seed)`, `Default`
- `Subsystem` impl (`name() == "weather"`), `module_name() == "weather"`
- Controls: `set_qnh(pa)`, `set_wind(dir_deg, speed_kt)`,
  `set_turbulence(0..1)`, `set_visibility(m)`, `set_precipitation(mm_h)`,
  `set_time_of_day(seconds)`, `set_sun_location(latitude_deg, day_of_year)`,
  `set_seed(u64)`, `set_sea_level_temperature(k)` (optional ISA-deviation input)
- Free functions: `isa_atmosphere(h, qnh, t0)`, `pressure_altitude_m(p)`,
  `dynamic_pressure(rho, speed)`, `wind_components_ned(dir, speed)`,
  `solar_position(time_of_day_s, latitude_deg, day_of_year)`,
  `daylight_from_elevation(elevation_rad)`
- Read-only accessors for derived detail: cloud layers, sun elevation/azimuth,
  gust magnitude, steady wind vector, last ISA sample, effective visibility,
  and **`render_state() -> RenderWeatherState`** — the renderer-facing snapshot
  (sun direction, visibility and cloud inputs) in `src/visual.rs`.
  The frozen `sim_types::WeatherState` and the C FFI are unchanged.

## Models

### ISA atmosphere (fidelity: standard atmosphere, verified)

Layered ISA in geopotential altitude, matching `cpp/atmosphere` exactly:

| Layer | Lapse dT/dh | Base |
|---|---|---|
| 0–11 km troposphere | −0.0065 K/m | 288.15 K / QNH |
| 11–20 km lower stratosphere | 0 (isothermal) | 216.65 K |
| 20–32 km | +0.001 K/m | 216.65 K |
| 32–47 km | +0.0028 K/m | 228.65 K |
| > 47 km | 0 (extrapolated) | 270.65 K |

`rho = p / (R·T)`, `a = sqrt(1.4·R·T)`. Verified at sea level
(288.15 K, 101325 Pa, 1.225 kg/m³, 340.294 m/s) and 10 km
(223.15 K, 26436.24 Pa, 0.412706 kg/m³, 299.463 m/s). QNH scales pressure and
density; temperature is unchanged. Inputs are clamped/finite-guarded.

### Wind, gusts, turbulence (fidelity: synthetic, estimated)

- Meteorological wind direction (degrees the wind comes **from**, clockwise
  from true north): `0° → [-V, 0, 0]` (blows south), `90° → [0, -V, 0]`,
  `180° → [+V, 0, 0]`, `270° → [0, +V, 0]` in NED. Knots → m/s at the boundary.
- A steady wind plus an along-track gust: gust amplitude =
  `speed · (0.05 + 0.25·turbulence) · noise`, so calm wind stays calm.
- Turbulence: three independent smoothed-noise streams (one per NED axis).
  Each stream is an LCG (`state = state·6364136223846793005 + 1442695040888963407`,
  53-bit output mapped to [−1, 1]) low-pass filtered with correlation times
  0.4 s / 1.3 s / 2.7 s (gust: 3 s). Output is clamped to
  `±15·turbulence` m/s. Streams are decorrelated with a SplitMix64 finalizer.
- Deterministic: same seed + same update sequence ⇒ bit-identical output.
  No wall clock, no unseeded RNG, no global state. Non-positive `dt` freezes
  the noise streams.

### Visibility, clouds, precipitation (fidelity: heuristic, placeholder)

- Reported visibility is exactly the configured value; a separate
  `effective_visibility_m()` accessor reduces it for precipitation/darkness
  for instrument use. Both are copied into `RenderWeatherState`.
- Cloud base ≈ `1800 − 1300·(precip/25) − 400·turbulence` metres, clamped to
  150–6000 m, with three heuristic layers (low/mid/high coverage), also
  copied into `RenderWeatherState`.
- Turbulence intensity is a 0–1 scaling knob, not an official severity scale.

### Sun / renderer inputs (fidelity: estimated simplified solar model)

`src/visual.rs` publishes a read-only `RenderWeatherState` with the solar
elevation/azimuth, a unit direction vector **toward** the sun in NED axes,
reported and effective visibility, cloud layers, precipitation and an ambient
daylight factor. It is **not** stored in `AircraftState` (which is frozen).

- Declination: Cooper's approximation `23.44°·sin(2π(284+N)/365)` (estimated,
  roughly ±1–2°).
- Hour angle: `15°·(local_solar_hours − 12)`; time-of-day is used directly as
  local solar time. No longitude, equation of time or refraction.
- Elevation: `asin(sinφ·sinδ + cosφ·cosδ·cosH)`; azimuth clockwise from true
  north: `atan2(sinH, cosH·sinφ − tanδ·cosφ) + π`.
- `daylight_factor`: smoothstep over elevation ±6° (renderer hint only).
- Defaults (latitude 0°, day 81 = equinox) give the sanity points sunrise
  06:00, zenith 12:00, sunset 18:00. Use `set_sun_location` for a real site.
- **Multi-airport integration:** when the selected airport changes (KSFO
  37.619806° N or EGLL 51.470748° N), the app should forward that airport's
  `reference.latitude_deg` and the desired day of year via
  `set_sun_location(lat_deg, day_of_year)`. `sun_is_site_specific_for_both_shipped_airports`
  verifies that the same time of day produces different sun directions at the
  two shipped airports. No world dependency is introduced in this crate.

## Limitations / approximations

- ISA uses geopotential altitude; the flight model supplies geometric height.
  The difference is negligible below ~20 km.
- No vertical steady wind; vertical motion is only in `turbulence_ned`.
- No wind shear with altitude (surface wind is applied at all altitudes),
  no gust gradient, no microbursts or wind-shear alerts.
- Cloud/precipitation models are illustrative, not numerical weather
  prediction. No humidity/temperature-dewpoint spread input exists in the
  frozen `WeatherState`.
- The solar model has no longitude, equation of time, refraction, terrain
  shading or twilight scattering; it is adequate for lighting direction and
  sky tint only.
- `Environment::sea_level_pressure_pa` is not used: QNH is authoritative via
  `set_qnh`. `Environment::sea_level_temperature_k` is used as ISA `t0` unless
  overridden with `set_sea_level_temperature`.
- `RenderWeatherState` is a separate read-only snapshot; the renderer must be
  wired to call `Weather::render_state()` (no `AircraftState` field exists for
  it, because `sim-types` is frozen).

## Tests

`cargo test -p weather` — 23 unit tests covering ISA sea level / 10 km,
layer continuity and monotonic density, pressure-altitude inversion, cardinal
wind directions, kt→m/s, bounded and zero turbulence, seed determinism and
divergence, authorized physics fields, QNH scaling, control clamping, sun
angle, finite guards, the simplified solar model (cardinal times, unit
direction, seasonal/latitude sign, twilight and guarded inputs), and the
renderer snapshot's control tracking and determinism.
