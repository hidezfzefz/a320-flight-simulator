# instruments — A320 cockpit display computation layer

Owner: AGENT 12. Contract: `docs/architecture/INTERFACES.md`.

This crate is a **pure computation layer**, not a set of visual mockups. It
takes an `&AircraftState` and produces `InstrumentData`, a renderer-agnostic
snapshot consumed by the 2D renderer, the cockpit/UI layers and the CLI
developer-mode ASCII view. It never mutates state, performs I/O or reads the
clock. `#![forbid(unsafe_code)]` is enforced.

## Public API

| Symbol | Purpose |
|---|---|
| `compute_instruments(&AircraftState) -> InstrumentData` | Deterministic pure computation. |
| `pfd_view`, `nd_view`, `ecam_view` | `DisplayView` trees of labelled fields with optional raw numeric values. |
| `render_pfd_ascii(&InstrumentData) -> String` | Fixed-layout terminal PFD for developer mode. |
| `render_view_ascii(&DisplayView) -> String` | Generic ASCII dump of any view. |
| `Instruments` (`Subsystem`) | Caches the last computed snapshot; `update` does not touch `AircraftState`. |
| `module_name()` | `"instruments"`. |

## Value provenance (all numeric values come from state)

| Display value | Source |
|---|---|
| IAS (kt) | `physics.eas_m_s` with a subsonic compressibility correction from `physics.mach` |
| EAS / TAS (kt) | `physics.eas_m_s` / `physics.tas_m_s` × `M_S_TO_KT` |
| Mach | `physics.mach` |
| Pressure altitude (ft) | ISA inversion of `physics.pressure_pa` |
| Radio altitude (ft) | `physics.altitude_m()` − `physics.ground_elevation_m`, floored at 0 ft |
| Vertical speed (fpm) | `−physics.velocity_ned[2]` (NED z is down) |
| Pitch / roll / quaternion yaw (deg) | Scalar-first `physics.quat` (body→NED, matching `a320_internal.hpp`) |
| Heading / track / GS (deg, kt) | `nav.heading_true_deg`, `nav.track_deg`, `nav.ground_speed_kt` |
| Load factor g, alpha, beta | `physics.g_load`, `physics.alpha_rad`, `physics.beta_rad` |
| FMA strings | `autoflight.active_*_mode` / `armed_*_mode` via `fma.rs` |
| FD command bars | FCU selections (`selected_heading_deg`, `selected_altitude_ft`, `selected_speed_kt`) vs current IAS/altitude/VS |
| N1 / N2 / EGT / fuel flow / thrust | `state.engines[0..2]` |
| Fuel quantities | `state.fuel.*` (kg, plus lb conversion) |
| Gear position / status / doors / brakes | `state.gear.*` |
| Electrical voltages | `state.electrical.*` |
| Hydraulic pressures | `state.hydraulic.pressure_pa[0..3]` (Pa and psi) |
| Alerts | `state.warnings` bitmask + electrical/hydraulic/fuel/gear/engine/failure state |
| Time | `state.t` |

Every fallback is recorded in `InstrumentData::notes` (e.g. invalid static
pressure → pressure altitude falls back to geometric altitude; degenerate
quaternion → attitude 0°; missing waypoint → `----`). These notes are
provenance metadata, not display values.

## Fidelity notes and explicit approximations

1. **Warning bit assignments are a convention.** The frozen interface defines
   `warnings: u64` but no bit map. `alerts::warning_bits` documents the assumed
   assignment. Unassigned set bits are shown as `UNMAPPED WARNING n` so nothing
   is lost. Remap in `alerts.rs` if sim-core adopts different bits.
2. **Autoflight mode codes are mirrored from `autoflight::modes`.** `ApState`
   stores modes as opaque `u8`s; the mapping in `fma.rs` matches the
   `LateralMode` / `VerticalMode` discriminants published in
   `rust/autoflight/src/modes.rs` (`HDG`, `NAV`, `LOC`, `APPR`; `ALT`, `V/S`,
   `ALT*`, `G/S`, `FLARE`). It is mirrored locally to keep this crate
   dependency-free, so re-check if autoflight changes its codes. Unknown codes
   are rendered as `MODE n`, i.e. derived from state rather than a fixed string.
   Armed modes are suffixed with `:` as a textual distinction (the autoflight
   FMA strings themselves have no suffix).
3. **FD command bars are derived, not the real Airbus guidance law.** `ApState`
   has no explicit FD deflection fields, so roll command = clamped heading
   error and pitch command = a documented proportional function of altitude
   error, vertical-speed error and speed error. The gains are display-mapping
   constants; every output is still a function of state.
4. **IAS compressibility correction** uses the perfect-gas subsonic
   impact-pressure ratio (gamma = 1.4), assumes no position/installation error
   and is extrapolated if Mach ≥ 1. At low Mach IAS equals EAS.
5. **Heading is true, not magnetic.** No magnetic-variation model is available
   in the state; the note is recorded in the snapshot.
6. **Alert thresholds** (bus undervoltage, hydraulic low pressure, low fuel)
   are illustrative decision thresholds, not certified A320 limits. They are
   named constants in `alerts.rs`, not displayed numbers.
7. **No cross-step integration.** Each snapshot is computed from the current
   state only; there are no latches beyond those already in `AircraftState`.
8. **Pressure altitude** uses ISA sea-level constants from `sim_types::units`;
   it does not use `weather.qnh`, so it is a standard-pressure indication, as
   on the aircraft's ALT standard setting. QNH is exposed on the ND view.

## Tests

`cargo test -p instruments` covers: IAS/EAS/Mach, TAS/GS, pressure/radio/geometric
altitude and V/S, quaternion extraction against a known attitude, attitude-rate
fields, heading/track, engine values, fuel/electrical/hydraulic, gear status,
FMA (including unknown mode codes), warnings and subsystem-derived alerts, an
explicit check that ~43 displayed numeric fields all change between two
different states (no literal constants), ASCII output containing the expected
formatted numbers, structured view contents, cache behaviour without state
mutation, and determinism.
