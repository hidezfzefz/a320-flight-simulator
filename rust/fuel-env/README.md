# fuel-env — fuel, pneumatic and environmental subsystem (AGENT 10)

Implements `sim_types::Subsystem` for the A320 simulator. Deterministic,
`#![forbid(unsafe_code)]`, std-only (plus `sim-types`). Writes **only**
`AircraftState.fuel`; all other state is read-only.

## What is modelled

### Fuel (`src/fuel.rs`)
- Five tanks in `FuelSummary` order: outer L, inner L, center, inner R,
  outer R. Quantities (kg) are written to `state.fuel.*` each step.
- Approximate usable capacities (kg): outer 2,200; inner 6,700; center 6,400.
- Fuel demand comes from `state.physics.fuel_flow_kg_s[0..2]` (the C++ engine
  model output). `state.engines[].fuel_flow_kg_s` is used only as a fallback
  when the physics array is zero, e.g. before sim-core's first step.
- Feed priority: center tank pumps first, then the engine's own inner tank,
  then the opposite inner tank if crossfeed is open. Pumps must be switched on
  and not failed. Unsupplied demand sets a per-engine starvation flag exposed
  via `fuel_starvation(engine)`.
- Outer-to-inner transfer opens when an inner tank falls below a trigger
  quantity, rate-limited. Approximate transfer valves can be failed.
- Controls: `set_pumps`, `set_crossfeed`, `set_fuel`, `set_fuel_all`,
  `set_failure`, `set_dry_mass_kg`.
- **Mass/CG are recommendations only**: `mass_cg_recommendation()` returns
  `{ mass_kg, cg_offset }`. The application/sim-core owns `state.physics` and
  must apply these values; this crate never writes physics fields. The dry
  (non-fuel) mass baseline is inferred once from `state.physics.mass_kg` minus
  initial fuel, or can be set explicitly with `set_dry_mass_kg`.

### Pneumatic (`src/pneumatic.rs`)
- Engine bleed availability per engine: bleed switch on **and** engine running
  **and** N2 at/above a threshold. Reads `state.engines` (authoritative) with a
  fallback to `state.physics.engine_running` / `n2`.
- APU bleed availability: **cross-agent dependency on AGENT 09 (electrical)**.
  `AircraftState` has no APU bleed field, so electrical must push it with
  `set_apu_bleed(bool)`. Availability additionally requires
  `state.electrical.apu_running` (read only). Document and wire this in the
  application when electrical is integrated.
- Exposed: `apu_bleed_available()`, `engine_bleed_available(i)`,
  `any_bleed_available()`, `bleed_pressure_psi()`.

### Environmental (`src/environmental.rs`)
- Pack flow (kg/s) per pack from `set_pack(0..1)`, gated on bleed availability
  and per-pack failure.
- Cabin pressure schedule from `state.physics.altitude_m()`: cabin altitude
  rises toward at most ~2,400 m (~8,000 ft) with separate climb/descent rate
  limits, so it lags the aircraft altitude. A controller failure makes the
  cabin follow ambient. Cabin differential pressure and cabin air density
  are exposed.
- Cabin temperature control: first-order lag toward `set_cabin_temp` while
  packs run; drifts toward ISA outside temperature otherwise.
- Air-density effect is **exposed via `air_density_impact()`** (cabin density
  / sea-level density). Weather (AGENT 17) owns `state.weather.*`; nothing is
  written there.

### Failures (`FailureKind`)
`PumpLeft`, `PumpRight`, `CenterPump`, `CrossfeedValve`, `OuterTransfer`,
`Pack1`, `Pack2`, `CabinPressure`, all toggled with `set_failure(kind, bool)`.

## Fidelity and explicit approximations

Everything numeric below is an **engineering approximation / estimate**, not
verified A320 performance data, in line with the repository honesty rules:

- Tank capacities, tank arms (for CG), transfer trigger and transfer rate are
  plausible representative values, not published figures.
- Fuel pumps are not gated on electrical bus voltage (dependency simplified);
  only the master switch and injected pump failures matter.
- The center tank feeds both engines while non-empty; inner-tank pumps are
  modelled as one main pump per side (standby pumps are not simulated).
- Transfer valves are modelled as a simple rate-limited quantity trigger.
- Bleed pressure is a fixed regulated value; no temperature, duct losses,
  engine-start or bleed-air load modelling.
- Engine bleed availability uses N2 > 50% and the engine running flags; it is
  a binary availability, not a pressure/flow schedule.
- The pressurization schedule is a rate-limited clamp, not a full controller
  with landing field elevation pre-selection or differential-pressure relief.
- ISA is used with a clamp above 11 km (troposphere formula extended as a
  constant), which is inaccurate in the stratosphere but adequate here.
- Cabin temperature is a single lumped zone with a 60 s time constant.
- The air-density output is derived from cabin pressure/temperature only; it
  is a small illustrative effect, not an aerodynamic correction.

No random numbers, no wall-clock reads, no global mutable state.

## Tests

`cargo test -p fuel-env` covers: fuel burn reduces quantity, transfer
sequence, center tank depletion before inner tanks, pump failure stops feed
(and crossfeed restores it), mass recommendation decreases with burn,
pressurization climbs the cabin gradually, pneumatic/pack controls, invalid
dt rejection, no writes to `state.physics`, and deterministic repeat.
