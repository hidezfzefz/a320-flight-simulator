# A320 Simulator — Binding Interface Specification (v1.0)

**This document is the contract. Do not change it without AGENT 01 approval.**
Every subagent MUST read this file in full before writing code.

## 1. Repository

Root: `/home/user/a320-flight-simulator`. All paths below are relative to it.

```
rust/sim-types   (owner: AGENT 01)  - canonical shared types; dependency-free
rust/ffi         (owner: AGENT 01)  - safe wrapper over C++ C ABI; includes build.rs
rust/app         (owner: AGENT 01)  - integration + CLI binary
rust/<module>    (owner: one agent) - one crate per subsystem
cpp/include      (owner: AGENT 01)  - a320_ffi.h + a320_internal.hpp (frozen contracts)
cpp/<module>     (owner: one agent) - C++ implementation modules
data/            - JSON/CSV configuration datasets
assets/          - binary assets (models, audio, textures)
docs/            - documentation
```

**Never edit files you do not own.** In particular `rust/sim-types`, `rust/ffi`,
`cpp/include/*`, `Cargo.toml` (workspace), `cpp/CMakeLists.txt` are owned by
AGENT 01. If you need a new shared type or C++ declaration, report it in your
final message instead of editing those files.

## 2. Rust workspace

Cargo workspace, edition 2021. Each subsystem crate:

```toml
[package]
name = "<crate-name>"
version.workspace = true
edition.workspace = true
license.workspace = true

[dependencies]
sim-types.workspace = true
# add only crates you actually use; prefer std-only
```

Each crate exports at least:

```rust
pub fn module_name() -> &'static str;   // already in the scaffold
pub struct <Module>;                    // your subsystem, Default + new()
impl Default for <Module> { ... }
impl sim_types::Subsystem for <Module> {
    fn name(&self) -> &'static str { "<crate-name>" }
    fn update(&mut self, state: &mut AircraftState, env: &Environment)
        -> Result<(), SimError>;
}
```

Keep detailed internal state in your own struct. Write **summary values only**
into `AircraftState` fields you own (see §5). Expose read-only public accessors
for detailed state so `rust/app` can build telemetry/displays.

Use `#![forbid(unsafe_code)]` in every Rust subsystem crate. No global mutable
state (`static mut`, `OnceLock<Mutex<...>>` etc.). Deterministic: no unseeded RNG,
no wall-clock reads inside `update`. If you need randomness, take a `u64` seed in
`new_with_seed(seed: u64)` and use a small deterministic LCG you implement.

## 3. C++ modules

C++17, static library `a320_physics` built by `cpp/CMakeLists.txt`. All public
declarations are frozen in `cpp/include/a320_internal.hpp`. Implement the
`.cpp` files inside your own module directory; CMake globs them automatically.

- SI units, `double` precision.
- No exceptions crossing the C ABI. `extern "C"` entry points live only in
  `cpp/flight_dynamics/src/flight_model.cpp`.
- Module functions take `const A320Config&` and use `a320::` namespace.
- `a320_internal.hpp` contains the quaternion helpers and constants.

Module → owner:

| Path | Owner | Responsibility |
|---|---|---|
| `cpp/flight_dynamics/` | AGENT 04 | 6-DOF integrator, C ABI entry points |
| `cpp/aerodynamics/` | AGENT 05 | forces and moments |
| `cpp/engines/` | AGENT 06 | engine model |
| `cpp/ground_physics/` | AGENT 08 | gear/contact/brakes |
| `cpp/atmosphere/` | AGENT 17 | ISA atmosphere |
| `cpp/tests/` | AGENT 19 | native C++ tests |

## 4. FFI contract

Frozen header: `cpp/include/a320_ffi.h`, ABI version **1**. Safe Rust wrapper:
`a320_ffi::FlightModel` with `step`, `reset`, `set_engine_control`, plus
`default_config()`. Rust `sim_types::A320PhysicsState` is a
`#[repr(C)]` byte-for-byte mirror of the C struct. **Never reorder fields.**

Ownership inside `A320PhysicsState`:

- **Rust writes before each `step`**: position_ned, velocity_ned, quat, pqr,
  mass_kg, cg_offset, inertia, elevator_rad, aileron_rad, rudder_rad, spoiler,
  flap_rad, slat_rad, throttle, gear_position, brake, steering_rad,
  parking_brake, on_ground (seed), rho_kg_m3, temperature_k, pressure_pa,
  speed_of_sound, wind_ned, turbulence_ned, ground_elevation_m.
- **C++ writes during `step`**: uvw, qbar_pa, alpha_rad, beta_rad, tas_m_s,
  eas_m_s, mach, lift_n, drag_n, side_force_n, pitch_mom, roll_mom, yaw_mom,
  n1, n2, egt_c, fuel_flow_kg_s, thrust_n, oil_pressure_psi, vibration,
  engine_running, accel_body, gear_compression, wheel_speed, g_load, contact,
  on_ground (authoritative), position_ned, velocity_ned, quat, pqr (integrated).

`dt` is passed separately; must be in `(0, 0.1]`. Fixed step is 1/120 s.

## 5. State ownership in `AircraftState`

| Field(s) | Owner | Readers |
|---|---|---|
| `physics.*` | sim-core (calls C++) | all |
| `engines[]` summaries | sim-core (from C++) | instruments, electrical, fuel |
| `electrical.*` | electrical (09) | all powered systems, instruments |
| `fuel.*` | fuel-env (10) | engines (via sim-core), CG, instruments |
| `hydraulic.*` | hydraulics (08) | gear, flight controls, instruments |
| `gear.*` | hydraulics (08) | sim-core (writes physics inputs), instruments |
| `autoflight.*` | autoflight (13) | instruments, cockpit, fbw |
| `nav.*` | navigation (11) | instruments, autoflight |
| `weather.*` | weather (17) | sim-core (writes environment inputs), instruments |
| `warnings`, `failure_active` | sim-core (aggregates subsystem reports) | instruments, UI |

Rule: **write only what you own.** Read anything. If you need a field another
subsystem owns, call that subsystem through the orchestrator; never cache a
mutated copy.

## 6. Fixed-step update order (mandatory)

`rust/app` and `sim-core` must call subsystems in this exact order each step:

```
1. weather      -> writes physics env inputs + weather.*
2. electrical   -> bus power availability
3. fuel-env     -> fuel flow, CG, pneumatics
4. hydraulics   -> pressure -> gear position/brakes
5. fbw          -> sidestick -> effective surface deflections (elevator/aileron/rudder)
6. autoflight   -> may override fbw commands, updates AP modes
7. navigation   -> position/track from physics (previous step) + route
8. instruments  -> displays from current state (read-only)
9. sim-core     -> copy inputs into physics, call C++ a320_step, copy outputs back
10. failure aggregation / warnings
```

Rendering, UI and audio run at frame rate and only **read** state. They never
mutate `AircraftState` during physics steps; input changes are queued as
`ControlInput` events consumed at the start of the next step.

## 7. Naming and data formats

- Rust: `snake_case` functions, `CamelCase` types, `SCREAMING_SNAKE_CASE` consts.
- C++: `snake_case` functions in `namespace a320`, `CamelCase` types.
- Data files: JSON with a top-level `"schema_version": 1`.
- All numeric data annotated with units in the key name: `_m`, `_kg`, `_pa`,
  `_deg`, `_rad`, `_kt`, `_m_s`, `_k`, `_percent`.
- Provenance: every dataset has a companion `PROVENANCE.md` with source,
  license, and `verified` / `estimated` / `placeholder` classification.

## 8. Definition of done for each agent

1. Real implementation in your owned path (no permanent stubs).
2. Unit tests in your crate/module (`cargo test -p <crate>` or CTest).
3. A short `README.md` in your module directory describing fidelity and
   explicit approximations.
4. `cargo build --workspace` still succeeds after your changes.
5. Final message to AGENT 01 listing: files changed, tests run, tests passed,
   known limitations.

## 9. Honesty rules

- Do not invent A320 performance numbers and present them as verified.
- Label every approximation in code comments and README.
- If data is unavailable, implement the best documented model and mark it.
- Do not claim a feature complete unless its test actually ran and passed.
