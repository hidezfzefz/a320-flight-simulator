# A320 Simulator — Central Technical Specification

**Status: design contract for the integrated build. This document describes the
intended architecture, not a claim that every component is validated.**
Phase 0 (foundation) is complete and tested. Most Phase 1+ subsystem crates now
contain real implementations owned by other agents, but they are documented
approximations and have not passed an integrated, built-and-tested tree at the
time of this snapshot. See `docs/MILESTONES.md` and `docs/LIMITATIONS.md` for the
honest current state.

The binding contract is `docs/architecture/INTERFACES.md` (read it first). This
document adds the rationale and the cross-cutting view: module map, dependency
direction, loop, FFI boundary, data flow, build order, threading, determinism,
and the extension point for a second aircraft. When this document and
`INTERFACES.md` disagree, `INTERFACES.md` wins (it is the frozen contract).

---

## 1. Module map and ownership

Paths are relative to the repository root. "Frozen" means owned by the
principal architect (AGENT 01) and not editable by subagents.

### 1.1 Frozen core (AGENT 01)

| Path | Role | Frozen? |
|---|---|---|
| `Cargo.toml`, `Cargo.lock` | Cargo workspace (17 members, resolver 2) | yes |
| `rust/sim-types/**` | Canonical shared types, SI units, `Subsystem` trait, `SimError`. `std`-only, `#![forbid(unsafe_code)]` | yes |
| `rust/ffi/**` | Safe Rust wrapper over the C ABI; `build.rs` links the static library | yes |
| `rust/app/**` | Integration/CLI binary (entry point) | yes |
| `cpp/include/a320_ffi.h` | Frozen C ABI v1 (`A320Config`, `A320PhysicsState`, functions) | yes |
| `cpp/include/a320_internal.hpp` | Frozen internal C++ declarations and constants | yes |
| `cpp/CMakeLists.txt` | Builds static library `a320_physics` (C++17) | yes |

### 1.2 Rust subsystem crates (one agent per crate)

| Crate | Owner | Responsibility (intended) |
|---|---|---|
| `rust/sim-core` | AGENT 03 | Orchestration: owns `FlightModel`, drives the fixed-step order, copies inputs/outputs, aggregates warnings |
| `rust/fbw` | AGENT 07 | Sidestick → effective control-surface deflections (normal/alternate/direct law) |
| `rust/hydraulics` | AGENT 08 | Green/Yellow/Blue pressure → gear position, brakes, steering |
| `rust/electrical` | AGENT 09 | Batteries, APU generator, external power, AC/DC buses |
| `rust/fuel-env` | AGENT 10 | Fuel tanks/pumps/flow, CG, pneumatics, environmental |
| `rust/navigation` | AGENT 11 | Position/track from physics, route/waypoint state |
| `rust/instruments` | AGENT 12 | PFD/ND/ECAM data products (read-only views of state) |
| `rust/autoflight` | AGENT 13 | AP/FD modes and auto-thrust; may override FBW commands |
| `rust/cockpit` | AGENT 14 | Cockpit controls and switch state → `ControlInput` events |
| `rust/rendering` | AGENT 15 | Frame-rate rendering backend (optional `wgpu`) |
| `rust/world` | AGENT 16 | Terrain/airport/scenery data and visuals |
| `rust/weather` | AGENT 17 | Weather state; writes environment inputs for physics |
| `rust/input-audio` | AGENT 18 | Input event capture and audio playback (frame-rate, read-only) |
| `rust/ui` | AGENT 20 | UI shell (read-only state views) |

Current implementation status (reported by `tools/check_interfaces.sh`, not
asserted by this document): 13 of 14 subsystem crates export `module_name()`
and implement `Subsystem`; `rust/rendering` is the exception — it is a
frame-rate, read-only layer with its own `Renderer` trait and does not implement
`Subsystem`. This is a contract gap to be resolved by its owner (AGENT 15) or
explicitly waived by AGENT 01. All subsystem crates use
`#![forbid(unsafe_code)]`; the script verifies this.

### 1.3 C++ computational modules

| Path | Owner | Responsibility |
|---|---|---|
| `cpp/flight_dynamics/` | AGENT 04 | 6-DOF integrator and the `extern "C"` ABI entry points (`flight_model.cpp`) |
| `cpp/aerodynamics/` | AGENT 05 | Forces and moments (`compute_aerodynamics`) |
| `cpp/engines/` | AGENT 06 | `EngineModel` spool/ thrust/ EGT model |
| `cpp/ground_physics/` | AGENT 08 | Gear contact, tyre friction, brakes, steering |
| `cpp/atmosphere/` | AGENT 17 | ISA atmosphere (`isa_atmosphere`, etc.) |
| `cpp/tests/` | AGENT 19 | Native CTest cases |

The `.cpp` files began as seed implementations and are being refined by their
owners; all numeric coefficients remain engineering estimates with clearly
marked approximations. CMake globs them into the `a320_physics` static library.

---

## 2. Dependency direction

Dependencies point strictly one way; there are no cycles and no upward calls.

```
                       ┌──────────────────────────────┐
                       │  rust/app  (CLI integration)  │
                       └───────────────┬──────────────┘
                                       │ uses
                       ┌───────────────▼──────────────┐
                       │        rust/sim-core          │  orchestrator
                       └───┬───────────────────┬──────┘
        uses Subsystem trait│                   │ safe wrapper
                            │                   ▼
   ┌────────────────────────▼───────┐   ┌────────────────────────┐
   │ rust/<subsystem>* (14 crates)  │   │      rust/ffi           │
   │ fbw, hyd, elec, fuel, nav, ...  │   │ (unsafe isolated here)  │
   └────────────────┬───────────────┘   └───────────┬────────────┘
                    │ all depend on                  │ C ABI v1
                    ▼                                ▼
            ┌───────────────────┐          ┌──────────────────────────┐
            │   rust/sim-types  │          │  C++ a320_physics (static)│
            │  types + traits   │          │  flight_dynamics/aero/... │
            └───────────────────┘          └──────────────────────────┘
```

Rules (from `INTERFACES.md`):

- Every subsystem depends on `sim-types`; `sim-types` depends on nothing but
  `std` (it is dependency-free so it always compiles).
- Subsystems **never** call each other directly. Cross-subsystem data is read
  from the shared `AircraftState` or, for a value another subsystem owns,
  requested through the orchestrator. There is no cached copy of a mutated
  foreign field.
- Only `sim-core` calls `a320_ffi::FlightModel`. No other Rust crate links the
  static library or calls the C ABI directly.
- Frame-rate layers (`rendering`, `ui`, `input-audio`, `cockpit` input) are
  **read-only** with respect to `AircraftState`; input changes are queued as
  `ControlInput` events and consumed at the start of the next physics step.

---

## 3. The fixed-step loop

The simulation advances in a deterministic fixed step of
**`DT = 1/120 s ≈ 8.333 ms`**. Rendering/input run independently at frame rate
and never mutate physics state mid-step.

```
loop (simulation clock):
    consume queued ControlInput events            # from cockpit/UI/input
    env.dt = 1/120; env.time_of_day_s += dt
    state.t += dt

    # ---- mandatory update order (INTERFACES.md §6) ----
    1  weather.update       -> physics env inputs + weather.*
    2  electrical.update    -> bus power availability
    3  fuel-env.update       -> fuel flow, CG, pneumatics
    4  hydraulics.update     -> pressure -> gear position/brakes
    5  fbw.update            -> sidestick -> effective surface deflections
    6  autoflight.update     -> may override fbw commands, AP modes
    7  navigation.update     -> position/track (previous physics step) + route
    8  instruments.update    -> displays from current state (read-only)
    9  sim-core:
         copy Rust-owned INPUT fields into state.physics
         FlightModel::step(&mut state.physics, dt)     # C++ a320_step
         copy C++-owned OUTPUT fields back into state.physics + engines[]
    10  aggregate warnings / failure_active

    # ---- frame-rate, read-only, outside the physics step ----
    rendering / ui / input-audio read state and present frames
```

The order is mandatory because of data dependencies: e.g. fuel affects CG and
mass before physics; hydraulics sets gear/brake before FBW and physics;
physics output from step *N* feeds navigation/instruments at step *N+1*.
A subsystem returning `Err(SimError)` must not be silently swallowed by the
engine — `SimError` variants distinguish configuration, dependency, numerical,
not-implemented and I/O failures.

`dt` is passed separately to `a320_step` and must satisfy `0 < dt <= 0.1`.
The 1/120 s step is enforced by the caller (Rust); C++ does not self-throttle.

---

## 4. The Rust/C++ boundary

### 4.1 FFI contract

- Header `cpp/include/a320_ffi.h`, **ABI version 1** (`A320_FFI_API_VERSION`).
- Opaque handle `A320Handle`; created with `a320_create`, destroyed with
  `a320_destroy`. No callbacks cross the boundary; no exceptions cross it.
- `A320PhysicsState` in Rust is `#[repr(C)]` and a byte-for-byte mirror of the
  C struct. **Field order and types must never change without an ABI bump.**
  `tools/check_interfaces.sh` pins the hashes of both mirror definitions.
- Units are SI throughout. Frames: NED (x North, y East, z Down) for position
  and velocity; body (x forward, y right, z down) for `uvw`, `pqr`, forces and
  moments. Quaternions are `(w, x, y, z)` rotating body → NED.
- `a320_step` reads the Rust-owned INPUT block and writes the C++-owned OUTPUT
  block in place (ownership split in `INTERFACES.md` §4). `a320_reset`
  re-seeds internal integrator/filter state; `a320_set_engine_control` sets
  fuel/starter/igniter per engine.

### 4.2 Safe wrapper

`rust/ffi/src/lib.rs` exposes `a320_ffi::FlightModel` with `step`, `reset`,
`set_engine_control`, plus `default_config()` and `abi_version()`. All raw
`unsafe extern "C"` calls and pointer handling are confined to this one frozen
crate (it uses `#![deny(unsafe_op_in_unsafe_fn)]` and documents each safety
argument). `FlightModel` is deliberately **not `Sync`**: it must be driven
from one thread. Subsystem crates use `#![forbid(unsafe_code)]` and never see
raw pointers.

### 4.3 Internal C++ contracts

`cpp/include/a320_internal.hpp` freezes the module-level API:
`isa_atmosphere`, `dynamic_pressure`, `pressure_altitude_m`,
`compute_aerodynamics`, `EngineModel`, `apply_ground_contact`, and quaternion
helpers (`quat_*`, `integrate_quaternion`). Modules take `const A320Config&`
and live in `namespace a320`. Only `flight_model.cpp` declares
`extern "C"` entry points.

---

## 5. Data flow (text diagram)

```
    cockpit / UI / input-audio  (frame-rate)
              │ queues ControlInput events
              ▼
   ┌──────────────────────────────────────────────────────────────┐
   │                  AircraftState (single, explicit)            │
   │  t, physics[A320PhysicsState], engines[2], electrical, fuel, │
   │  hydraulic, gear, autoflight, nav, weather, warnings,         │
   │  failure_active                                              │
   └──────────────────────────┬───────────────────────────────────┘
              written in fixed order by subsystems (§3)
                             │
   weather ──► env inputs (rho, T, p, a, wind, turbulence, terrain)
   electrical ──► bus power ──► powered systems
   fuel-env ──► fuel flow, mass/CG ──► physics INPUT
   hydraulics ──► gear/brake/steering ──► physics INPUT
   fbw + autoflight ──► elevator/aileron/rudder/spoiler/flap/slat ──► physics INPUT
   physics INPUT + C++ internal state (spools, filters) ──┐
                                                          ▼
                                    a320_step  (a320_ffi::FlightModel)
                                    • ISA / aero / engine / ground modules
                                    • 6-DOF integration
                                          │ writes OUTPUT block
                                          ▼
   physics OUTPUT (uvw, qbar, alpha/beta, TAS/EAS/Mach, forces/moments,
   N1/N2/EGT/FF/thrust, accel_body, gear compression, g-load, contact,
   integrated position/velocity/quat/pqr, authoritative on_ground)
                                          │
              ┌───────────────────────────┼──────────────────────────┐
              ▼                           ▼                          ▼
      navigation (pos/track)      engines[] summaries        warnings/failures
              │                           │                          │
              └──────────► instruments / rendering / ui / audio (read-only)
```

Ownership rule: a subsystem writes only the fields it owns (table in
`INTERFACES.md` §5) and may read any field. The physics INPUT/OUTPUT split is
the one exception where `sim-core` is the sole Rust writer and C++ is the sole
writer of the OUTPUT block.

---

## 6. Build order

Offline, cached dependencies only. No network fetches are required or
performed by the build (the workspace currently has zero external crates in
`Cargo.lock`; optional `wgpu`/`egui` are cached locally if a rendering backend
is enabled later).

```bash
cd /home/user/a320-flight-simulator
./scripts/build.sh                  # = cargo build --workspace
./scripts/test.sh                   # = cargo test --workspace + CMake/CTest C++ tests
cargo run -p a320-sim -- --help
```

Internally the order is:

1. CMake configures and compiles the C++17 sources into `libc.a320_physics.a`
   (driven by `rust/ffi/build.rs`).
2. `sim-types` compiles first (dependency-free).
3. `a320-ffi` compiles and links the static library.
4. Subsystem crates compile against `sim-types` (and never against `a320-ffi`).
5. `sim-core` links `a320-ffi` + subsystems and drives the loop.
6. `a320-sim` (`rust/app`) links everything into the CLI binary.

Verify the frozen contracts have not drifted with:

```bash
./tools/check_interfaces.sh
```

---

## 7. Thread model

- **One simulation thread** owns `AircraftState` and the `FlightModel` handle.
  `FlightModel` is intentionally not `Sync`; C++ internal integrator state is
  not designed for concurrent access.
- **Frame-rate consumers** (rendering, UI, audio, input capture) run on other
  threads but only *read* an immutable snapshot of state and *enqueue* input
  events. They never take a mutable borrow of physics state mid-step.
- **No global mutable state**: `#![forbid(unsafe_code)]` in subsystems, no
  `static mut`, no `OnceLock<Mutex<...>>` caches of simulation state.
- The handoff between the simulation thread and frame-rate consumers is a
  snapshot at a step boundary (copy of the `Copy`-able `AircraftState`) plus a
  queue of `ControlInput` events consumed at the next step. This keeps the
  physics loop lock-free and deterministic. *(This handoff is a design target;
  the current `rust/app` is a single-threaded headless scenario harness and does
  not yet spawn these threads.)*

---

## 8. Determinism strategy

A given sequence of input events and a given initial state must produce the
same state trajectory on every run and on every machine in the workspace.

- Fixed timestep `1/120 s`; no frame-rate-dependent integration. The accumulator
  is derived from elapsed simulated time, not wall-clock time inside `update`.
- No wall-clock reads and no unseeded RNG inside `update`. Randomness, if any,
  must come from `new_with_seed(seed: u64)` with a small deterministic LCG
  owned by the subsystem.
- No global mutable state and no concurrency inside the step.
- All numeric work is `f64`. Order of operations is fixed by the mandatory
  update order in §3; do not parallelise across subsystems within a step.
- `FlightModel::reset` gives a reproducible starting point from a saved
  `A320PhysicsState`.
- **Validation status:** the FFI wrapper's five integration tests pass
  (re-verified 2026-11-22: `cargo test -p a320-ffi` → 5/5). `rust/sim-core`
  implements a deterministic `FixedStepper`, an event bus and per-step replay
  hashing, and ships unit tests, but a full trajectory-level determinism /
  replay acceptance test across the integrated loop is **not yet passing**.
  At the last snapshot `cargo build --workspace` failed on in-progress edits in
  other agents' crates. Do not claim determinism as verified until that test
  runs green in the integrated tree.

---

## 9. Extension point: a second aircraft

The architecture separates *contract* from *data* so a second aircraft can be
added without changing the ABI or the loop:

1. **Configuration, not code, is the primary lever.** `A320Config` already
   externalises geometry, mass, inertia, thrust and aerodynamic coefficients.
   A new configuration (`a320_config_default` analogue per airframe) drives the
   same C++ modules. Suggested evolution: introduce an aircraft id / config
   registry selected at start-up; keep ABI v1 stable by adding an optional
   config-loading entry point rather than changing `A320PhysicsState`.
2. **Keep the frozen struct generic.** `A320PhysicsState` is deliberately a
   generic 6-DOF state (no A320-specific fields). A second aircraft reuses it;
   only the config and tables change.
3. **Data-driven systems.** Rust system crates should read their coefficients
   from `data/**` JSON (`schema_version: 1`, unit-suffixed keys) with a
   companion `PROVENANCE.md`, rather than hard-coding A320 numbers.
4. **One crate per aircraft family, or per-aircraft data package.** Either add
   a parallel `cpp/<aircraft>/` set of modules selected at link time, or provide
   a second static library that satisfies the same `a320_internal.hpp`
   declarations; `rust/app` chooses the implementation at start-up. The
   `Subsystem` trait and update order remain identical.
5. **ABI version bump is the escape hatch.** If a second aircraft genuinely
   needs new transfer fields, bump `A320_FFI_API_VERSION` and add a new header
   (e.g. `a320_ffi_v2.h`) alongside v1; never mutate the v1 layout in place.
6. **Ownership unchanged.** The second aircraft inherits the same state
   ownership table, fixed-step order, thread model and determinism rules.

*Status:* this is a design path, not implemented code. No second aircraft
exists in the repository.

---

## 10. Data confidence and provenance

Every dataset must carry a companion `PROVENANCE.md` with source, licence and a
`verified` / `estimated` / `placeholder` classification. Numeric values in
`a320_ffi.h` are explicitly marked as engineering estimates unless labelled
VERIFIED. See `docs/LIMITATIONS.md` for the confidence tiers applied across the
project and `docs/data-sources/` for per-dataset provenance (to be populated by
the owning agents).
