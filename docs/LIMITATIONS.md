# Limitations & Confidence Report

**Read this before trusting any number the simulator prints.** This is an
honest, current-state report, not a roadmap. It is a non-certified engineering
simulation and is not an aircraft, flight-control system, or a substitute for
qualified aviation training.

**Snapshot: 2026-11-22 (AGENT 01 documentation pass).** The team is editing
concurrently; this report describes what was observed, not what agents intend.

## 0. Current integration state (why fidelity claims are limited)

- **Foundation is tested:** `cargo test -p a320-ffi` → 5 passed, 0 failed
  (ABI version, version string, default config, bad-`dt` rejection, finite
  on-ground stepping), re-verified this snapshot.
- **Most subsystem crates contain real code now**, not stubs: `sim-core`,
  `fbw`, `hydraulics`, `electrical`, `fuel-env`, `navigation`, `instruments`,
  `autoflight`, `cockpit`, `world`, `weather`, `input-audio` and `ui` implement
  `Subsystem` and ship unit tests. `rust/rendering` implements its own
  `Renderer` trait instead of `Subsystem` (contract gap).
- **But they are not validated as a whole.** `cargo build --workspace` passes
  (exit 0, 4 warnings at the final check), but `cargo test --workspace` **fails**
  (exit 101): the `a320-sim` test `parked_state_is_finite_after_200_steps`
  asserts `on_ground != 0` yet the model reports `on_ground == 0` after 200
  parked steps. Tests in later crates did not run because the suite aborted.
  Unit tests existing in a crate is not evidence that the integrated simulator
  works.
- `rust/app` is a **headless scenario harness** (`info`, `run --scenario`,
  `help`) that drives the C++ model directly with a demonstrator control law.
  The demonstrator law is explicitly **not** an autopilot or a simulated
  aircraft system. Scenario runs have not been validated here.
- All flight-model and aircraft-system numbers remain **engineering
  estimates** or openly sourced figures, not certified data.

Nothing here should be described as "validated" or "flying correctly" until an
integrated build and test run has actually passed.

## 1. Data confidence tiers

Every numeric datum is classified as one of:

| Tier | Meaning |
|---|---|
| **verified** | Appears in a citable public source listed in `docs/data-sources/PROVENANCE.md`; cross-checked. Does **not** mean approved for a specific airframe or operational use. |
| **estimated** | Engineering approximation from publicly documented values; plausible but not authoritative. |
| **placeholder** | Model-internal reference or convenient stand-in; must not be trusted as aircraft data. |

Applied today:

- **verified:** physical constants (`P0 = 101325 Pa`, `T0 = 288.15 K`, lapse
  `0.0065 K/m`, `R_air = 287.05287`, `g0 = 9.80665`) and exact unit conversions
  in `sim-types/units.rs` and `a320_internal.hpp`. A subset of aircraft figures
  in `data/aircraft/a320/**` is labelled `verified` against public sources
  (e.g. MTOW option, OEW, span, wing area, CFM56-5B4 static thrust ~120 kN) —
  see `docs/data-sources/PROVENANCE.md` and `PERFORMANCE.md` for sources and
  licensing. These are public reference figures, not operator/type-certified
  data for a specific airframe.
- **estimated:** most A320-200/CFM56-5B performance coefficients in
  `A320Config` (inertias, `cd0`, Oswald efficiency, `cl_alpha`, CLmax values,
  stall angle), plus the bulk of the aero/engine/ground and aircraft-system
  model constants in the C++ and Rust modules. The C header itself labels these
  as estimates.
- **placeholder:** seed values chosen for numerical stability (e.g. EGT proxy
  at rest, generic flap lift increments, simple ground-contact thresholds) and
  display-only defaults in `A320PhysicsState::parked()` (64,000 kg ramp mass,
  generic inertia).
- `data/aircraft/a320/**`, `data/airports/ksfo.json` and
  `data/navigation/sample_navigation_database.json` exist with companion
  `PROVENANCE.md` files. The navigation dataset is explicitly
  **demonstration-only**, sourced from OurAirports public-domain CSV data, not
  an AIRAC cycle, with no official procedures and only a schema-level ILS
  model.

**No proprietary Airbus or CFM56-5B material was used** (ADR-006); see the
explicit statement in `docs/data-sources/PROVENANCE.md`.

## 2. What is NOT implemented or NOT validated

Each item below is an absence or an unverified approximation, not a success.

### 2.1 Visual / 3D / assets
- No 3D aircraft model, no cockpit or external 3D geometry, no textures,
  materials or liveries. `assets/` is effectively empty.
- No 3D world: no terrain mesh, airport modelling, scenery or ground traffic.
- `rust/rendering` provides a deterministic ASCII HUD (`SoftwareRenderer`) and
  a backend contract, **not** 3D rendering. `GpuRenderer` is an honest stub
  whose `present` always returns `SimError::NotImplemented`; no `wgpu`/`winit`
  dependency is linked in the default build.
- `rust/rendering` does not implement the `Subsystem` trait (contract gap).

### 2.2 Flight model fidelity (code present, not validated)
- No validated 6-DOF flight dynamics: no level-flight, climb, turn, descent or
  stall validation has run. Integrator details are owned by AGENT 04.
- No verified aerodynamic model: estimated linear-`CL`/parabolic-`CD` seed with
  soft stall clamp; no validated compressibility, high-alpha post-stall,
  ground-effect calibration or contamination effects.
- No verified engine model: first-order spool approximation; no real CFM56-5B
  performance deck, surge/stall, full FADEC logic or realistic start sequence.
- No certified or validated performance envelope.

### 2.3 Aircraft systems (code present, approximate, not validated)
- Electrical/APU: `rust/electrical` models AC/DC buses, TRUs, batteries and APU
  start with estimated constants; not validated against A320 documentation.
- Fuel/pneumatic/environmental: `rust/fuel-env` models tanks, pumps, CG,
  pneumatic and environmental flows with estimated constants; not validated.
- Hydraulics: `rust/hydraulics` models three-system pressure and gear drive;
  an earlier compile error was fixed by its owner, but the model is unvalidated.
- Gear/ground: C++ seed contact; no validated tyre model, anti-skid, brake
  thermal effects or gear dynamics.
- FBW: `rust/fbw` implements three approximate control laws with estimated
  protection limits; **not** Airbus normal/alternate/direct law data.
- Autoflight: `rust/autoflight` has AP/FD modes, guidance and FMS code with
  tests; **not** validated flight guidance. Earlier compile errors were fixed
  by its owner.
- Failure system: electrical failure injection exists; cross-system failure
  dependencies and `warnings`/`failure_active` aggregation are not validated.
- No pressurisation/cabin environmental system validated.

### 2.4 Avionics / ECAM / navigation
- `rust/instruments` produces ASCII/read-only display products (FMA, alerts,
  data views), not graphical PFD/ND.
- No **full ECAM**: no electronic centralised aircraft monitoring with alert
  messages, procedures and system page diagrams.
- No MCDU/FCU graphical interfaces.
- No **real navigation database**: only a demonstration-only sample derived
  from public OurAirports data. No AIRAC data, no SID/STAR/approach procedures,
  no ILS/VOR/ADF navaids (ILS exists only in the schema), no RNAV/GPS, no
  terrain/obstacle database. Not for real navigation.
- No ATC or traffic.

### 2.5 Audio / input / hardware
- No **hardware audio**: `rust/input-audio` defines a `SoundEvent`/`AudioMixer`
  architecture with a `NullAudio` backend that only records events. No audio
  playback, no audio device access, no samples/decoder.
- No joystick/yoke/pedal hardware support or HID device integration; no force
  feedback. Input is a software control-state model.

### 2.6 Application / integration
- No validated CLI scenario runner: the headless `run` harness exists but no
  scenario has been validated in an integrated, passing build.
- The full fixed-step orchestration order (INTERFACES.md §6) is **not** wired
  end-to-end; `sim-core` supplies stepping primitives, but `rust/app` drives
  the C++ model directly with a demonstrator law.
- No save/load or replay acceptance test has passed in an integrated tree,
  despite persistence/replay code existing in `sim-core`.
- No integrated flight-behaviour regression tests passing.
- No performance profiling or frame-rate budget validation.

### 2.7 Safety / certification
- Not certified, not validated, not suitable for training credit. No DO-178C /
  DO-330 processes, no requirements traceability, no verification of failure
  behaviour. Do not use for operational decisions.

### 2.8 Proprietary data
- No licensed/proprietary Airbus or CFM56-5B data is included, by policy
  (ADR-006). Fidelity is bounded by public estimates and openly sourced
  reference figures.

## 3. What IS present (so the limitations are not misread)

- Frozen contracts: C ABI v1 header, internal C++ header, canonical Rust types.
- `sim-types`: SI constants, `A320PhysicsState` mirror, `Subsystem`, `SimError`.
- `a320-ffi`: safe `FlightModel` wrapper; **5 passing tests (verified)**.
- C++ modules for atmosphere, aerodynamics, engines, ground contact and 6-DOF
  flight dynamics, compiled into a static library (seed + in-progress refinement).
- Rust subsystem implementations with unit tests in most crates (13/14
  implement `Subsystem`).
- Data files with provenance under `data/**` and `docs/data-sources/`.
- Documentation: interface contract, this report, decisions, architecture,
  milestones, build/test scripts, `tools/check_interfaces.sh`.

## 3.9 Integration findings (principal architect, final acceptance)

- **In-flight roll/AP coupling is not tuned.** The independent autopilot and
  FBW modules have passing unit tests, but the integrated AP->attitude->FBW
  loop can diverge during sustained cruise (a dutch-roll/roll coupling
  instability appears after ~60 s in the demonstrator). The `fly --scenario
  flight` preset therefore uses an app-level damped pitch-hold demonstrator,
  which is stable for at least 60 s. `--ap` selects the experimental
  integrated autopilot path; it is **not** production-ready.
- **No landing/approach demonstration.** Takeoff, climb, cruise hold and
  ground operations are exercised; a full ILS approach and flare are not.
- **Demo controllers are not aircraft systems.** The pitch-trim feed-forward
  used by `--demo-takeoff` lives in `rust/app`, not in the simulated A320.
  It is labelled as a demonstrator and does not claim FBW fidelity.
- **Save/load cannot restore hidden C++ engine thermal/filter state** because
  those fields are output-only in the frozen ABI (AGENT 19 finding).

## 4. Change control

Any change to frozen files must be approved by AGENT 01 and recorded in
`docs/DECISIONS.md`. The SHA256 pins in `tools/frozen.sha256` are verified by
`tools/check_interfaces.sh` (owner re-baseline via `--rebaseline`). When a
limitation is resolved by implemented, tested code, update the item here **and**
mark the corresponding milestone in `docs/MILESTONES.md` only after its test has
actually run and passed.
