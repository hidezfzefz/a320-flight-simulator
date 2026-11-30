# Limitations & Confidence Report

**Read this before trusting any number the simulator prints.** This is an
honest, current-state report, not a roadmap. It is a non-certified engineering
simulation and is not an aircraft, flight-control system, or a substitute for
qualified aviation training.

**Snapshot: 2026-11-22 (TEAM E / ROLE 2 performance + documentation pass).**
Other Phase 4 agents are editing concurrently; this report records what was
actually observed by this role, not what agents intend. Where a result comes
from a clean worktree at the baseline tag `v0.1.0-core` / `7ace958`, that is
stated explicitly.

## 0. Current integration state (why fidelity claims are limited)

- **Foundation is tested:** `cargo test -p a320-ffi` → 5 passed, 0 failed
  (ABI version, version string, default config, bad-`dt` rejection, finite
  on-ground stepping), re-verified this snapshot.
- **Workspace suite is green at the baseline snapshot:** `cargo test --workspace`
  was run by this role and returned **exit 0, 262 passed, 0 failed** across 43
  test-result groups; `./scripts/test.sh` returned **6 passed, 0 failed** for
  the C++ CTest suite. This is corroborated by
  `docs/development/ACCEPTANCE_BASELINE.log` and
  `docs/development/PHASE4_BASELINE.md`. An earlier revision of this document
  claimed `cargo test --workspace` failed (exit 101) at
  `parked_state_is_finite_after_200_steps`; that was a stale intermediate
  observation and is **no longer accurate** — the test passes in the runs
  above. (During this snapshot the live tree was intermittently uncompilable
  because other agents were mid-edit, e.g. an in-progress
  `rust/world/src/visual/` addition; that is a transient work-in-progress
  state, not a test result.)
- **Most subsystem crates contain real code**, not stubs: `sim-core`, `fbw`,
  `hydraulics`, `electrical`, `fuel-env`, `navigation`, `instruments`,
  `autoflight`, `cockpit`, `world`, `weather`, `input-audio` and `ui` implement
  `Subsystem` and ship unit tests. `rust/rendering` implements its own
  `Renderer` trait instead of `Subsystem` (contract gap).
- **But passing tests are not proof of correct flight.** The suite checks
  finiteness, determinism and documented per-module behaviour; it does not
  validate stability, track keeping or handling qualities. Measured divergence
  is recorded in §3.9.
- `rust/app` is a **headless harness** with two paths: `run --scenario ...`
  drives the C++ model directly with a scripted demonstrator law;
  `fly --scenario ...` runs the full subsystem orchestration but, for the
  in-flight preset, still falls back to an app-level temporary controller.
  These controllers are explicitly **not** autopilots or simulated aircraft
  systems (see §2.9).
- All flight-model and aircraft-system numbers remain **engineering
  estimates** or openly sourced figures, not certified data.

Nothing here should be described as "validated" or "flying correctly" just
because an integrated build/test run passed.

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

### 2.1 Visual / 3D / assets (updated for Phase 4)
- A real `wgpu-30`/`winit-0.30` interactive backend now exists in
  `rust/rendering/src/backend/` behind the `gpu` Cargo feature; it creates a
  window, depth/MSAA targets and a camera uniform, and renders a procedural
  scene. The **default** build remains dependency-free and still uses the
  ASCII `SoftwareRenderer`; the legacy `GpuRenderer` stub is retained only for
  the default contract test and is documented as such.
- Procedural geometry now covers an A320 exterior, runway/markings, taxiways,
  apron, buildings, terrain, sky and point lights (see
  `rust/rendering/src/scene/**` and `data/airports/ksfo_visual.json`).
- Still absent: textured/liveried aircraft models, a full 3D cockpit interior
  mesh, ground traffic, PBR materials/shadow maps beyond descriptors, and any
  visual fidelity validation against a real A320.
- The bounded GPU window self-test **runs and passes** with an interactive
  display and `--features gpu` (Gate D: 1 passed, 0 failed — real Vulkan wgpu
  frames). Only the separate capability **probe** is `#[ignore]`d and is never
  counted as a pass; see `docs/development/artifacts/gate_d_gpu_window.txt`.
- `rust/rendering` intentionally does not implement `Subsystem`: it is a
  frame-rate read-only consumer (documented waiver).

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
  data views); `cockpit::raster` additionally rasterises real state into
  graphical RGBA8 PFD/ND/ECAM screens (wave 3), whose CPU byte-upload contract
  is verified. This is a prototype display path, **not** a validated avionics
  suite, and a real ILS state is still absent from the frozen contract.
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
- No integrated flight-behaviour regression test that asserts *stability* or
  track keeping (the existing suite asserts finiteness/determinism only).
- **Performance is profiled in two separate regimes**: headless CPU iterations
  (`PERFORMANCE_PHASE4.md`) and real wgpu/winit displayed frames with
  1% low, physics/update, CPU and memory (`PERFORMANCE_PHASE5.md`). They must
  not be mixed. **Still absent:** GPU utilization percent / per-frame GPU time
  (no counter or timer query), a paced long-run frame-time test, and a
  long-duration performance/stability run.

### 2.7 Safety / certification
- Not certified, not validated, not suitable for training credit. No DO-178C /
  DO-330 processes, no requirements traceability, no verification of failure
  behaviour. Do not use for operational decisions.

### 2.8 Proprietary data
- No licensed/proprietary Airbus or CFM56-5B data is included, by policy
  (ADR-006). Fidelity is bounded by public estimates and openly sourced
  reference figures.

### 2.9 Classification: simulation vs demonstrator vs controller vs AP

Do not conflate these four categories. Only the first is a simulated aircraft
system, and even it is unvalidated.

| Category | Examples in this repo | Status |
|---|---|---|
| **Actual simulation** | C++ 6-DOF integrator/aero/engine/atmosphere/ground; Rust weather, world, electrical, fuel, hydraulics, FBW, navigation, instruments, audio; `Simulator::step()` orchestration | Real code, deterministic, finite in tested scenarios; coefficients estimated, not validated |
| **Scripted demonstrator** | `run --scenario parked/start/takeoff/cruise` with `demo_control` in `rust/app/src/main.rs` (writes elevator/throttle directly) | Demo law in the app; **not** a flight-control computer |
| **Temporary controller** | `fly --scenario ready --demo-takeoff` sidestick + pitch-trim feed-forward; `run_cruise_demo` damped pitch hold in `rust/app/src/simulation.rs` | App-level helpers making the demos possible; **not** FBW/autoflight fidelity |
| **Basic autopilot** | `--ap` path: `rust/autoflight` + AP→FBW attitude adaptation in `Simulator::step()` | **FUNCTIONAL IN SIMULATION** for HDG/ALT hold: passes a 30-minute, multi-case regression (max bank 20.75°, max beta 0.25°, max 1.07 g). NOT certified, no ILS/APPR mode. See `docs/development/EXPERIMENTAL_AP.md` |

The CLI's `# integrated flight: OK` message only means the run ended with a
**finite state**. Diverged runs also print "OK" (see §3.9 and
`docs/FLIGHT_REPORT_PHASE4.md`).

### 2.10 Performance and GPU limitations
- **Headless** profiling (`PERFORMANCE_PHASE4.md`): controller + fixed-step
  update + ASCII HUD, no display/vsync/3D scene. Its "FPS" is CPU throughput,
  **not** graphical frames per second.
- **Real-window** profiling (`PERFORMANCE_PHASE5.md`): a bounded wgpu/winit
  window presents 120 real frames and records displayed frame interval, 1% low,
  physics and integrated update, CPU and memory. Its target of 60 fps is
  nominal — the bounded driver does not pace to 60 fps and measured wall
  throughput was 96–251 fps. This proves presentation, not a stable display
  rate.
- **GPU usage percent is not measured**: real frames are submitted on a real
  adapter, but `intel_gpu_top` lacks the required permission, no sysfs
  `gpu_busy_percent` is exposed and there is no GPU timer-query instrumentation.
  Report **unavailable**, never "0 %" and never an invented value.
- The 1% low is the 2nd-slowest of only 119 intervals and is dominated by
  compositor/shared-host scheduling. It is a noise indicator, not a guaranteed
  worst case. See `PERFORMANCE_PHASE5.md` §3.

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

- **In-flight roll/AP coupling was diagnosed and the root cause fixed.**
  Historical divergence (evidence below) was caused by a sign error in the
  FBW sideslip feedback, not by gain tuning. After the fix the integrated AP
  passes a real 120 s closed-loop regression (max bank 0.011°, max beta
  0.0145°) and a 30-minute multi-case gate (1 800 s, max bank 20.75°, max beta
  0.25°, ≤ 1.07 g, AP engaged at end; `ap_30min_regression.txt`). Those are
  finite simulation outputs, **not** certification or handling-quality
  validation. The AP remains **experimental**; see
  `docs/development/EXPERIMENTAL_AP.md` for the exit criteria.
- **Historical measured divergence (TEAM E / ROLE 2, 2026-11-22, before the
  sign fix; exact telemetry in `docs/FLIGHT_REPORT_PHASE4.md` §5):**
  - `fly --scenario flight --seconds 60 --wind-kt 0` ended at
    `IAS=780.7 kt, roll=-142.8°, VSI=-17684 fpm, FMA=---/---, AP=false` —
    diverged in still air at 60 s. The earlier claim that the default hold is
    "stable for at least 60 s" was configuration-specific (zero wind, short
    window) and is not generally true.
  - `fly --scenario flight --seconds 30` with the **default** weather preset
    (8 kt wind) already ended at `roll=105.7°, alpha=49.0°, VSI=+6812 fpm,
    AP=false`.
  - `fly --scenario flight --ap --seconds 30` with default weather ended at
    `IAS=806.5 kt, roll=123.5°, AP=false`.
  - All three runs still printed `# integrated flight: OK`, because that
    message only checks finiteness. **No stability claim may be made from it.**
- **No autopilot-driven ILS approach.** A manual physical approach/flare/
  touchdown/rollout gate passes (Gate C) and the `land` CLI demo brakes to a
  stop, but the experimental AP has no approach/flare mode validation.
- **Demo controllers are not aircraft systems.** The pitch-trim feed-forward
  used by `--demo-takeoff` and the `run_cruise_demo` pitch hold live in
  `rust/app`, not in the simulated A320. They are labelled as demonstrators
  and do not claim FBW fidelity (see §2.9).
- **Save/load cannot restore hidden C++ engine thermal/filter state** because
  those fields are output-only in the frozen ABI (AGENT 19 finding).

## 4. Change control

Any change to frozen files must be approved by AGENT 01 and recorded in
`docs/DECISIONS.md`. The SHA256 pins in `tools/frozen.sha256` are verified by
`tools/check_interfaces.sh` (owner re-baseline via `--rebaseline`). When a
limitation is resolved by implemented, tested code, update the item here **and**
mark the corresponding milestone in `docs/MILESTONES.md` only after its test has
actually run and passed.
