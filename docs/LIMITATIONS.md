# Limitations & Confidence Report

**Read this before trusting any number the simulator prints.** This is an
honest, current-state report, not a roadmap. It is a non-certified engineering
simulation and is not an aircraft, flight-control system, or a substitute for
qualified aviation training.

**Snapshot: 2026-11-22 (TEAM E / ROLE 2 baseline pass); wave-5 update
2026-11-30 (§5); wave-6 update 2026-11-30 (§6); wave-7 update 2026-12-04 (§7);
wave-8 update 2026-12-05 (§8).** This report records what was actually observed
by this role, not what agents intend. Where a result comes from a clean worktree
at the baseline tag `v0.1.0-core` / `7ace958`, or from committed wave-5 HEAD
`fb8e965`, that is stated explicitly. Older sections are retained as history;
§8 is the current state.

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
  apron, buildings, terrain, sky and aerodrome lights (see
  `rust/rendering/src/scene/**` and `data/airports/ksfo_visual.json`).
- Wave 7 adds night/aerodrome lighting: the scene emits `DrawLayer::Emissive`
  runway edge/threshold/approach/taxiway lights from the shipped visual
  datasets; the backend classifies those materials, draws them additively and
  applies a per-frame time-of-day ambient scale clamped to `[0.15, 2.0]`.
  `scene/lighting.rs` uses an emissive multiplier of 0.06 by day and 1.0 at
  night. This is a procedural time-of-day cue, **not** a validated photometric
  lighting model, and its cost is not measured by the benchmark.
- Still absent: liveried/PBR aircraft models, a full 3D cockpit interior mesh,
  ground traffic, and visual validation of the texture, single directional
  shadow pass and night lighting against a real A320.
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
- The CLI scenario runner is integration-tested but not validated as a flight
  procedure: `./scripts/acceptance.sh` passes 5/5 scenarios as finite simulation
  outputs, not as operational evidence.
- `run --scenario ...` drives the C++ model directly with a scripted
  demonstrator law; `fly --scenario ...` uses the full `Simulator::step()`
  orchestration. The mandated order is implemented and exercised, but it is not
  validated against a real aircraft.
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

## 5. Wave-5 update (2026-11-30) — current state, supersedes stale items above

Measured by this role on committed wave-5 HEAD `fb8e965` ("X11 window backend,
production landing CLI, KSEA, Gate K"), clean tree, 10:14–10:15 UTC.

**Verified green:** `cargo build --workspace` exit 0; `cargo test --workspace`
**580 passed / 0 failed / 4 ignored**; `./scripts/acceptance.sh` PASS;
`./tools/check_interfaces.sh` PASS. Every app integration-test suite was also
run individually and passed (54 passed, 0 failed across 16 suites), including
`gates_k_wave5` 2/2. GPU-feature gate suites: `gates_d_renderer` 3 passed /
1 ignored, `gates_i_wave2` 4 passed / 0 failed.

**What wave 5 actually changed:**

- **Window launch:** the renderer prefers winit's X11 backend when both X11 and
  Wayland are present, because this host's Vulkan driver lacks
  `VK_KHR_wayland_surface`. This role re-ran `timeout 12 cargo run -q -p
  a320-sim --features gpu -- gui`: it survived to the timeout with no surface
  error. This fixes *launch on this host*, not display-rate or visual fidelity.
- **Production landing CLI:** `a320-sim land --seconds 140` now drives
  `ApproachController` via `CockpitAction`. Independently re-run: exit 0,
  touchdown sink **1.844 m/s**, max cross-track **4.850 m**,
  `touchdown_on_runway: true`, final `alt=-0.1m on_ground=1 gs=1.0m/s`. This is
  a physical simulation result, not flight-test or certification evidence.
- **Fourth airport:** KSEA shipped with dataset, visual, catalogue and
  provenance entries; Gate K 2/2 verifies it.
- **Bounded window with clicks:** Gate K presented 12/12 real frames, applied
  7 synthetic menu clicks and reached `Simulation` at EGLL/27R.

**Limitations still true after wave 5 (do not read the older text as resolved):**

- **Real-window performance exists but is not a stable frame rate.** Release
  headline: 2 014.581 µs average displayed frame, 37 469.458 µs 1% low,
  496.4 / 26.7 fps, 120/120 frames, CPU 85.6 % of one core, 56.2 MiB peak RSS.
  The bounded driver does not pace to the nominal 60 fps; 1% low is the
  2nd-slowest of 119 intervals. Headless numbers (27.137 µs average CPU
  iteration, 5.2 MiB peak RSS) are a separate regime — never compare them
  directly. See `docs/development/PERFORMANCE_PHASE5.md`.
- **GPU utilization percent / GPU time per frame remain unmeasured** (no timer
  query, `intel_gpu_top` permission denied). Report **unavailable**, not 0 %.
- **Landing stop telemetry (resolved in wave 7):** the `land` loop now runs to
  `LandingPhase::Stopped`, so the report records the stop position, stopping
  distance and `stopped_on_runway: true`; Gate K asserts those fields. The
  approach is still one fixed KSFO configuration, not general autoland.
- **Gate K artifact note (resolved):** `gate_k_land_cli.txt` now records the
  production `ApproachController` and the asserted stop telemetry.
- **Approach fix is a direct physics seed** in `main.rs` (an initial condition,
  not an in-flight control); principal integration should decide whether to move
  it behind the setup contract.
- **Synthetic clicks are not OS pointer / HID input**; no hardware device test.
- **APPR still uses a NavState geometry surrogate** — no ILS state exists in the
  frozen contract; no validated autopilot-driven ILS approach.
- **Device-side GPU upload** is only indirectly covered by the bounded window
  gate; Gate I verifies the CPU helper/byte contract, not a standalone device
  upload. **Hardware audio** remains unverified (recording mixer only).
- **AP remains experimental and uncertified** despite the 30-minute finite
  simulation gate; the CLI's `# integrated flight: OK` still means finite, not
  stable. `# landing: braking=true` and `on_ground=1` mean the ground model
  stopped the aircraft, not that handling qualities were validated.
- **No certification, Airbus/CFM proprietary data, or long-duration
  performance/stability run.** Wave-4 code was not re-measured by this role;
  later in-progress edits by other agents are not represented by these numbers.

## 6. Wave-6 update (2026-11-30) — visual/shadow and Gate L, current state

Measured by this role on committed HEAD `87defd2` ("procedural textures, shadow
mapping, Gate L window click-through"), clean tree, 11:12–11:13 UTC.

**Verified green:** `cargo build --workspace` exit 0; `cargo test --workspace`
**589 passed / 0 failed / 4 ignored**; `./scripts/acceptance.sh` PASS;
`./tools/check_interfaces.sh` PASS. All 16 app integration suites passed when
run individually (54 passed, 0 failed). `gates_l_gui_sink` runs **0 tests**
without `--features gpu` and **1 passed / 0 failed** with it — do not count the
featureless run as a gate pass.

**What wave 6 actually changed:** the wgpu backend now uploads a procedural
texture atlas and A2 material flags, and renders one directional shadow pass
(depth-only `Depth32Float`, comparison sampling, constant bias) from the
read-only `Lighting` snapshot. Rendering device/unit tests pass. An optional
`gpu-timer-query` Cargo feature exposes `last_gpu_frame_ns()`. Gate L presented
12/12 real frames in a bounded window and applied 7 synthetic winit
`CursorMoved`/`MouseInput` events through `WindowEventSink`, reaching
`Simulation` at EGLL/27R.

**Caveats that remain explicit (do not read the older text as resolved):**

- **ILS surrogate unchanged.** APPR capture is still validated against NavState
  geometry; the frozen contract has no ILS state and there is no certified or
  autopilot-driven ILS approach. No wave-6 change touches this.
- **Hardware audio unchanged.** Cues still drive a deterministic recording
  mixer; no audio playback device, no samples/decoder, no hardware test.
- **Visual fidelity is still procedural.** The new atlas, materials and single
  orthographic shadow cascade are approximations: no liveried/PBR assets, no
  cascade fitting beyond the descriptor, no visual comparison against a real
  A320, and no measured cost of these passes in the benchmark (it calls
  `run_window_test_with_source`, which installs no A2 `SceneParts`). The CPU-side
  `scene/lighting.rs` comments still describe a descriptor with "no shadow
  pass" while the GPU backend now implements one — an owner-side doc mismatch.
- **Gate L input is synthetic.** Events are injected by the test frame source
  through `WindowEventSink`; winit's own event loop is not yet wired to an input
  sink. No OS pointer device or HID test.
- **GPU utilization / per-frame GPU time still unmeasured by the benchmark.**
  The timer-query feature exists but is not enabled by `performance.rs`; report
  `unavailable`, never 0 %. The 60 fps target remains unpaced (171–329 fps wall
  throughput across runs); the 1% low is the 2nd-slowest of 119 intervals.
- **Wave-6 headline performance** (Release, real window): 1 887.002 µs average
  displayed frame, 47 125.095 µs 1% low, 529.9 / 21.2 fps, 4.135 µs physics,
  41.814 µs integrated update, 84.2 % CPU of one core, 60.2 MiB peak RSS,
  120/120 frames. Headless is a separate regime (29.539 µs average CPU
  iteration, 5.2 MiB peak). See `docs/development/PERFORMANCE_PHASE5.md`.
- **AP remains experimental and uncertified**; the CLI's `OK` means finite, not
  stable. No certification, proprietary Airbus/CFM data, or long-duration
  performance/stability run. Later in-progress edits by other agents are not
  represented by these numbers.

## 7. Wave-7 release limitations (2026-12-04, E2) — current state

`docs/RELEASE_NOTES.md` uses the descriptive label **v0.2.0-phase4 / wave 7**;
the wave-6 parent is `87defd2`. The rolling `v0.2.0-phase4` tag is republished at
the wave-7 commit; there is no `v0.3.0` tag or 0.3.0 package because the
workspace manifest is frozen at 0.1.0.

**Verified on this tree:** `cargo test --workspace` **594 passed / 0 failed /
4 ignored**; `cargo check -p a320-sim --features gpu,audio` pass;
`./scripts/acceptance_phase4.sh` **PASS** with Gates A, B, C, D software,
D window, E, H, I, I GPU upload, J, K, K GUI window and L all PASS;
`./scripts/package.sh` pass with **96 checksummed files**. The new
`scripts/cleanroom_verify.sh` and CI `cleanroom` job automate clean-room
checking; the results above are from the current tree, not a separate cleanroom
transcript.

These caveats are the release-position version of §2–§6 and remain explicit:

- **Not a certified product.** Non-certified engineering simulation; estimated
  or openly sourced coefficients; no handling-quality, performance-envelope or
  failure-behaviour validation.
- **ILS surrogate:** APPR capture is validated against NavState geometry; the
  frozen contract has no ILS state and there is no certified ILS/APPR approach.
- **Hardware audio:** state-derived cues drive a recording mixer only; no
  playback device, samples/decoder or hardware test.
- **Visual fidelity:** wave 6's atlas/materials and single shadow cascade plus
  wave 7's emissive aerodrome lights and time-of-day ambient scale are
  procedural approximations; no livery/PBR assets, no photometric validation of
  the night lighting, no real-aircraft visual comparison, and no profiled cost
  of those passes in the benchmark.
- **Input:** Gate L clicks are synthetic winit events through `WindowEventSink`;
  no OS pointer/HID device test.
- **GPU usage:** optional `gpu-timer-query` exists but the benchmark does not
  enable it; report `unavailable`, never 0 %. The 60 fps target is unpaced.
- **Telemetry/documentation status:** wave 7 populated the landing `stop_*`
  fields, corrected the Gate K artifact note and the `scene/lighting.rs`
  shadow-pass comment, and brought `INSTALLATION.md` / `USER_GUIDE.md` up to the
  GUI. The fixed KSFO approach remains the limit of the `land` command.
- **Release engineering:** the manifest and package directory are 0.1.0-named;
  the rolling phase tag is `v0.2.0-phase4`. `scripts/cleanroom_verify.sh` and
  the CI cleanroom job verify the committed tree; display-only gates are
  honestly `IGNORED` on headless runners.

## 8. Wave-8 update (2026-12-05) — current state

Wave 8 is a working tree on top of wave-7 commit `fd308bb`. It hardens the real
input path, adds an airport-parametric approach frame and measures the wave-7
night scene; it is not a certified system and not a new version.

- **Input identities, not hardware:** `winit_to_cockpit_actions` feeds real
  winit `WindowEvent` values (cursor, mouse buttons, wheel, top-level `Event`)
  and the `KeyboardEvent`/`JoystickEvent` values produced by this crate's
  winit/gilrs adapters through the real `InputHub`. It proves identity mapping,
  edge handling, deterministic replay and that no physics state is written. It
  does **not** open a window, read a physical keyboard/mouse/gamepad, or
  exercise the winit event loop. winit 0.30 makes `KeyEvent` non-constructible
  outside a live event, so keyboard tests use `from_winit_key_parts`, which is
  exactly what `from_winit_key_event` calls.
- **Joystick throttle precedence is now explicit:** the default config binds
  the first joystick's throttle axes, so an absent stick used to read `0.0` and
  overwrite keyboard throttle commands. Absolute axes now take precedence only
  after the device reports that axis. A present axis still overrides the
  keyboard; there is no merge or calibration of a real lever here.
- **Approach is airport-parametric but still surrogate guidance:**
  `ApproachController::for_icao`/`for_runway`/`with_runway_frame` read shipped
  datasets and prime the frozen `LandingGuidance` with a synthetic fix state.
  They do not validate an approach procedure, a STAR/IAP, obstacle clearance or
  a certified ILS; APPR remains a NavState surrogate. The shipped `land` CLI
  still uses the fixed KSFO initial condition and the historical lazy capture.
- **Night lighting is measured, not photometrically validated:** the GPU
  profile installs the real scene and reports night/dusk frame times, shadow
  pass counts and optional GPU timestamps for one KSFO scene on this host.
  There is no comparison with real aerodrome photometry, no multi-airport or
  weather sweep, and no claim that the numbers transfer to other GPUs.
- **Not validated for flight:** all earlier caveats remain: estimated
  coefficients, no handling-qualities or failure-behaviour validation,
  procedural visuals, recording-mixer-only audio, no physical HID/audio device
  test, experimental AP, and no certified autoland.
- **No wave-8 version/tag/package:** the frozen manifest stays `0.1.0`; the
  rolling tag `v0.2.0-phase4` is republished at the wave-8 commit; there is no
  `v0.3.0` tag or 0.3.0 package.

## 9. Wave-9 update (2026-12-06) — current state

Wave 9 is a working tree on top of wave-8 commit `87b2a2b`. It proves
multi-airport landings with the production controller, measures optional GPU
timestamps, and fixes two real terrain/altitude bugs it uncovered. It is not a
certified system and not a new version.

- **Multi-airport landings are measured, not just accepted:** Gate N drives the
  real `Simulator`, `Hydraulics`, FBW and C++ model through the production
  `ApproachController` for KSFO 10L, EGLL 27R, LFPG 26R and KSEA 34R. All four
  touch down on the runway with mains-first contact and stop on it, with peak
  explicit-frame cross-track **0.028–5.164 m** and touchdown sink **0.835–2.052
  m/s**. The demonstrator flares early and floats: touchdown is **1355–2064 m
  past the threshold**, not at a normal aiming point. This is still
  estimator-based surrogate guidance on a flat terrain platform; it is not
  approach-procedure, obstacle or ILS validation.
- **Ground-contact elevation sign bug (fixed):** `cpp/ground_physics/src/ground.cpp`
  treated `ground_elevation_m` as a down-positive NED coordinate
  (`ground_z = +elevation`), while `flight_model`, instruments, the world
  assertion and `parked()` all treat it as height above the datum (positive
  up). At LFPG (119.5 m) the contact plane was twice the field elevation too
  low, so a correctly flared aircraft fell through the visual surface and the
  report recorded a ~26 m/s "touchdown"; KSFO (3.96 m) had hidden the error.
  The C++ contact test helper was corrected to the same convention. This is a
  behaviour fix, not a new flight model.
- **Radio-altitude sign bug (fixed):** `hydraulics::landing::radio_altitude_m`
  added `ground_elevation_m` instead of subtracting it, inflating RA by twice
  the field elevation (238 m at LFPG, 264 m at KSEA) and preventing guidance
  capture. It now uses `-z - elevation - gear`, matching the rest of the tree.
- **Approach fix is now upwind of the threshold:** `ApproachRunwayFrame::from_end`
  and `setup_land_sim_for` place the fix at `-distance * heading_direction` with
  velocity toward the threshold. The previous sign put the fix past the
  threshold flying away, which the explicit-frame tests exposed. The frame also
  carries `airport_elevation_m` (field elevation) because priming and the
  terrain platform are referenced to the field, not the threshold.
- **GPU timestamps are measured on this host:** with
  `--features "gpu,rendering/gpu-timer-query"` (no frozen-file change) the
  benchmark reports real `TIMESTAMP_QUERY` readbacks: **117/120** frames in the
  direct Gate N run, main-colour-pass avg **20.428 µs**, p99 **67.332 µs**
  (night 17.477 µs / 57, dusk 23.231 µs / 60); the clean-room run measured
  32.524 µs / 101.501 µs. Across four runs the average ranged **16.6–32.5 µs**
  and p99 **41.9–101.5 µs**. It is one scene on one integrated adapter at
  320x240, the shadow pass is not timed, and GPU **utilization** remains
  unavailable. No utilization percentage is claimed.
- **Clean-room and package checks:** `scripts/cleanroom_verify.sh` passed all
  four stages on wave-9 commit `207a386` (build, 611 workspace tests, 6/6
  CTest, Gates A–N with 665 outcomes and 0 failures); transcript
  `cleanroom_207a386.txt`. The package smoke test
  (`package_smoke_wave9.txt`) verifies 104 checksummed files and the five
  headless CLI commands. Both are for this tree; any later commit needs a
  re-run.
- **Not validated for flight:** all earlier caveats remain: estimated
  coefficients, no handling-qualities or failure-behaviour validation,
  procedural visuals, recording-mixer-only audio, no physical HID/audio device
  test, experimental AP, and no certified autoland. APPR remains a NavState
  surrogate.
- **CLI help gap:** the frozen `rust/app/src/main.rs` `help` text does not list
  the `land` subcommand, although `land` works and is exercised by tests. The
  file is owner-frozen, so the gap is documented rather than edited.
- **No wave-9 version/tag/package:** the frozen manifest stays `0.1.0`; the
  rolling tag `v0.2.0-phase4` is republished at the wave-9 commit; there is no
  `v0.3.0` tag or 0.3.0 package.
