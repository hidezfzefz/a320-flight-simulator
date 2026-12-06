# Milestone board (principal architect)

Legend: `[x]` integrated + tested · `[~]` implemented, verification in progress · `[ ]` not started

## Phase 0 — Foundation — COMPLETE
- [x] Environment inspected (8 cores, 23 GiB, Rust 1.101, GCC 16.2, CMake 4.3)
- [x] Workspace skeleton (17 crates) created
- [x] Frozen C ABI `cpp/include/a320_ffi.h` published (v1)
- [x] Frozen C++ internal contract `cpp/include/a320_internal.hpp`
- [x] Canonical Rust types `rust/sim-types`
- [x] C++ static library builds; Rust FFI wrapper links via `build.rs`
- [x] `cargo build --workspace` green
- [x] `tools/check_interfaces.sh` green (with documented rendering waiver)

## Phase 1 — First flyable A320 — COMPLETE
- [x] 6-DOF integrator with quaternion kinematics, wind, Coriolis, guards
- [x] Continuous aerodynamic model (stall roll-off, high-lift, ground effect)
- [x] Engine start/spool/thrust model (CFM56-5B class, estimates labelled)
- [x] FBW command path with normal/alternate/direct laws and protections
- [x] Gear/ground contact, brakes, anti-skid, steering; parked-aircraft rest verified
- [x] Weather/atmosphere feeding density, wind and turbulence into physics
- [x] Headless CLI scenario runner (`run --scenario ...`)
- [x] Integrated `fly` command wiring all subsystems in the mandatory order
- [x] All 260 Rust tests and 6 C++ CTest cases pass
- [x] Crosswind ground-roll roll restraint (bank < 0.002 deg on ground; tested)

## Phase 2 — Aircraft systems — IMPLEMENTED, INTEGRATED
- [x] Electrical/APU, fuel/pneumatic/environmental, hydraulics/gear, failures
- [x] Interconnected through single-writer `AircraftState` and cockpit control channel

## Phase 3 — Cockpit & avionics — MODEL LAYER IMPLEMENTED
- [x] PFD/ND/ECAM data providers, FMA/alerts, ASCII PFD renderer
- [x] FCU/MCDU interaction model, AP/FD modes, guidance and autothrust
- [x] `wgpu-30` + `winit-0.30` interactive backend behind feature `gpu`; `cargo check -p a320-sim --features gpu` passes
- [x] Graphical-frame display lists for PFD/ND/ECAM from real state (tested)
- [x] Textured cockpit: PFD/ND/ECAM raster screens uploaded to the 3D cockpit
      quads (wave 3, `db70901`; CPU byte contract + bounded window verified,
      device-side upload only indirect — see wave-3 gaps below).

## Phase 4 — Interactive simulator — DELIVERED PROTOTYPE
- [x] Real wgpu/winit window + depth/MSAA + camera; procedural A320 exterior, runway, taxiways, apron, buildings, terrain, sky, lighting descriptors
- [x] KSFO visual dataset from OurAirports (public domain) with provenance
- [x] Direct keyboard/mouse/joystick input through `InputHub` → `CockpitAction` → FBW/systems
- [x] Calibration, dead zones, sensitivity, reversed axes, saved JSON config
- [x] Manual-flight scenarios: taxi, takeoff, climb, pitch/roll steps, heading change, level/descent
- [x] Landing: physical approach/flare/touchdown/rollout gate passes; CLI `land` stops on ground
- [x] FBW sideslip sign root-cause fixed; AP passes a real 120 s closed-loop regression (still not 30-min certified)
- [x] Gates A-E, G implemented in `rust/app/tests/gates_*.rs`
- [x] Bounded GPU window self-test runs and passes with a display + `--features gpu`
  (Gate D: 1 passed, 0 failed). Only the separate capability **probe** remains
  `#[ignore]`d; it is never claimed as a pass.

## Phase 5 — Refinement — PARTIAL
## Phase 6 — Release engineering — PARTIAL
- [x] `scripts/package.sh` produces a checksummed release directory
- [x] `scripts/acceptance.sh` runs full build/test/scenario gate
- [x] Clean-room verification script and CI job added
  (`scripts/cleanroom_verify.sh`, `cleanroom` job in `.github/workflows/ci.yml`)
- [ ] Final tagged clean-room run and release package after open defects close

**Scope note:** This board tracks integrated, tested work, not agent claims.

## Phase 4 — TEAM E / ROLE 2 addendum (2026-11-22, measured snapshot)

Only entries with a test this role actually ran are ticked. Work owned by other
Phase 4 agents is deliberately left unticked here.

- [x] Full integrated performance profile implemented as a runnable benchmark
  (`rust/app/tests/performance.rs::integrated_simulation_full_profile`).
  **Evidence:** `cargo test -p a320-sim --test performance` → 2 passed, 0 failed
  (debug) and `cargo test --release -p a320-sim --test performance` → 2 passed,
  0 failed (Release, clean worktree at `v0.1.0-core`). Measured values, host
  details and method in `docs/development/PERFORMANCE_PHASE4.md`.
- [x] Baseline verification re-run by this role: `cargo test --workspace` →
  **262 passed, 0 failed**; with the new profile test added,
  `cargo test --workspace` (clean worktree) → **263 passed, 0 failed**;
  `./scripts/test.sh` → **6 C++ tests passed, 0 failed**.
- [x] Honest Phase 4 flight/integration report written, classifying actual
  simulation, scripted demonstrator, temporary controller and experimental AP
  (`docs/FLIGHT_REPORT_PHASE4.md`); measured divergence reproduced there.
- [x] `docs/development/EXPERIMENTAL_AP.md` declares the AP **not functional**
  until the long-duration tests actually pass.
- [x] `docs/LIMITATIONS.md` corrected: the old "workspace tests fail" claim was
  stale; new divergence and GPU/performance limitations recorded.
- [ ] **Experimental autopilot** — NOT COMPLETE. Long-duration (≥30 min sim)
      stability, track-keeping, approach/flare and integration-gate tests are
      not implemented or not passing. Do not tick this until
      `docs/development/EXPERIMENTAL_AP.md` §3 criteria 1–6 pass.
- [ ] Graphical frame-rate / GPU-usage validation — not implemented (no GPU
      backend, no display; only headless CPU throughput is measured).
- [ ] Phase 4 acceptance gates A–E/G (TEAM E / ROLE 1) — not run or certified
      by this role; not ticked here.
- [ ] 3D renderer, real instruments, 3D scenery, hardware audio/input —
      still not implemented or unverified (see `docs/LIMITATIONS.md`).

**Classification reminder:** the integrated C++ model and subsystem
orchestration are a real (unvalidated) simulation; `run --scenario` laws are
scripted demonstrators; `--demo-takeoff`/`run_cruise_demo` are temporary
app-level controllers; `--ap` is experimental and not functional.

## Phase 4 wave 3 — TEAM E / ROLE 2 measured addendum (2026-11-30)

All ticks below are backed by a command this role ran on committed wave-3 HEAD
`db70901`, or by a gate artifact recorded at that HEAD. Work owned by other
agents is not re-certified here. Wave 3 is a **prototype refinement**, not a
validated aircraft.

- [x] Wave 3 committed (`db70901`): GPU cockpit screen textures, FCU latch
      contract / APPR capture, state-derived audio, AppFlow wiring, Gate I.
- [x] Workspace green **at committed `db70901`** (2026-11-30 03:43–03:45 UTC):
      `cargo build --workspace` → exit 0; `cargo test --workspace` →
      **549 passed, 0 failed, 3 ignored**; `./scripts/acceptance.sh` → **PASS**
      (5/5 integrated subsystem scenarios, final states finite).
- [x] Gate suite recorded PASS at wave-3 HEAD (E1,
      `docs/development/artifacts/phase4_acceptance_summary.txt`): A 3/3, B 3/3,
      C 2/2, D software 3/3, D GPU bounded window **1/1**, E 3/3, H 4/4,
      I 3/3, I GPU upload helper 4/4; gate command failures 0.
- [x] Real-window performance profile (this role): 3 × Release+GPU and
      1 × Debug+GPU runs, **3 passed / 0 failed each**; 120/120 real frames
      presented on a wgpu/winit window. Headline displayed frame time
      **2 577.843 µs** avg, **29 078.282 µs** 1% low; physics **2.871 µs**;
      integrated update **73.082 µs**; CPU **74.4 %** one core; peak RSS
      **59.4 MiB**; GPU utilization **unavailable**. Full method, repeats and
      caveats: `docs/development/PERFORMANCE_PHASE5.md`.
- [x] AP regressions recorded as simulation output (not certification):
      120 s → bank ≤ 0.0111°, beta ≤ 0.0145°, AP engaged at end; 30 min →
      1 800 s, bank ≤ 20.75°, beta ≤ 0.25°, ≤ 1.07 g, AP engaged at end
      (`docs/development/artifacts/ap_*_regression.txt`).
- [x] Cockpit raster / GPU-upload contract verified: PFD/ND/ECAM RGBA8,
      768×768, 256-byte alignment, state-sensitive, deterministic; CPU byte
      contract only — see gap below.

### Honest remaining gaps (wave 3, E2)

- [ ] **GPU utilization percent / per-frame GPU time** — not measured. No
      timer-query instrumentation and `intel_gpu_top` lacks CAP_PERFMON; see
      `PERFORMANCE_PHASE5.md §5`. Not "0 %".
- [ ] **60 fps pacing not demonstrated.** The bounded driver re-requests
      redraws and presented at 96–251 fps wall, so the 120-frame profile is
      ~0.5–1.2 s, not 2 s at a stable 60 fps. It proves real presentation, not
      a guaranteed display rate.
- [ ] **APPR capture uses a NavState geometry surrogate** — the frozen contract
      has no ILS state. `simulation.rs` still forwards raw FCU levels with its
      own edge latches; principal integration must decide whether to switch to
      `apply_fcu_latches` (Gate I artifact).
- [ ] **Audio playback not verified on hardware** — state-derived cues drive a
      recording mixer; real `cpal` output needs an audio device.
- [ ] **Real GPU upload on a device not independently verified.** Gate I checks
      the pure CPU helper and byte contract; actual `Queue::write_texture` is
      exercised only indirectly by the bounded window gate.
- [ ] **Experimental AP still not certified.** The 30-min gate is finite,
      stable-looking simulation output, not handling-quality validation; the
      "OK" CLI marker still means finite, not correct.
- [ ] **Phase 6 clean-room build / release notes** — still open.
- [ ] Gate certification (A–I) remains TEAM E / ROLE 1's ownership; this role
      quotes the recorded artifacts and does not re-certify them.

## Phase 4 wave 5 — TEAM E / ROLE 2 final measured addendum (2026-11-30)

All ticks are backed by a command this role ran on committed wave-5 HEAD
`fb8e965` ("X11 window backend, production landing CLI, KSEA, Gate K"), clean
tree. Wave 5 is a prototype refinement, not a validated aircraft.

- [x] Wave 5 committed (`fb8e965`): X11 backend preference, production `land`
      CLI via `ApproachController`, fourth airport (KSEA), Gate K.
- [x] Workspaces green **at `fb8e965`** (2026-11-30 10:14–10:15 UTC):
      `cargo build --workspace` → exit 0; `cargo test --workspace` →
      **580 passed, 0 failed, 4 ignored**; `./scripts/acceptance.sh` → **PASS**;
      `./tools/check_interfaces.sh` → **PASS** (frozen hashes + subsystem +
      unsafe policy).
- [x] Every app integration-test suite run individually, all green:
      `ffi_contract` 7, `gate_ap_30min` 1, `gate_ap_long_duration` 1,
      `gates_a_fbw` 3, `gates_b_manual_flight` 3, `gates_c_landing` 2,
      `gates_d_renderer` 3, `gates_e_state_agreement` 3, `gates_g_regression` 3,
      `gates_h_new_wave` 4, `gates_i_wave2` 3, `gates_j_wave4` 3,
      `gates_k_wave5` 2, `manual_flight_diag` 8, `performance` 3,
      `physics_behavior` 5 — **54 passed, 0 failed** across those suites.
      GPU-feature variants: `gates_d_renderer` 3 passed / 1 ignored,
      `gates_i_wave2` 4 passed / 0 failed.
- [x] Gate K recorded PASS: `gates_k_wave5` 2/2; the bounded winit/wgpu window
      with synthetic menu clicks presented **12/12** real frames, applied
      7 clicks, ended on `Simulation` with EGLL/27R and 177 physics steps.
      Clicks are injected at region centres from the frame source, **not** from
      an OS pointer device (`gate_k_gui_menu_click_through.txt`).
- [x] `land` CLI independently re-run by this role: `land --seconds 140` exit 0,
      touchdown sink **1.844 m/s**, max cross-track **4.850 m**,
      `touchdown_on_runway: true`, final `alt=-0.1m on_ground=1 gs=1.0m/s`.
      The 8 s relight outage was removed by not calling `a320_reset` at the
      approach fix.
- [x] X11 window on this host: `timeout 12 cargo run -p a320-sim --features gpu
      -- gui` stayed alive until the timeout with no surface error.
- [x] Real-window performance re-measured (this role): 3 × Release+GPU and
      1 × Debug+GPU runs, **3 passed / 0 failed each**, 120/120 real frames.
      Headline displayed frame time **2 014.581 µs** avg, **37 469.458 µs** 1%
      low; physics **2.883 µs**; integrated update **53.943 µs**; CPU **85.6 %**
      one core; peak RSS **56.2 MiB**; GPU utilization **unavailable**. Full
      method and caveats: `docs/development/PERFORMANCE_PHASE5.md`.

### Honest remaining gaps (wave 5, E2)

- [x] **Landing report now records the final stop (wave 7).** The `land` loop
      waits for `LandingPhase::Stopped` instead of breaking at 1 m/s; the report
      contains `stop_x_m`, `stop_y_m`, a nonzero stopping distance and
      `stopped_on_runway: true`. Gate K asserts the fields.
- [x] **Gate K artifact note corrected (wave 7).** `gate_k_land_cli.txt` now
      names the production `ApproachController` and records the asserted report;
      the stale demonstrator note is gone.
- [ ] **Approach fix is a direct physics seed** in `main.rs` (position, velocity,
      attitude written before the controller runs). It is an initial condition,
      not an in-flight input, but principal integration should decide whether to
      move it behind the setup contract.
- [ ] **Synthetic clicks are not real OS pointer input** — Gate K injects
      normalised region-centre clicks from the frame source; no HID device test.
- [ ] **GPU utilization percent / per-frame GPU time** still unmeasured (no
      counter, permission denied); **60 fps pacing** still not demonstrated.
- [ ] **APPR capture surrogate, device-side GPU upload, hardware audio,
      AP certification** remain open from wave 3; see §8 and `LIMITATIONS.md`.
- [x] **Clean-room build / release notes (wave 7).** `scripts/cleanroom_verify.sh`
      and the CI `cleanroom` job run the four stages from a clone at HEAD;
      `docs/RELEASE_NOTES.md` records the measured results openly. Gate
      certification (A–L) remains TEAM E / ROLE 1's ownership.

## Phase 4 wave 6 — TEAM E / ROLE 2 final docs addendum (2026-11-30)

Backed by commands this role ran on committed HEAD `87defd2` ("procedural
textures, shadow mapping, Gate L window click-through"), clean tree. Wave 6 is
a visual/acceptance prototype refinement, not a validated aircraft.

- [x] Wave 6 committed (`87defd2`): procedural atlas, textured material upload,
      directional shadow pass in the wgpu backend, Gate L window click-through.
- [x] Workspaces green **at `87defd2`** (2026-11-30 11:12–11:13 UTC):
      `cargo build --workspace` exit 0; `cargo test --workspace` →
      **589 passed, 0 failed, 4 ignored**; `./scripts/acceptance.sh` → **PASS**;
      `./tools/check_interfaces.sh` → **PASS**.
- [x] App integration suites run individually, all green: `ffi_contract` 7,
      `gate_ap_30min` 1, `gate_ap_long_duration` 1, `gates_a_fbw` 3,
      `gates_b_manual_flight` 3, `gates_c_landing` 2, `gates_d_renderer` 3,
      `gates_e_state_agreement` 3, `gates_g_regression` 3, `gates_h_new_wave` 4,
      `gates_i_wave2` 3, `gates_j_wave4` 3, `gates_k_wave5` 2,
      `manual_flight_diag` 8, `performance` 3, `physics_behavior` 5
      (**54 passed, 0 failed** across 16 suites). `gates_l_gui_sink` runs
      **0 tests without `--features gpu`**; with the feature it passes
      **1 passed, 0 failed**.
- [x] Gate L (with `--features gpu`): bounded wgpu window presented **12/12**
      real frames; synthetic winit `CursorMoved` + `MouseInput` events through
      `WindowEventSink` applied 7 clicks, reached `Simulation` at EGLL/27R,
      with 1 resize and 7 cursor / 7 press events
      (`gate_l_gui_sink.txt`).
- [x] Gate L recorded PASS in acceptance summary alongside A–K; gate command
      failures 0, `PHASE 4 ACCEPTANCE: PASS`.
- [x] Visual/shadow implementation has device-side coverage in the rendering
      crate (`real_device_records_shadow_and_material_passes_without_validation_errors`,
      atlas/material-upload tests); these are unit/device tests, not a visual
      fidelity comparison against a real A320.
- [x] Real-window performance re-measured (this role): 3 × Release+GPU and
      1 × Debug+GPU, **3 passed / 0 failed each**, 120/120 real frames.
      Headline displayed frame time **1 887.002 µs** avg, **47 125.095 µs** 1%
      low; physics **4.135 µs**; integrated update **41.814 µs**; CPU **84.2 %**
      one core; peak RSS **60.2 MiB**; GPU utilization **unavailable**. The
      benchmark uses `run_window_test_with_source`, so it does **not** measure
      the new textured/shadow scene path. Details: `PERFORMANCE_PHASE5.md`.

### Honest remaining gaps (wave 6, E2)

- [ ] **Gate L clicks are synthetic winit events injected by the test frame
      source**, delivered through `WindowEventSink`; the bounded API does not
      yet wire winit's own event loop to a real input sink. Not an OS pointer
      device test, not a HID test.
- [ ] **Visual fidelity remains procedural.** The new atlas/materials and single
      orthographic shadow cascade are approximations (constant bias, no cascade
      fitting, no PBR/livery validation, no visual comparison against a real
      aircraft). The `scene/lighting.rs` comments still describe the descriptor
      as "no shadow pass" in the CPU-side module; the GPU backend now has one.
- [ ] **ILS surrogate unchanged** — no ILS state in the frozen contract; no
      certified ILS/APPR approach. **Hardware audio unchanged** — deterministic
      recording mixer only, no playback device test.
- [ ] **GPU utilization / per-frame GPU time** still unmeasured by the benchmark.
      An optional `gpu-timer-query` feature now exists in `rendering`, but this
      harness does not enable it. **60 fps pacing** still not demonstrated.
- [ ] **Wave-6 visual cost not profiled** — the performance harness does not
      install A2 `SceneParts`, so textured/shadow frame-time cost is unknown.
- [ ] **AP certification and Phase 6 clean-room build/release notes** remain
      open. Gate certification (A–L) stays TEAM E / ROLE 1's ownership; this
      role quotes results and does not re-certify them.

## Requested v0.3.0 label — release-notes addendum (2026-11-30, historical)

This section recorded the requested `v0.3.0` label for committed HEAD `87defd2`
(wave 6). No `v0.3.0` tag, version bump or package was ever created; the
published tag remains `v0.2.0-phase4` at `87defd2`. The section is retained as
history; wave 7 is the next section.

- [x] **Release notes written** with the implemented/verified surface at wave 6,
      known limitations and install/run instructions (`docs/RELEASE_NOTES.md`).
- [x] **Release-tree checks run by E2 at wave 6:** `cargo build --workspace`
      exit 0; `cargo test --workspace` → **589 passed / 0 failed / 4 ignored**;
      `./scripts/test.sh` → **6 C++ tests passed, 0 failed**;
      `./tools/check_interfaces.sh` → PASS. Recorded gate summary at the same
      HEAD: gates A–L PASS, 0 gate command failures, `PHASE 4 ACCEPTANCE: PASS`.
- [x] `gates_l_gui_sink` correctly reported as **0 tests without `--features
      gpu`** and **1 passed / 0 failed with it**; the featureless run is not a
      gate pass.
- [ ] **No v0.3.0 version/tag/package.** The manifest still says 0.1.0 (frozen
      for this role), the packaged directory is 0.1.0-named, and the published
      tag is `v0.2.0-phase4` (points at `87defd2`).
- [ ] **Blockers unchanged at wave 6:** ILS surrogate, hardware audio, hardware
      pointer/HID input, visual fidelity validation, GPU timing/utilization in
      the benchmark, AP certification, stale companion docs (`INSTALLATION.md`,
      `USER_GUIDE.md`, Gate K note), landing `stop_*` telemetry, and the
      `scene/lighting.rs` shadow-descriptor comment.

## Phase 4 wave 7 — TEAM E / ROLE 2 docs addendum (2026-12-04)

Wave 7 is a working tree on top of committed `87defd2` (wave 6). It adds
night/aerodrome lighting and clean-room verification; it is not a validated
aircraft and not a tagged release.

- [x] **Night/aerodrome lighting:** the procedural scene emits
      `DrawLayer::Emissive` runway edge/threshold/approach/taxiway lights from
      the shipped visual datasets. The backend (`rust/rendering/src/backend/
      emissive.rs`) classifies emissive materials, draws them additively and
      applies a per-frame time-of-day ambient scale clamped to `[0.15, 2.0]`;
      `scene/lighting.rs` uses an emissive multiplier of 0.06 by day and 1.0 at
      night. The wave-6 directional shadow pass is retained.
- [x] **Clean-room verification added:** `scripts/cleanroom_verify.sh` clones
      HEAD into a temporary directory and runs `cargo build --workspace`,
      `cargo test --workspace`, CTest and `acceptance_phase4.sh`; a `cleanroom`
      job was added to `.github/workflows/ci.yml`.
- [x] **Verified on the wave-7 tree (2026-12-04):** `cargo test --workspace` →
      **594 passed / 0 failed / 4 ignored**; gate baseline **594 / 0 / 4**;
      `cargo check -p a320-sim --features gpu,audio` pass;
      `./scripts/acceptance_phase4.sh` **PASS** with Gates A, B, C, D software,
      D window, E, H, I, I GPU upload, J, K, K GUI window and L all PASS;
      `./scripts/package.sh` pass with **96 checksummed files** in
      `release/a320-simulator-0.1.0-x86_64-unknown-linux-gnu`.
- [x] **Gate summary at 2026-12-04:** 627 passed / 0 failed / 4 ignored summed
      across recorded runs; 0 gate command failures;
      `PHASE 4 ACCEPTANCE: PASS`.
- [ ] **No wave-7 version/tag/package.** The manifest remains 0.1.0; the
      published tag `v0.2.0-phase4` points at `87defd2` and excludes wave 7;
      there is no `v0.3.0` tag or 0.3.0 package. A final clean-room run on the
      tagged tree remains part of this step; the script and CI job automate it,
      but a separate cleanroom transcript is not included here.
- [ ] **Remaining blockers:** ILS/APPR surrogate (no ILS state in the frozen
      contract); hardware audio unvalidated (recording mixer only); visuals
      procedural, not photorealistic/PBR, with no measured cost of the lighting
      or shadow passes; Gate L uses synthetic winit events with no real HID
      test; GPU time/utilization unavailable; AP experimental; landing `stop_*`
      fixed KSFO-only `land` initial condition; ILS surrogate and visual
      fidelity remain approximate. The wave-5 telemetry/documentation gaps
      listed above were closed in wave 7.

## Phase 4 wave 8 — integration addendum (2026-12-05)

Wave 8 is a working tree on top of committed `fd308bb` (wave 7). It adds a
hardware-free input proof, an airport-parametric approach frame and a measured
night-lighting profile; it is not a validated aircraft and not a new version.

- [x] **Real input identities:** `rust/input-audio/tests/winit_to_cockpit_actions.rs`
      (8 tests) feeds OS-shaped winit cursor/mouse-button/wheel/top-level events
      and the `KeyboardEvent`/`JoystickEvent` values produced by the crate's
      winit/gilrs adapters through the real `InputHub`, asserting the resulting
      `CockpitAction`s, cockpit effects, deterministic replay and zero physics
      writes. `from_winit_key_parts` exposes the exact conversion used by
      `from_winit_key_event` because winit 0.30 cannot construct `KeyEvent`
      headlessly.
- [x] **Throttle precedence fixed:** absolute joystick throttle axes now
      override the keyboard only after the device has reported that axis
      (`JoystickState::has_axis`). This fixes the default config silently
      zeroing keyboard throttle input on machines without a joystick; a present
      axis still wins. Covered by two tests, including a positive override case.
- [x] **Airport/runway-parametric approach:** `ApproachRunwayFrame` and
      `ApproachController::for_icao`/`for_runway`/`with_runway_frame`/`frame`/
      `cross_track_m` read the shipped schema-1 datasets through `world` and
      prime the frozen `LandingGuidance` with a synthetic on-axis fix state.
      Five unit tests cover ICAO construction, runway-end metadata, invalid
      airports/runways, cross-track sign and no caller-state writes. `new()`
      and the shipped `land` path are unchanged.
- [x] **Night scene measured:** the GPU performance test installs the real
      wave-7 `SceneParts` and forces midnight for 60 presented frames and dusk
      for 60, recording frame/work times and shadow-pass counts. On this host
      (Intel UHD, Vulkan, Release+GPU): **3 passed / 0 failed**, 120/120 frames,
      frame avg **3162.5 µs**, p99 **22439.1 µs**, work avg **2966.0 µs**,
      midnight shadow passes **0**, dusk shadow passes **60**, GPU timestamps
      unavailable (feature not enabled). This measures one scene on one host.
- [x] **Gate M added:** `scripts/acceptance_phase4.sh` records the input tests
      (`gate_m_input`) and the approach-controller tests (`gate_m_approach`).
- [x] **Verified on the wave-8 tree (2026-12-05):** `cargo test --workspace` →
      **608 passed / 0 failed / 4 ignored** across 68 test-result groups;
      `./scripts/acceptance_phase4.sh` → **PASS** with Gates A–M;
      **657 passed / 0 failed / 4 ignored** summed across recorded runs and
      **0** gate command failures; `tools/check_interfaces.sh` and
      `cargo check -p a320-sim --features gpu,audio` pass; Release+GPU
      performance **3 passed / 0 failed**.
- [ ] **No wave-8 version/tag/package:** the manifest remains 0.1.0; the rolling
      tag `v0.2.0-phase4` is republished at the wave-8 commit; there is no
      `v0.3.0` tag or 0.3.0 package.
- [ ] **Remaining blockers:** APPR remains a NavState surrogate (no ILS state);
      the approach frame API is not approach-procedure validation; input is
      proven through adapters, not a physical HID device or live event loop;
      GPU timing/utilization remain unavailable; visuals are procedural and the
      night profile is a single-host measurement; hardware audio and AP
      certification remain out of scope.

## Wave 9 — multi-airport landings, GPU timestamps, terrain fixes (2026-12-06)

Wave 9 is a working tree on top of committed `87b2a2b` (wave 8). It proves the
production controller lands at four shipped airports, measures optional GPU
timestamps without touching frozen files, and fixes the terrain/altitude bugs
that proof exposed. It is not a validated aircraft and not a new version.

- [x] **Four-airport landing proof:** `cli_scenario_tests` drives the real
      simulator for KSFO 10L, EGLL 27R, LFPG 26R and KSEA 34R. All four pass
      with mains-first contact and a full stop on the runway:
      | airport | touchdown sink | peak cross-track | touchdown distance | stop distance |
      |---|---|---|---|---|
      | KSFO 10L | 1.865 m/s | 2.697 m | 2063.8 m | 681.6 m |
      | EGLL 27R | 0.835 m/s | 0.028 m | 2029.6 m | 564.3 m |
      | LFPG 26R | 1.170 m/s | 0.505 m | 1885.9 m | 576.0 m |
      | KSEA 34R | 2.052 m/s | 5.164 m | 1354.6 m | 637.9 m |
      Touchdown distance is measured from the modelled threshold; all values
      are within each runway length.
- [x] **Ground-contact elevation sign fixed:** `ground.cpp` used
      `ground_z = +ground_elevation_m`, but elevation is positive-up everywhere
      else. At LFPG this put the contact plane 239 m too low and produced a
      false ~26 m/s touchdown after a correctly flared approach. Fixed to
      `-ground_elevation_m`; the native contact test helper follows the same
      convention. CTest remains **6/6 PASS**.
- [x] **Radio-altitude sign fixed:** `radio_altitude_m` now computes
      `-z - ground_elevation_m - GEAR_HEIGHT_M`, consistent with
      `flight_model`, instruments and autoflight.
- [x] **Approach fix direction fixed:** the fix is upwind of the threshold
      (`-distance * heading_direction`) with velocity toward it. `from_end`
      also passes the true geometric distance and the field elevation
      (`airport_elevation_m`) to the guidance primer.
- [x] **GPU timestamps measured:** with
      `--features "gpu,rendering/gpu-timer-query"` the wave-7 scene benchmark
      reports real Vulkan `TIMESTAMP_QUERY` values. Direct Gate N run:
      **117/120** readbacks, main-colour-pass avg **20.428 µs**, p99
      **67.332 µs**, night 17.477 µs (n=57), dusk 23.231 µs (n=60). The
      clean-room run on commit `207a386` measured 32.524 µs / 101.501 µs;
      across four runs the average ranged 16.6–32.5 µs and p99 41.9–101.5 µs.
      This is run-to-run variance, not a target. See
      `docs/development/GPU_TIMING_WAVE9.md`.
- [x] **Gate N added:** `scripts/acceptance_phase4.sh` records the
      multi-airport tests and the optional GPU-timestamp run, reporting
      `MEASURED` / `UNAVAILABLE` / `IGNORED` honestly. CI also builds with
      `gpu,rendering/gpu-timer-query`.
- [x] **Verified on the wave-9 tree (2026-12-06):**
      `cargo test --workspace` → **611 passed / 0 failed / 4 ignored**;
      CTest **6/6 PASS**; `tools/check_interfaces.sh` PASS; 
      `./scripts/acceptance_phase4.sh` → **PASS**, Gates A–N, **665 passed /
      0 failed / 4 ignored** summed across recorded runs and **0** gate command
      failures; Gate N multi-airport **4/4 PASS**, GPU timestamps **MEASURED**.
- [x] **Clean-room verification on wave 9:** `scripts/cleanroom_verify.sh`
      cloned commit `207a386` and passed all four stages — cargo build,
      **611 passed / 0 failed / 4 ignored** workspace tests, CTest **6/6**,
      and Gates A–N (**665 passed / 0 failed / 4 ignored**, 0 gate failures,
      Gate N multi-airport 4/4, GPU timestamps MEASURED). Transcript
      `docs/development/artifacts/cleanroom_207a386.txt`.
- [x] **Package smoke test on wave 9:** `package_smoke_wave9.txt` verifies
      **104** checksummed files and `help` / `info` / `run --scenario parked` /
      `fly --scenario cold` / `land --seconds 140` all exit 0; `land` stops on
      the runway; the binary runs from `/tmp`; `ldd` shows no missing libraries.
- [ ] **No wave-9 version/tag/package:** the manifest remains 0.1.0; the rolling
      tag `v0.2.0-phase4` is republished at the wave-9 commit; there is no
      `v0.3.0` tag or 0.3.0 package.
- [ ] **Remaining blockers:** APPR remains a NavState surrogate (no ILS state);
      the airport frame is not approach-procedure validation; input is proven
      through adapters, not a physical HID device or live event loop; GPU
      utilization is unavailable and timestamps cover only the main colour
      pass on one host; visuals are procedural; hardware audio and AP
      certification remain out of scope. The frozen `help` text omits the
      working `land` subcommand.
