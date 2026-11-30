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
- [ ] Final clean-room build and release notes after all open defects close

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

- [ ] **Landing report does not record the final stop.** Re-run shows
      `stopped_on_runway: false` and `stop_x_m/stop_y_m/stopping_distance_m = 0`
      even though the aircraft is stopped on the ground. The stop-detection loop
      exits on ground speed < 1 m/s without filling those fields — a telemetry
      gap for principal integration.
- [ ] **Stale Gate K artifact note.** `gate_k_land_cli.txt` still says the CLI
      "runs the labelled landing demonstrator ... wiring it to
      `ApproachController` is a principal integration need", but at `fb8e965`
      `main.rs` already uses `ApproachController` through `CockpitAction`. The
      note is hardcoded in the test and must be corrected by its owner.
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
- [ ] **Phase 6 clean-room build / release notes** still open. Gate
      certification (A–K) remains TEAM E / ROLE 1's ownership; this role quotes
      recorded results and does not re-certify them.
