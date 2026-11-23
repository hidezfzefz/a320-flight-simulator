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
- [ ] Textured 3D cockpit interior geometry (data model + interaction exist)

## Phase 4 — Interactive simulator — DELIVERED PROTOTYPE
- [x] Real wgpu/winit window + depth/MSAA + camera; procedural A320 exterior, runway, taxiways, apron, buildings, terrain, sky, lighting descriptors
- [x] KSFO visual dataset from OurAirports (public domain) with provenance
- [x] Direct keyboard/mouse/joystick input through `InputHub` → `CockpitAction` → FBW/systems
- [x] Calibration, dead zones, sensitivity, reversed axes, saved JSON config
- [x] Manual-flight scenarios: taxi, takeoff, climb, pitch/roll steps, heading change, level/descent
- [x] Landing: physical approach/flare/touchdown/rollout gate passes; CLI `land` stops on ground
- [x] FBW sideslip sign root-cause fixed; AP passes a real 120 s closed-loop regression (still not 30-min certified)
- [x] Gates A-E, G implemented in `rust/app/tests/gates_*.rs`
- [ ] GPU window test remains `#[ignore]`d without an interactive display; never claimed as passed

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
