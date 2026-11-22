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

## Phase 1 — First flyable A320 — IN PROGRESS
- [x] 6-DOF integrator with quaternion kinematics, wind, Coriolis, guards
- [x] Continuous aerodynamic model (stall roll-off, high-lift, ground effect)
- [x] Engine start/spool/thrust model (CFM56-5B class, estimates labelled)
- [x] FBW command path with normal/alternate/direct laws and protections
- [x] Gear/ground contact, brakes, anti-skid, steering; parked-aircraft rest verified
- [x] Weather/atmosphere feeding density, wind and turbulence into physics
- [x] Headless CLI scenario runner (`run --scenario ...`)
- [x] Integrated `fly` command wiring all subsystems in the mandatory order
- [x] All 260 Rust tests and 6 C++ CTest cases pass
- [~] Crosswind ground-roll roll restraint (root cause identified, fix in progress)

## Phase 2 — Aircraft systems — IMPLEMENTED, INTEGRATED
- [x] Electrical/APU, fuel/pneumatic/environmental, hydraulics/gear, failures
- [x] Interconnected through single-writer `AircraftState` and cockpit control channel

## Phase 3 — Cockpit & avionics — MODEL LAYER IMPLEMENTED
- [x] PFD/ND/ECAM data providers, FMA/alerts, ASCII PFD renderer
- [x] FCU/MCDU interaction model, AP/FD modes, guidance and autothrust
- [ ] 3D cockpit geometry, real instrument drawing, wgpu backend (`GpuRenderer` is a documented `NotImplemented` stub)

## Phase 4 — World & environment — DATA MODEL ONLY
- [x] KSFO dataset from OurAirports (public domain), terrain provider, LOD model
- [ ] 3D scenery, runway/taxiway meshes, clouds, day/night visuals

## Phase 5 — Refinement — NOT STARTED
## Phase 6 — Release engineering — PARTIAL
- [x] `scripts/package.sh` produces a checksummed release directory
- [x] `scripts/acceptance.sh` runs full build/test/scenario gate
- [ ] Final clean-room build and release notes after all open defects close

**Scope note:** This board tracks integrated, tested work, not agent claims.
