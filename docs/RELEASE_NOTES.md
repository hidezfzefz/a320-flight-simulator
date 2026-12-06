# v0.2.0-phase4 / wave 9 — Release notes (engineering build, **not certified**)

Wave-9 integration, **2026-12-06**, on top of the wave-8 commit `87b2a2b`.
Wave 9 proves the production controller lands at four shipped airports,
measures optional GPU timestamps without changing frozen files, and fixes two
real terrain/altitude sign bugs the proof exposed. Earlier records below are
retained as history; §0 is the current wave.

## 0. Wave 9 addendum (2026-12-06)

| Area | Implemented | Evidence |
|---|---|---|
| Four-airport landings | The production `ApproachController` flies KSFO 10L, EGLL 27R, LFPG 26R and KSEA 34R through the real `Simulator`/`Hydraulics`/FBW/C++ model. All four touch down mains-first and stop on the runway. Measured touchdown sink **0.835–2.052 m/s**, peak explicit-frame cross-track **0.028–5.164 m**, stop distance **564–682 m**. | `cli_land_scenario_lands_at_{ksfo_10l,egll_27r,lfpg_26r,ksea_34r}`; Gate N |
| Ground-contact elevation sign | `ground.cpp` read `ground_elevation_m` as a down-positive NED coordinate while every other consumer treats it as height above the datum. At LFPG (119.5 m) this put the contact plane 239 m too low, so a correctly flared aircraft fell through the surface and reported a ~26 m/s touchdown; KSFO (3.96 m) masked it. Fixed to `ground_z = -elevation`; the native contact test helper was aligned. | `cpp/ground_physics/src/ground.cpp`, `cpp/tests/test_ground_contact.cpp`; CTest 6/6 |
| Radio-altitude sign | `radio_altitude_m` added the field elevation instead of subtracting it, inflating RA by twice the elevation (238 m at LFPG, 264 m at KSEA) and blocking guidance capture. Now `-z - elevation - gear`. | `rust/hydraulics/src/landing.rs` |
| Approach fix geometry | The fix is now upwind of the threshold (`-distance * heading_direction`) with velocity toward it; `from_end` passes the true distance and `airport_elevation_m` (field elevation) to the guidance primer. | `rust/app/src/approach.rs` |
| GPU timestamps | Optional `rendering/gpu-timer-query` (enabled from the command line; no frozen-file change) reports real Vulkan `TIMESTAMP_QUERY` values. Direct Gate N run: **117/120** readbacks, main-colour-pass avg **20.428 µs**, p99 **67.332 µs**, night 17.477 µs (n=57), dusk 23.231 µs (n=60). The clean-room run measured 32.524 µs / 101.501 µs; across four runs the average ranged 16.6–32.5 µs, so short-run variance is large. | `docs/development/GPU_TIMING_WAVE9.md`; Gate N |
| Gate N | `scripts/acceptance_phase4.sh` records the multi-airport tests and the optional GPU-timestamp run, reporting `MEASURED` / `UNAVAILABLE` / `IGNORED` honestly. CI builds with `gpu,rendering/gpu-timer-query`. | `gate_n_multi_airport`, `gate_n_gpu_time` |

Verified on this tree (2026-12-06): `cargo test --workspace` → **611 passed /
0 failed / 4 ignored**; CTest **6/6 PASS**; `tools/check_interfaces.sh` PASS;
`./scripts/acceptance_phase4.sh` → **PASS** with Gates A–N (**665 passed /
0 failed / 4 ignored** summed across recorded runs, **0** command failures);
Gate N multi-airport **4/4 PASS**, GPU timestamps **MEASURED**.

Honesty notes: APPR remains a NavState surrogate, not a certified ILS/autoland;
the airport frame is guidance plumbing, not approach-procedure or obstacle
validation; the terrain platform is flat at field elevation, so these landings
are not terrain/obstacle validation; GPU timestamps cover only the main colour
pass on one Intel UHD/Vulkan host, utilization remains unavailable, and no
utilization percentage is claimed. Clean-room verification passed all four
stages on commit `207a386` (611 workspace tests, 6/6 CTest, Gates A–N with 665
outcomes and 0 failures); the package smoke test verifies 104 checksummed files
and all five headless CLI commands.

## 0a. Wave 8 addendum (2026-12-05)

| Area | Implemented | Evidence |
|---|---|---|
| Real input identities | `winit_to_cockpit_actions` feeds OS-shaped winit key/cursor/mouse-button/wheel events and gilrs axis/button identities through the real `InputHub` into `CockpitAction` and `Cockpit`; asserts deterministic replay and that input never writes physics state. `from_winit_key_parts` exposes the same conversion as `from_winit_key_event` because winit 0.30 cannot construct `KeyEvent` headlessly. | `rust/input-audio/tests/winit_to_cockpit_actions.rs` (8 tests) |
| Absolute-vs-keyboard throttle | Fixed a real integration bug: the default config always binds the first joystick's throttle axes, so a missing stick read `0.0` and silently overwrote every keyboard throttle command. Absolute axes now override the keyboard only when the device has actually reported that axis (`JoystickState::has_axis`); a present axis still wins. | `rust/input-audio/src/lib.rs`, `joystick.rs`, two tests in the file above |
| Airport-parametric approach | `ApproachRunwayFrame` plus `ApproachController::for_icao`, `for_runway`, `with_runway_frame`, `frame()` and `cross_track_m()` build the approach from the shipped schema-version-1 datasets through `world`. The frozen `LandingGuidance` is primed once with a synthetic on-axis fix state; no caller physics field is written. `new()` keeps the historical `land` behaviour. | `rust/app/src/approach.rs`; five new unit tests |
| Night-lighting profile | The GPU performance test installs the real wave-7 `SceneParts` (atlas textures, emissive lights, shadow hook) and forces midnight for half the presented frames and dusk for the other half, recording per-phase shadow-pass counts and optional GPU timestamps. On this host: 120/120 frames, midnight 0 shadow passes, dusk 60, frame avg 3162.5 µs (p99 22439.1 µs), work avg 2966.0 µs. | `rust/app/tests/performance.rs`; `docs/development/PERFORMANCE_WAVE8.md` |
| Gate M | `scripts/acceptance_phase4.sh` now records Gate M: input identities plus the airport-parametric controller. Both are deterministic and run on every host. | `gate_m_input`, `gate_m_approach` artifacts |

Verified on this tree (2026-12-05): `cargo test --workspace` → **608 passed /
0 failed / 4 ignored**; `./scripts/acceptance_phase4.sh` → **PASS** with Gates
A–M (657 passed / 0 failed / 4 ignored summed across recorded runs, 0 command
failures); `tools/check_interfaces.sh` PASS;
`cargo check -p a320-sim --features gpu,audio` PASS; Release+GPU performance
**3 passed / 0 failed** with the night numbers in the table above.

Honesty notes: APPR remains a NavState surrogate, not a certified ILS/autoland;
the approach frame API is guidance plumbing, not approach-procedure validation;
the input proof uses the exact adapters but not a physical HID device; and the
night-lighting numbers measure one scene on this host, not a photometric claim.

## Wave 7 record (retained)

Owner: **TEAM E / ROLE 2 (E2)**. Notes authored **2026-12-04**. This label
describes the wave-7 working tree; the last commit before wave 7 was `87defd2`
("Phase 4 wave 6: procedural textures, shadow mapping, Gate L window
click-through"). The gate artifacts below were produced on this tree on
2026-12-04. Every claim here is backed by a recorded gate artifact or a command
actually run; nothing is projected.

**Version honesty:** the crate manifest still declares `version = "0.1.0"`
(owner-controlled, frozen for this role), and the only packaged directory is
`release/a320-simulator-0.1.0-x86_64-unknown-linux-gnu`. The published tag
`v0.2.0-phase4` is republished at the wave-7 commit; `87defd2` is the wave-6
parent. There is **no `v0.3.0` tag or 0.3.0 package** because the manifest is
frozen at 0.1.0. Do not treat the existing 0.1.0-named directory as a 0.3.0
release.

## 1. What is implemented

All items below exist in the wave-7 tree and have at least a passing test or a
recorded gate artifact. "Prototype" means real code with limited fidelity, not a
validated aircraft system.

| Area | Implemented | Evidence |
|---|---|---|
| Flight dynamics | C++17 6-DOF integrator, aerodynamics, engines, atmosphere, ground contact; frozen C ABI v1; safe Rust `FlightModel` wrapper | `rust/ffi`, `cpp/*`, `ffi_contract` 7/7; frozen hashes PASS |
| Orchestration | Rust `Simulator::step()` runs all subsystems in the mandatory order (INTERFACES.md §6) | workspace suite; `gates_e_state_agreement` 3/3 |
| Aircraft systems | electrical/APU, fuel/pneumatic, hydraulics/gear, FBW, weather, navigation, instruments, warnings | subsystem unit tests; `gates_a_fbw` 3/3 |
| CLI | `help`, `info`, `run --scenario` (parked/start/takeoff/cruise), `fly --scenario` (cold/powered/flight/ready), `land --seconds`, `--gui` (feature `gpu`) | `scripts/acceptance.sh` 5/5 scenarios; `gate_k_land_cli.txt`; `gate_l_gui_sink.txt` |
| Autoflight | experimental HDG/ALT hold; APPR arm → LOC/G/S capture via FCU latch contract; 120 s and 30 min simulation regressions | `ap_120s_regression.txt`, `ap_30min_regression.txt`, `gate_i_appr_mode_capture.txt` |
| Cockpit / instruments | PFD/ND/ECAM data providers, ASCII PFD, rasterised RGBA8 cockpit screens uploaded through the GPU helper | `gate_h_cockpit_raster.txt`, `gate_i_raster_upload_contract.txt`, `gate_i_gpu_cockpit_textures.txt` |
| GUI | real wgpu-30/winit-0.30 window, menu flow through `AppFlow`, X11 preference when both X11 and Wayland exist, bounded window self-test | `gate_d_gpu_window.txt`, `gate_k_gui_menu_click_through.txt`, `gate_l_gui_sink.txt` |
| Visuals | procedural aircraft/exterior/scenery, procedural texture atlas, textured materials, one directional shadow pass (`Depth32Float`, comparison sampling) retained from wave 6 | rendering device/unit tests; `gate_d_software_scene.txt`; wave-6 commit |
| Night / aerodrome lighting | procedural scene emits `DrawLayer::Emissive` runway edge/threshold/approach/taxiway lights from the shipped visual datasets; the backend classifies emissive materials, draws them additively, and applies a per-frame time-of-day ambient scale clamped to `[0.15, 2.0]`; `scene/lighting.rs` uses an emissive multiplier of 0.06 by day and 1.0 at night | `rust/rendering/src/backend/emissive.rs`; `rust/rendering/src/scene/lighting.rs`; rendering unit/device tests |
| Airports | KSFO, EGLL, LFPG, KSEA with datasets, visuals, catalogue and provenance entries | `gate_h_second_airport.txt`, `gate_j_third_airport.txt`, `gate_k_fourth_airport.txt` |
| Input / audio | `InputHub` polling into `CockpitAction`; state-derived audio cues through a recording mixer | `gates_a_fbw` 3/3, `gate_h_audio_events.txt`, `gate_i_audio_state_update.txt` |
| Gates | A–L integration gates as runnable `rust/app/tests/gates_*.rs` | `phase4_acceptance_summary.txt` (A–L PASS, 0 command failures) |
| Clean-room verification | `scripts/cleanroom_verify.sh` clones HEAD into a temporary directory and runs `cargo build --workspace`, `cargo test --workspace`, CTest and `acceptance_phase4.sh`; a `cleanroom` job runs the same script in CI | `scripts/cleanroom_verify.sh`; `.github/workflows/ci.yml` |

## 2. What is tested (exact results)

### 2.1 Gate artifacts at the wave-7 tree

From `docs/development/artifacts/phase4_acceptance_summary.txt` (started
2026-12-04 15:58:18 UTC, finished 15:58:33 UTC, wave-7 working tree, last commit
`87defd2`):

| Gate | Command recorded | Result |
|---|---|---|
| G baseline | `./scripts/acceptance.sh` | PASS — 594 passed / 0 failed / 4 ignored |
| G interfaces | `tools/check_interfaces.sh` | PASS — frozen hashes, subsystem and unsafe policy |
| A | `cargo test -p a320-sim --test gates_a_fbw -- --nocapture` | 3 passed / 0 failed |
| B | `cargo test -p a320-sim --test gates_b_manual_flight -- --nocapture` | 3 passed / 0 failed |
| C | `cargo test -p a320-sim --test gates_c_landing -- --nocapture` | 2 passed / 0 failed |
| D software | `cargo test -p a320-sim --test gates_d_renderer -- --nocapture` | 3 passed / 0 failed |
| D GPU window | `cargo test -p a320-sim --features gpu --test gates_d_renderer gate_d_gpu_bounded_window_presents_frames -- --exact --nocapture` | 1 passed / 0 failed — real Vulkan wgpu frames |
| E | `cargo test -p a320-sim --test gates_e_state_agreement -- --nocapture` | 3 passed / 0 failed |
| H | `cargo test -p a320-sim --test gates_h_new_wave -- --nocapture` | 4 passed / 0 failed |
| I | `cargo test -p a320-sim --test gates_i_wave2 -- --nocapture` | 3 passed / 0 failed |
| I GPU helper | `cargo test -p a320-sim --features gpu --test gates_i_wave2 -- --nocapture` | 4 passed / 0 failed (pure CPU helper, no device) |
| J | `cargo test -p a320-sim --test gates_j_wave4 -- --nocapture` | 3 passed / 0 failed |
| K | `cargo test -p a320-sim --test gates_k_wave5 -- --nocapture` | 2 passed / 0 failed |
| K GPU window | `cargo test -p a320-sim --features gpu --test gates_k_wave5 gate_k_gpu_menu_click_through_bounded_window -- --exact --nocapture` | 1 passed / 0 failed |
| L | `cargo test -p a320-sim --features gpu --test gates_l_gui_sink -- --nocapture` | 1 passed / 0 failed |

Artifact totals: **627 passed / 0 failed / 4 ignored** summed across the recorded
runs; **gate command failures 0**; `PHASE 4 ACCEPTANCE: PASS`. The same workspace
tests appear in both the baseline and individual gate runs, so 627 is a sum of
recorded outcomes, not a unique-test count. Four tests are ignored: a
real-gamepad discovery probe plus three doctest blocks marked `ignore` in source.
Ignored tests are never counted as passes.
`gates_l_gui_sink` runs **0 tests** without `--features gpu` — the featureless
run is not a Gate L pass.

### 2.2 Checks run by this role for these notes

On the wave-7 tree, 2026-12-04:

| Command | Result |
|---|---|
| `cargo test --workspace` | **594 passed, 0 failed, 4 ignored** |
| `cargo check -p a320-sim --features gpu,audio` | pass |
| `./scripts/acceptance_phase4.sh` | **PHASE 4 ACCEPTANCE: PASS** — Gates A, B, C, D software, D window, E, H, I, I GPU upload, J, K, K GUI window and L all PASS |
| `./scripts/package.sh` | pass — **96 checksummed files** in `release/a320-simulator-0.1.0-x86_64-unknown-linux-gnu` |

The new `scripts/cleanroom_verify.sh` and the CI `cleanroom` job were added in
wave 7 to automate this check. The gate results above are from the current
working tree; a separate cleanroom transcript is not included in these notes.

### 2.3 Performance

Wave-6 measured numbers remain the latest profile in
`docs/development/PERFORMANCE_PHASE5.md`: real window Release R0 displayed frame
time **1 887.002 µs** average, **47 125.095 µs** 1% low, **120/120** frames
presented, physics **4.135 µs**, integrated update **41.814 µs**, CPU **84.2 %**
of one core, peak RSS **60.2 MiB**. Headless CPU iterations are a separate regime
(**29.539 µs** average, **5.2 MiB** peak RSS). GPU utilization percent is
**unavailable**, never 0 %. These are throughput measurements on one shared host,
not a frame-rate guarantee. The benchmark does not install the textured/shadow
scene parts, and the wave-7 emissive/lighting path has **not** been profiled; no
new performance number is claimed for it.

## 3. Known limitations (must be read before use)

1. **Non-certified engineering simulation.** Not an aircraft, flight-control
   system, or substitute for qualified aviation training. Model coefficients are
   estimated or openly sourced reference figures; see `docs/LIMITATIONS.md`.
2. **ILS/APPR surrogate.** APPR capture is validated against NavState geometry.
   The frozen contract has **no ILS state**; there is no certified ILS approach
   and no validated autopilot-driven ILS capture.
3. **Hardware audio unvalidated.** Audio cues drive a deterministic recording
   mixer only; no playback device, samples/decoder or hardware test.
4. **Visual fidelity is procedural.** The atlas, materials, single orthographic
   shadow cascade and the wave-7 emissive/ambient night lighting are
   approximations: no liveried/PBR assets, no cascade fitting, no photometric
   validation of the night lighting, no comparison against a real aircraft, and
   no measured cost of those passes in the benchmark.
5. **Input is not hardware-verified.** Gate L injects synthetic winit events
   through `WindowEventSink`; winit's event loop is not wired to a real input
   sink, and no OS pointer/HID device test exists.
6. **CLI `OK` means finite, not stable.** `fly` prints `# integrated flight: OK`
   when the state is finite; stability is asserted only by the dedicated AP gates.
   The AP remains experimental and uncertified despite the 30-minute regression.
7. **Landing is one specific configuration.** The production `land` CLI uses
   `ApproachController` at KSFO with a fixed approach fix; it is a stabilised
   demonstrator, not a general autoland. Its report now records real stop
   telemetry and `stopped_on_runway: true` when the controller reaches its own
   `Stopped` phase (`docs/FLIGHT_REPORT_PHASE4.md`).
8. **GPU timing/utilization.** Optional `gpu-timer-query` exists in `rendering`
   but the benchmark does not enable it; no per-frame GPU time or utilization
   percentage is reported. The 60 fps target is not paced in the bounded window.
9. **Documentation surface.** `README.md`, `docs/INSTALLATION.md` and
   `docs/USER_GUIDE.md` now describe the GUI, renderer and current commands;
   older phase reports remain historical records.
10. **Release engineering.** The manifest is still 0.1.0 and the release
    directory keeps that name; `v0.2.0-phase4` is the rolling tag for this
    phase. `cleanroom_verify.sh` and the CI cleanroom job automate clean-room
    checking; its transcript lives in the temporary clean checkout it prints.

## 4. Install and run

### From source (Linux-first)

Prerequisites: Rust toolchain with Cargo 1.83+ (edition 2021, lockfile v4),
CMake 3.20+, a C++17 compiler (GCC 9+/Clang 10+), Make or Ninja, Bash and
coreutils. macOS works via Homebrew toolchains; on Windows use WSL2. No crates
are needed for the default build (the C++ library is built by `rust/ffi/build.rs`).

```bash
cd a320-flight-simulator
./scripts/build.sh                 # cargo build --workspace
./scripts/test.sh                  # workspace tests + 6 C++ CTest cases
./tools/check_interfaces.sh        # frozen contracts + policy
./scripts/acceptance.sh            # full build/test/scenario gate
./scripts/acceptance_phase4.sh     # Phase 4 gates A-L
./scripts/cleanroom_verify.sh      # clone HEAD, then build/test/CTest/gates
```

`cleanroom_verify.sh` clones the current HEAD into a temporary directory, so it
verifies committed state only; uncommitted wave-7 changes are not included until
they are committed.

### Run

```bash
cargo run -p a320-sim -- help
cargo run -p a320-sim -- info
cargo run -p a320-sim -- run  --scenario parked --seconds 10
cargo run -p a320-sim -- fly  --scenario cold   --seconds 20
cargo run -p a320-sim -- fly  --scenario ready --seconds 40 --demo-takeoff
cargo run -p a320-sim -- land --seconds 140
cargo run -p a320-sim --features gpu -- gui
```

The GUI requires the `gpu` feature and a working display/adapter; on hosts with
both Wayland and X11 the renderer selects X11. It opens on the menu; clicks drive
`AppFlow` to a validated setup (the delivered gate uses synthetic events).
`--demo-takeoff` and `run --scenario` control laws are labelled demonstrators,
not aircraft systems.

### Reproducible package and verification

```bash
./scripts/package.sh
# measured on this tree: pass, 96 checksummed files
# output: release/a320-simulator-<manifest-version>-<target-triple>/
cd release/a320-simulator-<manifest-version>-<target-triple>
sha256sum -c SHA256SUMS
```

`package.sh` builds with `cargo build --release --locked --workspace` and copies
the binary, `data/`, `assets/`, `docs/`, `README.md`, `LICENSE` and a sorted
`SHA256SUMS`. The existing directory is named `0.1.0` because the manifest is
unchanged; do not relabel it by hand. Re-run the gate script on the final tagged
tree before treating a package as shippable.

## 5. Integration needs / release blockers

Principal-owned (frozen files cannot be changed by this role):

1. If a semantic 0.3.0 release is wanted, bump the frozen manifest version,
   tag it and re-package under the new name. This wave stays on the rolling
   `v0.2.0-phase4` tag because the workspace manifest is owner-frozen.
2. Add a real ILS state to the frozen contract if APPR is to move beyond the
   NavState surrogate; wire `apply_fcu_latches` in the orchestrator.
3. Add hardware audio and real OS pointer/HID input tests; wire winit's event
   loop to the input sink.
4. Enable `gpu-timer-query` in a passing benchmark if GPU time is to be reported.
5. Run `./scripts/cleanroom_verify.sh` on the committed, tagged tree as the
   final release check; display-only gates are honestly `IGNORED` when no
   display exists.

## 6. Sources

- `docs/development/artifacts/phase4_acceptance_summary.txt` and the per-gate
  artifacts in that directory (recorded 2026-12-04 on the wave-7 tree, last
  commit `87defd2`).
- `docs/MILESTONES.md`, `docs/LIMITATIONS.md`, `docs/FLIGHT_REPORT_PHASE4.md`,
  `docs/development/PERFORMANCE_PHASE5.md`.
- `rust/rendering/src/backend/emissive.rs`, `rust/rendering/src/scene/lighting.rs`.
- `scripts/cleanroom_verify.sh`, `.github/workflows/ci.yml`.
- Interface contracts: `docs/architecture/INTERFACES.md`,
  `docs/architecture/PHASE4_INTERFACES.md`.
