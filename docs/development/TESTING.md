# A320 Simulator — Testing Guide

Owner: **AGENT 19 (Quality Assurance & Performance)**. This file documents the
real, runnable test suite. Every test listed here has been executed locally;
see the final QA report for the exact counts and measured performance.

## 1. Quick start

From the repository root:

```bash
# Build everything (Rust workspace + C++ flight model via rust/ffi/build.rs)
cargo build --workspace

# All Rust tests (unit tests in every crate + app integration tests)
cargo test --workspace

# Everything: Rust tests AND C++ native CTest executables
./scripts/test.sh
```

`./scripts/test.sh` configures CMake in `target/cpp-tests` with
`-DA320_BUILD_CPP_TESTS=ON`, builds it, and runs `ctest --output-on-failure`.
CMake globs `cpp/tests/*.cpp`, so every C++ source file added there becomes its
own CTest executable automatically. No external C++ test framework is needed:
`cpp/tests/test_support.hpp` provides `CHECK`, `CHECK_NEAR` and `CHECK_FINITE`.

To see the measured step time from the performance test:

```bash
cargo test -p a320-sim --test performance -- --nocapture
```

## 2. C++ native tests (`cpp/tests/`)

| Executable | What it proves |
|---|---|
| `test_atmosphere` | ISA sea level (288.15 K, 101325 Pa, 1.225 kg/m³, 340.29 m/s) and 10 km values; monotone decrease with altitude; isothermal tropopause; `dynamic_pressure = ½ρV²`; pressure→altitude inverse; caller-supplied sea-level reference. |
| `test_quaternion` | Identity rotation, normalization (including zero quaternion), body↔NED rotation round trip, length preservation, Euler round trip, and rate integration remaining normalized. |
| `test_engine` | Crank without fuel never lights; starter/fuel/igniter lights after the documented delay; spool-up to idle; full throttle produces thrust, fuel flow, EGT, oil pressure and vibration; lower throttle gives lower thrust; fuel cut shuts down; `reset()` semantics. |
| `test_aerodynamics` | Lift rises with α up to the stall peak and rolls off beyond it; flaps raise CLmax and lift at fixed α; slats add CLmax; gear/flaps/spoilers increase drag; side force, rudder/pitch moments; NaN inputs cannot escape. |
| `test_ground_contact` | Runway penetration is clamped to the static contact height (NED z is negative above the runway); descent rate is cancelled; contact bitmask and strut compression are set; gear-up is airborne; runway elevation is honoured; wheel brakes stop the aircraft. |
| `test_c_abi` | Frozen ABI struct sizes (688 / 168 bytes), ABI version and version string, config defaults, NULL/invalid-argument handling, reset-before-step requirement, invalid `dt` rejection, and finite outputs from a real step. |

These tests call the module functions directly, so they isolate a subsystem
from the integrator. This is important because a defect in the integrator can
otherwise be mistaken for a defect in a module (and vice versa).

## 3. Rust integration tests (`rust/app/tests/`)

All of these drive the real C++ library through the safe `a320_ffi::FlightModel`
wrapper and the frozen `sim_types::state::A320PhysicsState` transfer struct.

| Test file | Test | What it proves |
|---|---|---|
| `ffi_contract.rs` | `abi_version_is_one` | Rust constant and C++ `a320_api_version()` agree on ABI 1. |
| | `version_string_is_available` | Implementation version string is non-empty. |
| | `default_config_is_sane` | All documented default estimates are finite, positive and internally consistent (`cl_max_landing > cl_max_clean`, etc.). |
| | `physics_state_layout_matches_frozen_c_struct` | The `repr(C)` transfer struct is 688 bytes and byte-copyable. |
| | `invalid_dt_is_rejected` | `dt` of 0, negative, >0.1, NaN and infinity all return `InvalidArgument`; 0.1 is accepted. |
| | `engine_control_rejects_out_of_range_index` | Engine index 2 is rejected; 0 and 1 accepted. |
| | `step_requires_reset` | A fresh handle returns `NotInitialized` until `reset()` is called. |
| `physics_behavior.rs` | `parked_state_is_finite_after_200_steps` | Every floating-point field remains finite for 200 fixed steps, engines stay off, quaternion stays unit length, all three gear stay in contact and residual speed is bounded. |
| | `engine_start_and_full_throttle_increase_speed` | Both engines start through `set_engine_control`, N1 and thrust rise, and ground speed increases. Runs 18 simulated seconds because the current engine model has an 8 s light-off delay (the earlier seed model lit at ~4 s; the original ~6 s scenario is not sufficient). |
| | `deterministic_replay_is_bit_identical` | Two independent handles given identical inputs produce exactly equal final states (`PartialEq` on all fields). |
| | `state_copy_and_restore_is_exact` | `A320PhysicsState: Copy` preserves the struct exactly, and a fresh handle reset from a saved initial condition replays identically. |
| | `no_nans_under_aggressive_control_inputs` | 2000 steps of deterministic, wide-ranging throttle/surface/gear/brake/wind/turbulence inputs produce no NaN/Inf and keep the quaternion normalized. |
| `performance.rs` | `average_step_time_is_under_50_microseconds` | Mean `a320_step` time over 10 000 steps (after 1000 warm-up steps) is below 50 µs. The measured value is printed with `--nocapture`. |

### Current benchmark result

On the development machine (Release C++ library, debug Rust harness), the
measured average is approximately **1.2–1.6 µs per step** over 10 000 steps,
roughly 30–40× below the 50 µs guard rail and ~5000× below the 8.33 ms budget
of a 120 Hz fixed step.

## 4. CI (`.github/workflows/ci.yml`)

Two jobs run on push and pull request:

1. **rust** — `cargo build --workspace`, then `cargo test --workspace`.
2. **cpp** — configure CMake with tests enabled, build, then `ctest`.

CMake is installed on the GitHub-hosted Ubuntu runner; no extra test framework
is downloaded.

## 5. Known limitations / untested areas

These are deliberate scope boundaries, not silent gaps:

- **No certified-data validation.** All coefficients are engineering estimates
  from the implementation and its `README`/provenance files. Tests verify model
  *behaviour* (monotonicity, clamps, finiteness), not fidelity to a real A320.
- **No hardware-in-the-loop, renderer, audio or UI timing tests.** Rendering,
  cockpit and UI crates are covered by their own unit tests, but there is no
  frame-rate or visual regression test in this QA suite.
- **No long-duration / full-flight envelope sweep.** Only fixed scenarios
  (parked, engine start, aggressive 2000-step inputs) are exercised; a full
  10-hour endurance run is not part of CI.
- **Save/load is limited by the frozen ABI.** `a320_reset()` reinitialises
  engine thermal/filter state (e.g. EGT); those values are outputs, not inputs,
  in `A320PhysicsState`. A mid-flight snapshot therefore restores kinematics
  but not hidden C++ state. The test snapshots at a reset point, where exact
  equality is valid. If exact mid-flight save/load is required, the ABI must be
  extended by AGENT 01 (version bump).
- **Native tests call modules directly.** The integrator's gravity/contact
  interaction is only observed end-to-end through the Rust tests; a dedicated
  C++ integrator test is a future addition.
- **Small residual vertical velocity when parked.** The integrator re-applies
  gravity at 120 Hz after the contact model pre-cancels it, leaving roughly
  0.08 m/s of bounded vertical velocity. The Rust parked test asserts it stays
  below 1 m/s and that all three gear remain in contact; the exact contact
  clamp is asserted separately in `test_ground_contact`. During development a
  more serious double-compensation / wrong NED sign made a parked aircraft
  drift off the runway; the owning agents corrected it before the final run,
  and the strengthened assertion now passes.

## 6. Bugs found during QA

- **Ground contact (fixed by owning agents during QA):** `ground.cpp` initially
  used the wrong NED sign for the resting CG height and double-compensated
  gravity, so a parked aircraft drifted off the runway within ~200 steps. The
  native contact test and the Rust parked test caught it. AGENT 08/04 corrected
  the sign convention and impact handling; both tests now pass with the
  strengthened on-ground/contact assertions.
- **Ground-contact runway elevation (wave 9):** `ground.cpp` still read
  `ground_elevation_m` as a down-positive NED z, so at an elevated airport the
  contact plane was twice the field elevation too low. KSFO (3.96 m) hid it;
  LFPG (119.5 m) produced a 26 m/s "touchdown" after a correctly flared
  approach. Fixed to `ground_z = -ground_elevation_m`; the native test helper
  was aligned and the four-airport tests now pass.
- **Radio-altitude sign (wave 9):** `radio_altitude_m` added the field elevation
  instead of subtracting it, inflating RA by twice the elevation and blocking
  guidance capture at LFPG/KSEA. Fixed to `-z - elevation - gear`.
- **Approach fix direction (wave 9):** the fix was placed downwind of the
  threshold (past it, flying away). Fixed to `-distance * heading_direction`
  with velocity toward the threshold. The explicit-frame multi-airport tests
  caught it.
- **No other genuine module bug was found.** Other apparent failures were
  caused by the modules being legitimately replaced mid-run (engine light-off
  delay changed from ~4 s to 8 s, aerodynamic stall became a smooth roll-off),
  and the tests were updated to the actual implementations rather than weakened.

## 7. Wave-9 regression map

| Area | Test / command |
|---|---|
| Four-airport landings | `cargo test -p a320-sim --bin a320-sim cli_scenario_tests -- --nocapture` |
| Ground-contact elevation | `ctest` → `test_ground_contact` (elevation-shift case) |
| Radio altitude / guidance | `cargo test -p hydraulics` |
| Optional GPU timestamps | `cargo test --release --features "gpu,rendering/gpu-timer-query" -p a320-sim --test performance -- --nocapture --test-threads=1` |
| All gates | `./scripts/acceptance_phase4.sh` (Gate N) |

Wave-9 measured results: **611 passed / 0 failed / 4 ignored** for the workspace,
**6/6** CTest, **665 passed / 0 failed / 4 ignored** summed across gate runs, and
Gate N multi-airport **4/4** with GPU timestamps **MEASURED**.
