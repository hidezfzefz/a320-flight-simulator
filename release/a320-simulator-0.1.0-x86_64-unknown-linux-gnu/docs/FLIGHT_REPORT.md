# Flight report (measured, final acceptance)

All numbers below were produced by actually running the commands shown. They
are **simulation outputs**, not flight-test data. See `docs/LIMITATIONS.md`.

## Test environment
- Host: 8-core Intel i5-10210U, 23 GiB RAM, Linux x86_64.
- Rust 1.101 nightly, GCC 16.2, CMake 4.3.5.
- Fixed physics step: 1/120 s. All runs deterministic (seeded weather).

## Verification results

| Check | Command | Result |
|---|---|---|
| Workspace build | `cargo build --workspace` | PASS |
| Rust tests | `cargo test --workspace` | **260 passed, 0 failed** |
| C++ tests | `ctest` (CTest suite) | **6 passed, 0 failed** |
| Interface contract | `tools/check_interfaces.sh` | PASS (rendering waiver documented) |
| Full gate | `./scripts/acceptance.sh` | PASS |
| Physics step cost | QA benchmark (10 000 steps) | **~1.2–1.7 µs/step** |

## Scenario: cold and dark (`fly --scenario cold`, 10 s)
- Engines off, N1 = 0 %, electrical supplied by battery/GPU as configured.
- Aircraft remains on the runway; Indicated Airspeed reads the ambient wind
  speed, which is physically correct for a stationary airframe.
- State remains finite and bounded.

## Scenario: engine start (`run --scenario start`, 30 s)
- Starter/fuel/igniter held for 14 s in the physics-only harness.
- N1 reaches ground idle (~20 %) and stays finite; no failed-start latch.
- Engine model light-off is estimated at 8 s (not certified data).

## Scenario: takeoff (`fly --scenario ready --demo-takeoff`, 90 s)
- Engines reach N1 ≈ 88 %; brakes released; flaps at the estimated takeoff
  detent (D2, 15°).
- Rotation begins above 125 kt through the documented cockpit-control
  channel (`CockpitAction::Sidestick`), not by writing physics state directly.
- Measured at 90 s: **IAS ≈ 146 kt, altitude ≈ 1,040 ft, pitch ≈ 15°,
  AoA ≈ 11°, vertical speed ≈ +835 fpm, airborne (on_ground = 0).**
- With an 8 kt crosswind, the on-ground roll restraint keeps bank within
  ~0.002° while the main gear carries load (AGENT 08 measurement).

## Scenario: in-flight hold (`fly --scenario flight`, 60 s)
- Starting condition: 3,000 m, 280 kt, gear up, runway-aligned heading.
- Uses an app-level damped pitch-hold demonstrator (stable for ~60 s).
- Measured at 60 s with zero wind: **IAS ≈ 280 kt, altitude ≈ 2,970 m,
  VSI ≈ +195 fpm, bank ≈ −4°.**
- **Known limitation:** sustained flight beyond ~60 s can develop a
  roll/AP-coupling divergence. The integrated autopilot path (`--ap`) is
  experimental; see `docs/LIMITATIONS.md` §3.9.

## What these results do and do not prove
- They prove a real 6-DOF model is integrated with engines, controls,
  atmosphere, ground contact and aircraft systems, and that the loop is
  deterministic and finite for the tested scenarios.
- They do **not** prove A320 handling qualities, certified performance,
  approach/landing capability, or autopilot track-keeping. All aerodynamic
  and control-law constants are engineering estimates (see
  `docs/data-sources/PERFORMANCE.md`).
