# Phase 4 flight / integration report (measured, with explicit labels)

Owner: **TEAM E / ROLE 2**. Snapshot: **2026-11-22**.

All numbers below were produced by actually running the commands shown. They
are **simulation outputs**, not flight-test data and not evidence of A320
handling qualities. This report deliberately separates real simulation from
demo scripts, temporary controllers and the experimental autopilot.

## 0. Post-fix addendum (principal, 2026-11-23) — SUPERSEDES §5 divergence results

The FBW sideslip-feedback sign was corrected (see
`docs/development/ROLL_YAW_DIAGNOSIS.md` and `rust/fbw/src/fbw.rs`). This was a
sign correction with analytical evidence, **not** gain tuning. Re-measured on
the integrated tree:

| Scenario | Command | Measured result |
|---|---|---|
| AP 120 s, default weather | `cargo test -p a320-sim --test gate_ap_long_duration` | **PASS**: max bank 0.0111°, max beta 0.0145°, altitude 2684.6–2997.5 m, AP engaged at end |
| Takeoff 90 s | `fly --scenario ready --seconds 90 --demo-takeoff` | IAS 250.6 kt, 2003 ft, +4100 fpm, airborne; no roll divergence |
| Landing | `land --seconds 140` | flare engaged, braking applied, stopped on ground (GS 1.0 m/s) |
| AP 30 min, multi-case | `cargo test -p a320-sim --test gate_ap_30min` | **PASS**: 1800 s, max bank 20.75°, max beta 0.25°, max 1.07 g, IAS 224.7–287.6 kt, AP engaged at end |
| Workspace tests | `cargo test --workspace` | 434 passed, 0 failed, 3 ignored (plus the new 30-min AP test) |
| Baseline acceptance | `./scripts/acceptance.sh` | PASS |
| GPU feature | `cargo check -p a320-sim --features gpu` | PASS |
| Gate D GPU window | `cargo test -p a320-sim --features gpu --test gates_d_renderer gate_d_gpu_bounded_window_presents_frames -- --exact` | **PASS** — real Vulkan wgpu window, 3 frames presented (see `docs/development/artifacts/gate_d_gpu_window.txt`) |

The earlier divergence table in §5 is retained as the historical pre-fix
evidence. The `fly ... OK` caveat in §2 still applies: "OK" means finite and
completed, not automatically stable — stability is asserted by the dedicated
`gate_ap_long_duration` test.

## 1. Test environment

Same host as `docs/development/PERFORMANCE_PHASE4.md`: Intel i5-10210U, 8
logical cores, 23.28 GiB RAM, Linux 7.2.5-gentoo x86_64, Rust 1.101.0-nightly.
Measurements were taken in a clean git worktree at `v0.1.0-core` / `7ace958`
because other Phase 4 agents were editing the live tree concurrently.

## 2. Verification actually run by this role

| Check | Command | Result |
|---|---|---|
| Workspace test suite | `cargo test --workspace` (live tree, before concurrent edits) | **262 passed, 0 failed** (exit 0; 43 result groups) |
| Workspace suite with this role's benchmark | `cargo test --workspace` (clean worktree, modified `performance.rs`) | **263 passed, 0 failed** (exit 0; the added profile test included) |
| C++ native tests | `./scripts/test.sh` (clean worktree) | **6 passed, 0 failed** (`100% tests passed`) |
| Physics guard rail | `cargo test -p a320-sim --test performance` | **2 passed, 0 failed** (existing 50 µs guard + new full profile) |
| Full performance profile | `cargo test --release -p a320-sim --test performance -- --nocapture` | **2 passed, 0 failed**; numbers in `docs/development/PERFORMANCE_PHASE4.md` |
| Integrated CLI scenarios | `cargo run -q -p a320-sim -- fly ...` (runs in §5) | all returned exit 0 / `# integrated flight: OK` |

**Critical caveat about the CLI "OK"**: in `rust/app/src/main.rs`, `fly` prints
`# integrated flight: OK` whenever the run completes **with a finite state**.
It does **not** check stability, track keeping or physical plausibility. In §5,
several "OK" runs are in fact divergent. Do not read "OK" as "flew correctly".

The Phase 4 acceptance gates (`scripts/acceptance_phase4.sh`,
`rust/app/tests/gates_*.rs`) are owned by **TEAM E / ROLE 1**; this role did not
run or certify them. They are not marked complete here.

## 3. Honest classification of what runs

| Component | Class | What it really is |
|---|---|---|
| C++ 6-DOF integrator, aero, engine, atmosphere, ground contact | **actual simulation** | Real numeric models with estimated coefficients; finite and deterministic in the tested runs. Not validated against a real A320. |
| `Simulator::step()` subsystem orchestration | **actual simulation** | Runs weather, world, electrical, fuel, hydraulics, FBW, autoflight, navigation, C++ physics, instruments, audio in the mandated order. |
| `run --scenario parked/start/takeoff/cruise` + `demo_control` in `main.rs` | **scripted demonstrator** | A hand-written control law in the app that writes `elevator_rad`/`throttle` directly. It is not a flight-control computer and not an aircraft system. |
| `fly --scenario ready --demo-takeoff` pitch-hold + pitch-trim feed-forward | **temporary controller** | App-level sidestick and trim feed-forward injected through `CockpitAction`; exists to make the takeoff demo possible. Explicitly not FBW or autoflight fidelity. |
| `fly --scenario flight` default path (`run_cruise_demo`) | **temporary controller** | App-level damped pitch-attitude hold; used because the integrated AP is unstable. Not an autopilot. |
| `--ap` integrated path (`rust/autoflight` + AP→FBW adaptation) | **experimental AP — NOT FUNCTIONAL** | Unit tests pass in isolation; closed-loop runs diverge. See `docs/development/EXPERIMENTAL_AP.md`. |
| `GpuRenderer`, 3D scenery, graphical PFD/MCDU, audio playback | **not implemented** | Stubs or ASCII/data models only. See `docs/LIMITATIONS.md`. |

## 4. Performance summary (see dedicated report for full numbers)

Release, clean baseline host: average frame (headless CPU iteration)
**44.4 µs**, 1% low frame time **152 µs** → 1% low **≈6 580 cpu-iterations/s**;
physics step **2.33 µs**, integrated update **12.74 µs**, HUD render **31.62 µs**;
CPU **~84 % of one core / ~10 % of the machine**; peak RSS **5.2 MiB**; GPU
usage **unavailable** (no GPU backend). Full method, repeat runs and caveats:
`docs/development/PERFORMANCE_PHASE4.md`.

## 5. Measured integrated scenario runs (exact outputs)

Command form: `cargo run -q -p a320-sim -- fly --scenario <mode> --seconds N [flags]`.
Telemetry below is the final line of each run, quoted verbatim.

| Command | Final telemetry | Interpretation |
|---|---|---|
| `cold --seconds 10` | `IAS=8.0 kt alt=-5.3 ft N1=[0,0] gear=1.00 on_ground=1 AP=false` | Cold-and-dark stays parked; finite. |
| `ready --demo-takeoff --seconds 40` | `IAS=149.2 kt alt=39.7 ft N1=[88,88] pitch=13.2° alpha=10.3° vs=+809 fpm on_ground=0 AP=false` | Temporary takeoff controller gets the aircraft airborne; finite. **Not** proof of handling qualities. |
| `flight --seconds 30 --wind-kt 0` | `IAS=250.4 kt alt=9709 ft roll=0.4° pitch=4.0° vs=+426 fpm FMA=HDG/ALT AP=true` | Short, still-air window behaves; matches the earlier baseline note of stability in still air. |
| `flight --seconds 30` (default weather, 8 kt wind) | `IAS=197.9 kt alt=9274 ft roll=105.7° alpha=49.0° vs=+6812 fpm FMA=---/--- AP=false` | **Diverged** in 30 s with default wind; AP disengaged on invalid attitude. Still printed "OK". |
| `flight --seconds 60 --wind-kt 0` | `IAS=780.7 kt alt=11550 ft roll=-142.8° vs=-17684 fpm FMA=---/--- AP=false` | **Diverged in still air at 60 s**, confirming the documented roll/AP-coupling instability. Still printed "OK". |
| `flight --ap --seconds 30 --wind-kt 0` | `IAS=275.6 kt alt=8950 ft roll=0.6° vs=-1135 fpm FMA=HDG/ALT AP=true` | AP engaged and finite, but altitude fell ~900 ft in 30 s — no validated altitude keeping. |
| `flight --ap --seconds 30` (default weather) | `IAS=806.5 kt alt=10054 ft roll=123.5° FMA=---/--- AP=false` | **Catastrophically diverged** with wind. AP is not functional. |

**Finding:** the 20 s profile in `PERFORMANCE_PHASE4.md` sits inside the short
stable window; it measures speed, not stability. The earlier
`docs/FLIGHT_REPORT.md` claim of a stable 60 s in-flight hold applies only to a
narrow, zero-wind configuration and is **not** representative of the default
weather preset. A run returning `# integrated flight: OK` can be diverged.

## 6. What is NOT demonstrated in Phase 4

- No functional autopilot (see `docs/development/EXPERIMENTAL_AP.md`).
- No long-duration stable flight, no wind/turbulence robustness, no recovery
  from divergence.
- No approach, flare, touchdown or rollout demonstration.
- No real user input path, hardware audio, 3D renderer, graphical instruments
  or 3D scenery (see `docs/LIMITATIONS.md`).
- No certification, handling-quality or performance-envelope validation.

## 7. Sources

- Commands and exact outputs quoted above were run on 2026-11-22 in
  `/tmp/opencode/a320-bench-wt` (clean worktree at `7ace958`).
- Baseline counts corroborated by `docs/development/ACCEPTANCE_BASELINE.log`.
- Benchmark source: `rust/app/tests/performance.rs`; orchestrator:
  `rust/app/src/simulation.rs`; CLI: `rust/app/src/main.rs`.
