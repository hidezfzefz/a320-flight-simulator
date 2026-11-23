# Phase 4 — full integrated simulation performance & resource profile (MEASURED)

Owner: **TEAM E / ROLE 2**. Snapshot taken **2026-11-22** on the development host.
Every number in this document was produced by actually running the command
shown; nothing here is estimated, projected or copied from a data sheet.
Fidelity of the *model* is a separate question — see `docs/LIMITATIONS.md`.

## 1. Host and build environment (observed, not assumed)

| Item | Value | Source |
|---|---|---|
| CPU | Intel(R) Core(TM) i5-10210U @ 1.60 GHz | `/proc/cpuinfo` (`model name`) |
| Logical cores | 8 (4 physical cores × 2 threads) | `std::thread::available_parallelism()`, `lscpu` |
| RAM | 23.28 GiB total | `/proc/meminfo` (`MemTotal`) |
| Kernel | Linux 7.2.5-gentoo (PREEMPT_DYNAMIC, x86_64) | `uname -a`, `/proc/version` |
| OS | Gentoo Linux 2.18 | `/etc/os-release` |
| Rust | rustc 1.101.0-nightly (249c1e4e3 2026-11-05), cargo 1.101.0-nightly | `rustc --version`, `cargo --version` |
| C++ physics library | always built in **Release** by `rust/ffi/build.rs` | build script contract |
| GPU present on host | Intel CometLake-U UHD Graphics (iGPU), `/dev/dri/card0`, `renderD128` | `lspci`, `/dev/dri` |
| GPU used by simulator | **none** — no GPU backend linked; `SoftwareRenderer` is an ASCII HUD, `GpuRenderer::present` returns `NotImplemented` | `rust/rendering`, benchmark report line `gpu.usage` |

The benchmark prints all of the above host fields itself, so each result is
self-describing.

## 2. What was measured, and how

Benchmark source: `rust/app/tests/performance.rs`, tests
`average_step_time_is_under_50_microseconds` (physics-only guard rail) and
`integrated_simulation_full_profile` (the complete profile).

Commands (from `/home/user/a320-flight-simulator`):

```bash
cargo test -p a320-sim --test performance -- --nocapture
cargo test --release -p a320-sim --test performance -- --nocapture
```

Because the `a320-sim` binary target has no `[lib]`, an integration test cannot
import the orchestrator through the crate name. The benchmark pulls it in with
`#[path = "../src/simulation.rs"] mod simulation;` — this keeps the change
inside the owned file and does **not** touch frozen `rust/app/src/main.rs` or
`Cargo.toml`. The compiled `Simulator` is the same source used by
`a320-sim fly`.

Workload: the exact default in-flight path (`fly --scenario flight`), i.e.
KSFO, `StartMode::InFlight`, zero wind. Each measured iteration ("frame") is:

1. the app-level damped pitch-hold **demonstrator** command
   (`CockpitAction::Sidestick` + pitch trim), then
2. `Simulator::step()` — cockpit forwarding, weather, world, electrical,
   fuel, hydraulics, FBW, autoflight (with the experimental AP still engaged by
   the preset), navigation, the C++ 6-DOF physics step, instruments and audio,
   then
3. `Simulator::hud()` — one software ASCII HUD render.

After 600 warm-up frames, 2 400 frames (20 s of simulated time at dt = 1/120 s)
are timed individually with `std::time::Instant`.

Metric definitions (important — these are not marketing numbers):

| Metric | Definition |
|---|---|
| **Average frame time** | arithmetic mean of the 2 400 per-frame CPU times above |
| **1% low frame time** | 99th percentile (nearest-rank) of those frame times |
| **1% low frame rate** | `1 / (1% low frame time)` — the conventional definition |
| **Physics update time** | mean of 10 000 raw `a320_ffi::FlightModel::step` calls (warm engines, full throttle), after 1 000 warm-up calls |
| **Integrated simulation update time** | mean controller + `Simulator::step()` time (all subsystems + physics) |
| **CPU usage** | `(utime+stime)` delta from `/proc/self/stat` ÷ wall time ÷ `CLK_TCK` (from `getconf`, 100 Hz here); reported as % of one core and % of the 8-core machine |
| **Memory consumption** | `VmRSS` (current) and `VmHWM` (peak) from `/proc/self/status` |
| **GPU usage** | **unavailable** — see §6 |

A "frame" here is a **headless CPU iteration**, not a displayed frame. There is
no window, no display, no vsync and no GPU submission. The derived "FPS" is a
CPU throughput figure for this harness, **not** rendered frames per second on a
screen.

## 3. Results — Release profile (headline, stable run)

`cargo test --release -p a320-sim --test performance -- --nocapture`, clean
baseline worktree at tag `v0.1.0-core` / commit `7ace958`. Raw report lines are
quoted verbatim.

| Metric | Measured value | Report line |
|---|---|---|
| Average frame time | **44.362 µs** | `frame.avg_us = 44.362` |
| 1% low frame time | **151.964 µs** | `frame.p99_us = 151.964` |
| Average frame rate (CPU throughput) | **22 541.8 fps** | `fps.avg = 22541.8` |
| 1% low frame rate | **6 580.5 fps** | `fps.1pct_low = 6580.5` |
| Physics update time (raw C++ step) | **2.331 µs** | `physics.avg_us = 2.331` |
| Integrated simulation step (all subsystems) | **12.206 µs** | `sim_step.avg_us = 12.206` |
| Demonstrator controller (app-level) | 0.536 µs | `controller.avg_us = 0.536` |
| **Integrated simulation update time** (controller + step) | **12.742 µs** | `integrated.avg_us = 12.742` |
| Software ASCII HUD render | 31.620 µs | `hud.avg_us = 31.620` |
| CPU usage (single core) | **~83.5 % of one core** | `cpu.pct_one_core = 83.5%` |
| CPU usage (whole machine) | **~10.4 % of 8 cores** | `cpu.pct_machine = 10.4%` |
| Memory (resident) | 5.1 → 5.2 MiB | `mem.rss_mib = 5.1 -> 5.2` |
| Memory (peak resident) | **5.2 MiB** | `mem.peak_rss_mib = 5.2` |
| GPU usage | **unavailable** | `gpu.usage = unavailable: ...` |

The loop is single-threaded; ~83–100 % of one core is expected (a small amount
of the remaining time is spent in the test harness and OS). The 8-core
utilisation is the same work divided across the machine's logical cores.

## 4. Repeatability and variance (honesty about noise)

Four consecutive Release runs on the same host:

| Run | frame avg (µs) | frame p99 (µs) | fps avg | 1% low fps | physics (µs) | sim step (µs) | HUD (µs) | peak RSS (MiB) |
|---|---|---|---|---|---|---|---|---|
| 1 (headline) | 44.362 | 151.964 | 22 541.8 | 6 580.5 | 2.331 | 12.206 | 31.620 | 5.2 |
| 2 | 66.051 | 714.516 | 15 139.9 | 1 399.5 | 2.902 | 22.039 | 43.556 | 5.0 |
| 3 | 45.221 | 161.955 | 22 113.4 | 6 174.6 | 2.604 | 13.213 | 31.639 | 5.1 |
| 4 | 41.837 | 87.520 | 23 902.1 | 11 426.0 | 2.285 | 11.409 | 30.083 | 5.1 |

Interpretation: the mean values are stable (frame avg 42–66 µs, physics 2.3–2.9 µs),
but the **1% low is sensitive to host noise**. Run 2 coincided with other
Phase 4 agents compiling on the same machine and shows a 714 µs p99 outlier
(1% low dropping to ~1 400 fps). Treat the 1% low as "~6 000 fps on an idle
host, down to ~1 400 fps under concurrent load" — it is a measurement of this
shared development host, not of the simulator's intrinsic worst case. CPU %
from 10 ms `/proc` ticks over ~0.1 s windows has the same ±1-tick resolution
caveat.

## 5. Debug profile (for comparison)

`cargo test -p a320-sim --test performance -- --nocapture`, same clean worktree:

| Metric | Debug | Release |
|---|---|---|
| Average frame time | 182.039 µs | 44.362 µs |
| 1% low frame time | 279.107 µs | 151.964 µs |
| Average FPS (CPU throughput) | 5 493.3 | 22 541.8 |
| 1% low FPS | 3 582.9 | 6 580.5 |
| Physics update time | 2.588 µs | 2.331 µs |
| Integrated sim step | 41.374 µs | 12.206 µs |
| HUD render | 139.302 µs | 31.620 µs |
| CPU (one core / machine) | 100.3 % / 12.5 % | 83.5 % / 10.4 % |
| Peak RSS | 5.5 MiB | 5.2 MiB |

The C++ physics is Release in both cases (build-script contract); the ~3×
difference is unoptimised Rust orchestration and string formatting in the HUD.

A debug run against the live (concurrently edited) tree on the same host gave
frame avg 223.8 µs / p99 1 060 µs under load, consistent with the noise noted
in §4.

## 6. GPU usage — unavailable, and why

There is no GPU measurement to report:

- The simulator links no `wgpu`/`winit` backend in the default build.
  `rust/rendering::GpuRenderer` is a documented `NotImplemented` stub.
- The only renderer exercised by this workload is `SoftwareRenderer`, which
  produces an ASCII string. It submits no GPU work and issues no GPU timer
  queries.
- The host exposes an Intel UHD iGPU at `/dev/dri/card0`, but that is a host
  detail, not simulator GPU usage.

Consequently the correct value is **unavailable / not applicable**, not 0 % and
not an invented figure. If a real GPU renderer is implemented later, GPU usage
must be instrumented (e.g. timer queries or `nvidia-smi`/`intel_gpu_top` samples)
and recorded here with a new passing test.

## 7. What these numbers do and do not prove

Do prove:

- The complete integrated loop is real and runs: 3 000 steps (600 warm-up +
  2 400 measured) with a finite final state (`common::assert_finite` passes).
- The physics core costs ~2.3–2.9 µs/step, roughly **3 000× below** the 8 333 µs
  budget of a 120 Hz fixed step; the old 50 µs guard rail still passes.
- The whole integrated update (all subsystems + demonstrator controller) costs
  ~12 µs in Release, still far below the fixed-step budget. The bottleneck in
  this headless harness is the ASCII HUD string formatting (~31 µs), not
  physics or aircraft systems.
- The process is single-threaded and small (~5 MiB peak RSS).

Do **not** prove:

- Any graphical frame rate. There is no display, no 3D scene and no GPU work.
  "22 541 fps" is CPU iterations/second of a headless loop, not visible FPS.
- Handling qualities, fidelity or certification. All model coefficients are
  estimates (see `docs/data-sources/PERFORMANCE.md`).
- Autopilot correctness. The in-flight preset still has the experimental AP
  engaged during this profile; it is **not** validated (see
  `docs/development/EXPERIMENTAL_AP.md`). The demonstrator controller that is
  also applied is a temporary app-level controller, not an aircraft system.
- Long-duration stability. This is a 20 s simulated profile; it does not
  exercise the documented ~60 s AP divergence.

## 8. Sources / reproduction

- Benchmark: `rust/app/tests/performance.rs` (both tests). Full workspace
  verification with this benchmark included: `cargo test --workspace` in the
  clean worktree → **263 passed, 0 failed** (baseline 262 + this new test).
- Orchestrator under test: `rust/app/src/simulation.rs` (included via `#[path]`).
- Commands: see §2. Host values are printed by the benchmark and were
  cross-checked with `lscpu`, `free -h`, `uname -a`, `lspci`, `getconf CLK_TCK`.
- Baseline used for headline numbers: git tag `v0.1.0-core`, commit `7ace958`.
  The live tree was being edited concurrently by other Phase 4 agents during
  this snapshot; a Release re-run there was blocked by an unrelated, in-progress
  edit in `rust/world/src/visual/` (missing `ksfo_visual.json`, compile error
  E0521). Re-run the two commands above once that edit lands to refresh the
  numbers in this file.
