# Phase 5 — complete integrated simulator **with the `gpu` feature**: performance & resource profile (MEASURED)

Owner: **TEAM E / ROLE 2 (E2)**. Snapshot taken **2026-11-28**. Every number below
was produced by actually running the command shown; nothing is estimated,
projected or copied from a data sheet.

Two result sets live in this file and **must not be mixed**:

- **§2–§6: Phase 5, GPU-feature profile.** Real wgpu/winit window, real GPU
  submission, displayed frames. All lines are prefixed `[gpu-perf]`.
- **§7: earlier Phase 4, headless profile.** CPU iterations with an ASCII HUD
  and no GPU work, prefixed `[perf]`. Kept separately, with its original
  values, for comparison. Its "FPS" is CPU throughput, **not** displayed FPS.

Host identity (CPU model, kernel, RAM) is printed by the benchmark itself and
was already recorded in `PERFORMANCE_PHASE4.md §1`; it is not repeated here.

## 1. What was measured, and how

Benchmark source: `rust/app/tests/performance.rs`, test
`integrated_gpu_simulation_full_profile` (`#[cfg(feature = "gpu")]`). The two
Phase 4 tests in the same file are unchanged except for a clarifying header;
they remain the headless guard rail and headless full profile.

Commands (from the repository root). `--test-threads=1` keeps the window test
from running concurrently with the headless tests:

```bash
cargo test --features gpu -p a320-sim --test performance -- --nocapture --test-threads=1
cargo test --release --features gpu -p a320-sim --test performance -- --nocapture --test-threads=1
# headless comparison (Phase 4 numbers):
cargo test --release -p a320-sim --test performance -- --nocapture --test-threads=1
```

Measurement was taken from a clean detached worktree at the committed Phase 4
HEAD (`cef03b5`), because the live working tree contained unrelated,
in-progress edits in other crates that did not compile. Only the two files
owned by this role were added to that worktree; no other agent's file was
changed. The benchmark includes `rust/app/src/simulation.rs` via `#[path]` —
the same orchestrator source used by `a320-sim` — so no frozen file was touched.

### Workload — the shipped GUI integration, not a text fallback

`BenchFrameSource` mirrors `rust/app/src/gui.rs::LiveFrameSource` exactly:

1. `input_audio::InputHub::poll_with_dt(real_dt)` → cockpit actions →
   `Simulator::apply_action` (camera selection included);
2. fixed-step `Simulator::step()` at `dt = 1/120 s`, count derived from the
   wall-clock delta and capped at 240 per frame (physics decoupled from display
   rate, as in the GUI);
3. `instruments::compute_instruments` + `render_pfd_ascii` into an owned
   `rendering::OwnedFrame`;
4. `rendering::app::run_window_test_with_source` opens a real winit window,
   submits real wgpu render passes and presents the frames. The renderer only
   borrows the snapshot and never mutates simulation state.

KSFO / `StartMode::InFlight` / zero wind, with 600 warm-up steps, the same
starting point as the Phase 4 profile. A bounded window is used because the
interactive `run_gui` loop never terminates; `run_window_test_with_source`
returns a report **only** when real frames were submitted, and it fails loudly
(no ASCII fallback, no `NotImplemented` GpuRenderer stub) if no display or GPU
adapter is available. winit 0.30 permits only one event loop per process and
the bounded API caps frames at 120, so each run is one window with **120 real
presented frames** at a 60 fps target (≈2 displayed seconds). The compositor
resized the requested 320×240 window to roughly 897–900×1036; the report shows
the actual size.

### Metric definitions

| Metric | Definition |
|---|---|
| **Average frame time** | Mean wall interval between successive `next_frame()` calls = displayed frame interval, including GPU presentation and pacing |
| **1% low frame time** | 99th percentile (nearest rank) of those intervals. n = 119 samples ⇒ the **2nd-slowest** frame: real, but statistically noisy |
| **FPS avg / 1% low** | `1 / mean` and `1 / p99` frame time |
| **Physics step time** | Mean of 10 000 raw `a320_ffi::FlightModel::step` calls (warm engines, full throttle), after 1 000 warm-ups — identical method to Phase 4 |
| **Integrated update time** | Mean `InputHub` poll + **all** `Simulator::step()` calls in one displayed frame; a per-sim-step figure is derived from the measured steps/frame |
| **CPU usage** | `(utime+stime)` delta from `/proc/self/stat` ÷ wall time ÷ `CLK_TCK` (100 Hz), as % of one core and of the machine |
| **Memory** | `VmRSS` start→end and `VmHWM` peak from `/proc/self/status` |
| **GPU usage** | **Honest:** real backend, real adapter, real frames presented and measured wall presentation throughput. Utilization **percent unavailable** — see §5. Not 0 %, not invented |

## 2. Results — Release profile (headline, stable worktree, first run)

`cargo test --release --features gpu -p a320-sim --test performance -- --exact integrated_gpu_simulation_full_profile --nocapture`.
Raw report lines are quoted verbatim.

| Metric | Measured value | Report line |
|---|---|---|
| Average frame time | **11 449.046 µs** (11.45 ms) | `frame.avg_us = 11449.046` |
| 1% low frame time | **181 539.736 µs** (181.54 ms) | `frame.p99_us = 181539.736` |
| Average displayed FPS | **87.3** | `fps.avg = 87.3` |
| 1% low displayed FPS | **5.5** | `fps.1pct_low = 5.5` |
| CPU work per displayed frame | 394.389 µs (p99 6 352.335 µs) | `work.avg_us` / `work.p99_us` |
| Physics update time (raw C++ step) | **3.230 µs** | `physics.avg_us = 3.230` |
| Integrated sim step (all steps/frame) | 233.712 µs | `sim_step.avg_us = 233.712` |
| Integrated sim step per sim step | **149.178 µs** (1.57 steps/frame) | `sim_step.per_step_us` |
| InputHub poll | 90.562 µs | `input.avg_us = 90.562` |
| **Integrated simulation update time** | **324.274 µs** (input + all steps, per displayed frame) | `integrated.avg_us = 324.274` |
| ASCII PFD text | 70.116 µs | `hud.avg_us = 70.116` |
| CPU usage (one core) | **12.1 %** | `cpu.pct_one_core = 12.1%` |
| CPU usage (whole machine) | **1.5 %** | `cpu.pct_machine = 1.5%` |
| Memory (resident) | 6.1 → 41.9 MiB | `mem.rss_mib` |
| Memory (peak resident) | **61.5 MiB** | `mem.peak_rss_mib = 61.5` |
| GPU backend / adapter | `gpu-wgpu-30` / real integrated Vulkan adapter | `gpu.backend`, `gpu.adapter` |
| GPU frames presented | **120 / 120** | `gpu.frames_presented = 120` |
| GPU wall presentation throughput | **26.9 fps** (includes window/GPU setup) | `gpu.present_fps_wall = 26.9` |
| GPU utilization % | **unavailable** (not fabricated) | `gpu.usage = unavailable: ...` |
| Integrated steps executed | 188 (plus 600 warm-up) | `steps.executed` |

The process is not CPU-bound during presentation: the winit loop sleeps
between redraws, hence ~12 % of one core even though the simulator itself is
single-threaded. Peak RSS (~60 MiB) is an order of magnitude above the headless
profile (~5 MiB) because the real wgpu device, surface, swap chain and pipelines
are allocated.

## 3. Repeatability and variance (honesty about noise)

Five Release runs and three Debug runs on the same shared host (R4 was an
additional verification run after the host became quieter):

| Run | frame avg (ms) | frame p99 (ms) | fps avg | 1% low fps | physics (µs) | integrated (µs) | CPU % one core | peak RSS (MiB) | present fps (wall) |
|---|---|---|---|---|---|---|---|---|---|
| R0 (headline) | 11.45 | 181.54 | 87.3 | 5.5 | 3.230 | 324 | 12.1 | 61.5 | 26.9 |
| R1 | 20.71 | 330.86 | 48.3 | 3.0 | 7.923 | 196 | 10.3 | 56.3 | 29.5 |
| R2 | 33.11 | 198.67 | 30.2 | 5.0 | 15.385 | 1 618 | 7.7 | 56.2 | 25.7 |
| R3 | 15.51 | 214.20 | 64.5 | 4.7 | 3.512 | 204 | 10.9 | 59.8 | 30.5 |
| R4 | 12.37 | 114.83 | 80.8 | 8.7 | 2.659 | 200 | 14.9 | 59.3 | 42.6 |
| D0 | 13.05 | 152.52 | 76.7 | 6.6 | 5.706 | 770 | 32.1 | 68.7 | 46.3 |
| D1 | 13.51 | 146.38 | 74.0 | 6.8 | 6.775 | 804 | 30.1 | 67.8 | 50.1 |
| D2 | 11.93 | 83.75 | 83.8 | 11.9 | 8.491 | 849 | 32.8 | 67.8 | 55.5 |

Interpretation: the *displayed* frame time is dominated by compositor/window
scheduling and by concurrent activity on this shared development host, not by
simulation work. One more Release run (host briefly idle) reached a 6.44 ms
mean displayed frame time; only its frame lines were retained, so it is noted
here rather than tabulated. Across the tabulated runs, average frame time ranged
11–33 ms and the 1% low 84–331 ms;
the physics step (~3–15 µs) and integrated update (~0.2–1.6 ms) stayed far below
a 16.7 ms display budget. The 1% low uses only 119 intervals (2nd-slowest
frame) and must be read as a host-noise indicator, not a guaranteed worst case.
This is the honest reason the headline FPS figures are not a stable "simulator
frame rate".

## 4. Debug profile (for comparison)

First Debug run (D0), same clean worktree and workload:

| Metric | Debug | Release |
|---|---|---|
| Average frame time | 13 045.586 µs | 11 449.046 µs |
| 1% low frame time | 152 515.049 µs | 181 539.736 µs |
| Average displayed FPS | 76.7 | 87.3 |
| 1% low displayed FPS | 6.6 | 5.5 |
| Physics update time | 5.706 µs | 3.230 µs |
| Integrated update time | 769.561 µs | 324.274 µs |
| CPU (one core / machine) | 32.1 % / 4.0 % | 12.1 % / 1.5 % |
| Peak RSS | 68.7 MiB | 61.5 MiB |

The C++ physics is Release in both cases (build-script contract). Displayed
frame times are too noisy for a clean debug-vs-release conclusion; the CPU-work
lines are the meaningful comparison (unoptimised Rust input/HUD orchestration
is ~2× slower in Debug).

## 5. GPU usage — honest accounting

**Real, measured GPU work:** `gpu-wgpu-30` backend presented 120/120 frames in a
real window on a real integrated Vulkan adapter; wall throughput 26.9 fps
(headline run, including window setup). That is direct evidence of GPU
submission from the same bounded entry point used by Gate D
(`docs/development/artifacts/gate_d_gpu_window.txt`).

**Not measured — utilization percent.** The harness attempts a real probe each
run and prints the exact outcome:

```
intel_gpu_top -J -n 1 -s 100 -> Failed to initialize PMU! (Permission denied)
perf_event_paranoid=2
sysfs gpu_busy_percent=not exposed
```

`intel_gpu_top` needs `CAP_PERFMON` on this Linux host; the unprivileged test
process does not have it. No `gpu_busy_percent` sysfs node is exposed and this
harness has no GPU timer-query instrumentation (and cannot add any: it owns only
`rust/app/tests/performance.rs` and this document). Therefore the correct value
is **unavailable / not applicable**, not "0 %" and not a guessed number. To
report a utilization percentage later, add a passing test that samples a real
counter or timestamp query with the necessary permission, and record it here.

## 6. What these numbers do and do not prove

Do prove:

- The **complete integrated simulator runs with the real GPU backend**: 600
  warm-up steps + 188 measured steps in the headline run, 120 real frames
  presented, finite final physics state (`common::assert_finite` passes), and
  no renderer mutation of simulation state.
- The physics core costs ~3–15 µs/step, far below both the 8 333 µs 120 Hz
  budget and the 16 667 µs 60 Hz display budget.
- Integrated simulation update (real input poll + all subsystem steps) is
  ~0.2–1.6 ms per displayed frame in Release, i.e. not the frame-time limiter.
- Memory and CPU cost of the real GPU path is measurable (~60 MiB peak, ~12 %
  of one core in the headline run).

Do **not** prove:

- A stable displayed frame rate or an intrinsic worst case — the 1% low is
  dominated by compositor scheduling and shared-host noise (§3).
- GPU utilization percentage, GPU time per frame, or any vendor-specific GPU
  counter (§5).
- Handling qualities, model fidelity or certification (see `docs/LIMITATIONS.md`
  and `docs/data-sources/PERFORMANCE.md`).
- Long-duration stability or AP correctness: this is ~2 displayed seconds;
  the in-flight preset's experimental AP is not validated
  (`docs/development/EXPERIMENTAL_AP.md`).

## 7. Earlier **HEADLESS** numbers — Phase 4, kept separately (NOT Phase 5 results)

The following are the original Phase 4 **headless CPU-iteration** results,
reproduced unchanged from `PERFORMANCE_PHASE4.md` for continuity. They were
measured with **no window, no vsync and no GPU work** — a "frame" was one CPU
loop (demonstrator controller + one `Simulator::step()` + one ASCII HUD). The
`[perf]` prefix distinguishes them from every `[gpu-perf]` number above. Their
"FPS" is CPU throughput and must never be compared directly with the displayed
FPS in §2–§4.

| Phase 4 headless metric (Release) | Value |
|---|---|
| Average frame time | 44.362 µs |
| 1% low frame time | 151.964 µs |
| Average "FPS" (CPU throughput) | 22 541.8 |
| 1% low "FPS" | 6 580.5 |
| Physics update time | 2.331 µs |
| Integrated sim step | 12.206 µs |
| Integrated simulation update (controller + step) | 12.742 µs |
| CPU (one core / machine) | 83.5 % / 10.4 % |
| Peak RSS | 5.2 MiB |
| GPU usage | unavailable — no GPU backend was linked |

Debug headless comparison: average frame time 182.039 µs, 1% low 279.107 µs,
5 493.3 / 3 582.9 "FPS", integrated update 41.374 µs, peak RSS 5.5 MiB.

## 8. Sources / reproduction

- Benchmark: `rust/app/tests/performance.rs` (all three tests; only the new
  Phase 5 test is `#[cfg(feature = "gpu")]`).
- Results document: `docs/development/PERFORMANCE_PHASE5.md` (this file).
- Commands: see §1. Both configurations pass with `--test-threads=1`:
  headless **3 passed, 0 failed**; `--features gpu` **3 passed, 0 failed**.
- Workload bridge mirrors `rust/app/src/gui.rs::LiveFrameSource`; the bounded
  window entry point is `rendering::app::run_window_test_with_source`.
- Headless numbers: `docs/development/PERFORMANCE_PHASE4.md` (§3 and §5).
