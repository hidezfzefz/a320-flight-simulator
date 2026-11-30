# Phase 5 / Wave 3 — final performance report: complete integrated simulator **with the `gpu` feature** (MEASURED)

Owner: **TEAM E / ROLE 2 (E2)**. Final wave-3 snapshot taken **2026-11-30, 03:44–03:45 UTC** on the committed wave-3 HEAD `db70901` ("Phase 4 wave 3: GPU cockpit screen textures, FCU latch contract, audio state, APPR, AppFlow wiring, Gate I"). The working tree was clean for the whole measurement. Every number below was produced by actually running the command shown; nothing is estimated, projected or copied from a data sheet. All five runs passed **3 passed, 0 failed**.

Two result sets live in this file and **must not be mixed**:

- **§2–§6: Wave 3 final, GPU-feature profile.** Real wgpu/winit window, real GPU submission, displayed frames. All lines are prefixed `[gpu-perf]`.
- **§7: Headless profile.** CPU iterations with an ASCII HUD and no GPU work, prefixed `[perf]`. Its "FPS" is CPU throughput, **not** displayed FPS.

Host identity (CPU model, kernel, RAM) is printed by the benchmark itself and was already recorded in `PERFORMANCE_PHASE4.md §1`; it is not repeated here.

## 1. What was measured, and how

Benchmark source: `rust/app/tests/performance.rs`, test
`integrated_gpu_simulation_full_profile` (`#[cfg(feature = "gpu")]`). The two
Phase 4 tests in the same file are unchanged; they remain the headless guard
rail and headless full profile. This role changed no code for this snapshot.

Commands (from the repository root). `--test-threads=1` keeps the window test
from running concurrently with the headless tests:

```bash
cargo test --release --features gpu -p a320-sim --test performance -- --nocapture --test-threads=1
cargo test --features gpu -p a320-sim --test performance -- --nocapture --test-threads=1
cargo test --release -p a320-sim --test performance -- --nocapture --test-threads=1
```

Five runs were taken: three identical Release+GPU runs (R0 headline, R1/R2
repeatability), one Debug+GPU run (D0), and one dedicated headless Release run.
The benchmark includes `rust/app/src/simulation.rs` via `#[path]` — the same
orchestrator source used by `a320-sim` — so no frozen file was touched.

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
starting point as the headless profile. A bounded window is used because the
interactive `run_gui` loop never terminates; `run_window_test_with_source`
returns a report **only** when real frames were submitted, and it fails loudly
(no ASCII fallback, no `NotImplemented` GpuRenderer stub) if no display or GPU
adapter is available. winit 0.30 permits only one event loop per process and
the bounded API caps frames at 120, so each run is one window with **120 real
presented frames**. The compositor resized the requested 320×240 window to
**948×1036**; that is the actual size reported. The configured target is
60 fps, but the bounded driver re-requests redraws each cycle and **did not
pace to 60 fps on this host**: measured wall presentation throughput was
96–251 fps. All frame-time numbers below are the measured intervals, not the
nominal target.

### Metric definitions

| Metric | Definition |
|---|---|
| **Average frame time** | Mean wall interval between successive `next_frame()` calls = displayed frame interval, including GPU presentation and pacing |
| **1% low frame time** | 99th percentile (nearest rank) of those intervals. n = 119 samples ⇒ the **2nd-slowest** frame: real, but statistically noisy |
| **FPS avg / 1% low** | `1 / mean` and `1 / p99` frame time |
| **Physics step time** | Mean of 10 000 raw `a320_ffi::FlightModel::step` calls (warm engines, full throttle), after 1 000 warm-ups — identical method to the headless profile |
| **Integrated update time** | Mean `InputHub` poll + **all** `Simulator::step()` calls in one displayed frame; a per-sim-step figure is derived from the measured steps/frame |
| **CPU usage** | `(utime+stime)` delta from `/proc/self/stat` ÷ wall time ÷ `CLK_TCK` (100 Hz), as % of one core and of the machine |
| **Memory** | `VmRSS` start→end and `VmHWM` peak from `/proc/self/status` |
| **GPU usage** | **Honest:** real backend, real adapter, real frames presented and measured wall presentation throughput. Utilization **percent unavailable** — see §5. Not 0 %, not invented |

## 2. Wave 3 final — Release profile (headline, R0)

`cargo test --release --features gpu -p a320-sim --test performance -- --nocapture --test-threads=1`. Raw report lines are quoted verbatim.

| Metric | Measured value | Report line |
|---|---|---|
| Average frame time | **2 577.843 µs** (2.58 ms) | `frame.avg_us = 2577.843` |
| 1% low frame time | **29 078.282 µs** (29.08 ms) | `frame.p99_us = 29078.282` |
| Average displayed FPS | **387.9** | `fps.avg = 387.9` |
| 1% low displayed FPS | **34.4** | `fps.1pct_low = 34.4` |
| CPU work per displayed frame | 104.760 µs (p99 394.489 µs) | `work.avg_us` / `work.p99_us` |
| Physics update time (raw C++ step) | **2.871 µs** | `physics.avg_us = 2.871` |
| Integrated sim step (all steps/frame) | 8.309 µs (0.42 steps/frame) | `sim_step.avg_us` |
| Integrated sim step per sim step | 8.309 µs | `sim_step.per_step_us` |
| InputHub poll | 64.773 µs | `input.avg_us = 64.773` |
| **Integrated simulation update time** | **73.082 µs** (input + all steps, per displayed frame) | `integrated.avg_us = 73.082` |
| ASCII PFD text | 31.678 µs | `hud.avg_us = 31.678` |
| CPU usage (one core) | **74.4 %** | `cpu.pct_one_core = 74.4%` |
| CPU usage (whole machine) | **9.3 %** | `cpu.pct_machine = 9.3%` |
| Memory (resident) | 6.4 → 52.3 MiB | `mem.rss_mib` |
| Memory (peak resident) | **59.4 MiB** | `mem.peak_rss_mib = 59.4` |
| GPU backend / adapter | `gpu-wgpu-30` / real integrated Vulkan adapter | `gpu.backend`, `gpu.adapter` |
| GPU frames presented | **120 / 120** | `gpu.frames_presented = 120` |
| GPU wall presentation throughput | **185.9 fps** (presented frames / 0.645 s wall incl. window setup) | `gpu.present_fps_wall = 185.9` |
| GPU utilization % | **unavailable** (not fabricated) | `gpu.usage = unavailable: ...` |
| Integrated steps executed | 51 (plus 600 warm-up) | `steps.executed` |

The process is not CPU-bound during presentation: the winit loop waits between
redraws, hence ~74 % of one core even though the simulator itself is
single-threaded. Peak RSS (~59 MiB) is an order of magnitude above the headless
profile (~5 MiB) because the real wgpu device, surface, swap chain and
pipelines are allocated.

## 3. Repeatability and variance (honesty about noise)

Three identical Release runs and one Debug run on the same shared host, back
to back:

| Run | frame avg (ms) | frame p99 (ms) | fps avg | 1% low fps | physics (µs) | integrated (µs) | CPU % one core | peak RSS (MiB) | present fps (wall) |
|---|---|---|---|---|---|---|---|---|---|
| R0 (headline) | 2.58 | 29.08 | 387.9 | 34.4 | 2.871 | 73 | 74.4 | 59.4 | 185.9 |
| R1 | 2.59 | 39.98 | 386.1 | 25.0 | 2.432 | 69 | 80.4 | 59.5 | 247.5 |
| R2 | 2.47 | 33.74 | 405.6 | 29.6 | 2.526 | 65 | 77.5 | 59.5 | 251.3 |
| D0 (debug) | 6.12 | 64.19 | 163.4 | 15.6 | 2.820 | 396 | 69.9 | 67.6 | 96.4 |

Interpretation: the *displayed* frame time is dominated by compositor/window
scheduling and by concurrent activity on this shared development host, not by
simulation work. Average frame time ranged 2.47–2.59 ms in Release; the 1%
low ranged 29.08–39.98 ms — roughly an order of magnitude above the mean,
because with only 119 intervals the p99 is the 2nd-slowest frame and catches a
single scheduling spike. The physics step (~2.4–2.9 µs) and integrated update
(~65–73 µs per displayed frame) stayed far below both the 8 333 µs 120 Hz
budget and the 16 667 µs 60 Hz display budget. This is the honest reason the
headline FPS figures are not a stable "simulator frame rate"; they must be read
as measured throughput on this host, not an intrinsic capability.

## 4. Debug profile (for comparison)

D0, same workload:

| Metric | Debug (D0) | Release (R0) |
|---|---|---|
| Average frame time | 6 120.582 µs | 2 577.843 µs |
| 1% low frame time | 64 185.049 µs | 29 078.282 µs |
| Average displayed FPS | 163.4 | 387.9 |
| 1% low displayed FPS | 15.6 | 34.4 |
| Physics update time | 2.820 µs | 2.871 µs |
| Integrated update time | 395.702 µs | 73.082 µs |
| CPU (one core / machine) | 69.9 % / 8.7 % | 74.4 % / 9.3 % |
| Peak RSS | 67.6 MiB | 59.4 MiB |

The C++ physics is Release in both cases (build-script contract), so its numbers
are comparable. Displayed frame times are too noisy for a clean debug-vs-release
conclusion; the CPU-work lines are the meaningful comparison (unoptimised Rust
input/HUD orchestration is ~4–5× slower in Debug: 464.609 µs vs 104.760 µs per
displayed frame).

## 5. GPU usage — honest accounting

**Real, measured GPU work:** `gpu-wgpu-30` backend presented 120/120 frames in a
real window on a real integrated Vulkan adapter; wall throughput 185.9 fps in
the headline run (including window setup). That is direct evidence of GPU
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

- The **complete integrated simulator runs with the real GPU backend** in the
  wave-3 tree: 600 warm-up steps + 51 measured steps in the headline run, 120
  real frames presented, finite final physics state (`common::assert_finite`
  passes), and no renderer mutation of simulation state.
- The physics core costs ~2.4–2.9 µs/step, far below both the 8 333 µs 120 Hz
  budget and the 16 667 µs 60 Hz display budget.
- Integrated simulation update (real input poll + all subsystem steps) is
  ~65–73 µs per displayed frame in Release, i.e. not the frame-time limiter.
- Memory and CPU cost of the real GPU path is measurable (~59 MiB peak, ~74 %
  of one core in the headline run).

Do **not** prove:

- A stable displayed frame rate or an intrinsic worst case — the 1% low is
  dominated by compositor scheduling and shared-host noise (§3).
- GPU utilization percentage, GPU time per frame, or any vendor-specific GPU
  counter (§5).
- Handling qualities, model fidelity or certification (see `docs/LIMITATIONS.md`
  and `docs/data-sources/PERFORMANCE.md`).
- Long-duration stability or AP correctness: this is ~0.6 wall seconds for 120
  presented frames; the in-flight preset's experimental AP is not validated
  (`docs/development/EXPERIMENTAL_AP.md`).

## 7. Earlier **HEADLESS** numbers — kept separately (NOT GPU results)

The following are **headless CPU-iteration** results, taken in the same wave-3
session with the dedicated command
`cargo test --release -p a320-sim --test performance -- --nocapture --test-threads=1`.
They were measured with **no window, no vsync and no GPU work** — a "frame" was
one CPU loop (demonstrator controller + one `Simulator::step()` + one ASCII
HUD). The `[perf]` prefix distinguishes them from every `[gpu-perf]` number
above. Their "FPS" is CPU throughput and must never be compared directly with
the displayed FPS in §2–§4.

| Headless metric (Release, wave 3) | Value | Report line |
|---|---|---|
| Average frame time | 49.430 µs | `frame.avg_us = 49.430` |
| 1% low frame time | 80.601 µs | `frame.p99_us = 80.601` |
| Average "FPS" (CPU throughput) | 20 230.8 | `fps.avg = 20230.8` |
| 1% low "FPS" | 12 406.8 | `fps.1pct_low = 12406.8` |
| Physics update time | 3.045 µs | `physics.avg_us = 3.045` |
| Integrated sim step | 13.287 µs | `sim_step.avg_us = 13.287` |
| Integrated simulation update (controller + step) | 13.685 µs | `integrated.avg_us = 13.685` |
| ASCII HUD render | 35.745 µs | `hud.avg_us = 35.745` |
| CPU (one core / machine) | 100.4 % / 12.6 % | `cpu.pct_one_core`, `cpu.pct_machine` |
| Memory RSS / peak | 5.0 → 5.2 MiB / **5.2 MiB** | `mem.rss_mib`, `mem.peak_rss_mib` |
| GPU usage | unavailable — no GPU backend was linked | `gpu.usage` |
| Steps executed | 3 000 (600 warm-up + 2 400 measured) | `steps_executed` |

Debug headless (inside the D0 `--features gpu` run, same CPU-iteration method):
average frame time 270.120 µs, 1% low 634.374 µs, 3 702.1 / 1 576.4 "FPS",
integrated update 59.374 µs, peak RSS 67.6 MiB. The `[perf]` lines printed
inside a GPU-feature run share the process with the window test, so their RSS
reflects the wgpu allocations; use the dedicated headless run above for the
clean ~5 MiB headless footprint.

## 8. Superseded snapshots — for continuity only

- **2026-11-29, 20:31–20:32 UTC (wave 3 before the final commit):** Release
  headline 3 704.873 µs average frame time, 48 112.807 µs 1% low, 269.9 / 20.8
  FPS, 2.185 µs physics, 70.215 µs integrated update, 57.5 % / 7.2 % CPU,
  63.5 MiB peak RSS, 168.3 fps wall presentation.
- **2026-11-28 (Phase 4 HEAD `cef03b5`):** Release headline 11 449.046 µs
  average frame time, 181 539.736 µs 1% low, 87.3 / 5.5 FPS, 3.230 µs physics,
  324.274 µs integrated update, 12.1 % / 1.5 % CPU, 61.5 MiB peak RSS,
  26.9 fps wall presentation.

These are **not** the wave-3 final results and are superseded by §2–§4; they
are retained only so a reader comparing snapshots can see what changed.

## 9. Sources / reproduction

- Benchmark: `rust/app/tests/performance.rs` (all three tests; only the new
  Phase 5 test is `#[cfg(feature = "gpu")]`). This role changed no code for
  this snapshot.
- Results document: `docs/development/PERFORMANCE_PHASE5.md` (this file).
- Commands: see §1. All configurations pass with `--test-threads=1`: GPU
  **3 passed, 0 failed** (each of R0/R1/R2/D0); headless **3 passed, 0 failed**.
- Workload bridge mirrors `rust/app/src/gui.rs::LiveFrameSource`; the bounded
  window entry point is `rendering::app::run_window_test_with_source`.
- Headless methodology baseline: `docs/development/PERFORMANCE_PHASE4.md`.
- Timeline honesty: after these wave-3 measurements, other agents began wave-4
  edits to the live tree; the numbers here describe committed `db70901` only,
  not any later in-progress code.
