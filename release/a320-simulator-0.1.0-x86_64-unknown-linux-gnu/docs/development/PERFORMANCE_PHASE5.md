# Phase 5 / Wave 3 — final performance report: complete integrated simulator **with the `gpu` feature** (MEASURED)

Owner: **TEAM E / ROLE 2 (E2)**. Final wave-3 snapshot taken **2026-11-29, 20:31:53–20:32:28 UTC**. Every number below was produced by actually running the command shown; nothing is estimated, projected or copied from a data sheet. All five runs passed **3 passed, 0 failed**.

Code identity of the measured tree: HEAD `4c53a92` plus the wave-3 working-tree changes, diff SHA-256 `d0b13c12b25d240dc8ac916b303bd7dafe71c4bfd0de632f484331ef5318ad14` (stable for ~2 minutes before the run, so the source stopped changing underneath the benchmark). Only the two files owned by this role were changed by this role.

Two result sets live in this file and **must not be mixed**:

- **§2–§6: Wave 3 final, GPU-feature profile.** Real wgpu/winit window, real GPU submission, displayed frames. All lines are prefixed `[gpu-perf]`.
- **§7: Headless profile.** CPU iterations with an ASCII HUD and no GPU work, prefixed `[perf]`. Its "FPS" is CPU throughput, **not** displayed FPS.

Host identity (CPU model, kernel, RAM) is printed by the benchmark itself and was already recorded in `PERFORMANCE_PHASE4.md §1`; it is not repeated here.

## 1. What was measured, and how

Benchmark source: `rust/app/tests/performance.rs`, test
`integrated_gpu_simulation_full_profile` (`#[cfg(feature = "gpu")]`). The two
Phase 4 tests in the same file are unchanged; they remain the headless guard
rail and headless full profile.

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
168–280 fps. All frame-time numbers below are the measured intervals, not the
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

`cargo test --release --features gpu -p a320-sim --test performance -- --exact integrated_gpu_simulation_full_profile --nocapture`. Raw report lines are quoted verbatim.

| Metric | Measured value | Report line |
|---|---|---|
| Average frame time | **3 704.873 µs** (3.70 ms) | `frame.avg_us = 3704.873` |
| 1% low frame time | **48 112.807 µs** (48.11 ms) | `frame.p99_us = 48112.807` |
| Average displayed FPS | **269.9** | `fps.avg = 269.9` |
| 1% low displayed FPS | **20.8** | `fps.1pct_low = 20.8` |
| CPU work per displayed frame | 98.066 µs (p99 206.703 µs) | `work.avg_us` / `work.p99_us` |
| Physics update time (raw C++ step) | **2.185 µs** | `physics.avg_us = 2.185` |
| Integrated sim step (all steps/frame) | 12.055 µs (0.53 steps/frame) | `sim_step.avg_us` |
| Integrated sim step per sim step | 12.055 µs | `sim_step.per_step_us` |
| InputHub poll | 58.160 µs | `input.avg_us = 58.160` |
| **Integrated simulation update time** | **70.215 µs** (input + all steps, per displayed frame) | `integrated.avg_us = 70.215` |
| ASCII PFD text | 27.851 µs | `hud.avg_us = 27.851` |
| CPU usage (one core) | **57.5 %** | `cpu.pct_one_core = 57.5%` |
| CPU usage (whole machine) | **7.2 %** | `cpu.pct_machine = 7.2%` |
| Memory (resident) | 6.2 → 42.0 MiB | `mem.rss_mib` |
| Memory (peak resident) | **63.5 MiB** | `mem.peak_rss_mib = 63.5` |
| GPU backend / adapter | `gpu-wgpu-30` / real integrated Vulkan adapter | `gpu.backend`, `gpu.adapter` |
| GPU frames presented | **120 / 120** | `gpu.frames_presented = 120` |
| GPU wall presentation throughput | **168.3 fps** (presented frames / 0.713 s wall incl. window setup) | `gpu.present_fps_wall = 168.3` |
| GPU utilization % | **unavailable** (not fabricated) | `gpu.usage = unavailable: ...` |
| Integrated steps executed | 63 (plus 600 warm-up) | `steps.executed` |

The process is not CPU-bound during presentation: the winit loop waits between
redraws, hence ~57 % of one core even though the simulator itself is
single-threaded. Peak RSS (~60 MiB) is an order of magnitude above the headless
profile (~5 MiB) because the real wgpu device, surface, swap chain and
pipelines are allocated.

## 3. Repeatability and variance (honesty about noise)

Three identical Release runs and one Debug run on the same shared host, back
to back:

| Run | frame avg (ms) | frame p99 (ms) | fps avg | 1% low fps | physics (µs) | integrated (µs) | CPU % one core | peak RSS (MiB) | present fps (wall) |
|---|---|---|---|---|---|---|---|---|---|
| R0 (headline) | 3.70 | 48.11 | 269.9 | 20.8 | 2.185 | 70 | 57.5 | 63.5 | 168.3 |
| R1 | 2.59 | 32.01 | 385.8 | 31.2 | 2.365 | 67 | 65.3 | 59.8 | 280.0 |
| R2 | 2.63 | 30.86 | 380.0 | 32.4 | 1.547 | 65 | 73.4 | 60.1 | 259.1 |
| D0 (debug) | 6.05 | 34.11 | 165.3 | 29.3 | 1.895 | 308 | 70.5 | 67.6 | 124.4 |

Interpretation: the *displayed* frame time is dominated by compositor/window
scheduling and by concurrent activity on this shared development host, not by
simulation work. Average frame time ranged 2.59–3.70 ms in Release; the 1%
low ranged 30.86–48.11 ms — roughly an order of magnitude above the mean,
because with only 119 intervals the p99 is the 2nd-slowest frame and catches a
single scheduling spike. The physics step (~1.5–2.4 µs) and integrated update
(~65–70 µs per displayed frame) stayed far below both the 8 333 µs 120 Hz
budget and the 16 667 µs 60 Hz display budget. This is the honest reason the
headline FPS figures are not a stable "simulator frame rate"; they must be read
as measured throughput on this host, not an intrinsic capability.

## 4. Debug profile (for comparison)

D0, same workload:

| Metric | Debug (D0) | Release (R0) |
|---|---|---|
| Average frame time | 6 048.430 µs | 3 704.873 µs |
| 1% low frame time | 34 110.710 µs | 48 112.807 µs |
| Average displayed FPS | 165.3 | 269.9 |
| 1% low displayed FPS | 29.3 | 20.8 |
| Physics update time | 1.895 µs | 2.185 µs |
| Integrated update time | 307.592 µs | 70.215 µs |
| CPU (one core / machine) | 70.5 % / 8.8 % | 57.5 % / 7.2 % |
| Peak RSS | 67.6 MiB | 63.5 MiB |

The C++ physics is Release in both cases (build-script contract), so its numbers
are comparable. Displayed frame times are too noisy for a clean debug-vs-release
conclusion; the CPU-work lines are the meaningful comparison (unoptimised Rust
input/HUD orchestration is ~4× slower in Debug: 350.967 µs vs 98.066 µs per
displayed frame).

## 5. GPU usage — honest accounting

**Real, measured GPU work:** `gpu-wgpu-30` backend presented 120/120 frames in a
real window on a real integrated Vulkan adapter; wall throughput 168.3 fps in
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
  wave-3 tree: 600 warm-up steps + 63 measured steps in the headline run, 120
  real frames presented, finite final physics state (`common::assert_finite`
  passes), and no renderer mutation of simulation state.
- The physics core costs ~1.5–2.4 µs/step, far below both the 8 333 µs 120 Hz
  budget and the 16 667 µs 60 Hz display budget.
- Integrated simulation update (real input poll + all subsystem steps) is
  ~65–70 µs per displayed frame in Release, i.e. not the frame-time limiter.
- Memory and CPU cost of the real GPU path is measurable (~60 MiB peak, ~57 %
  of one core in the headline run).

Do **not** prove:

- A stable displayed frame rate or an intrinsic worst case — the 1% low is
  dominated by compositor scheduling and shared-host noise (§3).
- GPU utilization percentage, GPU time per frame, or any vendor-specific GPU
  counter (§5).
- Handling qualities, model fidelity or certification (see `docs/LIMITATIONS.md`
  and `docs/data-sources/PERFORMANCE.md`).
- Long-duration stability or AP correctness: this is ~0.7 wall seconds for 120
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
| Average frame time | 41.908 µs | `frame.avg_us = 41.908` |
| 1% low frame time | 92.662 µs | `frame.p99_us = 92.662` |
| Average "FPS" (CPU throughput) | 23 861.9 | `fps.avg = 23861.9` |
| 1% low "FPS" | 10 791.9 | `fps.1pct_low = 10791.9` |
| Physics update time | 2.735 µs | `physics.avg_us = 2.735` |
| Integrated sim step | 12.028 µs | `sim_step.avg_us = 12.028` |
| Integrated simulation update (controller + step) | 12.415 µs | `integrated.avg_us = 12.415` |
| ASCII HUD render | 29.493 µs | `hud.avg_us = 29.493` |
| CPU (one core / machine) | 98.8 % / 12.3 % | `cpu.pct_one_core`, `cpu.pct_machine` |
| Memory RSS / peak | 5.0 → 5.1 MiB / **5.1 MiB** | `mem.rss_mib`, `mem.peak_rss_mib` |
| GPU usage | unavailable — no GPU backend was linked | `gpu.usage` |
| Steps executed | 3 000 (600 warm-up + 2 400 measured) | `steps_executed` |

Debug headless (inside the `--features gpu` Debug run, same CPU-iteration
method): average frame time 166.627 µs, 1% low 350.904 µs, 6 001.4 / 2 849.8
"FPS", integrated update 36.576 µs, peak RSS 67.6 MiB. The `[perf]` lines
printed inside a GPU-feature run share the process with the window test, so
their RSS reflects the wgpu allocations; use the dedicated headless run above
for the clean ~5 MiB headless footprint.

## 8. Previous snapshot (2026-11-28), superseded — for continuity only

The earlier Phase 5 snapshot was measured at the committed Phase 4 HEAD
(`cef03b5`) because the live tree then contained unrelated, non-compiling
edits. Its Release headline was: 11 449.046 µs average frame time,
181 539.736 µs 1% low, 87.3 / 5.5 FPS, 3.230 µs physics, 324.274 µs integrated
update, 12.1 % / 1.5 % CPU, 61.5 MiB peak RSS, 26.9 fps wall presentation.
Those numbers are **not** wave-3 results and are superseded by §2–§4; they are
retained only so a reader comparing documents can see what changed.

## 9. Sources / reproduction

- Benchmark: `rust/app/tests/performance.rs` (all three tests; only the new
  Phase 5 test is `#[cfg(feature = "gpu")]`). This role changed only this file
  and this document.
- Results document: `docs/development/PERFORMANCE_PHASE5.md` (this file).
- Commands: see §1. All configurations pass with `--test-threads=1`: GPU
  **3 passed, 0 failed** (each of R0/R1/R2/D0); headless **3 passed, 0 failed**.
- Workload bridge mirrors `rust/app/src/gui.rs::LiveFrameSource`; the bounded
  window entry point is `rendering::app::run_window_test_with_source`.
- Headless methodology baseline: `docs/development/PERFORMANCE_PHASE4.md`.
