# Phase 5 / Wave 6 — final performance report: complete integrated simulator **with the `gpu` feature** (MEASURED)

Owner: **TEAM E / ROLE 2 (E2)**. Final wave-6 snapshot taken **2026-11-30, 11:12:05–11:13:02 UTC** on committed HEAD `87defd2` ("Phase 4 wave 6: procedural textures, shadow mapping, Gate L window click-through"). The working tree was clean for the whole measurement. Every number below was produced by actually running the command shown; nothing is estimated, projected or copied from a data sheet. All five runs passed **3 passed, 0 failed**.

Two result sets live in this file and **must not be mixed**:

- **§2–§6: Wave 6 final, GPU-feature profile.** Real wgpu/winit window, real GPU submission, displayed frames. All lines are prefixed `[gpu-perf]`.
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
**948×1036**; that is the actual size reported. The configured target is 60 fps,
but the bounded driver re-requests redraws each cycle and **did not pace to 60
fps on this host**: measured wall presentation throughput was 171–329 fps. All
frame times below are measured intervals, not the nominal target.

**Scope of the wave-6 visual work in these numbers:** wave 6 added a procedural
texture atlas, textured material upload and a directional shadow pass to the
wgpu backend. This benchmark calls `run_window_test_with_source` (no A2
`SceneParts`), so those new material/shadow passes are **not** exercised by the
frame times below. They are covered separately by rendering-crate device tests
(e.g. `real_device_records_shadow_and_material_passes_without_validation_errors`)
and by Gate L's bounded window. Do not read these numbers as a measurement of
shadow or textured-aircraft cost.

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

## 2. Wave 6 final — Release profile (headline, R0)

`cargo test --release --features gpu -p a320-sim --test performance -- --nocapture --test-threads=1`. Raw report lines are quoted verbatim.

| Metric | Measured value | Report line |
|---|---|---|
| Average frame time | **1 887.002 µs** (1.89 ms) | `frame.avg_us = 1887.002` |
| 1% low frame time | **47 125.095 µs** (47.13 ms) | `frame.p99_us = 47125.095` |
| Average displayed FPS | **529.9** | `fps.avg = 529.9` |
| 1% low displayed FPS | **21.2** | `fps.1pct_low = 21.2` |
| CPU work per displayed frame | 61.656 µs (p99 177.281 µs) | `work.avg_us` / `work.p99_us` |
| Physics update time (raw C++ step) | **4.135 µs** | `physics.avg_us = 4.135` |
| Integrated sim step (all steps/frame) | 3.675 µs (0.27 steps/frame) | `sim_step.avg_us` |
| Integrated sim step per sim step | 3.675 µs | `sim_step.per_step_us` |
| InputHub poll | 38.139 µs | `input.avg_us = 38.139` |
| **Integrated simulation update time** | **41.814 µs** (input + all steps, per displayed frame) | `integrated.avg_us = 41.814` |
| ASCII PFD text | 19.842 µs | `hud.avg_us = 19.842` |
| CPU usage (one core) | **84.2 %** | `cpu.pct_one_core = 84.2%` |
| CPU usage (whole machine) | **10.5 %** | `cpu.pct_machine = 10.5%` |
| Memory (resident) | 6.4 → 41.8 MiB | `mem.rss_mib` |
| Memory (peak resident) | **60.2 MiB** | `mem.peak_rss_mib = 60.2` |
| GPU backend / adapter | `gpu-wgpu-30` / real integrated Vulkan adapter | `gpu.backend`, `gpu.adapter` |
| GPU frames presented | **120 / 120** | `gpu.frames_presented = 120` |
| GPU wall presentation throughput | **297.0 fps** (presented frames / 0.404 s wall incl. window setup) | `gpu.present_fps_wall = 297.0` |
| GPU utilization % | **unavailable** (not fabricated) | `gpu.usage = unavailable: ...` |
| Integrated steps executed | 32 (plus 600 warm-up) | `steps.executed` |

The process is not CPU-bound during presentation: the winit loop waits between
redraws, hence ~84 % of one core even though the simulator itself is
single-threaded. Peak RSS (~60 MiB) is an order of magnitude above the headless
profile (~5 MiB) because the real wgpu device, surface, swap chain and
pipelines are allocated.

## 3. Repeatability and variance (honesty about noise)

Three identical Release runs and one Debug run on the same shared host, back
to back:

| Run | frame avg (ms) | frame p99 (ms) | fps avg | 1% low fps | physics (µs) | integrated (µs) | CPU % one core | peak RSS (MiB) | present fps (wall) |
|---|---|---|---|---|---|---|---|---|---|
| R0 (headline) | 1.89 | 47.13 | 529.9 | 21.2 | 4.135 | 42 | 84.2 | 60.2 | 297.0 |
| R1 | 2.55 | 38.78 | 392.3 | 25.8 | 2.964 | 59 | 86.4 | 59.5 | 241.0 |
| R2 | 1.68 | 19.77 | 594.3 | 50.6 | 2.078 | 52 | 87.8 | 56.2 | 329.3 |
| D0 (debug) | 3.79 | 28.22 | 264.1 | 35.4 | 2.106 | 239 | 86.8 | 68.1 | 170.8 |

Interpretation: the *displayed* frame time is dominated by compositor/window
scheduling and by concurrent activity on this shared development host, not by
simulation work. Average frame time ranged 1.68–2.55 ms in Release; the 1%
low ranged 19.77–47.13 ms — roughly an order of magnitude above the mean,
because with only 119 intervals the p99 is the 2nd-slowest frame and catches a
single scheduling spike. The physics step (~2.1–4.1 µs) and integrated update
(~42–59 µs per displayed frame) stayed far below both the 8 333 µs 120 Hz
budget and the 16 667 µs 60 Hz display budget. These FPS figures are measured
throughput on this host, not a stable "simulator frame rate" or an intrinsic
capability.

## 4. Debug profile (for comparison)

D0, same workload:

| Metric | Debug (D0) | Release (R0) |
|---|---|---|
| Average frame time | 3 786.463 µs | 1 887.002 µs |
| 1% low frame time | 28 215.470 µs | 47 125.095 µs |
| Average displayed FPS | 264.1 | 529.9 |
| 1% low displayed FPS | 35.4 | 21.2 |
| Physics update time | 2.106 µs | 4.135 µs |
| Integrated update time | 239.407 µs | 41.814 µs |
| CPU (one core / machine) | 86.8 % / 10.9 % | 84.2 % / 10.5 % |
| Peak RSS | 68.1 MiB | 60.2 MiB |

The C++ physics is Release in both cases (build-script contract), so its numbers
are comparable. Displayed frame times are too noisy for a clean debug-vs-release
conclusion; the CPU-work lines are the meaningful comparison (unoptimised Rust
input/HUD orchestration is ~4–5× slower in Debug: 282.702 µs vs 61.656 µs per
displayed frame).

## 5. GPU usage — honest accounting

**Real, measured GPU work:** `gpu-wgpu-30` backend presented 120/120 frames in a
real window on a real integrated Vulkan adapter; wall throughput 297.0 fps in
the headline run (including window setup). That is direct evidence of GPU
submission from the same bounded entry point used by Gate D
(`docs/development/artifacts/gate_d_gpu_window.txt`) and Gate L's 12-frame
click-through window (`gate_l_gui_sink.txt`).

**Not measured — utilization percent or per-frame GPU time.** The harness
attempts a real probe each run and prints the exact outcome:

```
intel_gpu_top -J -n 1 -s 100 -> Failed to initialize PMU! (Permission denied)
perf_event_paranoid=2
sysfs gpu_busy_percent=not exposed
```

Wave 6 added an **optional** `gpu-timer-query` Cargo feature in `rendering`
(implies `gpu`) exposing `WgpuRenderer::last_gpu_frame_ns()`. This benchmark
does **not** enable that feature and reports no timestamp-query duration, so no
per-frame GPU time is claimed here. Utilization percent is still unavailable:
report **unavailable**, not "0 %" and not an invented value. A later change can
enable the feature in a passing benchmark test and record that duration here.

## 6. What these numbers do and do not prove

Do prove:

- The **complete integrated simulator runs with the real GPU backend** in the
  wave-6 tree: 600 warm-up steps + 32 measured steps in the headline run, 120
  real frames presented, finite final physics state (`common::assert_finite`
  passes), and no renderer mutation of simulation state.
- The physics core costs ~2.1–4.1 µs/step, far below both the 8 333 µs 120 Hz
  budget and the 16 667 µs 60 Hz display budget.
- Integrated simulation update (real input poll + all subsystem steps) is
  ~42–59 µs per displayed frame in Release, i.e. not the frame-time limiter.
- Memory and CPU cost of the real GPU path is measurable (~60 MiB peak, ~84 %
  of one core in the headline run).

Do **not** prove:

- A stable displayed frame rate or an intrinsic worst case — the 1% low is
  dominated by compositor scheduling and shared-host noise (§3).
- GPU utilization percentage, GPU time per frame, or any vendor-specific GPU
  counter (§5).
- **The cost or visual correctness of wave 6's textured materials and shadow
  pass** — the benchmark does not install A2 `SceneParts` (§1).
- Handling qualities, model fidelity or certification (see `docs/LIMITATIONS.md`
  and `docs/data-sources/PERFORMANCE.md`).
- Long-duration stability or AP correctness: this is ~0.4 wall seconds for 120
  presented frames; the in-flight preset's experimental AP is not validated
  (`docs/development/EXPERIMENTAL_AP.md`).

## 7. Earlier **HEADLESS** numbers — kept separately (NOT GPU results)

The following are **headless CPU-iteration** results, taken in the same wave-6
session with the dedicated command
`cargo test --release -p a320-sim --test performance -- --nocapture --test-threads=1`.
They were measured with **no window, no vsync and no GPU work** — a "frame" was
one CPU loop (demonstrator controller + one `Simulator::step()` + one ASCII
HUD). The `[perf]` prefix distinguishes them from every `[gpu-perf]` number
above. Their "FPS" is CPU throughput and must never be compared directly with
the displayed FPS in §2–§4.

| Headless metric (Release, wave 6) | Value | Report line |
|---|---|---|
| Average frame time | 29.539 µs | `frame.avg_us = 29.539` |
| 1% low frame time | 48.996 µs | `frame.p99_us = 48.996` |
| Average "FPS" (CPU throughput) | 33 853.1 | `fps.avg = 33853.1` |
| 1% low "FPS" | 20 409.8 | `fps.1pct_low = 20409.8` |
| Physics update time | 1.935 µs | `physics.avg_us = 1.935` |
| Integrated sim step | 7.201 µs | `sim_step.avg_us = 7.201` |
| Integrated simulation update (controller + step) | 7.405 µs | `integrated.avg_us = 7.405` |
| ASCII HUD render | 22.134 µs | `hud.avg_us = 22.134` |
| CPU (one core / machine) | 98.2 % / 12.3 % | `cpu.pct_one_core`, `cpu.pct_machine` |
| Memory RSS / peak | 5.0 → 5.2 MiB / **5.2 MiB** | `mem.rss_mib`, `mem.peak_rss_mib` |
| GPU usage | unavailable — no GPU backend was linked | `gpu.usage` |
| Steps executed | 3 000 (600 warm-up + 2 400 measured) | `steps_executed` |

Debug headless (inside the D0 `--features gpu` run, same CPU-iteration method):
average frame time 175.627 µs, 1% low 254.545 µs, 5 693.9 / 3 928.6 "FPS",
integrated update 34.752 µs, peak RSS 68.1 MiB. The `[perf]` lines printed
inside a GPU-feature run share the process with the window test, so their RSS
reflects the wgpu allocations; use the dedicated headless run above for the
clean ~5 MiB headless footprint.

## 8. Superseded snapshots — for continuity only

- **2026-11-30 (wave 5, HEAD `fb8e965`):** 2 014.581 µs average frame time,
  37 469.458 µs 1% low, 496.4 / 26.7 FPS, 2.883 µs physics, 53.943 µs
  integrated, 85.6 % / 10.7 % CPU, 56.2 MiB peak RSS, 321.2 fps wall.
- **2026-11-30 (wave 3, HEAD `db70901`):** 2 577.843 µs average, 29 078.282 µs
  1% low, 387.9 / 34.4 FPS, 2.871 µs physics, 73.082 µs integrated,
  74.4 % / 9.3 % CPU, 59.4 MiB peak RSS, 185.9 fps wall.
- **2026-11-29 (pre-commit wave 3):** 3 704.873 µs average, 48 112.807 µs 1%
  low, 269.9 / 20.8 FPS, 2.185 µs physics, 70.215 µs integrated, 63.5 MiB
  peak RSS, 168.3 fps wall.
- **2026-11-28 (Phase 4 HEAD `cef03b5`):** 11 449.046 µs average,
  181 539.736 µs 1% low, 87.3 / 5.5 FPS, 3.230 µs physics, 324.274 µs
  integrated, 61.5 MiB peak RSS, 26.9 fps wall.

Wave 4 (`e249629`/`649f38a`) was not re-measured by this role. These snapshots
are **not** the wave-6 final results and are superseded by §2–§4.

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
- Scope honesty: numbers describe committed `87defd2` only. Any later
  in-progress edits by other agents are not represented here.
