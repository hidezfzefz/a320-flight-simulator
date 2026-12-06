# GPU timing — wave 9 verification

**Question:** does the optional `gpu-timer-query` feature actually produce
measured GPU pass durations on this host, or only report "unavailable"?

**Answer: yes.** With `rendering/gpu-timer-query` enabled, the wave-7 GPU scene
test reports completed render-pass timestamp readbacks out of 120 presented
frames. These are real `TIMESTAMP_QUERY` values from the Vulkan adapter, not
wall-clock estimates.

## Change

**No frozen file was modified.** `rust/app/Cargo.toml` is pinned by
`tools/frozen.sha256`, so the app-level feature was deliberately NOT added.
Instead the existing rendering-crate feature is enabled from the command line
with Cargo's dependency-feature syntax:

```sh
cargo test --release --features "gpu,rendering/gpu-timer-query" \
  -p a320-sim --test performance -- --nocapture --test-threads=1
```

`rust/rendering/Cargo.toml` already declared
`gpu-timer-query = ["gpu"]`; the app's own `gpu` feature supplies `winit`.
`rust/app/tests/performance.rs` needed no changes and no test was weakened.
`scripts/acceptance_phase4.sh` Gate N uses exactly this command.

## Commands run

```sh
cargo check -p a320-sim --features "gpu,rendering/gpu-timer-query"
cargo test --release --features "gpu,rendering/gpu-timer-query" \
  -p a320-sim --test performance integrated_gpu_simulation_full_profile \
  -- --exact --nocapture --test-threads=1
```

Both succeeded. Gate N runs the `integrated_gpu_simulation_full_profile` test
by exact name with this feature set and records **1 passed / 0 failed / 0
ignored**; the other performance tests are unaffected and were not part of the
Gate N run.

## Host and adapter

- Host CPU: `Intel(R) Core(TM) i5-10210U CPU @ 1.60GHz`, 8 logical cores,
  23.28 GiB RAM, kernel `Linux version 7.2.3-gentoo-dist-bin`.
- Display: `DISPLAY=:0` (X11; `WAYLAND_DISPLAY=wayland-1` was also set).
- GPU backend: `gpu-wgpu-30`; adapter:
  `32902 / 39745 (IntegratedGpu, backend Vulkan)` — the Intel UHD Vulkan
  adapter. The adapter/device expose `wgpu::Features::TIMESTAMP_QUERY`.
- Scene window: 320x240, real wgpu/winit window, real wave-7 KSFO
  night-lighting and shadow scene; 60 frames at solar midnight, 60 at 19:30
  local solar time.

## Verbatim result lines (final integration run, Gate N)

```text
[wave7-perf] gpu.timer_available        = true
[wave7-perf] gpu.time.status            = available: 117 / 120 frames had a completed render-pass timestamp (night 57, dusk 60); values are the main COLOUR pass only, the shadow depth pass is not timed
[wave7-perf] gpu.time.avg_us            = 20.428  (render-pass timestamp, main colour pass only)
[wave7-perf] gpu.time.p99_us            = 67.332  (n=117, nearest rank)
[wave7-perf] gpu.time.night.avg_us       = 17.477  (n=57)
[wave7-perf] gpu.time.dusk.avg_us        = 23.231  (n=60)
[wave7-perf] gpu.usage                   = unavailable as a percentage: intel_gpu_top -J -n 1 -s 100 -> Failed to initialize PMU! (Permission denied); perf_event_paranoid=2; sysfs gpu_busy_percent=not exposed. 120 real frames were submitted/presented by the wgpu backend; optional GPU timestamps (if enabled) measure pass duration, not utilization. No utilization figure is invented
[wave7-perf] caveat                      = timestamp readback is asynchronous and may lag 1-4 frames; no per-frame GPU counter other than the main pass is available
```

Matching `[gpu-perf]` lines:

```text
[gpu-perf] gpu.backend         = gpu-wgpu-30
[gpu-perf] gpu.adapter         = 32902 / 39745 (IntegratedGpu, backend Vulkan)
[gpu-perf] gpu.frames_presented= 120
[gpu-perf] gpu.time            = available: 117 / 120 frames had a completed render-pass timestamp (night 57, dusk 60); values are the main COLOUR pass only, the shadow depth pass is not timed
[gpu-perf] gpu.usage           = unavailable as a percentage: intel_gpu_top -J -n 1 -s 100 -> Failed to initialize PMU! (Permission denied); perf_event_paranoid=2; sysfs gpu_busy_percent=not exposed. 120 real frames were submitted/presented by the wgpu backend; optional GPU timestamps (if enabled) measure pass duration, not utilization. No utilization figure is invented
```

## Run-to-run variance (do not generalise one figure)

Four runs of the same command on the same host produced:

| run | samples | avg µs | p99 µs | night avg µs | dusk avg µs |
|---|---|---|---|---|---|
| 1 | 118 / 120 | 21.650 | 54.776 | 23.669 | 19.699 |
| 2 | 119 / 120 | 16.645 | 41.924 | 16.098 | 17.183 |
| 3 (direct Gate N) | 117 / 120 | 20.428 | 67.332 | 17.477 | 23.231 |
| 4 (clean-room, commit 207a386) | 119 / 120 | 32.524 | 101.501 | 35.355 | 29.741 |

The spread (16.6–32.5 µs average, 41.9–101.5 µs p99) is real short-run
variance on a shared integrated GPU, not a code change. All figures are
stated; none is a performance target.

## Interpretation

- `gpu.timer_available = true`: the feature compiled in, the adapter and
  device both expose `TIMESTAMP_QUERY`, and a `GpuTimer` was created.
- Across four runs the main-colour-pass mean ranged **16.6–32.5 µs** and p99
  **41.9–101.5 µs**; the direct Gate N run measured 20.428 µs / 67.332 µs and
  the clean-room run measured 32.524 µs / 101.501 µs.
- Per-phase averages also moved with the run: night 16.1–35.4 µs, dusk
  17.2–29.7 µs. The scene content was identical; only the host's shared GPU
  load differed.
- Missing readbacks varied (1–3 midnight frames). Every run reports its own
  `n` and never fills a missing sample.

## Caveats

- These timestamps cover the **main colour pass only**. The separate
  sun-shadow **depth pass is not timed**, so the numbers are not a full-frame
  GPU cost.
- Readback is **asynchronous and may lag 1-4 frames**; the missing night
  sample is evidence of that lag, not of a failed frame.
- Measured on **one scene, one host, one adapter** (Intel UHD via Vulkan) at
  320x240. Other adapters, resolutions or scene content will differ; this is
  a capability/behaviour verification, not a portable benchmark.
- Timestamp duration is **not utilization**. `gpu.usage` remains unavailable
  (`perf_event_paranoid=2`, PMU permission denied, no sysfs
  `gpu_busy_percent`), and no utilization percentage is claimed here.
- Without the feature the same test correctly reports GPU time unavailable;
  that reporting path was not altered.
