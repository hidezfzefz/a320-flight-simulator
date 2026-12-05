# Wave 8 — measured night-lighting / shadow scene profile (2026-12-05)

Owner: wave-8 integration. Snapshot taken **2026-12-05** on the wave-8 working
tree (parent commit `fd308bb`, wave 7). Every number below was printed by the
command shown; nothing is estimated or projected. The run passed **3 passed /
0 failed / 0 ignored**.

## 1. Command

```bash
cargo test --release --features gpu -p a320-sim --test performance \
  -- --nocapture --test-threads=1
```

Host reported by the benchmark: Intel Core i5-10210U, 8 logical cores, 23.28 GiB
RAM, Linux 7.2.3. GPU adapter: Intel UHD Graphics (CML GT2), Vulkan,
`gpu-wgpu-30`, 320x240 window. The `gpu-timer-query` feature was **not**
compiled in, so no GPU duration is claimed.

## 2. What the test does

`integrated_gpu_simulation_full_profile` installs the real wave-7
`SceneParts` (procedural texture atlas, emissive aerodrome lights, directional
shadow hook) in a real wgpu/winit window. A `BenchFrameSource` mirrors the
production GUI: real `InputHub` polling -> cockpit actions -> fixed-step
`Simulator::step()` -> instruments/ASCII PFD -> owned snapshot -> present. The
clock is forced to solar midnight on the **owned snapshot only** for the first
60 presented frames and to 19:30 local solar time for the remaining 60.

## 3. Headline numbers (verbatim from the run)

| Measurement | Value |
|---|---|
| Presented frames | `120 / 120` |
| Night / dusk frames | `60 / 60` |
| Scene draw calls | exterior 33, cockpit 25 |
| Scene triangles | exterior 20,882 |
| Scene lights / emissive draws | 9 / 9 |
| Atlas-textured draws | 14 |
| Shadow casters | 21 |
| Night scene (midnight) | daylight 0.000, sun 0.000, light gain 1.000 |
| Dusk scene (19:30) | daylight 0.120, sun 0.308, light gain 0.887 |
| Shadow passes, midnight | **0** (sun below horizon) |
| Shadow passes, dusk | **60** (one per dusk frame) |
| Frame interval avg / p99 | **3162.5 µs / 22439.1 µs** |
| Mean FPS / 1% low | 316.2 / 44.6 |
| CPU work avg / p99 | **2966.0 µs / 7665.7 µs** |
| Input avg / sim-step avg | 39.0 µs / 4.2 µs |
| Integrated input+steps avg | 43.2 µs |
| ASCII PFD avg | 24.4 µs |
| Physics guard rail (`a320_step`) | 1.074 µs/step over 10,000 steps |
| CPU % of one core / machine | 88.9% / 11.1% |
| RSS start / end / peak | 9.2 / 44.7 / 62.9 MiB |
| Presented frames per wall second | 260.3 (includes window/device setup) |
| Simulator steps executed | 20 (after 600 warmup steps) |
| GPU time | `unavailable`: `gpu-timer-query` not compiled in |
| GPU utilization % | `unavailable`: PMU permission denied; no figure invented |

## 4. What this does and does not prove

**Proves, on this host and build:**

- The real wave-7 scene installs and presents 120 real wgpu frames with all
  three paths active: atlas textures, emissive aerodrome lights and the shadow
  hook.
- The time-of-day gate is real: midnight submits **zero** sun shadow passes and
  dusk submits exactly **one per frame** (`60`), matching the lighting state.
- CPU frame work is measured separately from display pacing (`work.avg`) and
  from raw physics (`1.074 µs/step`).
- The benchmark now drives frames continuously; the earlier wave-8 draft
  stopped after two redraws and failed its deadline. That harness bug was fixed
  by scheduling redraws in `about_to_wait`.

**Does not prove:**

- Photometric correctness of the night lighting or any comparison with real
  aerodrome lighting.
- GPU duration or utilization: timestamps were never enabled and the PMU is
  unreadable, so both are reported `unavailable`, never zero.
- Long-flight behaviour: at ~316 fps the fixed-step policy executed only 20
  steps (≈0.17 s of simulated time) across the 120 displayed frames. This is a
  rendering/scene profile, not a flight-duration or stability test.
- Transferability: one 320x240 window, one KSFO scene, one integrated GPU, one
  run. The p99 frame interval (22.4 ms) shows real jank is still possible even
  though the mean is 3.2 ms; no smoothness target is claimed.
