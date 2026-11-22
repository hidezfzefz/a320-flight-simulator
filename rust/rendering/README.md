# `rendering` — Graphics & Rendering (Agent 15)

Owner: AGENT 15. Contract: `docs/architecture/INTERFACES.md`. All state passed
in is read-only; rendering never mutates `AircraftState` (INTERFACES.md §6).

## What this crate is (fidelity statement)

This crate is a **real, deterministic 2D text renderer plus the interfaces a
future 3D backend will implement**. It is **not** a 3D renderer.

| Delivered | Not delivered (out of scope for now) |
|---|---|
| `Renderer` trait: `present` / `resize` / `camera` | 3D A320 mesh, liveries, animations |
| `FrameData` read-only snapshot (camera mode, state copy, `&str` HUD text, debug flag) | Terrain / airport scenery, sky, weather visuals |
| `SoftwareRenderer`: framed ASCII HUD/cockpit panel into a `String`, optionally to stdout | Perspective projection, z-buffering, lighting, shadows |
| `CameraRig`: Cockpit / External / Chase / Free with quaternion body-axis offsets and smoothing | Textures, PBR materials, post-processing |
| `GpuRenderer` stub returning `SimError::NotImplemented` + documented integration plan | A working wgpu/winit window |

The HUD values (altitude from `physics.position_ned`, heading from
`nav.heading_true_deg`, IAS/VSI/attitude from the physics snapshot) and the
verbatim instrument `&str` are genuine frame data — not fabricated numbers.
Text layout is schematic and intentionally compact for terminal/CLI use.

Accepting instruments as a preformatted `&str` keeps this crate independent of
the `instruments` crate (no shared type coupling or build churn).

## Default build stays dependency-free

`Cargo.toml` depends only on `sim-types` (std-only). Bevy is not in the local
crate cache, so it is deliberately absent. `wgpu` 30 / `winit` 0.30 are cached
but are **not** linked by default. The `gpu` Cargo feature is declared as a
reserved no-op so `cargo build --workspace` always succeeds. The GPU stub is
compiled unconditionally (so its contract is testable with plain
`cargo test -p rendering`) and honestly reports `NotImplemented`.

Determinism: no wall-clock reads, no RNG, no global mutable state, no
`unsafe`. ASCII output is a pure function of `FrameData` + renderer settings.

## Public API

- `module_name() -> &'static str`
- `Renderer` — backend trait (`present`, `resize`, `camera`)
- `FrameData<'a>` — read-only per-frame snapshot
- `CameraMode`, `Camera`, `CameraRig` — camera model
- `rotate_body_to_ned`, `yaw_quat`, `heading_deg_from_quat` — quaternion helpers
  (conventions: NED world, body `x` fwd / `z` down, quaternion `[w,x,y,z]`)
- `SoftwareRenderer` — `new()`, `with_stdout(bool)`, `render_to_string()`,
  `buffer()`, `backend_name()`
- `GpuRenderer` — stub (`backend_name() == "gpu-wgpu-stub"`)

### Chase camera math

Offsets are stored in body axes (metres), rotated by the aircraft attitude
quaternion into NED, then added to `physics.position_ned`. A heading change
therefore sweeps the chase eye around the aircraft. `CameraRig::tick` applies
exponential smoothing (`position_alpha`) across calls for interpolation-friendly
motion; `CameraRig::camera` returns the unsmoothed target.

## Path to a future 3D backend

The extension point is **`rust/rendering/src/gpu_backend.rs`** — see its module
doc comment for the step-by-step wgpu/winit plan:

1. Add `wgpu = "30"`, `winit = "0.30"` (and `gltf`/`image`) as optional deps
   behind the `gpu` feature; leave the default build std-only.
2. `winit` event loop owns the window; map resize/input to `Renderer::resize`
   and the input queue (never mutate `AircraftState` here).
3. Create `wgpu::Instance` → adapter → device/queue → surface; hold them in
   `GpuRenderer`.
4. Convert NED `Camera::eye_ned` to view space, use `fov_deg` for the
   perspective projection.
5. Mesh + HUD/text pipelines; consume `FrameData::hud` for the overlay.
6. Load glTF A320 and scenery from `assets/` with documented provenance.
7. Replace the stub `present` with real command encoding + submit, driven by
   `FrameData::state.t` for deterministic animation.

## Tests

`cargo test -p rendering` covers: HUD altitude/heading from `FrameData`,
all four camera-mode switches, chase eye rotation with heading, deterministic
software output, debug overlay, trait methods, quaternion helpers, and the GPU
stub returning `NotImplemented`. All use only `std` + `sim-types`.
