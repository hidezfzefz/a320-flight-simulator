# `rendering/src/backend` — wgpu + winit rendering core

**Owner:** TEAM A / ROLE 1. **Do not edit outside owned paths.**

## What is actually implemented

This module is a real wgpu 30 + winit 0.30 interactive backend, compiled when
the `rendering` crate's `gpu` feature is enabled. On `resumed` the winit
`ApplicationHandler` creates an OS window, requests a hardware adapter and
device/queue, creates a `Surface`, configures the swap chain, and builds:

* a 4x MSAA colour attachment resolved into the swap-chain texture;
* a `Depth24Plus` depth-stencil attachment (same sample count);
* a 112-byte camera uniform buffer (view-projection, camera position, scene
  origin, time/aspect/fov/debug flags);
* a WGSL depth-tested pipeline (`shader.wgsl`) drawing a ground quad, an
  aircraft marker and a fin;
* a `SceneHook` trait so role 2 can record additional draw calls into the same
  render pass with the same camera uniform;
* camera-mode-aware scene routing: A2's CPU-side `SceneParts` are converted into
  a `ModeSceneHook` when the device becomes available. Cockpit mode draws the
  interior shell only; external/chase/free draw the A320 exterior plus scenery.
  A hook that covers the current mode suppresses the schematic preview so it
  cannot occlude A2 geometry (`SceneHook::covers_mode`).
* optional render-pass GPU timestamps behind the `gpu-timer-query` Cargo feature
  (implies `gpu`). `WgpuRenderer::last_gpu_frame_ns()` returns the most recent
  completed pass duration; the default and plain `gpu` builds are unchanged.

Redraws are paced by wall-clock time via `ControlFlow::WaitUntil` and a target
FPS (default 60), never by the physics timestep. `WindowEvent::Resized`
reconfigures the surface and recreates depth/MSAA targets. Keys 1-4 switch
camera modes, `D` toggles the debug flag, `Esc` closes the window.

## Wiring A2 scenes (integration point for the principal)

A2 builds CPU-side scenes, e.g. `Scene::from_cockpit(&state)` and
`SceneBuilder::new().build(&state)`. Pass them without any wgpu handles:

```rust,ignore
let parts = rendering::app::SceneParts::new()
    .with_cockpit(rendering::scene::Scene::from_cockpit(&state))
    .with_exterior(rendering::scene::SceneBuilder::new().build(&state)?);

rendering::run_gui_with_parts(config, Box::new(live_frame_source), Some(parts))?;
// or, for a bounded window proof:
rendering::app::run_window_test_with_parts(config, Box::new(source), Some(parts))?;
```

The backend creates the pipelines inside `resumed`, using its own camera bind
group layout, so the scene shares the renderer's exact view-projection (the
cockpit eye looks along body-forward). `ModeSceneHook` also accepts pre-built
`Arc<dyn SceneHook>` layers through the existing `run_gui_with` API.

## What is deliberately NOT implemented here

* No A320 mesh, scenery, runway, buildings, terrain, lighting, shadows or
  textures of our own. Those belong to role 2 (`src/scene/**`, `src/mesh/**`)
  and are consumed through `SceneParts` / `SceneHook`. A2's baked vertex colours
  are drawn as-is; there is no texture sampling, PBR, HDR, transparency sorting
  or shadow map.
* No HUD text rendering. `FrameData::hud` is accepted and exposed to hooks but
  the clear scene does not draw it. Cockpit displays come from TEAM B.
* No user input mapping to `CockpitControls`. Keyboard here only changes the
  view. Real input mapping belongs to TEAM C (`input-audio`).
* No window is opened during `cargo test`; the headless self-tests construct
  only CPU-side data structures (`uniforms`, `geometry`, camera matrices).

## Fidelity of the preview scene

The built-in geometry is a schematic placeholder: a flat green ground quad
 centred on the aircraft, a yellow triangular marker and a red fin. Its only
 purpose is to prove the GPU pipeline, depth test, MSAA resolve, uniform upload
 and resize path work. It is **not** an aircraft or scenery representation.

## Compatibility

The dependency-free `gpu_backend::GpuRenderer` stub remains for the default
build and its existing contract test. The real renderer is
`backend::WgpuRenderer` (also aliased `backend::GpuRenderer` under the `gpu`
feature). The integration entry point is `app::run_gui` / `app::run_gui_with`.

## Tests

* `cargo test --workspace` — default build, no GPU dependencies.
* `cargo test -p rendering --features gpu --lib` — headless mode-routing tests.
* `cargo test -p rendering --features gpu-timer-query --lib` — includes a real
  adapter/device timestamp-query readback test (skips only if the adapter lacks
  `TIMESTAMP_QUERY`).
* `cargo test -p a320-sim --features gpu --test gates_d_renderer` — active
  bounded window proof; `cargo test -p rendering --features gpu --lib -- --ignored`
  proves the A2 cockpit scene part on a real window (needs a display).

## Dependencies (pinned, optional)

| crate | version | purpose |
| --- | --- | --- |
| `wgpu` | `=30.0.2` | GPU device, surface, swap chain, pipelines |
| `winit` | `=0.30.13` | window and event loop |
| `pollster` | `=0.4.0` | native async adapter/device setup |

`wgpu` is declared with `default-features = false` and only the native
`std`, `parking_lot`, `wgsl`, `vulkan`, `gles`, `dx12`, `metal` features, to
avoid pulling a second `wasm-bindgen` major that would conflict with the
`winit 0.30 / js-sys` pin in the workspace lockfile.
