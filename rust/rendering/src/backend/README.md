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
* B1 cockpit screen textures (`cockpit_textures.rs`, `cockpit_screen.wgsl`):
  PFD/ND/ECAM are rasterised from each cockpit frame's read-only state, padded
  to wgpu's 256-byte row alignment with `RgbaTexture::padded_rgba`, uploaded as
  `Rgba8UnormSrgb`, and sampled by an unlit textured pipeline on A2's named
  screen quads. Exterior modes skip the per-frame rasterisation.
* A2 material consumption (`scene_textures.rs`, `scene_hook.rs`): the shared
  procedural atlas is uploaded once as `Rgba8UnormSrgb` and sampled from mesh
  UVs already remapped by A2; `Material` colours, emissive/unlit flags and
  `casts_shadow` / `receives_shadow` are baked into a shaded vertex buffer.
* Directional sun shadows (`shadow.rs`): one depth-only pass from A2's
  `Lighting` / `ShadowMapDescriptor` (resolution, orthographic volume, bias),
  followed by comparison-sampler shadow lookup in the main pass. The shadow
  target is `Depth32Float`; the pass is skipped at night or without a scene.
* Emissive aerodrome/navigation lights (`emissive.rs`, `scene_hook.rs`): A2's
  `DrawLayer::Emissive` / `MAT_ADDITIVE` parts are classified read-only, given
  their `Material::glow` tint (A2 already folds dataset intensity and the
  time-of-day night factor into it), and drawn in a second pass with simple
  `src + dst` additive blending, depth testing but no depth writes. Lit parts
  are scaled each frame by the bounded ratio of the current state-derived
  ambient term to the one baked into the scene. No HDR bloom or physically
  correct falloff is claimed; this is a visual cue only.

Redraws are paced by wall-clock time via `ControlFlow::WaitUntil` and a target
FPS (default 60), never by the physics timestep. `WindowEvent::Resized`
reconfigures the surface and recreates depth/MSAA targets. Keys 1-4 switch
camera modes, `D` toggles the debug flag, `Esc` closes the window.

On Linux, both the interactive GUI and the bounded self-test use one shared
event-loop builder (`build_event_loop`). When `DISPLAY` is set, it explicitly
selects winit's **X11** backend even if `WAYLAND_DISPLAY`/`XDG_SESSION_TYPE`
advertise Wayland. This is required on hosts whose Vulkan driver implements
`VK_KHR_xcb_surface` but not `VK_KHR_wayland_surface`: without the override,
winit opens a Wayland window and `create_surface` fails with "Vulkan driver
does not support VK_KHR_wayland_surface". If X11 setup fails, the builder
falls back to winit's default backend selection. The wgpu renderer and its
Vulkan adapter are unchanged — there is no ASCII/stub fallback.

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

For a cockpit scene, no extra texture call is needed: the renderer uploads
B1's three 768x768 screen textures before each cockpit frame and the scene hook
binds them to the `cockpit/screen/{pfd,nd,ecam}/quad` draws by slot name. That
also suppresses A2's baked quad colours and its geometry-only symbol overlay
so the uploaded pixels are not covered. A pre-built custom `SceneHook` passed
via `run_gui_with` bypasses this wiring and keeps its own shading.

## What is deliberately NOT implemented here

* No A320 mesh, scenery, runway, buildings, terrain or texture artwork of our
  own. Those belong to role 2 (`src/scene/**`, `src/mesh/**`) and are consumed
  through `SceneParts` / `SceneHook`. The shadow map is a single-cascade visual
  approximation: no cascade fitting, PCF kernel tuning, PBR, HDR or
  transparency sorting. A2's atlas is procedural placeholder artwork, not
  airline livery.
* No HUD text rendering. `FrameData::hud` is accepted and exposed to hooks but
  the clear scene does not draw it. Cockpit screen text comes from TEAM B's
  rasteriser; the other A2 label atlases remain placeholder slots.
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
| `cockpit` | workspace path | B1 software rasteriser for the three screen textures (enabled by `gpu`) |

`wgpu` is declared with `default-features = false` and only the native
`std`, `parking_lot`, `wgsl`, `vulkan`, `gles`, `dx12`, `metal` features, to
avoid pulling a second `wasm-bindgen` major that would conflict with the
`winit 0.30 / js-sys` pin in the workspace lockfile.
