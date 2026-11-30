# `rendering::scene::cockpit` — procedural A320 interior (A2)

**Owner:** TEAM A / ROLE 2 (A2 scene geometry). Read-only from `AircraftState`.

## What is actually produced

Deterministic CPU-side meshes and material descriptors for:

- `cockpit/panes/*`: two slanted windshield panes, two side windows, mullions
- `cockpit/glareshield` + 4 label quads addressing a label-atlas UV sub-rectangle
- `cockpit/fcu/*`: body, face quad and two knobs
- `cockpit/screen/pfd|nd|ecam/*`: framed **square screen quads** with full `[0,0]..[1,1]` UVs, unlit emissive materials and stable texture-slot ids
- `cockpit/screens/symbol-overlay`: small procedural bars addressing a symbol atlas (not real display content)
- `cockpit/pedestal/*`, `cockpit/throttle-*`, two `cockpit/sidestick/*`, `cockpit/overhead/*`

Each part is a [`CockpitPart`] (mesh + material + body-to-scene transform +
optional texture slot) that converts into the existing `scene::Part`, so it
flows through `Scene::draw_commands()` → `upload_scene()` → A1's `SceneRenderHook`
without backend changes.

## Fidelity / limitations (honest)

- All dimensions, colours and screen sizes are **estimated visual
  approximations**. No verified Airbus cockpit geometry exists in this repo.
- Meshes are authored in body axes `[forward, right, down]` (metres) and placed
  by the same quaternion-derived transform as `scene::geometry::aircraft`.
  The pilot eye used by `CameraRig` is `[0.35, 0, -0.55]`; display faces are
  forward of it and face aft (`-x`).
- All materials are baked/unlit (`MAT_UNLIT`), so panels are visible in the
  current baked-colour shader. There is no cabin lighting, PBR, shadow pass or
  real transparency (glass alpha is recorded but ignored by the upload path).
- **Texture-data stubs:** `texture_data_stubs()` returns named slots for the
  three *live* displays with dimensions/channel counts and `bytes: Vec::new()`;
  every stub's `status` is `TEXTURE_PLACEHOLDER_STATUS`. UVs are ready, pixels
  are not. Live PFD/ND/ECAM content belongs to role B1's `DisplayList`, not to
  this geometry. Solid panels (`panel`, `trim`, `metal`, `lever`, `label`)
  instead bind cells of the shared procedural atlas in `scene::texture`; their
  UVs are remapped into that cell when the part is built.
- **Primary display slot contract:** the real display units are bound to the
  stable ids `SLOT_PFD = "pfd"`, `SLOT_ND = "nd"`, `SLOT_ECAM = "ecam"`
  (`PRIMARY_DISPLAY_SLOTS`) at `PRIMARY_DISPLAY_TEXTURE_SIZE_PX = 768` (square,
  4 channels). Part name, material name and `CockpitPart::texture_slot` all
  derive from the same id constant, so the binding cannot drift or be swapped.
  The quads are square so a 768 x 768 raster maps 1:1 without stretching.
  `texture_stub(id)` looks up a descriptor by exact id; `slot_for_quad_name()`
  maps a draw-command name back to its canonical slot id for backends.
- No interaction: clicking a cockpit control still goes through `CockpitAction`
  → `CockpitControls` → owning subsystem (PHASE4 invariant 2).

## Integration for A1

```rust
use rendering::scene::{Scene, SceneBuilder};
// Cockpit-only scene for a cockpit camera:
let scene = Scene::from_cockpit(&state);
// Or combined with airport/exterior geometry (opt-in, default off):
let scene = SceneBuilder::new().set_cockpit(true).build(&state)?;
// Existing hand-off, unchanged:
let gpu_ready = rendering::scene::upload::upload_scene(&scene);
```

`Scene::from_cockpit` uses the same lighting fallback and position offset as
other scene constructors; call `SceneBuilder::with_aircraft_position_offset`
when the physics NED origin differs from the airport reference.

## Tests

`cargo test -p rendering` includes eleven cockpit tests: required element
inventory, per-mesh `validate_mesh` sanity, pilot-facing display quads with
full UVs and sane layout, placeholder stub/slot consistency, stable 768 x 768
primary ids, per-quad slot identity (including one-to-one, non-cross-wired
bindings), id stability across states/build paths, cockpit-panel atlas bindings
with cell-local UVs (display quads stay unbound), transform attachment at
heading 90°, and deterministic standalone scene + upload-buffer coverage.
No GPU window or pixel is exercised.
