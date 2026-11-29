# `rendering::scene` — procedural, GPU-ready scene data

**Owner:** TEAM A / ROLE 2 (scene geometry, materials, lighting).
Contract: `docs/architecture/INTERFACES.md` and `docs/architecture/PHASE4_INTERFACES.md`.
All state input is read-only; this module never writes `AircraftState`.

## Fidelity statement — read before trusting any claim

This module **builds and validates real geometry and descriptors on the CPU**.
It does **not** create a GPU device, open a window, upload buffers, rasterise a
triangle, sample a texture or render a shadow map. `Scene::draw_commands()` and
`scene::upload::upload_scene()` are hand-off points for a backend. The wgpu
backend in `crate::backend` currently draws its own schematic clear scene
(ground quad + marker); no module in this crate actually presents this scene
yet. Integration step for the principal: feed `SceneUpload` to a `SceneHook`.

| Actually produced and tested | Only described / staged |
|---|---|
| A320 exterior: fuselage lathe, swept wings + tip fences, tailplane, fin, 2 engine nacelles/pylons, 3-point gear (body axes, transformed by state quaternion) | Airline livery, flaps/slats/gear *animation*, PBR shading |
| A320 cockpit interior: windshield + side panes/mullions, glareshield and label atlas UVs, FCU, framed square PFD/ND/ECAM screen quads with full UVs and stable slot ids (`pfd`/`nd`/`ecam`, 768 x 768), pedestal, throttle quadrant/levers, two sidesticks, overhead panel/controls (`Scene::from_cockpit` or `SceneBuilder::set_cockpit(true)`) | **Texture pixels** (all slots are empty stubs), live display content, clickable controls, interior lighting/shadows, airline-specific detail |
| Runway surfaces from published KSFO thresholds, procedural centreline/threshold/aiming-point paint, edge lights | Survey-grade airport modelling, real ICAO paint plans |
| Taxiway ribbons + centreline, aprons from visual dataset, 5 dataset buildings or 6 procedural placeholders, building roof lights / point lights / light runs | Real terminal architecture, traffic, texturing |
| Terrain height-field grid using the same deterministic platform+hills function as `world::terrain` | Real DEM/LiDAR terrain, spatial streaming/LOD switching |
| Sky hemisphere with baked day/night gradient | Volumetric clouds, weather particles, atmospheric scattering |
| Material descriptors, `DirectionalLight`, `AmbientLight`, sun from time-of-day/latitude/day, `ShadowMapDescriptor` | **Shadow-map rendering is NOT implemented.** No depth pass, no cascades, no PCF, no material textures. |
| `SceneUpload`: flat 6-float vertices (render-space position + baked colour), `u32` indices, per-draw ranges | GPU buffers are not created here; shading is simple Lambert baked on CPU, not a lit/pbr pipeline |

## Public API (what the principal should wire)

```rust
use rendering::scene::{Scene, SceneBuilder, SceneError};
use rendering::scene::upload::{upload_scene, UPLOAD_VERTEX_FLOATS};
use sim_types::state::AircraftState;

let scene = SceneBuilder::new()
    .with_embedded_ksfo()?                 // data/airports/ksfo.json
    .with_ksfo_visual_dataset()            // data/airports/ksfo_visual.json if present
    .with_time_of_day_s(weather_time_s)    // from Weather::time_of_day_s()
    .build(&state)?;                       // read-only state snapshot
let commands = scene.draw_commands();      // mesh index, material, transform
let gpu_ready = upload_scene(&scene);      // Vec<f32> pos+rgb, Vec<u32>, ranges
```

With the `gpu` feature enabled, `scene::gpu_hook::SceneRenderHook::new(device,
format, sample_count, scene)` implements `backend::SceneHook` and, once passed
to `WgpuRenderer::set_scene_hook`, actually issues `draw_indexed` calls for the
uploaded geometry. This path is compile-checked but **no window was opened and
no pixel was visually verified** by this role; the hook uses a deliberately
simple baked-colour shader (no shadow pass).

Convenience constructors: `Scene::from_airport_json(text, &state) -> Result<Scene, SceneError>`,
`Scene::from_airport(&AirportData, &state) -> Scene` and
`Scene::from_cockpit(&state) -> Scene`. The latter uses a typed
`AirportData` that the principal can fill from `world::Airport` (or simply
parse `world::default_dataset_json()`); this crate deliberately has **no**
`world` dependency because `rendering/Cargo.toml` is owned by TEAM A / ROLE 1.

Cockpit interior details are in [`cockpit/README.md`](cockpit/README.md). For a
cockpit view, either pass `Scene::from_cockpit(&state)` to the hook or enable
`SceneBuilder::new().set_cockpit(true)` (default **off**, so existing airport
scenes are byte-identical). The interior shares the exterior's
`with_aircraft_position_offset` and state quaternion; it is still a plain
`Scene`, so no backend changes are needed.

`SceneBuilder::build()` automatically tries to load `ksfo_visual.json` when no
visual data was supplied. When it is missing, all procedural fallbacks are used
and `SceneStats` records the same draw-call structure.

## Data provenance

| Data | Source / confidence |
|---|---|
| KSFO reference, runway thresholds/elevations/headings, lengths/widths | OurAirports public-domain rows, transcribed exactly — **verified** (`data/airports/PROVENANCE.md`) |
| KSFO taxiway centrelines | **estimated/derived** in the source dataset (not published by OurAirports) |
| `ksfo_visual.json` markings | **verified source-derived** for runway lines computed from published fields; **estimated** building/apron footprints; **procedural** light runs (see `data/airports/PROVENANCE_VISUAL.md`) |
| Terrain hills | **placeholder/procedural**, identical formula to `world::terrain` |
| Fallback buildings/apron and all aircraft body contours except span/wheelbase/track | **estimated** visual approximation; A320 length ~37.6 m, station radii, wing chords and engine/fin proportions are not Airbus geometry |
| Verified aircraft figures used | wing span 34.1 m, wheelbase 12.64 m, main-gear track 7.59 m from `data/aircraft/a320/aircraft.json` |
| Cockpit dimensions, panel colours and screen sizes | **estimated** visual approximations, not Airbus data; no verified cockpit geometry is shipped |
| Cockpit texture slots | **placeholder** descriptors only: stable ids `pfd`/`nd`/`ecam` at 768 x 768 for the real DUs (other atlas slots are smaller); zero pixel bytes (see `cockpit::TEXTURE_PLACEHOLDER_STATUS`) |

## Lighting and shadows

`sun_direction(time_of_day_s, latitude_deg, day_of_year)` uses an equinox-style
declination and hour-angle approximation: no equation of time, refraction or
site longitude. `lighting_from_state` attenuates the beam by visibility,
precipitation and low cloud from the read-only `WeatherState`; when no explicit
time is supplied it interprets `state.t` modulo 24 h (documented fallback —
`AircraftState` has no time-of-day field and `sim-types` is frozen).

`ShadowMapDescriptor` carries resolution, orthographic extent, bias and cascade
count. **It is a descriptor only.** Neither this crate nor the current backend
renders a shadow pass; no shadow is visible in any image.

## Tests actually run

`cargo test -p rendering` → 77 passed, 0 failed at final check
(includes 12 A2 cockpit/slot tests; other counts may move as concurrent agents
land): geometry sanity for every mesh (finite vertices/normals/UV/colour,
normals normalised to 1e-3, no zero-area triangles, indices in range),
deterministic mesh/scene/upload output (bit-identical repeat builds), KSFO +
`ksfo_visual.json` JSON parsing, aircraft transform heading/position, sun
cardinal directions and night/fog attenuation, shadow-descriptor sanity,
draw-command validity, and upload buffers' stride/coverage/determinism. A2
tests cover the cockpit element inventory, mesh validity, pilot-facing square
display quads with full UVs, placeholder texture slots vs. used slots, stable
`pfd`/`nd`/`ecam` ids at 768 x 768, per-quad slot identity (one-to-one, exact-id
lookup, no cross-wiring, stability across states and build paths),
body-transform attachment, and hook-path upload of a cockpit-only `Scene`.

`cargo test -p rendering --features gpu` could not be verified at this check:
concurrent A1 backend work in `backend/cockpit_textures.rs` failed to compile
against wgpu 30 (`ImageDataLayout`/`MipmapFilterMode` API errors). This is
outside A2's owned paths (`scene/**`, `mesh/**`); re-run after A1 lands.

No test opens a GPU window or proves a pixel was rasterised. See `mesh/README.md`
and the `rendering` crate README for the rest of the system's honest status.
