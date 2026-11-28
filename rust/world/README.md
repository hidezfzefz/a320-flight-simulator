# `world` subsystem (AGENT 16)

Airport / runway / taxiway / terrain data model for the A320 simulator.
Contract: `docs/architecture/INTERFACES.md`. The crate is `#![forbid(unsafe_code)]`
and has no dependencies beyond `sim-types`.

## What it does

- Parses schema_version 1 JSON airport datasets with a small std-only JSON
  reader (`src/json.rs`, `src/model.rs`). No third-party crates, no build-time
  code generation.
- Provides `Airport`, `Runway`, `RunwayEnd`, `Taxiway`, `TerrainPatch`,
  `Surface`, `TerrainDatasetConfig`.
- Converts geodetic ↔ local NED with a documented flat-earth tangent plane
  (`src/geo.rs`).
- Samples a deterministic terrain function: a perfectly flat airport platform
  plus smooth procedural low hills outside a configurable radius
  (`src/terrain.rs`). This is **not real terrain data**.
- Produces data-only LOD patch lists for a camera (`src/lod.rs`); no rendering.
- Parses the render-ready KSFO and EGLL visual datasets (`src/visual/`, D2):
  runway geometry/markings, taxiway centrelines, aprons, buildings, lighting and
  terrain patches, every entity carrying an explicit provenance label. This
  is data only; the renderer consumes it. See `src/visual/README.md` and
  `data/airports/PROVENANCE_VISUAL.md`.
- Selects LOD patches for **multiple airports** (`src/lod.rs`,
  `AirportLodIndex`): each airport keeps its own geodetic origin, only airports
  within `MAX_LOCAL_LOD_RANGE_M` of the camera are considered, and patch ids
  are ICAO-prefixed so results can be merged without collisions.
- Implements `sim_types::Subsystem`; `update()` writes exactly one state field:
  `state.physics.ground_elevation_m`.
- Controls: `set_airport(icao)`, `select_runway(id)`.

## Public API (highlights)

```rust
use world::{World, Subsystem, RunwayAlignment, TerrainPatch};
use sim_types::{AircraftState, Environment};

let mut world = World::new();              // embedded KSFO dataset
world.set_airport("KSFO")?;                // load data/airports/ksfo.json
world.select_runway("28R")?;               // by end id, or "10L/28R"
let a: Option<RunwayAlignment> = world.runway_alignment();
//   -> origin lat/lon/elevation + heading_true_deg for nav/physics seeding
let elev = world.elevation_at(37.62, -122.38);
let patches: Vec<TerrainPatch> = world.world_for_camera(&[0.0, 0.0, 0.0], 3000.0);
world.update(&mut state, &env)?;           // writes state.physics.ground_elevation_m

// Second licensed airport (EGLL) and its visual dataset:
world.set_airport("EGLL")?;
let visual = world.visual()?;              // world::visual::AirportVisual
assert_eq!(visual.airport_icao, "EGLL");

// Multi-airport LOD: geodetic camera, ICAO-prefixed patch ids.
let index = world::AirportLodIndex::from_builtin()?;
let selections = index.select(51.470748, -0.459909, 3000.0); // EGLL only
// selections[0].origin is the NED reference for selections[0].terrain_patches
```

`RunwayAlignment::origin_*` and `heading_true_deg` are the recommended seed for
`nav` and `physics` when placing the aircraft on a runway. Heading is **true**,
normalised to [0, 360). No magnetic declination is modelled.

`world_for_camera(position, radius_m)` takes local NED metres
`[east_m, north_m, down_m]` **relative to the airport reference point** (the
terrain origin) and returns patches from three world-anchored grids:

| Detail | Cell size | Range from camera |
|---|---|---|
| 3 (finest) | 250 m | 0 – 500 m |
| 2 | 500 m | 500 – 2 000 m |
| 1 (coarse) | 2 000 m | 2 000 m – `radius_m` |

The list is sorted by (detail, north, east) and capped at 32 cells per axis
per band, so it is bounded and repeatable. It is metadata only — the renderer
may ignore it.

## Fidelity and explicit approximations

1. **Flat-earth coordinate conversion.** `R = 6 371 008.8 m`, fixed
   `cos(lat0)` for longitude scaling. Valid near the airport: tangent-plane
   vertical error ≈ `d²/(2R)` ≈ 7.9 m at 10 km and 31 m at 20 km; horizontal
   scale error ≈0.01 % at 10 km. Not for long-range navigation.
2. **Flat airport platform.** Inside `platform_radius_m` (6 km for KSFO),
   terrain elevation is exactly the published field elevation (3.9624 m).
   Published threshold elevations at KSFO range from 1.524 m to 3.9624 m,
   so the platform differs from an individual threshold by up to ~2.44 m.
   The terrain does **not** model runway camber, drainage or local gradients.
3. **Procedural hills.** Outside the platform a C1-continuous smoothstep ramps
   in a fixed sum of sine/cosine waves with amplitudes/wavelengths/seed from
   the dataset. Deterministic — no RNG, no wall clock, no global state.
   They are **illustrative**, not a DEM. Hills can be negative (valleys).
4. **Taxiways.** OurAirports does not publish taxiway centrelines. The KSFO
   taxiways are hand-derived/estimated from the published threshold positions
   and marked `derived/estimated` in `data/airports/PROVENANCE.md`. Not
   survey-grade; no taxiway elevations, signage or lighting are modelled.
5. **Runway selection.** Selecting a runway id uses its `end_a` threshold;
   selecting an end id (e.g. "28R") uses that exact threshold. Displaced
   thresholds are reported but not applied to NED origin.
6. **True heading only.** No magnetic variation/compass model.
7. **No rendering / no collision mesh.** `TerrainPatch` is data; the physics
   ground contact uses the scalar `elevation_at()` value only.

## Data

`../data/airports/ksfo.json` — San Francisco International Airport, four
runways (10L/28R, 10R/28L, 1L/19R, 1R/19L) and a small four-taxiway network.

`../data/airports/egll.json` — London Heathrow Airport, two runways
(09L/27R, 09R/27L) and a five-taxiway network. Both datasets transcribe the
public-domain OurAirports rows exactly (unit-converted); taxiways are estimated
and terrain is procedural. Source, licence (Unlicense / public domain) and
field-by-field classification are in `../data/airports/PROVENANCE.md`.
`../data/airports/generate_egll_visual.py` deterministically rebuilds the EGLL
visual dataset from `egll.json` (Python stdlib, no RNG/clock/network).

Visual datasets: `ksfo_visual.json` and `egll_visual.json`. Their licences and
the exact verified / estimated / procedural split are in
`../data/airports/PROVENANCE_VISUAL.md`; only published runway thresholds,
widths, headings and displacements are *verified* (not survey-grade).
Taxiways, aprons and buildings are *estimated*; markings, lighting and terrain
patches are *procedural*.

`../assets/airports/` — reserved for future binary assets; v1 is entirely
procedural, so no binary assets are required.

## Integration note for AGENT 01

`world::World` is not in the mandatory fixed-step order in INTERFACES.md §6.
To get ground contact right, call `world.update(&mut state, &env)` **before**
`sim-core` copies inputs into the C++ physics step. This crate writes only
`state.physics.ground_elevation_m`; it does not touch `position_ned`, `quat`
or any field owned by another subsystem.

## Tests

`cargo test -p world` covers: embedded dataset parsing + schema_version
validation (both airports), runway headings in [0, 360), threshold elevation
vs published within tolerance, terrain continuity at the platform boundary,
LOD patch expectations, deterministic repeats (including `update()`), control
methods, ground-elevation write-through, switching between KSFO and EGLL,
multi-airport LOD locality/prefixing, visual dataset validity, geometry
cross-checks against the verified thresholds and pinned fingerprints.
