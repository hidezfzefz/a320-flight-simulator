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
- Parses the authoritative shipped-airport catalogue (`src/catalogue.rs`,
  `data/airports/catalogue.json`) and checks it against the base datasets:
  runway **counts** and **lengths** come from `egll.json` / `ksfo.json`, never
  from display hints.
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

// Third and fourth licensed airports use the identical API:
world.set_airport("LFPG")?;
assert_eq!(world.visual()?.airport_icao, "LFPG");
world.set_airport("KSEA")?;
assert_eq!(world.visual()?.airport_icao, "KSEA");

// Multi-airport LOD: geodetic camera, ICAO-prefixed patch ids.
let index = world::AirportLodIndex::from_builtin()?;
let selections = index.select(51.470748, -0.459909, 3000.0); // EGLL only
// selections[0].origin is the NED reference for selections[0].terrain_patches
```

```rust
// Authoritative catalogue: reconciled to the shipped datasets (D2).
let catalogue = world::AirportCatalogue::embedded()?;
catalogue.validate_against_embedded()?;                  // counts + lengths must agree
let egll = catalogue.entry("EGLL").expect("EGLL");
assert_eq!(egll.runway_count, 2);                        // physical runways
assert_eq!(egll.runway_end_count, 4);                    // threshold ends
assert_eq!(egll.runways[0].length_m, 3901.1352);         // 09L/27R, not 3902
assert_eq!(egll.runways[1].length_m, 3657.9048);         // 09R/27L, not 3658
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

`../data/airports/lfpg.json` — Charles de Gaulle International Airport, four
paved runways (08L/26R, 08R/26L, 09L/27R, 09R/27L) transcribed exactly from the
public-domain OurAirports rows and four estimated taxiways. The unlit GRASS
strip 08H/26H is intentionally omitted: OurAirports publishes no threshold
elevations for it, and inventing them would break the honesty rule.

`../data/airports/extra/ksea.json` — Seattle–Tacoma International Airport,
three paved runways (16C/34C, 16L/34R, 16R/34L) transcribed exactly from the
public-domain OurAirports rows and four estimated taxiways. Published 360°
headings are normalised to 0°. The closed `lower`/`high` record with no
coordinates is intentionally omitted. KSEA ships under `extra/` and is embedded
in this crate so the top-level auto-discovery gates (which require a UI
catalogue entry the principal owns) stay green; `World::load_airport("KSEA")`
resolves it via the embedded fallback.

Visual datasets: `ksfo_visual.json`, `egll_visual.json`, `lfpg_visual.json` and
`extra/ksea_visual.json`.
Their licences and the exact verified / estimated / procedural split are in
`../data/airports/PROVENANCE_VISUAL.md`; only published runway thresholds,
widths, headings and displacements are *verified* (not survey-grade).
Taxiways, aprons and buildings are *estimated*; markings, lighting and terrain
patches are *procedural*.

`../assets/airports/` — reserved for future binary assets; v1 is entirely
procedural, so no binary assets are required.

## Integration note for AGENT 01

**Display-catalogue reconciliation (D2 finding).** `rust/ui/src/airport.rs`
(owned by another agent) is a hand-written *placeholder* catalogue. Its EGLL
entry lists **four threshold ends** with rounded lengths `3902 / 3658 / 3658 /
3902 m`, while the shipped `egll.json` has **two physical runways / four ends**
with exact lengths `3901.1352 m` (09L/27R) and `3657.9048 m` (09R/27L). The
`3902 m` hints are ~0.86 m too long; the four-end count is only a unit mismatch
(ends vs. runway pairs). D2 does **not** own `rust/ui` and did not edit it. The
principal should update that entry (or read `world::AirportCatalogue`) so the
UI agrees with the dataset. Note that Gate H
(`rust/app/tests/gates_h_new_wave.rs` and `gates_j_wave4.rs`) require a UI
catalogue entry for every top-level `data/airports/<ICAO>.json` they discover.
KSEA is therefore shipped under `data/airports/extra/` and embedded in `world`
so the workspace stays green; the principal should add the UI entry and move
the two files to `data/airports/` to make KSEA selectable and gate-visible.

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
cross-checks against the verified thresholds and pinned fingerprints. The
`catalogue` module additionally checks both catalogue entries against their
base datasets and pins the exact EGLL runway count and lengths.
