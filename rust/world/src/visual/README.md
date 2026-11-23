# `rust/world/src/visual` — render-ready airport visuals (D2)

**Owner:** TEAM D / ROLE 2. **Data:** `data/airports/ksfo_visual.json`.
**Licence / classification:** `data/airports/PROVENANCE_VISUAL.md`.

A **data-only** module: it parses, validates and expands airport visual
geometry. It contains no renderer, no GPU/wgpu calls, no camera and no mesh
generation. The drawing pipeline (owned by A1/A2) consumes these plain
structures and decides how to turn them into a picture.

## Contract API (Phase 4 interfaces)

```rust
use world::visual::{AirportVisual, LightPosition};

let visual = AirportVisual::from_json(world::visual::default_visual_json())?;
let runways = visual.runway_patches();   // &[VisualRunway]
let buildings = visual.building_patches(); // &[VisualBuilding]
let lights: Vec<LightPosition> = visual.light_positions();
let fingerprint = visual.canonical_fingerprint(); // stable 16-hex-char digest
```

`World::default_visual()` is a read-only convenience wrapper for KSFO.
All structures derive `Clone + Debug + PartialEq`, so callers can snapshot
and compare them without a renderer.

## What is in the dataset

| Group | Type | Classification |
|---|---|---|
| Runway centrelines / 8 thresholds, widths, headings, surfaces | `VisualRunway`, `VisualRunwayEnd` | **verified_source_derived** (OurAirports, public domain) |
| Runway markings (centreline, threshold, aiming point, touchdown zone, edge, designator) | `VisualMarking` | **procedural** |
| Taxiway centrelines (4) | `VisualTaxiway` | **estimated** |
| Taxiway centreline markings | `VisualMarking` | **procedural** |
| Apron polygons (2) | `VisualApron` | **estimated** |
| Buildings (5: terminals, cargo, tower, fire station) | `VisualBuilding` | **estimated** |
| Light runs (41) + explicit point lights (2) | `LightRun`, `PointLight`, `LightPosition` | **procedural** |
| Terrain patches (32) | `VisualTerrainPatch` | **procedural** |

Every entity carries a `Provenance` enum value; `from_json` rejects any label
not present in the dataset's provenance legend and validates all geometry
(finite coordinates, non-degenerate strokes/polygons, positive extents,
consistent runway thresholds, nominal light spacing).

## Coordinate frame

Horizontal geometry is `[east_m, north_m]` relative to the published KSFO
reference point (37.619806, −122.374821). The vertical component of a
`Point3M` is `up_m` — metres **above** the reference elevation, positive up
(this is deliberately *not* NED down). The flat-earth conversion is identical
to `world::geo` (`R = 6 371 008.8 m`); see that module for range limitations.

`LightRun` values are compact parameterised segments; `light_positions()`
expands them (`t = i/(count−1)`) into explicit world positions. `spacing_m`
stores the **exact** pitch `|end−start|/(count−1)`, which validation checks
against the segment endpoints.

## Fidelity and limitations

- Verified means *transcribed from a public-domain source*, not survey-grade.
- Marking dimensions and all lighting are illustrative deterministic
  conventions, not the real KSFO installation or certification geometry.
- Taxiways, aprons and buildings are hand-approximated; no official airport
  diagram, imagery or DEM was used. Terrain patches are procedural samples,
  not real elevation data.
- `VisualTerrainPatch` and `VisualMarking` are data. No textures, materials,
  glyph outlines or 3D models are included; `color` / `color_hint` are plain
  renderer hints.

## Tests

`cargo test -p world` (module `visual::tests`) covers: full JSON validation,
provenance/licence coverage, geometry cross-check against the verified
`ksfo.json` thresholds, marking well-formedness, light-run expansion,
procedural terrain patch data, malformed-document rejection, parse equality
and a pinned canonical fingerprint for deterministic-output verification.
