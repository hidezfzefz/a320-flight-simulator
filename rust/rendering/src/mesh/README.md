# `rendering::mesh` — GPU-ready mesh data

**Owner:** TEAM A / ROLE 2 (scene geometry). Contract: `docs/architecture/INTERFACES.md`
and `docs/architecture/PHASE4_INTERFACES.md`. Read-only from `AircraftState`.

## What this actually is

A dependency-free, deterministic **CPU-side geometry layer**. It builds vertex
and index buffers a GPU backend can upload; it never opens a window, creates a
device, or draws a triangle. All data is `f32`, `#![forbid(unsafe_code)]`, no
global state, no RNG and no wall-clock reads.

| Delivered | Not delivered |
|---|---|
| `Vertex` (`repr(C)`, 12 floats = 48 bytes: pos3 / normal3 / uv2 / colour4) | Texture images, mipmaps, material shaders |
| `Mesh` with `u32` triangle indices, `vertex_floats()`, `index_data()`, `remap_uv()` for atlas sub-rects | GPU buffer objects |
| Primitives: oriented quads/triangles, boxes, cylinders/cones, UV spheres, ground ribbons, rotated boxes, `panel_into` / `panel_mesh` with an explicit `[u0,v0,u1,v1]` UV rectangle | Mesh import (glTF/OBJ), animation/skinning |
| `Transform` (row-major 3x3 + translation), `model_matrix()` (column-major 4x4) | Scene graph / hierarchy |
| `validate_mesh`: finite positions/normals/UV/colour, unit normals, index range, non-degenerate triangles | GPU-side validation |

## Conventions

- Scene geometry uses `[east_m, north_m, up_m]`, Z up, right-handed, metres,
  relative to the airport reference point. (`camera.rs` uses a different
  render world `[east, up, -north]`; `scene::upload` converts between them.)
- Triangles are wound so the face normal points outward/up. Primitives take an
  `expected` normal and flip winding automatically, so hand-authored polygons
  cannot be accidentally inside-out.
- The cone tip and sphere poles never emit zero-area triangles.
- Atlas UVs: `Mesh::remap_uv([u0, v0, u1, v1])` tiles source UVs with `fract`
  semantics (exact integers map to 1, not 0) and maps them into one atlas cell.
  `scene::Part::new` applies it automatically when the material carries a
  `TextureBinding`; unbound materials keep their source UVs.

## Tests

`cargo test -p rendering` covers vertex stride/layout, yaw transform semantics,
index re-basing on merge, box/cylinder/cone/sphere/ribbon validity and
determinism, `panel_into` UV rectangles and winding flips, metric-UV tiling via
`remap_uv` (including exact-1.0 edges and negative coordinates), and rejection
of NaN vertices, zero normals, out-of-range indices and degenerate triangles.
The panel primitive is used by the cockpit screen quads and label atlases in
`scene::cockpit`.
