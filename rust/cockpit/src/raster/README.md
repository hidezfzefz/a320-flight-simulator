# Cockpit display software rasteriser (TEAM B / ROLE 1)

**Ownership:** `rust/cockpit/src/raster/**` (new module inside the existing
`cockpit` crate). No workspace, dependency or frozen-file changes.

## What this module is

`Rasterizer` turns any `pfd::display_list::DisplayList` (the same lists the
ASCII fallback and a future GPU backend consume) into an opaque, packed RGBA8
`RgbaTexture`. It is dependency-free (`std` only), deterministic and
`#![forbid(unsafe_code)]`; it never mutates `AircraftState` and performs no I/O.

Three equivalent integration paths are exposed:

```rust
use cockpit::raster::{render_pfd_texture, Rasterizer, RgbaTexture};
use sim_types::state::AircraftState;

fn screen_textures(state: &AircraftState) -> [RgbaTexture; 3] {
    let r = Rasterizer::new(1024, 1024); // or 512x512 for a small panel
    [r.render_pfd(state), r.render_nd(state), r.render_ecam(state)]
}

// One-shot helpers compute compute_instruments(state) internally:
let pfd = render_pfd_texture(state, 1024, 1024);
let bytes: &[u8] = pfd.as_rgba(); // width * height * 4, top-to-bottom, RGBA
```

`render_screen_texture(state, Screen::Nd, w, h)` and
`Rasterizer::render_data(&InstrumentData, Screen)` dispatch to the same three
renderers. The stable handles `PfdView`, `NdView` and `EcamView` expose
`new()` / `render(&InstrumentData) -> DisplayList` as required by
`docs/architecture/PHASE4_INTERFACES.md`.

## GPU upload contract

- `RgbaTexture::as_rgba()` is a contiguous `w*h*4` byte slice, row-major,
  first row at the top, alpha always 255. Compatible with
  `Rgba8Unorm` / `Rgba8UnormSrgb` textures.
- `bytes_per_row()` is the tight stride. `wgpu::Queue::write_texture` requires
  a 256-byte-aligned row stride for multi-row uploads, so call
  `padded_rgba(256)` (or the exported `GPU_ROW_ALIGNMENT`) and pass that stride.
- Dimensions are clamped to `1..=4096`; zero-sized requests become 1x1.
- Non-square textures stretch the square `[0,1]` view; the caller should pick
  the panel aspect ratio it wants (a square texture is undistorted).

## Fidelity and explicit approximations

- Geometry: lines, rectangles (filled/outlined), circles, polylines and arcs
  use analytic distance coverage for simple anti-aliasing. Stroke widths and
  panel positions come from the display lists and are presentation geometry.
- Text: bundled 5x7 bitmap font covering printable ASCII. Lowercase letters
  reuse the uppercase glyph shapes; every `DisplayValue.text` string is drawn
  verbatim apart from that case mapping. Text is crisp (integer pixel cells),
  not anti-aliased, and uses a small inter-glyph advance.
- Colour roles map to a fixed dark-glass cockpit palette. These colours are a
  presentation choice, **not** certified Airbus colours.
- Overlapping shapes use normal source-over alpha blending; repeated overlaps
  of the same role can appear slightly brighter. There is no z-buffer, no
  clipping plane beyond the texture bounds, and no damage tracking — every
  frame is rasterised from scratch.
- Non-finite coordinates, radii or stroke widths are skipped (not clamped),
  so a corrupted state cannot draw a misleading full-screen shape.

Every displayed number/string still comes from `instruments::compute_instruments`
via the existing PFD/ND/ECAM renderers. This module adds **no** aircraft data,
no new state fields and no new approximation to the readings themselves.

## Tests

`cargo test -p cockpit raster` covers: RGBA layout and padded upload rows,
palette and font completeness, every primitive (including arcs and text
alignment), non-finite geometry safety, determinism and resize, dispatch /
view-handle agreement, and — for each of PFD, ND and ECAM — an assertion that
mutating aircraft state changes pixel bytes.

No performance numbers are claimed. Integration into a visible cockpit screen
requires the principal to wire these textures into the rendering backend;
`rust/app/src/main.rs` and the rendering crate are owned elsewhere and were
not changed here.
