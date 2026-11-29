# Cockpit display software rasteriser (TEAM B / ROLE 1)

**Ownership:** `rust/cockpit/src/raster/**` (new module inside the existing
`cockpit` crate). No workspace, dependency or frozen-file changes.

## What this module is

`Rasterizer` turns any `pfd::display_list::DisplayList` (the same lists the
ASCII fallback and a future GPU backend consume) into an opaque, packed RGBA8
`RgbaTexture`. It is dependency-free (`std` only), deterministic and
`#![forbid(unsafe_code)]`; it never mutates `AircraftState` and performs no I/O.

## Stable API for A1 (frozen integration contract)

These are the supported entry points. All three one-shot helpers take exactly
one argument — a read-only `&AircraftState` — and return an opaque, square
`DEFAULT_TEXTURE_SIZE` (1024x1024) `RgbaTexture`. They compute
`instruments::compute_instruments(state)` internally and never mutate state:

```rust
use cockpit::raster::{
    render_ecam_texture, render_nd_texture, render_pfd_texture,
    RgbaTexture, DEFAULT_TEXTURE_SIZE, GPU_ROW_ALIGNMENT,
};
use sim_types::AircraftState;

fn screen_textures(state: &AircraftState) -> [RgbaTexture; 3] {
    [render_pfd_texture(state), render_nd_texture(state), render_ecam_texture(state)]
}

let screens = screen_textures(&AircraftState::default());
let pfd = &screens[0];
assert_eq!(pfd.dimensions(), (DEFAULT_TEXTURE_SIZE, DEFAULT_TEXTURE_SIZE));
let tight: &[u8] = pfd.as_rgba();       // width * height * 4, top-to-bottom, RGBA
let gpu_bytes: Vec<u8> = pfd.padded_rgba(GPU_ROW_ALIGNMENT); // 256-byte row stride
```

Do not add size parameters to these three functions: the one-argument
signature is the contract A1 integrates against. For a different size use
`render_screen_texture(&state, Screen::Nd, w, h)`, and for custom palettes or
reuse across frames use `Rasterizer::new(w, h)` / `Rasterizer::render`.
`Rasterizer::render_data(&InstrumentData, Screen)` and the stable handles
`PfdView`, `NdView` and `EcamView` (`new()` /
`render(&InstrumentData) -> DisplayList`, required by
`docs/architecture/PHASE4_INTERFACES.md`) dispatch to the same three renderers.

## GPU upload contract

- `RgbaTexture::as_rgba()` is a contiguous `w*h*4` byte slice, row-major,
  first row at the top, alpha always 255. Compatible with
  `Rgba8Unorm` / `Rgba8UnormSrgb` textures.
- `bytes_per_row()` is the tight stride. `wgpu::Queue::write_texture` requires
  a 256-byte-aligned row stride for multi-row uploads: call
  `padded_rgba(GPU_ROW_ALIGNMENT)` (the exported constant equals 256 **bytes**)
  and pass the returned stride as `ImageDataLayout::bytes_per_row`.
  `padded_rgba` returns a fresh `Vec<u8>`; `as_rgba()` remains borrowed/tight.
- Dimensions are clamped to `1..=4096`; zero-sized requests become 1x1. The
  one-shot helpers always use `DEFAULT_TEXTURE_SIZE` (1024) square.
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
view-handle agreement, the one-shot helpers' default size / opacity / GPU
padding contract, and — for each of PFD, ND and ECAM — assertions that
mutating aircraft state changes pixel bytes **both** through `Rasterizer` and
through the one-shot `render_*_texture(&state)` entry points (including the
padded upload bytes).

No performance numbers are claimed. Integration into a visible cockpit screen
requires the principal to wire these textures into the rendering backend;
`rust/app/src/main.rs` and the rendering crate are owned elsewhere and were
not changed here.
