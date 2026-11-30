# `rendering/src/menu` — reusable menu textured quad

**Owner:** TEAM A / ROLE 1. Reads only B2's `UiState`; writes no simulation state.

## What it does

`ui::render_menu(&UiState)` returns deterministic plain text. This module maps
those lines to a B1 `DisplayList` of static annotations, rasterises it with
`cockpit::raster::Rasterizer`, and returns a `MenuQuad`:

* opaque RGBA8, top-to-bottom rows, 4 bytes per pixel;
* row stride padded to `GPU_ROW_ALIGNMENT` (256) via
  `RgbaTexture::padded_rgba`, ready for `Queue::write_texture`;
* full `[0,0]..[1,1]` UV rectangle (`v=0` is the top raster row, so quads
  whose `v` grows upward must sample `1-v`, as `cockpit_screen.wgsl` does);
* the exact source text and line count for diagnostics.

With the `gpu` feature, `MenuTexture` owns an `Rgba8UnormSrgb` wgpu texture and
uploads the padded bytes; its `TextureView` is handed to the caller's pipeline.

## Public API

```rust,ignore
let quad = rendering::render_menu_quad(&ui_state);       // default 1024x1024
let quad = MenuRenderer::new(1024, 512).render_state(&ui_state);
let quad = rendering::render_menu_text("custom text");   // no UiState needed

quad.rgba(); quad.bytes_per_row(); quad.uv_rect(); quad.is_gpu_ready();

// feature `gpu`:
let mut tex = rendering::menu::MenuTexture::new(&device, &quad);
tex.upload(&queue, &quad)?;
let view = tex.view();
```

The principal wires it into `rust/app/src/gui.rs` / `main.rs`; this module never
edits those files and contains no window/event-loop code.

## Fidelity and explicit approximations

* B1's schematic 5x7 bitmap font and presentation palette are reused; this is
  not a GUI toolkit, anti-aliased typography or certified Airbus artwork.
* Font size is fitted to the longest line and line count. There is no word
  wrap, scrolling, selection highlight or per-screen layout: the glyphs are
  exactly the characters from `ui::render_menu`.
* The `DisplayList` is tagged with `Screen::Pfd` because B1's type requires a
  screen tag; the rasteriser ignores it. No `DisplayValue` is registered —
  menu text is an annotation, not an instrument reading.
* Texture is square by default; a backend needing a different aspect should
  use `MenuRenderer::new(w, h)` and map `uv_rect()` onto its own quad.
* The `gpu` upload test skips truthfully when no adapter is available; a
  passing headless test proves the CPU contract, not an on-screen image.

## Tests

`cargo test -p rendering --lib` covers UiState dependence (screen navigation
and flight-setup values both change the pixels), determinism, 256-byte padding,
UVs, opacity and line preservation. `cargo test -p rendering --features gpu
--lib` additionally uploads a real menu texture on an available adapter.
