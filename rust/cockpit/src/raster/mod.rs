//! # raster
//!
//! Dependency-free software rasteriser that turns the cockpit
//! [`DisplayList`](crate::pfd::display_list::DisplayList) values into opaque
//! RGBA8 textures ready for GPU upload.
//!
//! The three display renderers ([`crate::pfd`], [`crate::nd`],
//! [`crate::ecam`]) produce normalised, backend-neutral geometry and text from
//! `instruments::compute_instruments`. [`Rasterizer`] maps that geometry into
//! a [`RgbaTexture`]; no wgpu, image or font crate is involved. The public
//! one-shot helpers ([`render_pfd_texture`], [`render_nd_texture`],
//! [`render_ecam_texture`], [`render_screen_texture`]) are the simplest
//! integration points for a rendering backend.
//!
//! ## Stable API for the rendering backend (A1)
//!
//! These entry points are the supported integration contract. They are pure
//! functions of the supplied state snapshot: no I/O, no globals, no mutation
//! of `AircraftState`, and no dependency beyond `sim-types` / `instruments`.
//!
//! ```
//! use cockpit::raster::{
//!     render_ecam_texture, render_nd_texture, render_pfd_texture,
//!     RgbaTexture, DEFAULT_TEXTURE_SIZE, GPU_ROW_ALIGNMENT,
//! };
//! use sim_types::AircraftState;
//!
//! let state = AircraftState::default();
//! let screens: [RgbaTexture; 3] = [
//!     render_pfd_texture(&state),
//!     render_nd_texture(&state),
//!     render_ecam_texture(&state),
//! ];
//! for tex in &screens {
//!     let (width, height) = tex.dimensions();
//!     assert_eq!((width, height), (DEFAULT_TEXTURE_SIZE, DEFAULT_TEXTURE_SIZE));
//!     // Tight bytes for direct use, padded bytes for `wgpu::Queue::write_texture`.
//!     assert_eq!(tex.as_rgba().len(), width as usize * height as usize * 4);
//!     let gpu_bytes = tex.padded_rgba(GPU_ROW_ALIGNMENT);
//!     assert_eq!(gpu_bytes.len() / height as usize % GPU_ROW_ALIGNMENT, 0);
//! }
//! ```
//!
//! For a non-default size call [`render_screen_texture`] with an explicit
//! `Screen` and dimensions, or use [`Rasterizer::new`] / [`Rasterizer::render`]
//! for full control (including a custom [`Palette`]). The one-shot helpers
//! are deliberately fixed at [`DEFAULT_TEXTURE_SIZE`] so their signature
//! stays stable; the pixels are state-derived and change whenever a reading
//! on the corresponding screen changes.
//!
//! Fidelity: this is a schematic 2D panel renderer, not a photorealistic
//! cockpit. Shapes are anti-aliased analytically, text uses a bundled 5x7
//! bitmap font (lowercase shares the uppercase glyphs), colours are a
//! presentation palette rather than certified Airbus colours. The *values*
//! drawn are the real state-derived readings supplied by `instruments`.
//! See `README.md` for the complete limitation list.

pub mod font;
mod rasterizer;
mod texture;

#[cfg(test)]
mod tests;

pub use rasterizer::{
    render_display, render_ecam_texture, render_nd_texture, render_pfd_texture,
    render_screen_texture, Palette, Rasterizer, DEFAULT_TEXTURE_SIZE, GPU_ROW_ALIGNMENT,
    MAX_TEXTURE_DIMENSION,
};
pub use texture::{RgbaTexture, BYTES_PER_PIXEL};
