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
