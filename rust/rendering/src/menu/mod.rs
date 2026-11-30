//! Reusable menu screen component for rendering backends.
//!
//! B2's [`ui::render_menu`] is a deterministic plain-text view of `UiState`.
//! This component turns that text into a GPU-ready textured quad:
//!
//! ```ignore
//! let quad = rendering::render_menu_quad(&ui_state); // padded RGBA8 + full UVs
//! assert!(quad.is_gpu_ready());
//! // with the `gpu` feature:
//! let mut texture = rendering::menu::MenuTexture::new(&device, &quad);
//! texture.upload(&queue, &quad)?;
//! // bind `texture.view()` in your textured-quad pipeline and draw `quad.uv_rect()`.
//! ```
//!
//! The rasterisation reuses B1's [`cockpit::raster`] (5x7 font, schematic
//! palette) and produces 256-byte-row-padded opaque RGBA8 bytes suitable for
//! `wgpu::Queue::write_texture`. No simulation state is read or written and no
//! interaction is handled here: this is a read-only view component for the
//! principal to call from `gui.rs`/`main.rs`.

#[cfg(feature = "gpu")]
mod gpu;
mod menu_quad;

#[cfg(test)]
mod tests;

pub use menu_quad::{
    menu_display_list, render_menu_quad, render_menu_text, MenuQuad, MenuRenderer,
    DEFAULT_MENU_HEIGHT_PX, DEFAULT_MENU_WIDTH_PX,
};
#[cfg(feature = "gpu")]
pub use gpu::MenuTexture;

/// Stable module name for telemetry and error messages.
pub fn module_name() -> &'static str {
    "rendering-menu"
}
