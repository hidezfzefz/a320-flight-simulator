//! CPU-side, GPU-ready textured quad for the B2 menu (no device required).
//!
//! [`ui::render_menu`] produces deterministic plain text. This module maps
//! those lines into a B1 [`DisplayList`] of static annotations, rasterises it
//! with [`cockpit::raster::Rasterizer`], and returns the **padded RGBA8 bytes**
//! that `wgpu::Queue::write_texture` expects. The quad covers the full
//! `[0,0]..[1,1]` UV rectangle, so any backend textured-quad pipeline can
//! display it without a second copy.
//!
//! Fidelity: the 5x7 bitmap font and presentation palette are B1's schematic
//! cockpit renderer, not a GUI toolkit or certified typography. Font size is
//! fitted to the longest line and the line count; no wrapping or scrolling is
//! performed. Every displayed character comes from `ui::render_menu`, never
//! from a cached or hand-written menu string.

use cockpit::pfd::display_list::{Color, DisplayBuilder, DisplayList, TextAlign, TextLayout};
use cockpit::raster::{Rasterizer, GPU_ROW_ALIGNMENT, MAX_TEXTURE_DIMENSION, Palette};
use ui::UiState;

/// Default square menu texture edge. Matches a large cockpit display so the
/// same unlit textured-quad pipeline can present it.
pub const DEFAULT_MENU_WIDTH_PX: u32 = 1024;
pub const DEFAULT_MENU_HEIGHT_PX: u32 = 1024;
/// B1's font advances roughly `5/7 * 1.12` em per character.
const GLYPH_ADVANCE_EM: f64 = 0.8;
/// Left margin as a fraction of texture width.
const LEFT_MARGIN: f64 = 0.02;

/// A padded RGBA8 menu texture plus the UV rectangle of the quad that samples
/// it. Pure data: it can be built before any device or window exists.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct MenuQuad {
    width_px: u32,
    height_px: u32,
    /// 256-byte-aligned row stride (passed to `Queue::write_texture`).
    bytes_per_row: u32,
    /// Padded RGBA bytes, top-to-bottom rows, fully opaque.
    rgba: Vec<u8>,
    /// Exact `ui::render_menu` text that produced these pixels.
    text: String,
    line_count: usize,
}

impl MenuQuad {
    pub fn dimensions(&self) -> (u32, u32) {
        (self.width_px, self.height_px)
    }

    pub fn width_px(&self) -> u32 {
        self.width_px
    }

    pub fn height_px(&self) -> u32 {
        self.height_px
    }

    /// Row stride in bytes, always a multiple of [`GPU_ROW_ALIGNMENT`].
    pub fn bytes_per_row(&self) -> u32 {
        self.bytes_per_row
    }

    /// Full unit UV rectangle `[u0, v0, u1, v1]` for a screen quad.
    ///
    /// `v = 0` addresses the first (top) raster row, matching WebGPU's texture
    /// coordinates. A quad whose `v` grows upward (like A2's cockpit quads)
    /// must sample with `1 - v`, exactly as `cockpit_screen.wgsl` does.
    pub fn uv_rect(&self) -> [f32; 4] {
        [0.0, 0.0, 1.0, 1.0]
    }

    /// Borrow the padded RGBA upload bytes.
    pub fn rgba(&self) -> &[u8] {
        &self.rgba
    }

    /// Take ownership of the padded RGBA upload bytes.
    pub fn into_rgba(self) -> Vec<u8> {
        self.rgba
    }

    /// Original `ui::render_menu` text (diagnostics / provenance).
    pub fn text(&self) -> &str {
        &self.text
    }

    pub fn line_count(&self) -> usize {
        self.line_count
    }

    /// True when the byte buffer can be handed to `write_texture` unchanged.
    pub fn is_gpu_ready(&self) -> bool {
        self.width_px > 0
            && self.height_px > 0
            && self.bytes_per_row as usize % GPU_ROW_ALIGNMENT == 0
            && self.bytes_per_row as usize >= self.width_px as usize * 4
            && self.rgba.len() == self.bytes_per_row as usize * self.height_px as usize
    }

    /// Number of pixels that differ from B1's opaque background colour.
    /// A blank buffer is a bug; this makes "menu text was actually drawn"
    /// checkable without a GPU or a screenshot.
    pub fn non_background_pixels(&self) -> usize {
        let background = Palette::COCKPIT.background;
        self.rgba
            .chunks_exact(4)
            .filter(|p| *p != background)
            .count()
    }
}

/// Reusable rasteriser configuration for menu textures.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct MenuRenderer {
    width_px: u32,
    height_px: u32,
}

impl Default for MenuRenderer {
    fn default() -> Self {
        Self::new(DEFAULT_MENU_WIDTH_PX, DEFAULT_MENU_HEIGHT_PX)
    }
}

impl MenuRenderer {
    /// Dimensions are clamped to B1's `MAX_TEXTURE_DIMENSION`, so the returned
    /// quad always reports the size that was really rasterised.
    pub fn new(width_px: u32, height_px: u32) -> Self {
        Self {
            width_px: width_px.clamp(1, MAX_TEXTURE_DIMENSION),
            height_px: height_px.clamp(1, MAX_TEXTURE_DIMENSION),
        }
    }

    pub fn dimensions(&self) -> (u32, u32) {
        (self.width_px, self.height_px)
    }

    /// Rasterise the current B2 menu state. Reads `UiState` only.
    pub fn render_state(&self, state: &UiState) -> MenuQuad {
        self.render_text(&ui::render_menu(state))
    }

    /// Rasterise any menu text with the same layout. Useful when a caller
    /// already holds the text (for example a localised string).
    pub fn render_text(&self, text: &str) -> MenuQuad {
        let (list, line_count) = menu_display_list(text, self.width_px, self.height_px);
        let texture = Rasterizer::new(self.width_px, self.height_px).render(&list);
        let (width_px, height_px) = texture.dimensions();
        let rgba = texture.padded_rgba(GPU_ROW_ALIGNMENT);
        let bytes_per_row = rgba.len() / height_px.max(1) as usize;
        MenuQuad {
            width_px,
            height_px,
            bytes_per_row: bytes_per_row as u32,
            rgba,
            text: text.to_owned(),
            line_count,
        }
    }
}

/// Convenience: rasterise `ui::render_menu(state)` at the default size.
pub fn render_menu_quad(state: &UiState) -> MenuQuad {
    MenuRenderer::default().render_state(state)
}

/// Convenience: rasterise menu text at the default size.
pub fn render_menu_text(text: &str) -> MenuQuad {
    MenuRenderer::default().render_text(text)
}

/// Build a display list of static annotations from menu text. Kept public so
/// a caller can rasterise it with its own palette/size if needed.
pub fn menu_display_list(text: &str, width_px: u32, height_px: u32) -> (DisplayList, usize) {
    let lines: Vec<&str> = text.lines().collect();
    let line_count = lines.len();
    let longest = lines.iter().map(|l| l.chars().count()).max().unwrap_or(1).max(1);

    // Fit the whole menu into the square: width is the binding constraint for
    // long airport lines, height for long navigation histories.
    let by_width = width_px as f64 / (longest as f64 * GLYPH_ADVANCE_EM + 2.0);
    let by_height = height_px as f64 / (line_count.max(1) as f64 + 2.0);
    let cell_px = by_width.min(by_height).clamp(1.0, 256.0);
    let size = cell_px / height_px.max(1) as f64;

    let mut builder = DisplayBuilder::new();
    builder.rect(0.005, 0.005, 0.99, 0.99, Color::Secondary, false);
    for (index, line) in lines.iter().enumerate() {
        if line.is_empty() {
            continue;
        }
        builder.annotation(
            (*line).to_owned(),
            TextLayout {
                x: LEFT_MARGIN,
                y: (index as f64 + 1.0) / (line_count.max(1) as f64 + 1.0),
                size,
                align: TextAlign::Start,
                color: color_for_line(line, index),
            },
        );
    }
    let list = builder.finish(
        cockpit::pfd::Screen::Pfd,
        vec![format!("menu text: {line_count} lines")],
    );
    (list, line_count)
}

/// Presentation-only colour choice. The strings themselves are never altered.
fn color_for_line(line: &str, index: usize) -> Color {
    let trimmed = line.trim_start();
    if trimmed.starts_with("===") {
        Color::Secondary
    } else if index <= 1
        || trimmed.starts_with("Available:")
        || trimmed.starts_with("Flight setup:")
        || trimmed.starts_with("Airports available")
        || trimmed.starts_with("Supported aircraft")
        || trimmed.starts_with("Enter a number")
    {
        Color::Accent
    } else {
        Color::Primary
    }
}
