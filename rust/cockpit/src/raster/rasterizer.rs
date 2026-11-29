//! Dependency-free software rasteriser for backend-neutral `DisplayList`s.
//!
//! Every item is mapped from normalised view space (`[0,1]`, origin top-left,
//! y down) onto a packed RGBA8 buffer. Geometry uses analytic coverage for
//! simple anti-aliasing; text uses the bundled 5x7 bitmap font. The renderer
//! is pure: it reads the display list and never touches `AircraftState`.
//!
//! Non-finite coordinates and widths are skipped rather than clamped into a
//! misleading shape. Non-square textures stretch the square view space; a
//! caller that wants an undistorted screen should request a square texture or
//! perform aspect correction in its own mapping.

use instruments::InstrumentData;
use sim_types::state::AircraftState;

use super::font::{glyph, GLYPH_H, GLYPH_W};
use super::texture::RgbaTexture;
use crate::pfd::display_list::{Color, DisplayItem, DisplayList, Screen, Shape, TextItem};

/// Texture edge used by the one-shot helpers and `Rasterizer::default()`.
///
/// This is a square texture, so the normalised `[0,1]` display view is drawn
/// without aspect distortion. Callers that need a different size (for example
/// to match a panel's own aspect ratio) should use [`render_screen_texture`]
/// or [`Rasterizer::new`] instead.
pub const DEFAULT_TEXTURE_SIZE: u32 = 1024;
/// Upper bound for a single texture dimension (memory-safety guard).
pub const MAX_TEXTURE_DIMENSION: u32 = 4096;
/// Row alignment in **bytes** required by `wgpu::Queue::write_texture` for a
/// multi-row upload. Pass this to [`RgbaTexture::padded_rgba`] and use the
/// returned stride as `bytes_per_row`; it is always a multiple of 256.
pub const GPU_ROW_ALIGNMENT: usize = 256;

/// Semantic-colour to RGBA8 mapping. This is a presentation choice, not a
/// certified Airbus palette; alert colours follow the display-list roles.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Palette {
    pub background: [u8; 4],
    pub primary: [u8; 4],
    pub secondary: [u8; 4],
    pub accent: [u8; 4],
    pub warning: [u8; 4],
    pub caution: [u8; 4],
    pub advisory: [u8; 4],
}

impl Palette {
    /// Dark glass cockpit palette: green-cyan main symbols, amber accents and
    /// distinct red/amber/cyan alert roles.
    pub const COCKPIT: Self = Self {
        background: [3, 11, 14, 255],
        primary: [92, 235, 186, 255],
        secondary: [66, 126, 138, 255],
        accent: [255, 205, 74, 255],
        warning: [255, 76, 76, 255],
        caution: [255, 168, 48, 255],
        advisory: [116, 194, 255, 255],
    };

    /// Maps a semantic role onto an opaque RGBA8 colour.
    pub fn color(self, role: Color) -> [u8; 4] {
        match role {
            Color::Primary => self.primary,
            Color::Secondary => self.secondary,
            Color::Accent => self.accent,
            Color::Warning => self.warning,
            Color::Caution => self.caution,
            Color::Advisory => self.advisory,
        }
    }
}

impl Default for Palette {
    fn default() -> Self {
        Self::COCKPIT
    }
}

/// State-free rasteriser. Reuse one instance to draw every frame into a new
/// texture; `render` allocates a fresh buffer each time, so it is safe to
/// hold old textures while a new frame is being produced.
#[derive(Clone, Debug)]
pub struct Rasterizer {
    width: u32,
    height: u32,
    palette: Palette,
}

impl Default for Rasterizer {
    fn default() -> Self {
        Self::new(DEFAULT_TEXTURE_SIZE, DEFAULT_TEXTURE_SIZE)
    }
}

impl Rasterizer {
    /// Creates a rasteriser for `width x height` textures. Dimensions are
    /// clamped to `1..=MAX_TEXTURE_DIMENSION`.
    pub fn new(width: u32, height: u32) -> Self {
        let clamp = |v: u32| v.clamp(1, MAX_TEXTURE_DIMENSION);
        Self {
            width: clamp(width),
            height: clamp(height),
            palette: Palette::COCKPIT,
        }
    }

    pub fn with_palette(mut self, palette: Palette) -> Self {
        self.palette = palette;
        self
    }

    pub fn palette(&self) -> Palette {
        self.palette
    }

    pub fn dimensions(&self) -> (u32, u32) {
        (self.width, self.height)
    }

    pub fn resize(&mut self, width: u32, height: u32) {
        let clamp = |v: u32| v.clamp(1, MAX_TEXTURE_DIMENSION);
        self.width = clamp(width);
        self.height = clamp(height);
    }

    /// Rasterises one display list into a fresh RGBA8 texture.
    pub fn render(&self, list: &DisplayList) -> RgbaTexture {
        let mut texture = RgbaTexture::new(self.width, self.height, self.palette.background);
        for item in &list.items {
            match item {
                DisplayItem::Shape(shape) => draw_shape(&mut texture, self.palette, shape),
                DisplayItem::Text(text) => draw_text(&mut texture, self.palette, text),
            }
        }
        texture
    }

    /// Rasterises a PFD straight from an `AircraftState` snapshot.
    pub fn render_pfd(&self, state: &AircraftState) -> RgbaTexture {
        self.render(&crate::pfd::render_pfd(state))
    }

    /// Rasterises an ND straight from an `AircraftState` snapshot.
    pub fn render_nd(&self, state: &AircraftState) -> RgbaTexture {
        self.render(&crate::nd::render_nd(state))
    }

    /// Rasterises an ECAM page straight from an `AircraftState` snapshot.
    pub fn render_ecam(&self, state: &AircraftState) -> RgbaTexture {
        self.render(&crate::ecam::render_ecam(state))
    }

    /// Rasterises any of the three screens from an existing instruments
    /// snapshot, using the same display-list renderers as the ASCII fallback.
    pub fn render_data(&self, data: &InstrumentData, screen: Screen) -> RgbaTexture {
        match screen {
            Screen::Pfd => self.render(&crate::pfd::render_pfd_data(data)),
            Screen::Nd => self.render(&crate::nd::render_nd_data(data)),
            Screen::Ecam => self.render(&crate::ecam::render_ecam_data(data)),
        }
    }
}

/// Convenience: one-shot rasterisation at the requested size.
pub fn render_display(list: &DisplayList, width: u32, height: u32) -> RgbaTexture {
    Rasterizer::new(width, height).render(list)
}

/// Rasterise the requested screen from a state snapshot at an explicit size.
///
/// This is the sized counterpart of the one-shot helpers below. Dimensions are
/// clamped by [`Rasterizer::new`] to `1..=MAX_TEXTURE_DIMENSION`; non-square
/// sizes stretch the square display view.
pub fn render_screen_texture(
    state: &AircraftState,
    screen: Screen,
    width: u32,
    height: u32,
) -> RgbaTexture {
    Rasterizer::new(width, height).render_data(&instruments::compute_instruments(state), screen)
}

/// Stable one-shot PFD entry point: state in, opaque RGBA8 texture out.
///
/// The texture is `DEFAULT_TEXTURE_SIZE` square and is a pure function of
/// `state`. This exact signature is part of the Phase 4 integration contract;
/// callers wanting a custom size should use [`render_screen_texture`].
pub fn render_pfd_texture(state: &AircraftState) -> RgbaTexture {
    render_screen_texture(state, Screen::Pfd, DEFAULT_TEXTURE_SIZE, DEFAULT_TEXTURE_SIZE)
}

/// Stable one-shot ND entry point. See [`render_pfd_texture`] for the contract.
pub fn render_nd_texture(state: &AircraftState) -> RgbaTexture {
    render_screen_texture(state, Screen::Nd, DEFAULT_TEXTURE_SIZE, DEFAULT_TEXTURE_SIZE)
}

/// Stable one-shot ECAM entry point. See [`render_pfd_texture`] for the contract.
pub fn render_ecam_texture(state: &AircraftState) -> RgbaTexture {
    render_screen_texture(state, Screen::Ecam, DEFAULT_TEXTURE_SIZE, DEFAULT_TEXTURE_SIZE)
}

// --- Geometry helpers -------------------------------------------------------

/// Normalised coordinate to pixel coordinate, rejecting non-finite input.
fn px(value: f64, size: u32) -> Option<f64> {
    if value.is_finite() {
        Some(value * size as f64)
    } else {
        None
    }
}

/// Normalised stroke width to pixels; negative and non-finite widths are
/// rejected so no shape silently turns into a filled blob.
fn stroke_px(value: f64, size: u32) -> Option<f64> {
    if value.is_finite() && value >= 0.0 {
        Some(value * size as f64)
    } else {
        None
    }
}

fn coverage(value: f64) -> f64 {
    value.clamp(0.0, 1.0)
}

fn draw_shape(texture: &mut RgbaTexture, palette: Palette, shape: &Shape) {
    match *shape {
        Shape::Line { x1, y1, x2, y2, color, width } => {
            if let (Some(x1), Some(y1), Some(x2), Some(y2), Some(w)) = (
                px(x1, texture.width()),
                px(y1, texture.height()),
                px(x2, texture.width()),
                px(y2, texture.height()),
                stroke_px(width, texture.width()),
            ) {
                draw_line(texture, x1, y1, x2, y2, w, palette.color(color));
            }
        }
        Shape::Rect { x, y, w, h, color, filled, width } => {
            if let (Some(x), Some(y), Some(w), Some(h), Some(stroke)) = (
                px(x, texture.width()),
                px(y, texture.height()),
                px(w, texture.width()),
                px(h, texture.height()),
                stroke_px(width, texture.width()),
            ) {
                draw_rect(texture, x, y, w, h, filled, stroke, palette.color(color));
            }
        }
        Shape::Circle { cx, cy, r, color, filled, width } => {
            if let (Some(cx), Some(cy), Some(r), Some(stroke)) = (
                px(cx, texture.width()),
                px(cy, texture.height()),
                px(r, texture.width()),
                stroke_px(width, texture.width()),
            ) {
                draw_circle(texture, cx, cy, r, filled, stroke, palette.color(color));
            }
        }
        Shape::Polyline { ref points, color, width } => {
            if let Some(w) = stroke_px(width, texture.width()) {
                let rgba = palette.color(color);
                for pair in points.windows(2) {
                    if let (Some(x1), Some(y1), Some(x2), Some(y2)) = (
                        px(pair[0].0, texture.width()),
                        px(pair[0].1, texture.height()),
                        px(pair[1].0, texture.width()),
                        px(pair[1].1, texture.height()),
                    ) {
                        draw_line(texture, x1, y1, x2, y2, w, rgba);
                    }
                }
            }
        }
        Shape::Arc { cx, cy, r, start_deg, end_deg, color, width } => {
            if let (Some(cx), Some(cy), Some(r), Some(stroke)) = (
                px(cx, texture.width()),
                px(cy, texture.height()),
                px(r, texture.width()),
                stroke_px(width, texture.width()),
            ) {
                if r > 0.0 && start_deg.is_finite() && end_deg.is_finite() {
                    draw_arc(
                        texture,
                        cx,
                        cy,
                        r,
                        start_deg,
                        end_deg,
                        stroke,
                        palette.color(color),
                    );
                }
            }
        }
    }
}

fn draw_line(
    texture: &mut RgbaTexture,
    x1: f64,
    y1: f64,
    x2: f64,
    y2: f64,
    width: f64,
    color: [u8; 4],
) {
    let half = (width * 0.5).max(0.25);
    let margin = half + 1.0;
    let min_x = x1.min(x2) - margin;
    let max_x = x1.max(x2) + margin;
    let min_y = y1.min(y2) - margin;
    let max_y = y1.max(y2) + margin;
    let vx = x2 - x1;
    let vy = y2 - y1;
    let len2 = vx * vx + vy * vy;

    for y in bounds(min_y, max_y, texture.height()) {
        for x in bounds(min_x, max_x, texture.width()) {
            let sx = x as f64 + 0.5;
            let sy = y as f64 + 0.5;
            let t = if len2 > 0.0 {
                (((sx - x1) * vx + (sy - y1) * vy) / len2).clamp(0.0, 1.0)
            } else {
                0.0
            };
            let dx = sx - (x1 + t * vx);
            let dy = sy - (y1 + t * vy);
            let dist = (dx * dx + dy * dy).sqrt();
            texture.blend(x, y, color, coverage(half + 0.5 - dist));
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn draw_rect(
    texture: &mut RgbaTexture,
    x: f64,
    y: f64,
    w: f64,
    h: f64,
    filled: bool,
    width: f64,
    color: [u8; 4],
) {
    let left = x.min(x + w);
    let right = x.max(x + w);
    let top = y.min(y + h);
    let bottom = y.max(y + h);
    if filled {
        for py in bounds(top - 1.0, bottom + 1.0, texture.height()) {
            let cy = py as f64 + 0.5;
            let cover_y = coverage(cy - top + 0.5) * coverage(bottom - cy + 0.5);
            if cover_y <= 0.0 {
                continue;
            }
            for px in bounds(left - 1.0, right + 1.0, texture.width()) {
                let cx = px as f64 + 0.5;
                let cover_x = coverage(cx - left + 0.5) * coverage(right - cx + 0.5);
                texture.blend(px, py, color, cover_x * cover_y);
            }
        }
    } else {
        let stroke = width.max(0.5);
        draw_line(texture, left, top, right, top, stroke, color);
        draw_line(texture, right, top, right, bottom, stroke, color);
        draw_line(texture, right, bottom, left, bottom, stroke, color);
        draw_line(texture, left, bottom, left, top, stroke, color);
    }
}

fn draw_circle(
    texture: &mut RgbaTexture,
    cx: f64,
    cy: f64,
    r: f64,
    filled: bool,
    width: f64,
    color: [u8; 4],
) {
    if r <= 0.0 {
        return;
    }
    let half = width * 0.5;
    let margin = r + half.max(0.5) + 1.0;
    for y in bounds(cy - margin, cy + margin, texture.height()) {
        for x in bounds(cx - margin, cx + margin, texture.width()) {
            let dx = x as f64 + 0.5 - cx;
            let dy = y as f64 + 0.5 - cy;
            let dist = (dx * dx + dy * dy).sqrt();
            let cov = if filled {
                coverage(r + 0.5 - dist)
            } else {
                coverage(half.max(0.25) + 0.5 - (dist - r).abs())
            };
            texture.blend(x, y, color, cov);
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn draw_arc(
    texture: &mut RgbaTexture,
    cx: f64,
    cy: f64,
    r: f64,
    start_deg: f64,
    end_deg: f64,
    width: f64,
    color: [u8; 4],
) {
    // Positive clockwise sweep. `rem_euclid` avoids unbounded loops for very
    // large or negative inputs; an empty sweep is drawn as a full circle.
    let mut span = (end_deg - start_deg).rem_euclid(360.0);
    if span <= 0.0 {
        span = 360.0;
    }
    // Angle is clockwise from screen-up, matching the display-list contract.
    let steps = (span.to_radians() * r).ceil().clamp(1.0, 4096.0) as usize;
    let mut previous = None;
    for i in 0..=steps {
        let angle = (start_deg + span * i as f64 / steps as f64).to_radians();
        let point = (cx + r * angle.sin(), cy - r * angle.cos());
        if let Some((px, py)) = previous {
            draw_line(texture, px, py, point.0, point.1, width.max(0.5), color);
        }
        previous = Some(point);
    }
}

/// Inclusive pixel range for a geometric span, clipped to the texture.
fn bounds(min: f64, max: f64, size: u32) -> std::ops::Range<isize> {
    let lo = min.floor() as isize;
    let hi = max.ceil() as isize;
    (lo.max(0))..(hi.min(size as isize))
}

// --- Text -------------------------------------------------------------------

fn draw_text(texture: &mut RgbaTexture, palette: Palette, item: &TextItem) {
    let layout = &item.layout;
    let cell_h = fit_cell(layout.size, texture.height());
    if cell_h <= 0.0 {
        return;
    }
    let anchor_x = match px(layout.x, texture.width()) {
        Some(v) => v,
        None => return,
    };
    let top = match px(layout.y, texture.height()) {
        Some(v) => v,
        None => return,
    };

    // 5x7 font cells are taller than they are wide; a small advance adds
    // breathing room between glyphs. Both are presentation choices.
    let cell_w = (cell_h * GLYPH_W as f64 / GLYPH_H as f64).max(1.0);
    let advance = cell_w * 1.12;
    let bytes: Vec<u8> = item.text.bytes().map(|b| b.to_ascii_uppercase()).collect();
    let total_w = bytes.len() as f64 * advance - (advance - cell_w);
    let left = match layout.align {
        crate::pfd::display_list::TextAlign::Start => anchor_x,
        crate::pfd::display_list::TextAlign::Center => anchor_x - total_w * 0.5,
        crate::pfd::display_list::TextAlign::End => anchor_x - total_w,
    };
    let color = palette.color(layout.color);
    let unit_w = cell_w / GLYPH_W as f64;
    let unit_h = cell_h / GLYPH_H as f64;

    for (index, byte) in bytes.iter().enumerate() {
        let rows = glyph(*byte).or_else(|| glyph(b'?')).expect("font has a fallback glyph");
        let glyph_left = left + index as f64 * advance;
        for (row, bits) in rows.iter().enumerate() {
            for col in 0..GLYPH_W {
                if bits & (1 << (GLYPH_W - 1 - col)) == 0 {
                    continue;
                }
                let x0 = (glyph_left + col as f64 * unit_w).floor() as isize;
                let x1 = (glyph_left + (col + 1) as f64 * unit_w).ceil() as isize;
                let y0 = (top + row as f64 * unit_h).floor() as isize;
                let y1 = (top + (row + 1) as f64 * unit_h).ceil() as isize;
                for y in y0.max(0)..y1.min(texture.height() as isize) {
                    for x in x0.max(0)..x1.min(texture.width() as isize) {
                        texture.blend(x, y, color, 1.0);
                    }
                }
            }
        }
    }
}

fn fit_cell(size: f64, pixels: u32) -> f64 {
    if !size.is_finite() || size <= 0.0 {
        return 0.0;
    }
    (size * pixels as f64).round().clamp(1.0, 256.0)
}
