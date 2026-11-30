//! Deterministic procedural RGBA8 texture atlas for scene materials.
//!
//! No image crate, no file I/O, no RNG seed and no wall clock: [`atlas()`] is a
//! pure function of the constants below, so two calls return byte-identical
//! pixels. The atlas is a **CPU data descriptor** like the meshes: a backend
//! must still upload it as a texture and sample it; nothing here rasterises a
//! triangle.
//!
//! # Fidelity / provenance
//!
//! Every cell is **placeholder/procedural**, not Airbus artwork or an airport
//! survey. The livery is deliberately a plain white/grey scheme, nacelles are
//! brushed grey, winglets are pale grey, and the pavement cells are speckled
//! grey with simple periodic joint/streak patterns. Patterns repeat on a
//! 16-pixel block so a tiled cell has no seam at its 128-pixel edges.
//!
//! The three cockpit *display* slots (PFD/ND/ECAM) are intentionally **not**
//! cells here: they carry live B1 raster textures and remain documented stubs
//! in [`super::cockpit`].

/// Stable id reported in every material binding, so a backend can cache one
/// uploaded texture for a whole scene.
pub const ATLAS_ID: &str = "scene-procedural-v1";
/// Side length of one square atlas cell, in pixels.
pub const CELL_SIZE_PX: u32 = 128;
/// Cells per atlas row and column.
pub const ATLAS_GRID: u32 = 4;
/// Atlas edge in pixels (`CELL_SIZE_PX * ATLAS_GRID`).
pub const ATLAS_SIZE_PX: u32 = CELL_SIZE_PX * ATLAS_GRID;

pub const CELL_LIVERY_WHITE: &str = "livery-white";
pub const CELL_LIVERY_GREY: &str = "livery-grey";
pub const CELL_NACELLE: &str = "nacelle";
pub const CELL_WINGLET: &str = "winglet";
pub const CELL_RUNWAY: &str = "runway";
pub const CELL_ASPHALT: &str = "asphalt";
pub const CELL_TAXIWAY: &str = "taxiway";
pub const CELL_CONCRETE: &str = "concrete";
pub const CELL_TERRAIN: &str = "terrain";
pub const CELL_COCKPIT_PANEL: &str = "cockpit-panel";
pub const CELL_COCKPIT_TRIM: &str = "cockpit-trim";
pub const CELL_COCKPIT_METAL: &str = "cockpit-metal";
pub const CELL_COCKPIT_LABEL: &str = "cockpit-label";
pub const CELL_PAINT_WHITE: &str = "paint-white";
pub const CELL_PAINT_YELLOW: &str = "paint-yellow";
pub const CELL_PAINT_RED: &str = "paint-red";

/// One named atlas cell, addressed by grid column/row (row 0 is texture top).
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct AtlasCell {
    pub name: &'static str,
    pub column: u32,
    pub row: u32,
}

impl AtlasCell {
    /// Normalised `[u0, v0, u1, v1]` rectangle of this cell in the atlas.
    pub const fn rect(self) -> [f32; 4] {
        let step = 1.0 / ATLAS_GRID as f32;
        [self.column as f32 * step, self.row as f32 * step,
         (self.column as f32 + 1.0) * step, (self.row as f32 + 1.0) * step]
    }

    /// Pixel rectangle `[x0, y0, x1, y1)` of this cell in the atlas image.
    pub const fn pixel_rect(self) -> [u32; 4] {
        [self.column * CELL_SIZE_PX, self.row * CELL_SIZE_PX,
         (self.column + 1) * CELL_SIZE_PX, (self.row + 1) * CELL_SIZE_PX]
    }
}

/// All atlas cells in row-major order, one per grid slot.
pub const CELLS: [AtlasCell; 16] = [
    AtlasCell { name: CELL_LIVERY_WHITE, column: 0, row: 0 },
    AtlasCell { name: CELL_LIVERY_GREY, column: 1, row: 0 },
    AtlasCell { name: CELL_NACELLE, column: 2, row: 0 },
    AtlasCell { name: CELL_WINGLET, column: 3, row: 0 },
    AtlasCell { name: CELL_RUNWAY, column: 0, row: 1 },
    AtlasCell { name: CELL_ASPHALT, column: 1, row: 1 },
    AtlasCell { name: CELL_TAXIWAY, column: 2, row: 1 },
    AtlasCell { name: CELL_CONCRETE, column: 3, row: 1 },
    AtlasCell { name: CELL_TERRAIN, column: 0, row: 2 },
    AtlasCell { name: CELL_COCKPIT_PANEL, column: 1, row: 2 },
    AtlasCell { name: CELL_COCKPIT_TRIM, column: 2, row: 2 },
    AtlasCell { name: CELL_COCKPIT_METAL, column: 3, row: 2 },
    AtlasCell { name: CELL_COCKPIT_LABEL, column: 0, row: 3 },
    AtlasCell { name: CELL_PAINT_WHITE, column: 1, row: 3 },
    AtlasCell { name: CELL_PAINT_YELLOW, column: 2, row: 3 },
    AtlasCell { name: CELL_PAINT_RED, column: 3, row: 3 },
];

/// Exact-name lookup for a cell descriptor.
pub fn cell(name: &str) -> Option<AtlasCell> {
    CELLS.iter().copied().find(|c| c.name == name)
}

/// Exact-name lookup for the normalised UV rectangle of a cell.
pub fn uv_rect(name: &str) -> Option<[f32; 4]> { cell(name).map(AtlasCell::rect) }

/// The atlas binding carried by a [`super::Material`].
#[derive(Clone, Debug, PartialEq)]
pub struct TextureBinding {
    /// Id of the atlas image the backend should upload once.
    pub atlas: &'static str,
    /// Exact cell name (also the key for [`cell`] / [`uv_rect`]).
    pub cell: &'static str,
    /// Cached normalised UV rectangle, copied into every bound mesh's UVs.
    pub uv_rect: [f32; 4],
}

impl TextureBinding {
    /// Bind a known cell; panics only on a programmer error (unknown constant).
    pub fn new(cell_name: &'static str) -> Self {
        let uv_rect = uv_rect(cell_name).expect("known procedural atlas cell");
        Self { atlas: ATLAS_ID, cell: cell_name, uv_rect }
    }
}

/// Generated RGBA8 atlas pixels plus their cell descriptors.
#[derive(Clone, Debug, PartialEq)]
pub struct TextureAtlas {
    pub id: &'static str,
    pub width_px: u32,
    pub height_px: u32,
    pub cells: Vec<AtlasCell>,
    /// Row-major RGBA bytes, `width_px * height_px * 4` long.
    pub rgba: Vec<u8>,
}

impl TextureAtlas {
    /// Read one pixel from a cell, in cell-local coordinates.
    pub fn pixel(&self, cell_name: &str, x: u32, y: u32) -> Option<[u8; 4]> {
        let c = cell(cell_name)?;
        if x >= CELL_SIZE_PX || y >= CELL_SIZE_PX { return None; }
        let [x0, y0, _, _] = c.pixel_rect();
        let i = ((y0 + y) * ATLAS_SIZE_PX + x0 + x) as usize * 4;
        Some([self.rgba[i], self.rgba[i + 1], self.rgba[i + 2], self.rgba[i + 3]])
    }
}

/// 16 x 16 repeating deterministic speckle (tileable across cell edges).
fn speckle(x: u32, y: u32) -> f32 {
    let bx = x % 16;
    let by = y % 16;
    let mut h = bx.wrapping_mul(3_747_613_933) ^ by.wrapping_mul(668_265_263) ^ 0x9e37_79b9;
    h ^= h >> 13;
    h = h.wrapping_mul(1_274_126_177);
    h ^= h >> 16;
    (h & 0xff) as f32 / 255.0
}

fn byte(v: f32) -> u8 { v.round().clamp(0.0, 255.0) as u8 }

/// One cell pixel. All patterns use integer-frequency waves or a 16-pixel
/// repeating block, so opposite edges of a cell agree when the UVs tile.
fn tile_pixel(cell_name: &str, x: u32, y: u32) -> [u8; 4] {
    let u = x as f32 / CELL_SIZE_PX as f32;
    let v = y as f32 / CELL_SIZE_PX as f32;
    let n = speckle(x, y);
    let wave = |freq: u32, coord: f32| {
        (std::f64::consts::TAU * freq as f64 * coord as f64).sin() as f32
    };
    let edge = u < 0.02 || u > 0.98 || v < 0.02 || v > 0.98;
    let rgb = match cell_name {
        CELL_LIVERY_WHITE => [232.0 + 6.0 * n, 235.0 + 5.0 * n, 237.0 + 5.0 * n],
        CELL_LIVERY_GREY => [150.0 + 8.0 * n, 155.0 + 8.0 * n, 160.0 + 8.0 * n],
        CELL_NACELLE => {
            let b = 6.0 * wave(4, u);
            [110.0 + b + 7.0 * n, 116.0 + b + 7.0 * n, 124.0 + b + 7.0 * n]
        }
        CELL_WINGLET => {
            let b = 5.0 * wave(2, u);
            [220.0 + b + 5.0 * n, 224.0 + b + 5.0 * n, 228.0 + b + 5.0 * n]
        }
        CELL_RUNWAY => {
            let streak = 5.0 * wave(8, v);
            [60.0 + 10.0 * n + streak, 63.0 + 10.0 * n + streak, 66.0 + 10.0 * n + streak]
        }
        CELL_ASPHALT => [70.0 + 12.0 * n, 73.0 + 12.0 * n, 76.0 + 12.0 * n],
        CELL_TAXIWAY => {
            let joint = if u < 0.01 || u > 0.99 { 8.0 } else { 0.0 };
            [76.0 + 12.0 * n - joint, 79.0 + 12.0 * n - joint, 80.0 + 12.0 * n - joint]
        }
        CELL_CONCRETE => {
            let joint = if edge { 12.0 } else { 0.0 };
            [132.0 + 10.0 * n - joint, 133.0 + 10.0 * n - joint, 130.0 + 10.0 * n - joint]
        }
        CELL_TERRAIN => [92.0 + 18.0 * n, 104.0 + 18.0 * n, 78.0 + 18.0 * n],
        CELL_COCKPIT_PANEL => {
            let grid = if edge { 9.0 } else { 0.0 };
            [46.0 + 6.0 * n - grid, 50.0 + 6.0 * n - grid, 54.0 + 6.0 * n - grid]
        }
        CELL_COCKPIT_TRIM => [26.0 + 6.0 * n, 29.0 + 6.0 * n, 32.0 + 6.0 * n],
        CELL_COCKPIT_METAL => {
            let brushed = 6.0 * wave(16, u);
            [100.0 + brushed + 6.0 * n, 106.0 + brushed + 6.0 * n, 112.0 + brushed + 6.0 * n]
        }
        CELL_COCKPIT_LABEL => {
            let border = if edge { 55.0 } else { 0.0 };
            [180.0 + 6.0 * n - border, 192.0 + 6.0 * n - border, 198.0 + 6.0 * n - border]
        }
        CELL_PAINT_WHITE => [232.0 + 4.0 * n, 233.0 + 4.0 * n, 230.0 + 4.0 * n],
        CELL_PAINT_YELLOW => [225.0 + 4.0 * n, 178.0 + 4.0 * n, 30.0 + 4.0 * n],
        CELL_PAINT_RED => [150.0 + 4.0 * n, 45.0 + 4.0 * n, 40.0 + 4.0 * n],
        _ => [0.0, 0.0, 0.0],
    };
    [byte(rgb[0]), byte(rgb[1]), byte(rgb[2]), 255]
}

/// Build the full atlas. Pure and deterministic; safe to call every frame,
/// though a backend should upload the result once and reuse it.
pub fn atlas() -> TextureAtlas {
    let mut rgba = vec![0u8; (ATLAS_SIZE_PX * ATLAS_SIZE_PX * 4) as usize];
    for c in &CELLS {
        let [x0, y0, _, _] = c.pixel_rect();
        for y in 0..CELL_SIZE_PX {
            for x in 0..CELL_SIZE_PX {
                let dst = ((y0 + y) * ATLAS_SIZE_PX + x0 + x) as usize * 4;
                rgba[dst..dst + 4].copy_from_slice(&tile_pixel(c.name, x, y));
            }
        }
    }
    TextureAtlas {
        id: ATLAS_ID,
        width_px: ATLAS_SIZE_PX,
        height_px: ATLAS_SIZE_PX,
        cells: CELLS.to_vec(),
        rgba,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::BTreeSet;

    #[test]
    fn atlas_is_deterministic_sized_and_opaque() {
        let a = atlas();
        assert_eq!(a, atlas(), "atlas generation must be bit-identical");
        assert_eq!(a.id, ATLAS_ID);
        assert_eq!((a.width_px, a.height_px), (512, 512));
        assert_eq!(a.rgba.len(), 512 * 512 * 4);
        assert_eq!(a.cells.len(), 16);
        assert!(a.rgba.iter().skip(3).step_by(4).all(|v| *v == 255), "every pixel is opaque");
        assert_eq!(a.pixel(CELL_LIVERY_WHITE, 0, 0), Some(tile_pixel(CELL_LIVERY_WHITE, 0, 0)));
    }

    #[test]
    fn cells_are_unique_and_tile_the_atlas_without_overlap() {
        let names: BTreeSet<&str> = CELLS.iter().map(|c| c.name).collect();
        assert_eq!(names.len(), CELLS.len(), "duplicate cell name");
        let mut seen = BTreeSet::new();
        for (i, c) in CELLS.iter().enumerate() {
            assert_eq!(c.column, (i % ATLAS_GRID as usize) as u32);
            assert_eq!(c.row, (i / ATLAS_GRID as usize) as u32);
            assert_eq!(c.rect(), uv_rect(c.name).unwrap());
            let [x0, y0, x1, y1] = c.pixel_rect();
            assert_eq!((x1 - x0, y1 - y0), (CELL_SIZE_PX, CELL_SIZE_PX));
            for y in y0..y1 {
                for x in x0..x1 {
                    assert!(seen.insert((x, y)), "cell {} overlaps another", c.name);
                }
            }
        }
        assert_eq!(seen.len(), (ATLAS_SIZE_PX * ATLAS_SIZE_PX) as usize, "cells must cover the atlas");
        assert!(cell("not-a-cell").is_none());
        assert!(uv_rect("LIVERY-WHITE").is_none(), "cell names are exact");
    }

    #[test]
    fn procedural_cells_have_expected_tones_and_variation() {
        let a = atlas();
        let mean = |name: &str| -> [f32; 3] {
            let mut sum = [0.0; 3];
            for y in 0..CELL_SIZE_PX {
                for x in 0..CELL_SIZE_PX {
                    let p = a.pixel(name, x, y).unwrap();
                    for k in 0..3 { sum[k] += p[k] as f32; }
                }
            }
            sum.map(|s| s / (CELL_SIZE_PX * CELL_SIZE_PX) as f32)
        };
        let white = mean(CELL_LIVERY_WHITE);
        let grey = mean(CELL_LIVERY_GREY);
        let panel = mean(CELL_COCKPIT_PANEL);
        let label = mean(CELL_COCKPIT_LABEL);
        let runway = mean(CELL_RUNWAY);
        let concrete = mean(CELL_CONCRETE);
        assert!(white[0] > grey[0] + 50.0, "white livery must be brighter than grey");
        assert!(grey[0] > panel[0] + 60.0, "belly grey must be brighter than cockpit panel");
        assert!(label[0] > panel[0] + 80.0, "label cells must be legible on panels");
        assert!(concrete[0] > runway[0] + 40.0, "apron concrete brighter than runway");
        let yellow = mean(CELL_PAINT_YELLOW);
        assert!(yellow[0] > yellow[2] + 100.0, "yellow paint must be yellow");
        let p0 = a.pixel(CELL_ASPHALT, 3, 5).unwrap();
        let p1 = a.pixel(CELL_ASPHALT, 9, 11).unwrap();
        assert_ne!(p0, p1, "asphalt must have procedural speckle");
        assert_eq!(a.pixel(CELL_LIVERY_WHITE, CELL_SIZE_PX, 0), None);
    }

    #[test]
    fn bindings_are_exact_and_stable() {
        for c in &CELLS {
            let b = TextureBinding::new(c.name);
            assert_eq!(b.atlas, ATLAS_ID);
            assert_eq!(b.cell, c.name);
            assert_eq!(b.uv_rect, c.rect());
            assert_eq!(b.uv_rect, uv_rect(c.name).unwrap());
        }
        assert_eq!(TextureBinding::new(CELL_NACELLE), TextureBinding::new(CELL_NACELLE));
        let b0 = TextureBinding::new(CELL_NACELLE);
        let b1 = TextureBinding::new(CELL_WINGLET);
        assert_ne!(b0.uv_rect, b1.uv_rect, "different cells must not share UV space");
    }
}
