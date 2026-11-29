//! Packed RGBA8 frame buffer produced by the cockpit software rasteriser.
//!
//! The buffer is row-major, top-to-bottom, four bytes per pixel in `R,G,B,A`
//! order and always fully opaque. That is exactly the layout expected by a
//! `Rgba8Unorm` / `Rgba8UnormSrgb` GPU texture; [`RgbaTexture::padded_rgba`]
//! additionally produces the row-aligned copy some upload APIs require.

/// Bytes per pixel in a cockpit display texture.
pub const BYTES_PER_PIXEL: usize = 4;

/// A dense RGBA8 texture. Every pixel is opaque; no external crate is needed
/// to interpret or upload it.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct RgbaTexture {
    width: u32,
    height: u32,
    pixels: Vec<u8>,
}

impl RgbaTexture {
    /// Allocates a texture filled with one RGBA colour. Zero-sized requests
    /// are clamped to one pixel so the buffer is never empty.
    pub fn new(width: u32, height: u32, fill: [u8; BYTES_PER_PIXEL]) -> Self {
        let width = width.max(1);
        let height = height.max(1);
        let mut pixels = vec![0u8; width as usize * height as usize * BYTES_PER_PIXEL];
        for pixel in pixels.as_chunks_mut::<BYTES_PER_PIXEL>().0 {
            pixel.copy_from_slice(&fill);
        }
        Self { width, height, pixels }
    }

    pub fn width(&self) -> u32 {
        self.width
    }

    pub fn height(&self) -> u32 {
        self.height
    }

    pub fn dimensions(&self) -> (u32, u32) {
        (self.width, self.height)
    }

    /// Borrow the tightly packed RGBA bytes (length `width * height * 4`).
    pub fn as_rgba(&self) -> &[u8] {
        &self.pixels
    }

    /// Take ownership of the tightly packed RGBA bytes.
    pub fn into_rgba(self) -> Vec<u8> {
        self.pixels
    }

    /// Tight row stride in bytes.
    pub fn bytes_per_row(&self) -> usize {
        self.width as usize * BYTES_PER_PIXEL
    }

    /// Copy into a buffer whose row stride (in **bytes**) is rounded up to
    /// `alignment`.
    ///
    /// This is the GPU-upload form of the texture. `wgpu::Queue::write_texture`
    /// requires `bytes_per_row` to be a multiple of 256 when more than one row
    /// is written, so pass [`GPU_ROW_ALIGNMENT`](super::GPU_ROW_ALIGNMENT) (256)
    /// for that case and upload the returned slice with the padded stride:
    ///
    /// ```ignore
    /// let bytes = tex.padded_rgba(GPU_ROW_ALIGNMENT);
    /// let bytes_per_row = ((tex.bytes_per_row() + GPU_ROW_ALIGNMENT - 1)
    ///     / GPU_ROW_ALIGNMENT) * GPU_ROW_ALIGNMENT;
    /// queue.write_texture(
    ///     wgpu::ImageCopyTexture {
    ///         texture: &gpu_tex, mip_level: 0,
    ///         origin: wgpu::Origin3d::ZERO, aspect: wgpu::TextureAspect::All,
    ///     },
    ///     &bytes,
    ///     wgpu::ImageDataLayout {
    ///         offset: 0, bytes_per_row: Some(bytes_per_row as u32), rows_per_image: None,
    ///     },
    ///     wgpu::Extent3d {
    ///         width: tex.width(), height: tex.height(), depth_or_array_layers: 1,
    ///     },
    /// );
    /// ```
    ///
    /// The tight (unpadded) bytes remain available through [`Self::as_rgba`]
    /// and are preferable for a single-row or already-aligned upload.
    pub fn padded_rgba(&self, alignment: usize) -> Vec<u8> {
        let alignment = alignment.max(1);
        let tight = self.bytes_per_row();
        let padded = tight.div_ceil(alignment) * alignment;
        let mut out = vec![0u8; padded * self.height as usize];
        for row in 0..self.height as usize {
            let src = row * tight;
            let dst = row * padded;
            out[dst..dst + tight].copy_from_slice(&self.pixels[src..src + tight]);
        }
        out
    }

    /// One pixel, or `None` outside the texture.
    pub fn pixel(&self, x: u32, y: u32) -> Option<[u8; BYTES_PER_PIXEL]> {
        if x >= self.width || y >= self.height {
            return None;
        }
        let i = (y as usize * self.width as usize + x as usize) * BYTES_PER_PIXEL;
        Some([
            self.pixels[i],
            self.pixels[i + 1],
            self.pixels[i + 2],
            self.pixels[i + 3],
        ])
    }

    /// Number of pixels whose RGBA bytes differ from another texture of the
    /// same size. Used by the state-sensitivity tests; also handy for a
    /// caller checking whether a frame actually changed.
    pub fn diff_pixels(&self, other: &RgbaTexture) -> usize {
        assert_eq!(self.dimensions(), other.dimensions(), "texture sizes differ");
        self.pixels
            .as_chunks::<BYTES_PER_PIXEL>()
            .0
            .iter()
            .zip(other.pixels.as_chunks::<BYTES_PER_PIXEL>().0.iter())
            .filter(|(a, b)| a != b)
            .count()
    }

    /// Number of pixels that differ from a flat background colour.
    pub fn pixels_other_than(&self, background: [u8; BYTES_PER_PIXEL]) -> usize {
        self.pixels
            .as_chunks::<BYTES_PER_PIXEL>()
            .0
            .iter()
            .filter(|p| **p != background)
            .count()
    }

    /// Source-over blend of one covered pixel. Coverage is clamped to `[0,1]`;
    /// alpha stays 255 because a cockpit screen is an opaque surface.
    pub(crate) fn blend(
        &mut self,
        x: isize,
        y: isize,
        color: [u8; BYTES_PER_PIXEL],
        coverage: f64,
    ) {
        if coverage <= 0.0 || x < 0 || y < 0 {
            return;
        }
        if x >= self.width as isize || y >= self.height as isize {
            return;
        }
        let coverage = coverage.clamp(0.0, 1.0);
        let i = (y as usize * self.width as usize + x as usize) * BYTES_PER_PIXEL;
        let alpha = coverage * color[3] as f64 / 255.0;
        for channel in 0..3 {
            let dst = self.pixels[i + channel] as f64;
            self.pixels[i + channel] =
                (color[channel] as f64 * alpha + dst * (1.0 - alpha)).round() as u8;
        }
        self.pixels[i + 3] = 255;
    }
}
