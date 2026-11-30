//! Optional wgpu texture wrapper for [`MenuQuad`] (feature `gpu`).
//!
//! This is deliberately a small, self-contained helper: it owns the GPU
//! texture and the upload path, and exposes the `TextureView` for whichever
//! textured-quad pipeline the principal uses. It does not open a window, draw
//! a quad or mutate `UiState`.

use sim_types::SimError;

use super::MenuQuad;
use crate::backend::cockpit_textures::COCKPIT_SCREEN_FORMAT;

/// A GPU-resident copy of one menu texture.
pub struct MenuTexture {
    texture: wgpu::Texture,
    view: wgpu::TextureView,
    width: u32,
    height: u32,
    uploads: u64,
}

impl std::fmt::Debug for MenuTexture {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("MenuTexture")
            .field("width", &self.width)
            .field("height", &self.height)
            .field("uploads", &self.uploads)
            .field("format", &"Rgba8UnormSrgb")
            .finish_non_exhaustive()
    }
}

impl MenuTexture {
    /// Allocate a texture sized to `quad`. Call [`MenuTexture::upload`] before
    /// sampling it (the first frame may use `new` + `upload` together).
    pub fn new(device: &wgpu::Device, quad: &MenuQuad) -> Self {
        let (width, height) = quad.dimensions();
        let texture = device.create_texture(&wgpu::TextureDescriptor {
            label: Some("rendering-menu-texture"),
            size: wgpu::Extent3d {
                width: width.max(1),
                height: height.max(1),
                depth_or_array_layers: 1,
            },
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format: COCKPIT_SCREEN_FORMAT,
            usage: wgpu::TextureUsages::TEXTURE_BINDING | wgpu::TextureUsages::COPY_DST,
            view_formats: &[],
        });
        let view = texture.create_view(&wgpu::TextureViewDescriptor::default());
        Self { texture, view, width, height, uploads: 0 }
    }

    pub fn dimensions(&self) -> (u32, u32) {
        (self.width, self.height)
    }

    pub fn view(&self) -> &wgpu::TextureView {
        &self.view
    }

    pub fn texture(&self) -> &wgpu::Texture {
        &self.texture
    }

    /// Format every menu texture is uploaded as.
    pub fn format() -> wgpu::TextureFormat {
        COCKPIT_SCREEN_FORMAT
    }

    /// Number of successful uploads performed on this texture.
    pub fn uploads(&self) -> u64 {
        self.uploads
    }

    /// Upload the padded RGBA bytes. Fails loudly on a size/alignment mismatch
    /// instead of silently presenting stale or misaligned pixels.
    pub fn upload(&mut self, queue: &wgpu::Queue, quad: &MenuQuad) -> Result<(), SimError> {
        if !quad.is_gpu_ready() {
            return Err(SimError::InvalidConfiguration(
                "menu quad is not GPU-upload ready (bad size or row padding)".into(),
            ));
        }
        if quad.dimensions() != (self.width, self.height) {
            return Err(SimError::InvalidConfiguration(format!(
                "menu quad size {:?} does not match texture {}x{}",
                quad.dimensions(),
                self.width,
                self.height
            )));
        }
        queue.write_texture(
            wgpu::TexelCopyTextureInfo {
                texture: &self.texture,
                mip_level: 0,
                origin: wgpu::Origin3d::ZERO,
                aspect: wgpu::TextureAspect::All,
            },
            quad.rgba(),
            wgpu::TexelCopyBufferLayout {
                offset: 0,
                bytes_per_row: Some(quad.bytes_per_row()),
                rows_per_image: Some(quad.height_px()),
            },
            wgpu::Extent3d {
                width: quad.width_px(),
                height: quad.height_px(),
                depth_or_array_layers: 1,
            },
        );
        self.uploads += 1;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use ui::{Screen, UiState};

    #[test]
    fn menu_texture_uploads_padded_rgba_on_a_real_device() {
        // Headless adapter/device: no window and no display needed. Skips
        // truthfully when the host exposes no adapter.
        let instance = wgpu::Instance::new(wgpu::InstanceDescriptor {
            backends: wgpu::Backends::PRIMARY,
            ..wgpu::InstanceDescriptor::new_without_display_handle()
        });
        let Some(adapter) = pollster::block_on(instance.request_adapter(
            &wgpu::RequestAdapterOptions::default(),
        ))
        .ok()
        else {
            eprintln!("[menu] skipped GPU upload test: no adapter");
            return;
        };
        let (device, queue) = pollster::block_on(adapter.request_device(
            &wgpu::DeviceDescriptor::default(),
        ))
        .expect("device");

        let mut state = UiState::new();
        state.navigate(Screen::AircraftSelection).unwrap();
        state.navigate(Screen::FlightSetup).unwrap();
        let quad = super::super::render_menu_quad(&state);
        let mut texture = MenuTexture::new(&device, &quad);
        assert_eq!(texture.dimensions(), quad.dimensions());
        assert_eq!(MenuTexture::format(), COCKPIT_SCREEN_FORMAT);
        texture.upload(&queue, &quad).expect("menu upload");
        texture.upload(&queue, &quad).expect("repeat menu upload");
        assert_eq!(texture.uploads(), 2);

        // A differently sized quad must be rejected rather than uploading a
        // mismatched row stride into the existing texture.
        let smaller = super::super::MenuRenderer::new(64, 64).render_state(&state);
        assert!(texture.upload(&queue, &smaller).is_err());
    }
}
