//! GPU upload of A2's procedural material atlas (feature `gpu`).
//!
//! A2's [`crate::scene::texture::atlas`] is a deterministic CPU-side RGBA8
//! descriptor. This module uploads it exactly once into an `Rgba8UnormSrgb`
//! texture and exposes a bind group (group 2 of the shaded scene pipeline) so
//! every A2 material with a `TextureBinding` can be sampled from its already
//! remapped UVs. Materials without a binding (sky, screens, lights) keep their
//! baked vertex colours.
//!
//! Fidelity: the atlas is A2's procedural placeholder artwork, not airline
//! livery. No mipmaps, anisotropy or HDR decoding are applied.

use crate::scene::texture::{atlas, TextureAtlas, ATLAS_ID};

/// Format of the uploaded atlas (matches B1 cockpit textures).
pub const ATLAS_FORMAT: wgpu::TextureFormat = wgpu::TextureFormat::Rgba8UnormSrgb;
/// wgpu row alignment used for the upload.
const ROW_ALIGNMENT: usize = 256;

/// Pad A2's tight atlas rows and return `(bytes, stride)`.
pub fn padded_atlas_bytes(atlas: &TextureAtlas) -> (Vec<u8>, u32) {
    let tight = atlas.width_px as usize * 4;
    let stride = tight.div_ceil(ROW_ALIGNMENT) * ROW_ALIGNMENT;
    let mut out = vec![0_u8; stride * atlas.height_px as usize];
    for row in 0..atlas.height_px as usize {
        let src = row * tight;
        let dst = row * stride;
        out[dst..dst + tight].copy_from_slice(&atlas.rgba[src..src + tight]);
    }
    (out, stride as u32)
}

/// Owns the uploaded A2 atlas and its sampler/bind group.
pub struct SceneTextures {
    texture: wgpu::Texture,
    #[allow(dead_code)] // kept alive through `view` / bind group; label source
    view: wgpu::TextureView,
    #[allow(dead_code)] // sampler is owned by the bind group
    sampler: wgpu::Sampler,
    layout: wgpu::BindGroupLayout,
    bind_group: wgpu::BindGroup,
    width: u32,
    height: u32,
}

impl std::fmt::Debug for SceneTextures {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("SceneTextures")
            .field("width", &self.width)
            .field("height", &self.height)
            .field("atlas", &ATLAS_ID)
            .field("format", &"Rgba8UnormSrgb")
            .finish_non_exhaustive()
    }
}

impl SceneTextures {
    /// Generate A2's atlas, create the GPU texture and upload it once.
    pub fn new(device: &wgpu::Device, queue: &wgpu::Queue) -> Self {
        let source = atlas();
        let width = source.width_px;
        let height = source.height_px;
        let (bytes, stride) = padded_atlas_bytes(&source);
        let texture = device.create_texture(&wgpu::TextureDescriptor {
            label: Some("a2-material-atlas"),
            size: wgpu::Extent3d { width, height, depth_or_array_layers: 1 },
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format: ATLAS_FORMAT,
            usage: wgpu::TextureUsages::TEXTURE_BINDING | wgpu::TextureUsages::COPY_DST,
            view_formats: &[],
        });
        queue.write_texture(
            wgpu::TexelCopyTextureInfo {
                texture: &texture,
                mip_level: 0,
                origin: wgpu::Origin3d::ZERO,
                aspect: wgpu::TextureAspect::All,
            },
            &bytes,
            wgpu::TexelCopyBufferLayout {
                offset: 0,
                bytes_per_row: Some(stride),
                rows_per_image: Some(height),
            },
            wgpu::Extent3d { width, height, depth_or_array_layers: 1 },
        );
        let view = texture.create_view(&wgpu::TextureViewDescriptor::default());
        let sampler = device.create_sampler(&wgpu::SamplerDescriptor {
            label: Some("a2-atlas-sampler"),
            address_mode_u: wgpu::AddressMode::ClampToEdge,
            address_mode_v: wgpu::AddressMode::ClampToEdge,
            mag_filter: wgpu::FilterMode::Linear,
            min_filter: wgpu::FilterMode::Linear,
            mipmap_filter: wgpu::MipmapFilterMode::Nearest,
            ..Default::default()
        });
        let layout = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("a2-atlas-bgl"),
            entries: &[
                wgpu::BindGroupLayoutEntry {
                    binding: 0,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Texture {
                        sample_type: wgpu::TextureSampleType::Float { filterable: true },
                        view_dimension: wgpu::TextureViewDimension::D2,
                        multisampled: false,
                    },
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 1,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Sampler(wgpu::SamplerBindingType::Filtering),
                    count: None,
                },
            ],
        });
        let bind_group = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("a2-atlas-bg"),
            layout: &layout,
            entries: &[
                wgpu::BindGroupEntry {
                    binding: 0,
                    resource: wgpu::BindingResource::TextureView(&view),
                },
                wgpu::BindGroupEntry {
                    binding: 1,
                    resource: wgpu::BindingResource::Sampler(&sampler),
                },
            ],
        });
        Self { texture, view, sampler, layout, bind_group, width, height }
    }

    pub fn dimensions(&self) -> (u32, u32) {
        (self.width, self.height)
    }

    pub fn layout(&self) -> &wgpu::BindGroupLayout {
        &self.layout
    }

    pub fn bind_group(&self) -> &wgpu::BindGroup {
        &self.bind_group
    }

    pub fn texture(&self) -> &wgpu::Texture {
        &self.texture
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn atlas_upload_is_padded_deterministic_and_matches_a2() {
        let source = atlas();
        let (bytes, stride) = padded_atlas_bytes(&source);
        assert_eq!(source.id, ATLAS_ID);
        assert_eq!(source.width_px, source.height_px);
        assert_eq!(stride as usize % ROW_ALIGNMENT, 0);
        assert_eq!(stride as usize, source.width_px as usize * 4);
        assert_eq!(bytes.len(), stride as usize * source.height_px as usize);
        assert_eq!(bytes, padded_atlas_bytes(&source).0);
        let same = (0..source.width_px as usize * 4).all(|i| bytes[i] == source.rgba[i]);
        assert!(same, "first row must be an exact copy");
    }

    #[test]
    fn uploads_on_a_real_device_when_an_adapter_exists() {
        let instance = wgpu::Instance::new(wgpu::InstanceDescriptor {
            backends: wgpu::Backends::PRIMARY,
            ..wgpu::InstanceDescriptor::new_without_display_handle()
        });
        let Some(adapter) = pollster::block_on(instance.request_adapter(
            &wgpu::RequestAdapterOptions::default(),
        ))
        .ok()
        else {
            eprintln!("[scene textures] skipped: no adapter");
            return;
        };
        let (device, queue) = pollster::block_on(adapter.request_device(
            &wgpu::DeviceDescriptor::default(),
        ))
        .expect("device");
        let textures = SceneTextures::new(&device, &queue);
        let source = atlas();
        assert_eq!(textures.dimensions(), (source.width_px, source.height_px));
        assert_eq!(ATLAS_FORMAT, wgpu::TextureFormat::Rgba8UnormSrgb);
    }
}
