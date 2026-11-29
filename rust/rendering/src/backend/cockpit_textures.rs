//! B1 cockpit screen textures for the wgpu backend (feature `gpu`).
//!
//! This module is the A1 side of the display wiring. B1's
//! [`cockpit::raster`] turns a read-only `AircraftState` snapshot into opaque
//! RGBA8 textures; A2's cockpit scene provides named screen-quad slots
//! (`pfd`, `nd`, `ecam`) with full UV rectangles. Here we:
//!
//! 1. rasterise those three screens **per frame** from `FrameData::state`,
//! 2. copy each buffer with [`cockpit::raster::RgbaTexture::padded_rgba`]
//!    using [`cockpit::raster::GPU_ROW_ALIGNMENT`] (256-byte rows, the wgpu
//!    texture-upload alignment B1 documents),
//! 3. upload as `Rgba8UnormSrgb` textures, and
//! 4. expose a textured pipeline + per-slot bind groups so the cockpit scene
//!    hook can bind them instead of its baked placeholder colours.
//!
//! Everything is read-only with respect to simulation state. The CPU-side
//! helpers are pure and can be tested without a device; the GPU resources are
//! owned by [`WgpuRenderer`](super::renderer_impl::WgpuRenderer) so a hook
//! never needs to create a device of its own.
//!
//! Fidelity: the 768x768 square matches A2's documented slot dimensions. The
//! rasteriser is B1's schematic 5x7-font panel renderer, not photorealistic
//! glass-cockpit artwork; it draws *real* state-derived readings. The textured
//! pipeline is unlit and does no HDR/bloom/alpha compositing.

use sim_types::SimError;
use sim_types::state::AircraftState;

use crate::camera::CameraMode;

/// Square texture edge used for the three A2 screen slots. This is A2's
/// canonical primary-display size, so no resampling is needed on the quad.
pub const COCKPIT_SCREEN_TEXTURE_SIZE: u32 =
    crate::scene::cockpit::PRIMARY_DISPLAY_TEXTURE_SIZE_PX;
/// GPU format of every B1 texture. `Srgb` matches the palette values B1
/// writes; sampling converts them to linear before the unlit shader outputs.
pub const COCKPIT_SCREEN_FORMAT: wgpu::TextureFormat = wgpu::TextureFormat::Rgba8UnormSrgb;

const SCREEN_SHADER: &str = include_str!("cockpit_screen.wgsl");

/// The three B1 displays that back A2's screen quads.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum CockpitScreenSlot {
    Pfd,
    Nd,
    Ecam,
}

impl CockpitScreenSlot {
    pub const ALL: [Self; 3] = [Self::Pfd, Self::Nd, Self::Ecam];

    /// A2 texture-slot name (`scene::cockpit::texture_data_stubs`).
    pub fn slot_name(self) -> &'static str {
        match self {
            Self::Pfd => crate::scene::cockpit::SLOT_PFD,
            Self::Nd => crate::scene::cockpit::SLOT_ND,
            Self::Ecam => crate::scene::cockpit::SLOT_ECAM,
        }
    }

    /// Exact A2 draw-command name of the screen quad that addresses the slot.
    pub fn quad_name(self) -> &'static str {
        match self {
            Self::Pfd => "cockpit/screen/pfd/quad",
            Self::Nd => "cockpit/screen/nd/quad",
            Self::Ecam => "cockpit/screen/ecam/quad",
        }
    }

    /// Map an A2 texture-slot id to this typed slot.
    pub fn from_slot_name(id: &str) -> Option<Self> {
        match id {
            crate::scene::cockpit::SLOT_PFD => Some(Self::Pfd),
            crate::scene::cockpit::SLOT_ND => Some(Self::Nd),
            crate::scene::cockpit::SLOT_ECAM => Some(Self::Ecam),
            _ => None,
        }
    }

    /// Map an A2 draw-command name to the screen slot it must display, using
    /// A2's own name -> slot resolver so the two sides cannot drift.
    pub fn from_quad_name(name: &str) -> Option<Self> {
        let id = crate::scene::cockpit::slot_for_quad_name(name)?;
        Self::from_slot_name(id)
    }

    /// B1 display list to rasterise for this slot.
    pub fn screen(self) -> cockpit::pfd::Screen {
        match self {
            Self::Pfd => cockpit::pfd::Screen::Pfd,
            Self::Nd => cockpit::pfd::Screen::Nd,
            Self::Ecam => cockpit::pfd::Screen::Ecam,
        }
    }

    /// Stable index into the renderer's texture arrays.
    pub fn index(self) -> usize {
        match self {
            Self::Pfd => 0,
            Self::Nd => 1,
            Self::Ecam => 2,
        }
    }
}

/// One CPU-prepared, GPU-ready screen upload. `bytes` is row-padded to
/// [`cockpit::raster::GPU_ROW_ALIGNMENT`] (256), so `bytes_per_row` can be
/// passed directly to `Queue::write_texture` without further processing.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ScreenUpload {
    pub width: u32,
    pub height: u32,
    pub bytes_per_row: u32,
    pub bytes: Vec<u8>,
}

impl ScreenUpload {
    /// Total byte length expected for the padded rectangle.
    pub fn padded_len(&self) -> usize {
        self.bytes_per_row as usize * self.height as usize
    }
}

/// Pure A1 helper: rasterise one B1 screen and return 256-byte-row-padded RGBA bytes.
/// Does not touch a GPU, a window or simulation state.
pub fn rasterize_screen_upload(
    state: &AircraftState,
    slot: CockpitScreenSlot,
    size: u32,
) -> ScreenUpload {
    let texture = cockpit::raster::render_screen_texture(state, slot.screen(), size, size);
    let (width, height) = texture.dimensions();
    let bytes = texture.padded_rgba(cockpit::raster::GPU_ROW_ALIGNMENT);
    let padded_row = bytes.len() / height.max(1) as usize;
    ScreenUpload {
        width,
        height,
        bytes_per_row: padded_row as u32,
        bytes,
    }
}

/// True when `upload` satisfies `wgpu::Queue::write_texture`'s layout rules
/// for the expected square texture size. Used before every upload.
pub fn upload_is_valid(upload: &ScreenUpload, expected_size: u32) -> bool {
    let alignment = cockpit::raster::GPU_ROW_ALIGNMENT;
    upload.width == expected_size
        && upload.height == expected_size
        && upload.bytes_per_row as usize >= upload.width as usize * 4
        && upload.bytes_per_row as usize % alignment == 0
        && upload.bytes.len() == upload.padded_len()
}

/// GPU-resident B1 textures and the unlit pipeline that samples them.
///
/// Owned by the renderer; the cockpit scene hook only borrows it through
/// [`SceneContext`](super::renderer_impl::SceneContext).
pub struct CockpitTextures {
    textures: Vec<wgpu::Texture>,
    bind_groups: Vec<wgpu::BindGroup>,
    bind_group_layout: wgpu::BindGroupLayout,
    pipeline: wgpu::RenderPipeline,
    size: u32,
    /// Number of individual screen textures uploaded (3 per cockpit frame).
    texture_uploads: u64,
    /// Row stride of the most recent upload, for diagnostics.
    last_bytes_per_row: u32,
}

impl std::fmt::Debug for CockpitTextures {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("CockpitTextures")
            .field("size", &self.size)
            .field("texture_uploads", &self.texture_uploads)
            .field("last_bytes_per_row", &self.last_bytes_per_row)
            .field("format", &format!("{:?}", COCKPIT_SCREEN_FORMAT))
            .finish_non_exhaustive()
    }
}

impl CockpitTextures {
    /// Allocate the three `Rgba8UnormSrgb` textures, a shared filtering
    /// sampler, one bind group per slot and the textured render pipeline.
    /// `camera_layout` is the backend's group 0; this module adds group 1.
    pub fn new(
        device: &wgpu::Device,
        camera_layout: &wgpu::BindGroupLayout,
        format: wgpu::TextureFormat,
        sample_count: u32,
    ) -> Self {
        let size = COCKPIT_SCREEN_TEXTURE_SIZE;
        let mut textures = Vec::with_capacity(CockpitScreenSlot::ALL.len());
        let mut views = Vec::with_capacity(CockpitScreenSlot::ALL.len());
        for slot in CockpitScreenSlot::ALL {
            let texture = device.create_texture(&wgpu::TextureDescriptor {
                label: Some(match slot {
                    CockpitScreenSlot::Pfd => "cockpit-texture-pfd",
                    CockpitScreenSlot::Nd => "cockpit-texture-nd",
                    CockpitScreenSlot::Ecam => "cockpit-texture-ecam",
                }),
                size: wgpu::Extent3d {
                    width: size,
                    height: size,
                    depth_or_array_layers: 1,
                },
                mip_level_count: 1,
                sample_count: 1,
                dimension: wgpu::TextureDimension::D2,
                format: COCKPIT_SCREEN_FORMAT,
                usage: wgpu::TextureUsages::TEXTURE_BINDING | wgpu::TextureUsages::COPY_DST,
                view_formats: &[],
            });
            views.push(texture.create_view(&wgpu::TextureViewDescriptor::default()));
            textures.push(texture);
        }

        let sampler = device.create_sampler(&wgpu::SamplerDescriptor {
            label: Some("cockpit-screen-sampler"),
            address_mode_u: wgpu::AddressMode::ClampToEdge,
            address_mode_v: wgpu::AddressMode::ClampToEdge,
            address_mode_w: wgpu::AddressMode::ClampToEdge,
            mag_filter: wgpu::FilterMode::Linear,
            min_filter: wgpu::FilterMode::Linear,
            mipmap_filter: wgpu::MipmapFilterMode::Nearest,
            ..Default::default()
        });

        let bind_group_layout = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("cockpit-screen-bgl"),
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

        let bind_groups = views
            .iter()
            .map(|view| {
                device.create_bind_group(&wgpu::BindGroupDescriptor {
                    label: Some("cockpit-screen-bg"),
                    layout: &bind_group_layout,
                    entries: &[
                        wgpu::BindGroupEntry {
                            binding: 0,
                            resource: wgpu::BindingResource::TextureView(view),
                        },
                        wgpu::BindGroupEntry {
                            binding: 1,
                            resource: wgpu::BindingResource::Sampler(&sampler),
                        },
                    ],
                })
            })
            .collect();

        let module = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("cockpit-screen-wgsl"),
            source: wgpu::ShaderSource::Wgsl(SCREEN_SHADER.into()),
        });
        let layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("cockpit-screen-pipeline-layout"),
            bind_group_layouts: &[Some(camera_layout), Some(&bind_group_layout)],
            immediate_size: 0,
        });
        let pipeline = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("cockpit-screen-pipeline"),
            layout: Some(&layout),
            vertex: wgpu::VertexState {
                module: &module,
                entry_point: Some("vs"),
                compilation_options: Default::default(),
                buffers: &[Some(wgpu::VertexBufferLayout {
                    // position[3] + uv[2], both f32.
                    array_stride: 5 * std::mem::size_of::<f32>() as u64,
                    step_mode: wgpu::VertexStepMode::Vertex,
                    attributes: &[
                        wgpu::VertexAttribute {
                            format: wgpu::VertexFormat::Float32x3,
                            offset: 0,
                            shader_location: 0,
                        },
                        wgpu::VertexAttribute {
                            format: wgpu::VertexFormat::Float32x2,
                            offset: 12,
                            shader_location: 1,
                        },
                    ],
                })],
            },
            fragment: Some(wgpu::FragmentState {
                module: &module,
                entry_point: Some("fs"),
                compilation_options: Default::default(),
                targets: &[Some(wgpu::ColorTargetState {
                    format,
                    blend: None,
                    write_mask: wgpu::ColorWrites::ALL,
                })],
            }),
            primitive: wgpu::PrimitiveState {
                topology: wgpu::PrimitiveTopology::TriangleList,
                cull_mode: None, // cockpit panels are viewed from one side but stay double-sided
                ..Default::default()
            },
            depth_stencil: Some(wgpu::DepthStencilState {
                format: super::DEPTH_FORMAT,
                depth_write_enabled: Some(true),
                depth_compare: Some(wgpu::CompareFunction::Less),
                stencil: Default::default(),
                bias: Default::default(),
            }),
            multisample: wgpu::MultisampleState {
                count: sample_count.max(1),
                ..Default::default()
            },
            multiview_mask: None,
            cache: None,
        });

        // Texture views are borrowed only while the bind groups are built;
        // the bind groups keep the GPU views alive afterwards.
        Self {
            textures,
            bind_groups,
            bind_group_layout,
            pipeline,
            size,
            texture_uploads: 0,
            last_bytes_per_row: 0,
        }
    }

    pub fn size(&self) -> u32 {
        self.size
    }

    /// Number of individual texture uploads observed (3 per cockpit frame).
    pub fn texture_uploads(&self) -> u64 {
        self.texture_uploads
    }

    pub fn bytes_per_row(&self) -> u32 {
        self.last_bytes_per_row
    }

    pub fn pipeline(&self) -> &wgpu::RenderPipeline {
        &self.pipeline
    }

    pub fn bind_group_layout(&self) -> &wgpu::BindGroupLayout {
        &self.bind_group_layout
    }

    pub fn bind_group(&self, slot: CockpitScreenSlot) -> &wgpu::BindGroup {
        &self.bind_groups[slot.index()]
    }

    /// Rasterise all three screens from the borrowed frame state and upload
    /// the padded bytes. Called once per cockpit frame by the renderer.
    pub fn upload_frame(
        &mut self,
        queue: &wgpu::Queue,
        state: &AircraftState,
    ) -> Result<(), SimError> {
        for slot in CockpitScreenSlot::ALL {
            let upload = rasterize_screen_upload(state, slot, self.size);
            if !upload_is_valid(&upload, self.size) {
                return Err(SimError::InvalidConfiguration(format!(
                    "invalid padded cockpit upload for {}: {}x{} stride={} bytes={}",
                    slot.slot_name(),
                    upload.width,
                    upload.height,
                    upload.bytes_per_row,
                    upload.bytes.len()
                )));
            }
            queue.write_texture(
                wgpu::TexelCopyTextureInfo {
                    texture: &self.textures[slot.index()],
                    mip_level: 0,
                    origin: wgpu::Origin3d::ZERO,
                    aspect: wgpu::TextureAspect::All,
                },
                &upload.bytes,
                wgpu::TexelCopyBufferLayout {
                    offset: 0,
                    bytes_per_row: Some(upload.bytes_per_row),
                    rows_per_image: Some(upload.height),
                },
                wgpu::Extent3d {
                    width: upload.width,
                    height: upload.height,
                    depth_or_array_layers: 1,
                },
            );
            self.last_bytes_per_row = upload.bytes_per_row;
            self.texture_uploads += 1;
        }
        Ok(())
    }
}

/// Whether a camera mode displays the cockpit screens at all. The renderer
/// skips rasterisation for exterior modes so they stay frame-rate cheap.
pub fn screens_visible(mode: CameraMode) -> bool {
    mode == CameraMode::Cockpit
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample_state(alt_m: f64) -> AircraftState {
        let mut state = AircraftState::default();
        state.physics.position_ned = [0.0, 0.0, -alt_m];
        state.physics.eas_m_s = 140.0;
        state.nav.heading_true_deg = 123.4;
        state
    }

    #[test]
    fn slots_match_a2_quad_names_and_b1_screens() {
        let size = COCKPIT_SCREEN_TEXTURE_SIZE;
        for slot in CockpitScreenSlot::ALL {
            assert_eq!(CockpitScreenSlot::from_quad_name(slot.quad_name()), Some(slot));
            assert_eq!(CockpitScreenSlot::from_slot_name(slot.slot_name()), Some(slot));
            // Guard the hard-coded A2 quad names against silent drift, and
            // check the size comes from A2's canonical descriptor.
            assert!(crate::scene::Scene::from_cockpit(&AircraftState::default())
                .draw_commands()
                .iter()
                .any(|cmd| cmd.name == slot.quad_name()));
            let stub = crate::scene::cockpit::texture_stub(slot.slot_name()).unwrap();
            assert_eq!((stub.width_px, stub.height_px), (size, size));
        }
        assert_eq!(CockpitScreenSlot::from_quad_name("cockpit/screen/pfd/frame"), None);
        assert_eq!(CockpitScreenSlot::Pfd.screen(), cockpit::pfd::Screen::Pfd);
        assert_eq!(CockpitScreenSlot::Nd.screen(), cockpit::pfd::Screen::Nd);
        assert_eq!(CockpitScreenSlot::Ecam.screen(), cockpit::pfd::Screen::Ecam);
        assert_eq!(CockpitScreenSlot::ALL.iter().map(|s| s.index()).collect::<Vec<_>>(), vec![0, 1, 2]);
    }

    #[test]
    fn padded_upload_is_256_byte_aligned_and_state_sensitive() {
        let size = COCKPIT_SCREEN_TEXTURE_SIZE;
        let a = rasterize_screen_upload(&sample_state(1000.0), CockpitScreenSlot::Pfd, size);
        let b = rasterize_screen_upload(&sample_state(1000.0), CockpitScreenSlot::Pfd, size);
        let c = rasterize_screen_upload(&sample_state(2500.0), CockpitScreenSlot::Pfd, size);
        assert_eq!(a, b); // deterministic
        assert_ne!(a.bytes, c.bytes); // derived from FrameData state
        assert!(upload_is_valid(&a, size), "{:?}", a);
        assert_eq!(a.bytes_per_row as usize % cockpit::raster::GPU_ROW_ALIGNMENT, 0);
        assert_eq!(a.bytes_per_row as usize, (size as usize * 4).div_ceil(256) * 256);
        assert_eq!(a.bytes.len(), a.padded_len());
        // Every row has 256-byte-aligned stride; padding bytes are zero.
        let tight = size as usize * 4;
        let pad = a.bytes_per_row as usize - tight;
        if pad > 0 {
            for row in 0..size as usize {
                assert!(a.bytes[row * a.bytes_per_row as usize + tight
                    ..(row + 1) * a.bytes_per_row as usize]
                    .iter().all(|&b| b == 0));
            }
        }
    }

    #[test]
    fn all_three_slots_upload_independently() {
        let state = sample_state(1500.0);
        let mut seen = Vec::new();
        for slot in CockpitScreenSlot::ALL {
            let up = rasterize_screen_upload(&state, slot, COCKPIT_SCREEN_TEXTURE_SIZE);
            assert!(upload_is_valid(&up, COCKPIT_SCREEN_TEXTURE_SIZE));
            seen.push(up.bytes);
        }
        assert!(seen.iter().any(|b| b.iter().any(|&v| v != 0)), "blank textures");
        assert!(seen[0] != seen[1] && seen[1] != seen[2], "slots must differ");
    }

    #[test]
    fn small_textures_also_pad_to_alignment() {
        // 3x3 texture: 12 tight bytes per row -> 256 padded bytes per row.
        let up = rasterize_screen_upload(&sample_state(0.0), CockpitScreenSlot::Nd, 3);
        assert_eq!(up.bytes_per_row, cockpit::raster::GPU_ROW_ALIGNMENT as u32);
        assert_eq!(up.bytes.len(), 3 * 256);
        assert!(upload_is_valid(&up, 3));
    }

    #[test]
    fn screens_only_visible_in_cockpit_mode() {
        assert!(screens_visible(CameraMode::Cockpit));
        for mode in [CameraMode::External, CameraMode::Chase, CameraMode::Free] {
            assert!(!screens_visible(mode), "{mode:?}");
        }
    }
}
