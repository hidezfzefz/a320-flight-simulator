//! Directional-light shadow mapping for the wgpu backend (feature `gpu`).
//!
//! A1 consumes A2's [`Lighting`] snapshot — sun direction, `ShadowMapDescriptor`
//! resolution/volume/bias and the per-part shadow flags — to render one
//! depth-only pass from the sun and sample it in the main pass. This module
//! owns the depth target, the light uniform and both bind-group layouts. The
//! scene hook supplies the caster geometry and the shaded main-pass pipeline.
//!
//! Fidelity: a single orthographic cascade, nearest-ish PCF via a comparison
//! sampler and a constant depth bias. It is a visual approximation, not a
//! physically correct ILS/certified rendering feature. The shadow volume is
//! centred on the aircraft origin; no cascades or camera fitting beyond A2's
//! descriptor are implemented. Nothing here writes simulation state.

use crate::camera::{look_at_render, mat4_mul, Mat4};
use crate::scene::lighting::{Lighting, ShadowMapDescriptor};

/// Depth-only target format. `Depth32Float` supports comparison sampling.
pub const SHADOW_DEPTH_FORMAT: wgpu::TextureFormat = wgpu::TextureFormat::Depth32Float;
/// Shadow passes deliberately use no MSAA; the main pass keeps its own count.
pub const SHADOW_SAMPLE_COUNT: u32 = 1;
/// Clamps used to keep the A2 descriptor within sane device limits.
pub const MIN_SHADOW_RESOLUTION: u32 = 256;
pub const MAX_SHADOW_RESOLUTION: u32 = 2048;
/// Bytes in the light uniform: `mat4x4<f32>` + `vec4<f32>`.
pub const LIGHT_UNIFORM_BYTES: usize = 80;

const SHADOW_DEPTH_SHADER: &str = r#"
struct Light {
    light_vp: mat4x4<f32>,
    params: vec4<f32>,
};
@group(0) @binding(0) var<uniform> light: Light;

@vertex
fn vs(@location(0) pos: vec3<f32>) -> @builtin(position) vec4<f32> {
    return light.light_vp * vec4<f32>(pos, 1.0);
}
"#;

/// Sanitised square shadow-map resolution from A2's descriptor.
pub fn shadow_resolution(descriptor: &ShadowMapDescriptor) -> u32 {
    descriptor
        .resolution_px
        .clamp(MIN_SHADOW_RESOLUTION, MAX_SHADOW_RESOLUTION)
        .max(1)
}

/// WebGPU (zero-to-one depth) orthographic projection, column-major.
fn ortho_webgpu(
    left: f32,
    right: f32,
    bottom: f32,
    top: f32,
    near: f32,
    far: f32,
) -> Mat4 {
    let sx = 2.0 / (right - left).abs().max(1e-6);
    let sy = 2.0 / (top - bottom).abs().max(1e-6);
    let near = near.max(1e-3);
    let far = far.max(near + 1e-3);
    let mut m = [[0.0_f32; 4]; 4];
    m[0][0] = sx;
    m[1][1] = sy;
    m[2][2] = 1.0 / (near - far);
    m[3][0] = -(right + left) / (right - left).abs().max(1e-6);
    m[3][1] = -(top + bottom) / (top - bottom).abs().max(1e-6);
    m[3][2] = near / (near - far);
    m[3][3] = 1.0;
    m
}

/// Projection * view for the sun's shadow camera.
///
/// `sun_dir_scene` is A2's unit vector **from the surface toward the light**
/// in scene `[east, north, up]`; `center_render` is the render-world point the
/// volume follows; `half` is A2's scene-axis half extent. Returns a finite
/// zero-to-one-depth matrix whenever the inputs are finite.
pub fn light_view_projection(
    sun_dir_scene: [f32; 3],
    center_render: [f32; 3],
    half: [f32; 3],
) -> Mat4 {
    // Scene [E,N,U] -> render [E,U,-N].
    let raw = [sun_dir_scene[0], sun_dir_scene[2], -sun_dir_scene[1]];
    let len = (raw[0] * raw[0] + raw[1] * raw[1] + raw[2] * raw[2]).sqrt();
    let dir = if len > 1e-6 {
        [raw[0] / len, raw[1] / len, raw[2] / len]
    } else {
        [0.0, 1.0, 0.0]
    };
    let hx = half[0].abs().max(1.0);
    let hy = half[2].abs().max(1.0);
    let hz = half[1].abs().max(1.0);
    let radius = hx.max(hy).max(hz);
    let distance = radius * 2.0 + 1.0;
    let eye = [
        center_render[0] + dir[0] * distance,
        center_render[1] + dir[1] * distance,
        center_render[2] + dir[2] * distance,
    ];
    let view = look_at_render(eye, center_render, [0.0, 1.0, 0.0]);
    let proj = ortho_webgpu(-hx, hx, -hy, hy, 0.1, distance + radius * 2.0);
    mat4_mul(&proj, &view)
}

/// CPU mirror of the WGSL `Light` block, serialised without `unsafe`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LightUniform {
    pub light_vp: Mat4,
    /// `x` depth bias, `y` normal bias (recorded), `z` shadow strength,
    /// `w` enabled flag.
    pub params: [f32; 4],
}

impl LightUniform {
    pub fn to_le_bytes(&self) -> [u8; LIGHT_UNIFORM_BYTES] {
        let mut out = [0_u8; LIGHT_UNIFORM_BYTES];
        let mut offset = 0;
        for column in self.light_vp {
            for value in column {
                out[offset..offset + 4].copy_from_slice(&value.to_le_bytes());
                offset += 4;
            }
        }
        for value in self.params {
            out[offset..offset + 4].copy_from_slice(&value.to_le_bytes());
            offset += 4;
        }
        debug_assert_eq!(offset, LIGHT_UNIFORM_BYTES);
        out
    }
}

/// GPU resources for one shadow map.
pub struct ShadowMap {
    // Kept for GPU resource lifetime; the views/bind groups below are what
    // passes actually bind.
    #[allow(dead_code)]
    depth_texture: wgpu::Texture,
    depth_view: wgpu::TextureView,
    light_buffer: wgpu::Buffer,
    #[allow(dead_code)]
    light_layout: wgpu::BindGroupLayout,
    light_bind_group: wgpu::BindGroup,
    main_layout: wgpu::BindGroupLayout,
    main_bind_group: wgpu::BindGroup,
    depth_pipeline: wgpu::RenderPipeline,
    resolution: u32,
    updates: u64,
}

impl std::fmt::Debug for ShadowMap {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("ShadowMap")
            .field("resolution", &self.resolution)
            .field("updates", &self.updates)
            .field("format", &"Depth32Float")
            .finish_non_exhaustive()
    }
}

impl ShadowMap {
    /// Allocate the depth target and both pipeline layouts. `descriptor` comes
    /// from A2's lighting snapshot; its resolution is clamped to device-safe
    /// limits.
    pub fn new(device: &wgpu::Device, descriptor: &ShadowMapDescriptor) -> Self {
        let resolution = shadow_resolution(descriptor);
        let depth_texture = device.create_texture(&wgpu::TextureDescriptor {
            label: Some("a1-shadow-depth"),
            size: wgpu::Extent3d {
                width: resolution,
                height: resolution,
                depth_or_array_layers: 1,
            },
            mip_level_count: 1,
            sample_count: SHADOW_SAMPLE_COUNT,
            dimension: wgpu::TextureDimension::D2,
            format: SHADOW_DEPTH_FORMAT,
            usage: wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::TEXTURE_BINDING,
            view_formats: &[],
        });
        let depth_view = depth_texture.create_view(&wgpu::TextureViewDescriptor::default());

        let light_buffer = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("a1-shadow-light-uniform"),
            size: LIGHT_UNIFORM_BYTES as u64,
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let light_layout = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("a1-shadow-light-bgl"),
            entries: &[wgpu::BindGroupLayoutEntry {
                binding: 0,
                visibility: wgpu::ShaderStages::VERTEX,
                ty: wgpu::BindingType::Buffer {
                    ty: wgpu::BufferBindingType::Uniform,
                    has_dynamic_offset: false,
                    min_binding_size: None,
                },
                count: None,
            }],
        });
        let light_bind_group = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("a1-shadow-light-bg"),
            layout: &light_layout,
            entries: &[wgpu::BindGroupEntry {
                binding: 0,
                resource: light_buffer.as_entire_binding(),
            }],
        });

        let sampler = device.create_sampler(&wgpu::SamplerDescriptor {
            label: Some("a1-shadow-comparison-sampler"),
            compare: Some(wgpu::CompareFunction::LessEqual),
            mag_filter: wgpu::FilterMode::Linear,
            min_filter: wgpu::FilterMode::Linear,
            mipmap_filter: wgpu::MipmapFilterMode::Nearest,
            ..Default::default()
        });
        let main_layout = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("a1-shadow-main-bgl"),
            entries: &[
                wgpu::BindGroupLayoutEntry {
                    binding: 0,
                    visibility: wgpu::ShaderStages::VERTEX | wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Buffer {
                        ty: wgpu::BufferBindingType::Uniform,
                        has_dynamic_offset: false,
                        min_binding_size: None,
                    },
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 1,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Texture {
                        sample_type: wgpu::TextureSampleType::Depth,
                        view_dimension: wgpu::TextureViewDimension::D2,
                        multisampled: false,
                    },
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 2,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Sampler(wgpu::SamplerBindingType::Comparison),
                    count: None,
                },
            ],
        });
        let main_bind_group = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("a1-shadow-main-bg"),
            layout: &main_layout,
            entries: &[
                wgpu::BindGroupEntry {
                    binding: 0,
                    resource: light_buffer.as_entire_binding(),
                },
                wgpu::BindGroupEntry {
                    binding: 1,
                    resource: wgpu::BindingResource::TextureView(&depth_view),
                },
                wgpu::BindGroupEntry {
                    binding: 2,
                    resource: wgpu::BindingResource::Sampler(&sampler),
                },
            ],
        });

        let module = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("a1-shadow-depth-wgsl"),
            source: wgpu::ShaderSource::Wgsl(SHADOW_DEPTH_SHADER.into()),
        });
        let layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("a1-shadow-depth-layout"),
            bind_group_layouts: &[Some(&light_layout)],
            immediate_size: 0,
        });
        let depth_pipeline = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("a1-shadow-depth-pipeline"),
            layout: Some(&layout),
            vertex: wgpu::VertexState {
                module: &module,
                entry_point: Some("vs"),
                compilation_options: Default::default(),
                buffers: &[Some(wgpu::VertexBufferLayout {
                    // Must match A1's material vertex layout in scene_hook;
                    // only `position` is consumed by the depth-only shader.
                    array_stride: crate::backend::scene_hook::MATERIAL_VERTEX_FLOATS as u64
                        * std::mem::size_of::<f32>() as u64,
                    step_mode: wgpu::VertexStepMode::Vertex,
                    attributes: &[wgpu::VertexAttribute {
                        format: wgpu::VertexFormat::Float32x3,
                        offset: 0,
                        shader_location: 0,
                    }],
                })],
            },
            fragment: None,
            primitive: wgpu::PrimitiveState {
                topology: wgpu::PrimitiveTopology::TriangleList,
                cull_mode: None,
                ..Default::default()
            },
            depth_stencil: Some(wgpu::DepthStencilState {
                format: SHADOW_DEPTH_FORMAT,
                depth_write_enabled: Some(true),
                depth_compare: Some(wgpu::CompareFunction::Less),
                stencil: Default::default(),
                bias: wgpu::DepthBiasState { constant: 2, slope_scale: 2.0, clamp: 0.0 },
            }),
            multisample: wgpu::MultisampleState {
                count: SHADOW_SAMPLE_COUNT,
                ..Default::default()
            },
            multiview_mask: None,
            cache: None,
        });

        Self {
            depth_texture,
            depth_view,
            light_buffer,
            light_layout,
            light_bind_group,
            main_layout,
            main_bind_group,
            depth_pipeline,
            resolution,
            updates: 0,
        }
    }

    pub fn resolution(&self) -> u32 {
        self.resolution
    }

    pub fn updates(&self) -> u64 {
        self.updates
    }

    pub fn depth_pipeline(&self) -> &wgpu::RenderPipeline {
        &self.depth_pipeline
    }

    pub fn light_bind_group(&self) -> &wgpu::BindGroup {
        &self.light_bind_group
    }

    /// Group 1 layout the shaded scene pipeline must declare.
    pub fn main_layout(&self) -> &wgpu::BindGroupLayout {
        &self.main_layout
    }

    pub fn main_bind_group(&self) -> &wgpu::BindGroup {
        &self.main_bind_group
    }

    /// Upload this frame's sun volume and bias. `center_render` is normally
    /// A2's scene origin in render coordinates; when `follow_camera` is set
    /// the caller passes the render-space camera target instead.
    pub fn update(&mut self, queue: &wgpu::Queue, lighting: &Lighting, center_render: [f32; 3]) {
        let descriptor = lighting.shadow;
        let strength = if descriptor.enabled && lighting.sun.intensity > 0.0 {
            0.75
        } else {
            0.0
        };
        let light = LightUniform {
            light_vp: light_view_projection(
                lighting.sun.direction,
                center_render,
                descriptor.ortho_half_extent_m,
            ),
            params: [
                descriptor.depth_bias,
                descriptor.normal_bias,
                strength,
                if descriptor.enabled { 1.0 } else { 0.0 },
            ],
        };
        queue.write_buffer(&self.light_buffer, 0, &light.to_le_bytes());
        self.updates += 1;
    }

    /// Begin the depth-only pass. Caller records caster draws and drops the
    /// pass before the main colour pass samples `main_bind_group()`.
    pub fn begin_pass<'a>(
        &'a self,
        encoder: &'a mut wgpu::CommandEncoder,
    ) -> wgpu::RenderPass<'a> {
        encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
            label: Some("a1-shadow-depth-pass"),
            color_attachments: &[],
            depth_stencil_attachment: Some(wgpu::RenderPassDepthStencilAttachment {
                view: &self.depth_view,
                depth_ops: Some(wgpu::Operations {
                    load: wgpu::LoadOp::Clear(1.0),
                    store: wgpu::StoreOp::Store,
                }),
                stencil_ops: None,
            }),
            timestamp_writes: None,
            occlusion_query_set: None,
            multiview_mask: None,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample_lighting() -> Lighting {
        crate::scene::lighting_from_state(
            &sim_types::state::AircraftState::default(),
            Some(43_200.0),
            Some(37.619806),
            172,
        )
    }

    #[test]
    fn resolution_is_clamped_to_a_sane_square() {
        let mut d = ShadowMapDescriptor::default();
        assert_eq!(shadow_resolution(&d), 2048);
        d.resolution_px = 1;
        assert_eq!(shadow_resolution(&d), MIN_SHADOW_RESOLUTION);
        d.resolution_px = u32::MAX;
        assert_eq!(shadow_resolution(&d), MAX_SHADOW_RESOLUTION);
    }

    #[test]
    fn light_matrix_is_finite_and_maps_volume_inside_unit_cube() {
        let m = light_view_projection([0.3, 0.4, 0.866], [10.0, 20.0, 30.0], [700.0, 700.0, 400.0]);
        assert!(m.iter().flatten().all(|v| v.is_finite()));
        let transform = |p: [f32; 3]| {
            let mut out = [0.0_f32; 4];
            for row in 0..4 {
                out[row] = m[0][row] * p[0] + m[1][row] * p[1] + m[2][row] * p[2] + m[3][row];
            }
            out
        };
        let centre = transform([10.0, 20.0, 30.0]);
        assert!(centre[3] > 0.0, "{centre:?}");
        let c = [centre[0] / centre[3], centre[1] / centre[3], centre[2] / centre[3]];
        assert!((0.0..=1.0).contains(&c[0]), "{c:?}");
        assert!((0.0..=1.0).contains(&c[1]), "{c:?}");
        assert!((0.0..=1.0).contains(&c[2]), "{c:?}");
        // Degenerate sun direction must still produce a finite matrix.
        let fallback = light_view_projection([0.0, 0.0, 0.0], [0.0; 3], [1.0; 3]);
        assert!(fallback.iter().flatten().all(|v| v.is_finite()));
    }

    #[test]
    fn light_uniform_serialises_exactly() {
        let identity: Mat4 = [
            [1.0, 0.0, 0.0, 0.0],
            [0.0, 1.0, 0.0, 0.0],
            [0.0, 0.0, 1.0, 0.0],
            [0.0, 0.0, 0.0, 1.0],
        ];
        let light = LightUniform { light_vp: identity, params: [0.0005, 0.02, 0.75, 1.0] };
        let bytes = light.to_le_bytes();
        assert_eq!(bytes.len(), LIGHT_UNIFORM_BYTES);
        let f = |i: usize| f32::from_le_bytes(bytes[i * 4..i * 4 + 4].try_into().unwrap());
        assert_eq!(f(0), 1.0); // identity matrix diagonal
        assert_eq!(f(5), 1.0);
        assert_eq!(f(10), 1.0);
        assert_eq!(f(15), 1.0);
        assert_eq!(f(16), 0.0005); // params start after the 16 matrix floats
        assert_eq!(f(17), 0.02);
        assert_eq!(f(18), 0.75);
        assert_eq!(f(19), 1.0);
        let lighting = sample_lighting();
        assert!(lighting.shadow.enabled);
        assert!(lighting.sun.direction.iter().all(|v| v.is_finite()));
    }
}
