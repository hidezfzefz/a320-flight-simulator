//! Optional wgpu hook that actually draws a [`Scene`] in the backend's pass.
//!
//! Compiled only with the `gpu` Cargo feature; the default build is unchanged.
//! Usage in the principal's GUI wiring:
//!
//! ```ignore
//! let scene = SceneBuilder::new().build(&state)?;
//! let hook = std::sync::Arc::new(SceneRenderHook::new(
//!     renderer.device(), renderer.surface_format(), renderer.sample_count(), scene));
//! renderer.set_scene_hook(Some(hook));
//! ```
//!
//! The hook uses its **own** tiny unlit pipeline and passes the view-projection
//! matrix as an instance-stepped vertex buffer, so no bind-group layout has to
//! match the backend's. It consumes `crate::scene::upload::upload_scene` and
//! issues one `draw_indexed` per draw range.
//!
//! Honest limitations: colours are baked on the CPU (Lambert + ambient); there
//! is no texture sampling, PBR, HDR, transparency sorting or shadow pass. The
//! camera is reconstructed from `FrameData`'s mode + state via `CameraRig`, so
//! it can differ from the backend's smoothed/freelook camera.

use crate::backend::renderer_impl::{SceneContext, SceneHook};
use crate::camera::{camera_view_projection, CameraRig, Mat4};
use crate::renderer::FrameData;

use super::upload::{upload_scene, SceneUpload, UPLOAD_VERTEX_FLOATS};
use super::Scene;

const SHADER: &str = r#"
struct Out {
    @builtin(position) clip: vec4<f32>,
    @location(0) color: vec3<f32>,
};

@vertex
fn vs(
    @location(0) pos: vec3<f32>,
    @location(1) color: vec3<f32>,
    @location(2) c0: vec4<f32>,
    @location(3) c1: vec4<f32>,
    @location(4) c2: vec4<f32>,
    @location(5) c3: vec4<f32>,
) -> Out {
    let vp = mat4x4<f32>(c0, c1, c2, c3);
    var out: Out;
    out.clip = vp * vec4<f32>(pos, 1.0);
    out.color = color;
    return out;
}

@fragment
fn fs(in: Out) -> @location(0) vec4<f32> {
    return vec4<f32>(in.color, 1.0);
}
"#;

fn f32_bytes(values: &[f32]) -> Vec<u8> {
    let mut out = Vec::with_capacity(values.len() * 4);
    for v in values { out.extend_from_slice(&v.to_le_bytes()); }
    out
}
fn u32_bytes(values: &[u32]) -> Vec<u8> {
    let mut out = Vec::with_capacity(values.len() * 4);
    for v in values { out.extend_from_slice(&v.to_le_bytes()); }
    out
}
fn serialize_mat4(m: &Mat4) -> [u8; 64] {
    let mut out = [0_u8; 64];
    let mut off = 0;
    for col in m {
        for value in col {
            out[off..off + 4].copy_from_slice(&value.to_le_bytes());
            off += 4;
        }
    }
    out
}

/// View-projection used by the hook. Public so it can be tested without a GPU.
pub fn hook_view_projection(frame: &FrameData<'_>, aspect: f64) -> Mat4 {
    let mut rig = CameraRig::new();
    rig.set_mode(frame.camera_mode);
    let camera = rig.camera(&frame.state);
    let target = frame.state.physics.position_ned;
    camera_view_projection(&camera, target, aspect)
}

/// Draws a baked-colour scene into the wgpu backend's existing render pass.
pub struct SceneRenderHook {
    device: wgpu::Device,
    upload: SceneUpload,
    format: wgpu::TextureFormat,
    sample_count: u32,
    vertex_buffer: wgpu::Buffer,
    index_buffer: wgpu::Buffer,
    vp_buffer: wgpu::Buffer,
    pipeline: wgpu::RenderPipeline,
}

impl SceneRenderHook {
    /// Upload `scene` to GPU buffers and build the pipeline. Call once per
    /// change of scene content (e.g. airport or time of day).
    pub fn new(device: &wgpu::Device, format: wgpu::TextureFormat, sample_count: u32, scene: Scene) -> Self {
        let upload = upload_scene(&scene);
        let sample_count = sample_count.max(1);
        let vertex_buffer = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("scene-vertices"),
            size: (upload.vertices.len() * std::mem::size_of::<f32>()).max(4) as u64,
            usage: wgpu::BufferUsages::VERTEX | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let index_buffer = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("scene-indices"),
            size: (upload.indices.len() * std::mem::size_of::<u32>()).max(4) as u64,
            usage: wgpu::BufferUsages::INDEX | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let vp_buffer = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("scene-view-projection"),
            size: 64,
            usage: wgpu::BufferUsages::VERTEX | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let module = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("scene-shader"),
            source: wgpu::ShaderSource::Wgsl(SHADER.into()),
        });
        let vertex_layout = wgpu::VertexBufferLayout {
            array_stride: (UPLOAD_VERTEX_FLOATS * std::mem::size_of::<f32>()) as u64,
            step_mode: wgpu::VertexStepMode::Vertex,
            attributes: &[
                wgpu::VertexAttribute { format: wgpu::VertexFormat::Float32x3, offset: 0, shader_location: 0 },
                wgpu::VertexAttribute { format: wgpu::VertexFormat::Float32x3, offset: 12, shader_location: 1 },
            ],
        };
        let vp_layout = wgpu::VertexBufferLayout {
            array_stride: 64,
            step_mode: wgpu::VertexStepMode::Instance,
            attributes: &[
                wgpu::VertexAttribute { format: wgpu::VertexFormat::Float32x4, offset: 0, shader_location: 2 },
                wgpu::VertexAttribute { format: wgpu::VertexFormat::Float32x4, offset: 16, shader_location: 3 },
                wgpu::VertexAttribute { format: wgpu::VertexFormat::Float32x4, offset: 32, shader_location: 4 },
                wgpu::VertexAttribute { format: wgpu::VertexFormat::Float32x4, offset: 48, shader_location: 5 },
            ],
        };
        let layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("scene-pipeline-layout"),
            bind_group_layouts: &[],
            immediate_size: 0,
        });
        let pipeline = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("scene-pipeline"),
            layout: Some(&layout),
            vertex: wgpu::VertexState {
                module: &module,
                entry_point: Some("vs"),
                buffers: &[Some(vertex_layout), Some(vp_layout)],
                compilation_options: Default::default(),
            },
            fragment: Some(wgpu::FragmentState {
                module: &module,
                entry_point: Some("fs"),
                targets: &[Some(wgpu::ColorTargetState {
                    format,
                    blend: None,
                    write_mask: wgpu::ColorWrites::ALL,
                })],
                compilation_options: Default::default(),
            }),
            primitive: wgpu::PrimitiveState {
                topology: wgpu::PrimitiveTopology::TriangleList,
                cull_mode: None, // sky dome and flat markings are double-sided
                ..Default::default()
            },
            depth_stencil: Some(wgpu::DepthStencilState {
                format: crate::backend::DEPTH_FORMAT,
                depth_write_enabled: Some(true),
                depth_compare: Some(wgpu::CompareFunction::Less),
                stencil: Default::default(),
                bias: Default::default(),
            }),
            multisample: wgpu::MultisampleState {
                count: sample_count,
                ..Default::default()
            },
            multiview_mask: None,
            cache: None,
        });
        Self {
            device: device.clone(), upload, format, sample_count,
            vertex_buffer, index_buffer, vp_buffer, pipeline,
        }
    }

    /// Replace the displayed scene. Buffers are recreated so a larger scene
    /// never writes past the original allocation.
    pub fn set_scene(&mut self, queue: &wgpu::Queue, scene: Scene) {
        let upload = upload_scene(&scene);
        self.vertex_buffer = self.device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("scene-vertices"),
            size: (upload.vertices.len() * std::mem::size_of::<f32>()).max(4) as u64,
            usage: wgpu::BufferUsages::VERTEX | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        self.index_buffer = self.device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("scene-indices"),
            size: (upload.indices.len() * std::mem::size_of::<u32>()).max(4) as u64,
            usage: wgpu::BufferUsages::INDEX | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        queue.write_buffer(&self.vertex_buffer, 0, &f32_bytes(&upload.vertices));
        queue.write_buffer(&self.index_buffer, 0, &u32_bytes(&upload.indices));
        self.upload = upload;
    }

    pub fn scene_upload(&self) -> &SceneUpload { &self.upload }
    pub fn format(&self) -> wgpu::TextureFormat { self.format }
    pub fn sample_count(&self) -> u32 { self.sample_count }
}

impl SceneHook for SceneRenderHook {
    fn record<'p>(&self, pass: &mut wgpu::RenderPass<'p>, ctx: &SceneContext<'_, '_>) {
        // Re-upload on every record: the CPU buffers are already flattened, so
        // this is a single memcpy per buffer and keeps `new` Queue-free.
        ctx.queue.write_buffer(&self.vertex_buffer, 0, &f32_bytes(&self.upload.vertices));
        ctx.queue.write_buffer(&self.index_buffer, 0, &u32_bytes(&self.upload.indices));
        let aspect = ctx.width as f64 / ctx.height.max(1) as f64;
        ctx.queue.write_buffer(&self.vp_buffer, 0, &serialize_mat4(&hook_view_projection(ctx.frame, aspect)));
        pass.set_pipeline(&self.pipeline);
        pass.set_vertex_buffer(0, self.vertex_buffer.slice(..));
        pass.set_vertex_buffer(1, self.vp_buffer.slice(..));
        pass.set_index_buffer(self.index_buffer.slice(..), wgpu::IndexFormat::Uint32);
        for range in &self.upload.ranges {
            pass.draw_indexed(range.first_index..range.first_index + range.index_count, 0, 0..1);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::camera::CameraMode;
    use sim_types::state::A320PhysicsState;

    #[test]
    fn view_projection_is_finite_and_mode_sensitive() {
        let mut state = sim_types::state::AircraftState::default();
        state.physics = A320PhysicsState::parked();
        let frame = FrameData { camera_mode: CameraMode::External, state, hud: "", debug_overlay: false };
        let a = hook_view_projection(&frame, 16.0 / 9.0);
        assert!(a.iter().flatten().all(|v| v.is_finite()));
        let mut cockpit = frame.clone();
        cockpit.camera_mode = CameraMode::Cockpit;
        assert_ne!(a, hook_view_projection(&cockpit, 16.0 / 9.0));
        assert_eq!(serialize_mat4(&a).len(), 64);
    }
}
