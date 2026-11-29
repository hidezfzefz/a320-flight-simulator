//! Camera-mode-aware scene wiring (feature `gpu`).
//!
//! This is the wiring point A2's scene parts plug into. A2 owns the geometry
//! (`crate::scene`) and builds one or more [`crate::scene::Scene`] snapshots;
//! this module turns those snapshots into draw calls inside the backend's
//! render pass and routes them by camera mode:
//!
//! | camera mode | scene drawn |
//! |---|---|
//! | [`CameraMode::Cockpit`] | the cockpit **interior shell** layer |
//! | [`CameraMode::External`], [`CameraMode::Chase`], [`CameraMode::Free`] | aircraft exterior + scenery layer |
//!
//! Unlike A2's `scene::gpu_hook::SceneRenderHook`, [`SceneDrawHook`] binds the
//! backend's camera uniform (group 0), so the scene uses exactly the same
//! view-projection as the built-in scene. In particular the cockpit eye looks
//! along the aircraft body-forward axis, which is what an interior shell must
//! be seen from. Colours come from A2's CPU-side baked upload
//! ([`crate::scene::upload::upload_scene`]): no PBR, shadows, HDR or
//! transparency sorting are implied.
//!
//! The one exception is the three cockpit screen quads. Their baked material
//! colours are suppressed and the quads are re-drawn with
//! [`super::cockpit_textures`]'s textured pipeline, binding the B1 texture for
//! the matching slot (`pfd` / `nd` / `ecam`). The UVs and positions come from
//! A2's mesh, so this is still the A2 quad geometry — only the shading changes.
//!
//! Nothing here mutates simulation state; the hook only reads the borrowed
//! [`crate::renderer::FrameData`] supplied by the renderer.

use std::sync::Arc;

use crate::backend::cockpit_textures::CockpitScreenSlot;
use crate::backend::renderer_impl::{SceneContext, SceneHook};
use crate::backend::DEPTH_FORMAT;
use crate::camera::CameraMode;
use crate::scene::upload::{upload_scene, SceneUpload, UPLOAD_STRIDE_BYTES};
use crate::scene::Scene;

const SCENE_SHADER: &str = r#"
struct Uniforms {
    view_proj: mat4x4<f32>,
    camera_pos: vec4<f32>,
    scene_origin: vec4<f32>,
    params: vec4<f32>,
};
@group(0) @binding(0) var<uniform> u: Uniforms;

struct Out {
    @builtin(position) clip: vec4<f32>,
    @location(0) color: vec3<f32>,
};

@vertex
fn vs(@location(0) pos: vec3<f32>, @location(1) color: vec3<f32>) -> Out {
    var out: Out;
    out.clip = u.view_proj * vec4<f32>(pos, 1.0);
    out.color = color;
    return out;
}

@fragment
fn fs(in: Out) -> @location(0) vec4<f32> {
    return vec4<f32>(in.color, 1.0);
}
"#;

/// Which scene layer a camera mode displays. Pure/copyable so it can be
/// unit-tested without a GPU.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum SceneLayer {
    Cockpit,
    Exterior,
}

/// Map a camera mode to the A2 scene layer that should be visible.
pub fn layer_for_mode(mode: CameraMode) -> SceneLayer {
    match mode {
        CameraMode::Cockpit => SceneLayer::Cockpit,
        CameraMode::External | CameraMode::Chase | CameraMode::Free => SceneLayer::Exterior,
    }
}

/// A2's CPU-side scene parts, grouped by the camera mode that displays them.
///
/// `cockpit` is the interior shell (and any cockpit furniture) authored in
/// scene coordinates; `exterior` is the A320 exterior plus airport scenery.
/// Both are ordinary [`Scene`] snapshots produced by A2's scene builder, so
/// this struct needs no device and can be constructed before the window opens.
#[derive(Clone, Debug, Default)]
pub struct SceneParts {
    pub cockpit: Option<Scene>,
    pub exterior: Option<Scene>,
}

impl SceneParts {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn with_cockpit(mut self, scene: Scene) -> Self {
        self.cockpit = Some(scene);
        self
    }

    pub fn with_exterior(mut self, scene: Scene) -> Self {
        self.exterior = Some(scene);
        self
    }

    pub fn is_empty(&self) -> bool {
        self.cockpit.is_none() && self.exterior.is_none()
    }

    /// Build the GPU hook once a device exists. Returns `None` for empty parts
    /// so the backend keeps its built-in clear-scene preview.
    pub fn build_hook(
        &self,
        device: &wgpu::Device,
        camera_layout: &wgpu::BindGroupLayout,
        format: wgpu::TextureFormat,
        sample_count: u32,
    ) -> Option<ModeSceneHook> {
        if self.is_empty() {
            return None;
        }
        let cockpit = self.cockpit.as_ref().map(|scene| {
            Arc::new(SceneDrawHook::new(
                device,
                camera_layout,
                format,
                sample_count,
                scene.clone(),
            )) as Arc<dyn SceneHook>
        });
        let exterior = self.exterior.as_ref().map(|scene| {
            Arc::new(SceneDrawHook::new(
                device,
                camera_layout,
                format,
                sample_count,
                scene.clone(),
            )) as Arc<dyn SceneHook>
        });
        Some(ModeSceneHook::new(cockpit, exterior))
    }
}

/// Routes `record` to the cockpit or exterior layer based on the frame's
/// camera mode. Implements [`SceneHook`], so it can also be passed directly to
/// the pre-existing `run_gui_with` API.
pub struct ModeSceneHook {
    cockpit: Option<Arc<dyn SceneHook>>,
    exterior: Option<Arc<dyn SceneHook>>,
}

impl ModeSceneHook {
    pub fn new(
        cockpit: Option<Arc<dyn SceneHook>>,
        exterior: Option<Arc<dyn SceneHook>>,
    ) -> Self {
        Self { cockpit, exterior }
    }

    /// Layer selected for `mode`, without touching a GPU.
    pub fn selected_for_mode(&self, mode: CameraMode) -> Option<&(dyn SceneHook + 'static)> {
        match layer_for_mode(mode) {
            SceneLayer::Cockpit => self.cockpit.as_deref(),
            SceneLayer::Exterior => self.exterior.as_deref(),
        }
    }
}

impl SceneHook for ModeSceneHook {
    fn record<'p>(&self, pass: &mut wgpu::RenderPass<'p>, ctx: &SceneContext<'_, '_>) {
        if let Some(hook) = self.selected_for_mode(ctx.frame.camera_mode) {
            hook.record(pass, ctx);
        }
    }

    fn covers_mode(&self, mode: CameraMode) -> bool {
        self.selected_for_mode(mode).is_some()
    }
}

/// Floats per textured quad vertex: transformed `position[3]` + `uv[2]`.
pub const TEXTURED_VERTEX_FLOATS: usize = 5;

/// One A2 screen quad to be shaded with a B1 texture rather than a baked
/// material colour.
#[derive(Clone, Debug, PartialEq)]
struct TexturedQuadDraw {
    slot: CockpitScreenSlot,
    first_index: u32,
    index_count: u32,
}

/// CPU-only copy of the textured quad geometry, testable without a device.
#[derive(Clone, Debug, Default, PartialEq)]
struct TexturedQuadData {
    vertices: Vec<f32>,
    indices: Vec<u32>,
    draws: Vec<TexturedQuadDraw>,
}

/// Extract A2's named screen quads from a scene snapshot.
///
/// The baked `SceneUpload` flattens vertices to position+colour and drops the
/// UVs, so textured quads need their own small vertex buffer. Positions are
/// transformed and converted scene `[E,N,U]` -> render `[E,U,-N]` exactly as
/// in `upload_scene`; UVs are copied verbatim from the A2 mesh.
fn collect_textured_quads(scene: &Scene) -> TexturedQuadData {
    let mut data = TexturedQuadData::default();
    for cmd in scene.draw_commands() {
        let Some(slot) = CockpitScreenSlot::from_quad_name(&cmd.name) else {
            continue;
        };
        let Some(mesh) = scene.mesh(cmd.mesh) else {
            continue;
        };
        if mesh.vertices.is_empty() || mesh.indices.is_empty() {
            continue;
        }
        let first_vertex = data.vertices.len() / TEXTURED_VERTEX_FLOATS;
        let first_index = data.indices.len() as u32;
        for v in &mesh.vertices {
            let world = cmd.transform.apply_position(v.position);
            data.vertices.extend_from_slice(&[
                world[0], world[2], -world[1], v.uv[0], v.uv[1],
            ]);
        }
        data.indices.extend(mesh.indices.iter().map(|i| i + first_vertex as u32));
        data.draws.push(TexturedQuadDraw {
            slot,
            first_index,
            index_count: mesh.indices.len() as u32,
        });
    }
    data
}

/// GPU buffers for the extracted A2 screen quads.
struct TexturedQuads {
    data: TexturedQuadData,
    vertex_buffer: wgpu::Buffer,
    index_buffer: wgpu::Buffer,
}

impl TexturedQuads {
    fn new(device: &wgpu::Device, scene: &Scene) -> Self {
        let data = collect_textured_quads(scene);
        let vertex_buffer = create_buffer_for(
            device,
            "a2-cockpit-textured-vertices",
            f32_bytes_len(&data.vertices),
        );
        let index_buffer = create_buffer_for(
            device,
            "a2-cockpit-textured-indices",
            u32_bytes_len(&data.indices),
        );
        Self { data, vertex_buffer, index_buffer }
    }

    fn replace(&mut self, device: &wgpu::Device, scene: &Scene) {
        *self = Self::new(device, scene);
    }
}

/// True for the A2 baked draws that the textured pipeline replaces. The
/// geometry-only symbol overlay is suppressed too: B1's raster texture
/// already carries the real symbols, and leaving A2's placeholder strip in
/// front of the quad would occlude the uploaded pixels.
fn replaced_by_texture(name: &str) -> bool {
    CockpitScreenSlot::from_quad_name(name).is_some()
        || name == "cockpit/screens/symbol-overlay"
}

/// Draws one A2 [`Scene`] snapshot with the backend's camera uniform.
///
/// Rebuild the hook (or call [`SceneDrawHook::set_scene`]) when the scene
/// content changes, e.g. after a time-of-day or airport change.
pub struct SceneDrawHook {
    device: wgpu::Device,
    upload: SceneUpload,
    vertex_buffer: wgpu::Buffer,
    index_buffer: wgpu::Buffer,
    pipeline: wgpu::RenderPipeline,
    textured_quads: TexturedQuads,
}

impl SceneDrawHook {
    pub fn new(
        device: &wgpu::Device,
        camera_layout: &wgpu::BindGroupLayout,
        format: wgpu::TextureFormat,
        sample_count: u32,
        scene: Scene,
    ) -> Self {
        let upload = upload_scene(&scene);
        let vertex_buffer =
            create_buffer_for(device, "a2-scene-vertices", f32_bytes_len(&upload.vertices));
        let index_buffer =
            create_buffer_for(device, "a2-scene-indices", u32_bytes_len(&upload.indices));

        let module = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("a2-scene-shader"),
            source: wgpu::ShaderSource::Wgsl(SCENE_SHADER.into()),
        });
        let layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("a2-scene-pipeline-layout"),
            bind_group_layouts: &[Some(camera_layout)],
            immediate_size: 0,
        });
        let pipeline = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("a2-scene-pipeline"),
            layout: Some(&layout),
            vertex: wgpu::VertexState {
                module: &module,
                entry_point: Some("vs"),
                compilation_options: Default::default(),
                buffers: &[Some(wgpu::VertexBufferLayout {
                    array_stride: UPLOAD_STRIDE_BYTES as u64,
                    step_mode: wgpu::VertexStepMode::Vertex,
                    attributes: &[
                        wgpu::VertexAttribute {
                            format: wgpu::VertexFormat::Float32x3,
                            offset: 0,
                            shader_location: 0,
                        },
                        wgpu::VertexAttribute {
                            format: wgpu::VertexFormat::Float32x3,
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
                cull_mode: None, // interiors, flat markings and sky need both faces
                ..Default::default()
            },
            depth_stencil: Some(wgpu::DepthStencilState {
                format: DEPTH_FORMAT,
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
        let textured_quads = TexturedQuads::new(device, &scene);
        Self {
            device: device.clone(), upload, vertex_buffer, index_buffer, pipeline,
            textured_quads,
        }
    }

    /// Replace the displayed scene. Buffers are recreated so a larger scene
    /// never writes past the original allocation.
    pub fn set_scene(&mut self, scene: Scene) {
        self.upload = upload_scene(&scene);
        self.vertex_buffer = create_buffer_for(
            &self.device,
            "a2-scene-vertices",
            f32_bytes_len(&self.upload.vertices),
        );
        self.index_buffer = create_buffer_for(
            &self.device,
            "a2-scene-indices",
            u32_bytes_len(&self.upload.indices),
        );
        self.textured_quads.replace(&self.device, &scene);
    }

    pub fn upload(&self) -> &SceneUpload {
        &self.upload
    }
}

impl SceneHook for SceneDrawHook {
    fn record<'p>(&self, pass: &mut wgpu::RenderPass<'p>, ctx: &SceneContext<'_, '_>) {
        // Buffers are uploaded from the queue supplied with the live pass. The
        // CPU-side data is already flattened, so this is one memcpy per buffer
        // and needs no queue at hook construction time.
        ctx.queue
            .write_buffer(&self.vertex_buffer, 0, &f32_bytes(&self.upload.vertices));
        ctx.queue
            .write_buffer(&self.index_buffer, 0, &u32_bytes(&self.upload.indices));
        let has_textured_quads = !self.textured_quads.data.draws.is_empty();
        pass.set_pipeline(&self.pipeline);
        pass.set_bind_group(0, ctx.camera_bind_group, &[]);
        pass.set_vertex_buffer(0, self.vertex_buffer.slice(..));
        pass.set_index_buffer(self.index_buffer.slice(..), wgpu::IndexFormat::Uint32);
        for range in &self.upload.ranges {
            // The baked colours would draw over (or z-fight with) the real
            // screen pixels; those ranges are issued by the textured pass.
            if has_textured_quads && replaced_by_texture(&range.name) {
                continue;
            }
            pass.draw_indexed(
                range.first_index..range.first_index + range.index_count,
                0,
                0..1,
            );
        }

        if has_textured_quads {
            let textures = ctx.cockpit_textures;
            pass.set_pipeline(textures.pipeline());
            pass.set_bind_group(0, ctx.camera_bind_group, &[]);
            pass.set_vertex_buffer(0, self.textured_quads.vertex_buffer.slice(..));
            pass.set_index_buffer(
                self.textured_quads.index_buffer.slice(..),
                wgpu::IndexFormat::Uint32,
            );
            for draw in &self.textured_quads.data.draws {
                pass.set_bind_group(1, textures.bind_group(draw.slot), &[]);
                pass.draw_indexed(
                    draw.first_index..draw.first_index + draw.index_count,
                    0,
                    0..1,
                );
            }
        }
    }
}

// `wgpu::util::DeviceExt::create_buffer_init` needs `Encoded` (unsafe-cast) data;
// this crate forbids unsafe, so build little-endian bytes explicitly instead.
fn f32_bytes(values: &[f32]) -> Vec<u8> {
    let mut out = Vec::with_capacity(values.len() * 4);
    for value in values {
        out.extend_from_slice(&value.to_le_bytes());
    }
    out
}

fn u32_bytes(values: &[u32]) -> Vec<u8> {
    let mut out = Vec::with_capacity(values.len() * 4);
    for value in values {
        out.extend_from_slice(&value.to_le_bytes());
    }
    out
}

fn f32_bytes_len(values: &[f32]) -> usize {
    values.len() * std::mem::size_of::<f32>()
}

fn u32_bytes_len(values: &[u32]) -> usize {
    values.len() * std::mem::size_of::<u32>()
}

fn create_buffer_for(device: &wgpu::Device, label: &str, byte_len: usize) -> wgpu::Buffer {
    device.create_buffer(&wgpu::BufferDescriptor {
        label: Some(label),
        size: byte_len.max(4) as u64,
        usage: wgpu::BufferUsages::VERTEX
            | wgpu::BufferUsages::INDEX
            | wgpu::BufferUsages::COPY_DST,
        mapped_at_creation: false,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    struct NoopHook;
    impl SceneHook for NoopHook {
        fn record<'p>(&self, _pass: &mut wgpu::RenderPass<'p>, _ctx: &SceneContext<'_, '_>) {}
    }

    #[test]
    fn layer_for_mode_puts_cockpit_alone_in_the_interior() {
        assert_eq!(layer_for_mode(CameraMode::Cockpit), SceneLayer::Cockpit);
        for mode in [CameraMode::External, CameraMode::Chase, CameraMode::Free] {
            assert_eq!(layer_for_mode(mode), SceneLayer::Exterior, "{mode:?}");
        }
    }

    #[test]
    fn mode_hook_selects_and_reports_coverage_without_a_gpu() {
        let cockpit: Arc<dyn SceneHook> = Arc::new(NoopHook);
        let exterior: Arc<dyn SceneHook> = Arc::new(NoopHook);
        let hook = ModeSceneHook::new(Some(cockpit), Some(exterior));
        for mode in [CameraMode::Cockpit, CameraMode::External, CameraMode::Chase, CameraMode::Free] {
            assert!(hook.selected_for_mode(mode).is_some(), "{mode:?}");
            assert!(hook.covers_mode(mode), "{mode:?}");
        }

        let exterior_only = ModeSceneHook::new(None, Some(Arc::new(NoopHook) as Arc<dyn SceneHook>));
        assert!(exterior_only.selected_for_mode(CameraMode::Cockpit).is_none());
        assert!(!exterior_only.covers_mode(CameraMode::Cockpit));
        assert!(exterior_only.covers_mode(CameraMode::External));
        assert!(exterior_only.covers_mode(CameraMode::Chase));

        let empty = ModeSceneHook::new(None, None);
        assert!(!empty.covers_mode(CameraMode::Cockpit));
        assert!(!empty.covers_mode(CameraMode::Chase));
    }

    #[test]
    fn scene_parts_start_empty() {
        let parts = SceneParts::new();
        assert!(parts.is_empty());
        assert!(parts.cockpit.is_none() && parts.exterior.is_none());
    }

    #[test]
    fn a2_screen_quad_slots_are_extracted_for_b1_textures() {
        let state = sim_types::state::AircraftState::default();
        let scene = crate::scene::Scene::from_cockpit(&state);
        let data = collect_textured_quads(&scene);
        assert_eq!(data.draws.len(), 3, "pfd/nd/ecam quads expected");
        assert_eq!(
            data.draws.iter().map(|d| d.slot).collect::<Vec<_>>(),
            vec![
                CockpitScreenSlot::Pfd,
                CockpitScreenSlot::Nd,
                CockpitScreenSlot::Ecam,
            ]
        );
        assert_eq!(data.vertices.len() % TEXTURED_VERTEX_FLOATS, 0);
        assert_eq!(data.vertices.len() / TEXTURED_VERTEX_FLOATS, 12);
        assert_eq!(data.indices.len(), 18);
        assert!(data.vertices.iter().all(|f| f.is_finite()));
        // Full [0,1] UV rects survive the baked-upload flattening.
        for draw in &data.draws {
            let end = (draw.first_index + draw.index_count) as usize;
            assert_eq!(draw.index_count, 6);
            assert!(end <= data.indices.len());
            let u = |axis: usize| {
                data.indices[draw.first_index as usize..end]
                    .iter()
                    .map(|&i| data.vertices[i as usize * TEXTURED_VERTEX_FLOATS + 3 + axis])
                    .fold((f32::INFINITY, f32::NEG_INFINITY), |(lo, hi), v| {
                        (lo.min(v), hi.max(v))
                    })
            };
            assert_eq!(u(0), (0.0, 1.0));
            assert_eq!(u(1), (0.0, 1.0));
        }
        // A1 suppresses exactly the baked draws it replaces.
        for slot in CockpitScreenSlot::ALL {
            assert!(replaced_by_texture(slot.quad_name()));
        }
        assert!(replaced_by_texture("cockpit/screens/symbol-overlay"));
        assert!(!replaced_by_texture("cockpit/screen/pfd/frame"));
        assert!(collect_textured_quads(&crate::scene::SceneBuilder::new().build(&state).unwrap()).draws.is_empty());
    }

    #[test]
    fn bytes_are_little_endian() {
        // Exercise the same explicit byte conversion used for the GPU buffers.
        let out = f32_bytes(&[1.0, -2.5]);
        assert_eq!(&out[0..4], &1.0_f32.to_le_bytes());
        assert_eq!(&out[4..8], &(-2.5_f32).to_le_bytes());
        assert_eq!(u32_bytes(&[7]), 7_u32.to_le_bytes());
        assert_eq!(f32_bytes_len(&[1.0, 2.0]), 8);
    }
}
