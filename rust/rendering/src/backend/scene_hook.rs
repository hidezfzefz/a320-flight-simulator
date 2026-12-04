//! Camera-mode-aware, material- and shadow-aware A2 scene wiring (`gpu`).
//!
//! A2 owns the geometry, materials, UVs, texture slots and lighting snapshot;
//! this module is the backend consumer. It builds one material vertex buffer
//! per scene from A2's [`crate::scene::Material`] descriptors (base colour,
//! emissive, unlit flags, shadow flags) and renders it with:
//!
//! * a main-pass pipeline that samples A1's sun shadow map in group 1, and
//! * a depth-only pipeline used by the renderer's shadow pass for casters.
//!
//! Camera modes are routed exactly as before (cockpit interior vs exterior).
//! The three cockpit screen quads keep their B1 raster textures through a
//! separate unlit pipeline; their A2 materials still supply geometry and UVs.
//! Everything here is read-only with respect to simulation state.

use std::sync::Arc;

use crate::backend::cockpit_textures::CockpitScreenSlot;
use crate::backend::emissive::{ambient_scale, emissive_tint, is_emissive};
use crate::backend::renderer_impl::{SceneContext, SceneHook};
use crate::backend::shadow::ShadowMap;
use crate::backend::DEPTH_FORMAT;
use crate::camera::CameraMode;
use crate::scene::lighting::Lighting;
use crate::scene::{DrawLayer, Scene, MAT_ADDITIVE, MAT_UNLIT};

const SCENE_SHADER: &str = r#"
struct CameraUniform {
    view_proj: mat4x4<f32>,
    camera_pos: vec4<f32>,
    scene_origin: vec4<f32>,
    params: vec4<f32>,
};
@group(0) @binding(0) var<uniform> u: CameraUniform;

struct Light {
    light_vp: mat4x4<f32>,
    params: vec4<f32>, // depth bias, normal bias, strength, enabled
};
@group(1) @binding(0) var<uniform> light: Light;
@group(1) @binding(1) var shadow_tex: texture_depth_2d;
@group(1) @binding(2) var shadow_sampler: sampler_comparison;

// A2's procedural material atlas; UVs are already atlas-space in the mesh.
@group(2) @binding(0) var atlas_tex: texture_2d<f32>;
@group(2) @binding(1) var atlas_sampler: sampler;

struct Out {
    @builtin(position) clip: vec4<f32>,
    @location(0) color: vec3<f32>,
    @location(1) light_clip: vec4<f32>,
    @location(2) receive: f32,
    @location(3) uv: vec2<f32>,
    @location(4) has_texture: f32,
};

@vertex
fn vs(
    @location(0) pos: vec3<f32>,
    @location(1) color: vec3<f32>,
    @location(2) receive: f32,
    @location(3) uv: vec2<f32>,
    @location(4) has_texture: f32,
) -> Out {
    var out: Out;
    out.clip = u.view_proj * vec4<f32>(pos, 1.0);
    out.color = color;
    out.light_clip = light.light_vp * vec4<f32>(pos, 1.0);
    out.receive = receive;
    out.uv = uv;
    out.has_texture = has_texture;
    return out;
}

@fragment
fn fs(in: Out) -> @location(0) vec4<f32> {
    // Sample in uniform control flow: WGSL requires this for implicit
    // derivatives. Out-of-volume samples are replaced with full light.
    let q = in.light_clip.xyz / max(in.light_clip.w, 1e-6);
    var sampled = textureSampleCompare(
        shadow_tex, shadow_sampler, q.xy, q.z - light.params.x
    );
    if (q.x < 0.0 || q.x > 1.0 || q.y < 0.0 || q.y > 1.0 || q.z < 0.0 || q.z > 1.0) {
        sampled = 1.0;
    }
    var shade = 1.0;
    if (in.receive > 0.5 && light.params.w > 0.5) {
        shade = mix(1.0, sampled, light.params.z);
    }
    // A2's atlas cells are procedural placeholders; multiply their tone onto
    // the baked material colour. Untextured materials keep their own colour.
    let texel = textureSample(atlas_tex, atlas_sampler, in.uv);
    let albedo = mix(vec3<f32>(1.0), texel.rgb, in.has_texture);
    return vec4<f32>(in.color * albedo * shade, 1.0);
}
"#;

/// Floats per shaded vertex:
/// `position[3], color[3], receive_shadow[1], uv[2], has_texture[1]`.
pub const MATERIAL_VERTEX_FLOATS: usize = 10;
/// Floats per textured quad vertex: transformed `position[3]` + `uv[2]`.
pub const TEXTURED_VERTEX_FLOATS: usize = 5;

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
    /// so the backend keeps its built-in clear-scene preview. `shadow` supplies
    /// the group-1 layout shared by the sun shadow map.
    pub fn build_hook(
        &self,
        device: &wgpu::Device,
        camera_layout: &wgpu::BindGroupLayout,
        shadow: &ShadowMap,
        atlas_layout: &wgpu::BindGroupLayout,
        format: wgpu::TextureFormat,
        sample_count: u32,
    ) -> Option<ModeSceneHook> {
        if self.is_empty() {
            return None;
        }
        let cockpit = self.cockpit.as_ref().map(|scene| {
            Arc::new(SceneDrawHook::new(
                device, camera_layout, shadow, atlas_layout, format, sample_count, scene.clone(),
            )) as Arc<dyn SceneHook>
        });
        let exterior = self.exterior.as_ref().map(|scene| {
            Arc::new(SceneDrawHook::new(
                device, camera_layout, shadow, atlas_layout, format, sample_count, scene.clone(),
            )) as Arc<dyn SceneHook>
        });
        Some(ModeSceneHook::new(cockpit, exterior))
    }
}

/// Routes `record` and `record_shadow` to the layer chosen by camera mode.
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

    fn record_shadow<'p>(&self, pass: &mut wgpu::RenderPass<'p>, ctx: &SceneContext<'_, '_>) {
        if let Some(hook) = self.selected_for_mode(ctx.frame.camera_mode) {
            hook.record_shadow(pass, ctx);
        }
    }

    fn lighting(&self) -> Option<&Lighting> {
        // Shadow volumes for both layers use the same per-frame sun, so either
        // layer's snapshot is valid. Prefer cockpit when available.
        self.cockpit
            .as_deref()
            .and_then(|h| h.lighting())
            .or_else(|| self.exterior.as_deref().and_then(|h| h.lighting()))
    }

    fn covers_mode(&self, mode: CameraMode) -> bool {
        self.selected_for_mode(mode).is_some()
    }
}

/// One A2 draw call's material/shadow metadata in GPU-ready form.
#[derive(Clone, Debug, PartialEq)]
pub struct MaterialRange {
    pub name: String,
    pub first_index: u32,
    pub index_count: u32,
    /// 1.0 when A2 says the material receives sun shadows.
    pub receive_shadow: f32,
    /// True when A2 says the part casts sun shadows.
    pub casts_shadow: bool,
    /// True for A2 emissive/additive parts (nav lights, airport lights).
    pub emissive: bool,
}

/// CPU-side material upload built only from A2 scene data. Headless-testable.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct MaterialData {
    /// Interleaved `position[3], color[3], receive[1], uv[2], has_texture[1]`
    /// in render coordinates. UVs are already A2 atlas-space for textured parts.
    pub vertices: Vec<f32>,
    pub indices: Vec<u32>,
    pub ranges: Vec<MaterialRange>,
}

/// Bake A2 materials into the shaded vertex layout. This is the same lighting
/// approximation as `scene::upload::upload_scene` (Lambert + hemisphere
/// ambient, unlit/emissive shortcut) with A2's `receives_shadow` / `casts_shadow`
/// flags carried per draw instead of being dropped.
fn build_material_data(scene: &Scene) -> MaterialData {
    let mut data = MaterialData::default();
    let sun = scene.lighting().sun.direction;
    let ambient = scene.lighting().ambient.intensity.clamp(0.0, 1.5);
    for cmd in scene.draw_commands() {
        let Some(mesh) = scene.mesh(cmd.mesh) else { continue; };
        if mesh.vertices.is_empty() || mesh.indices.is_empty() {
            continue;
        }
        let unlit = cmd.material.flags & (MAT_UNLIT | MAT_ADDITIVE) != 0;
        let emissive = is_emissive(&cmd.material);
        let has_texture = if cmd.material.texture.is_some() { 1.0 } else { 0.0 };
        let receive = if cmd.receives_shadow && !unlit && cmd.material.layer != DrawLayer::Sky {
            1.0
        } else {
            0.0
        };
        let casts = cmd.casts_shadow && cmd.material.layer != DrawLayer::Sky;
        let first_vertex = data.vertices.len() / MATERIAL_VERTEX_FLOATS;
        let first_index = data.indices.len() as u32;
        for v in &mesh.vertices {
            let world = cmd.transform.apply_position(v.position);
            let base = [
                cmd.material.base_color[0] * v.color[0],
                cmd.material.base_color[1] * v.color[1],
                cmd.material.base_color[2] * v.color[2],
            ];
            let rgb = if emissive {
                // A2's LightData intensity is already folded into
                // `Material::glow`; additive blending supplies the glow.
                emissive_tint(&cmd.material)
            } else if unlit {
                [
                    base[0] + cmd.material.emissive[0],
                    base[1] + cmd.material.emissive[1],
                    base[2] + cmd.material.emissive[2],
                ]
            } else {
                let n = cmd.transform.apply_direction(v.normal);
                let nlen = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt();
                let n = if nlen > 1e-9 {
                    [n[0] / nlen, n[1] / nlen, n[2] / nlen]
                } else {
                    [0.0, 0.0, 1.0]
                };
                let ndotl = (n[0] * sun[0] + n[1] * sun[1] + n[2] * sun[2]).max(0.0);
                let diffuse = 0.18 * ambient + 0.82 * scene.lighting().sun.intensity * ndotl;
                [
                    (base[0] * diffuse + cmd.material.emissive[0]).max(0.0),
                    (base[1] * diffuse + cmd.material.emissive[1]).max(0.0),
                    (base[2] * diffuse + cmd.material.emissive[2]).max(0.0),
                ]
            };
            data.vertices.extend_from_slice(&[
                world[0], world[2], -world[1], rgb[0], rgb[1], rgb[2], receive,
                v.uv[0], v.uv[1], has_texture,
            ]);
        }
        data.indices.extend(mesh.indices.iter().map(|i| i + first_vertex as u32));
        data.ranges.push(MaterialRange {
            name: cmd.name.clone(),
            first_index,
            index_count: mesh.indices.len() as u32,
            receive_shadow: receive,
            casts_shadow: casts,
            emissive,
        });
    }
    data
}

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

fn collect_textured_quads(scene: &Scene) -> TexturedQuadData {
    let mut data = TexturedQuadData::default();
    for cmd in scene.draw_commands() {
        let Some(slot) = CockpitScreenSlot::from_quad_name(&cmd.name) else { continue; };
        let Some(mesh) = scene.mesh(cmd.mesh) else { continue; };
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

struct TexturedQuads {
    data: TexturedQuadData,
    vertex_buffer: wgpu::Buffer,
    index_buffer: wgpu::Buffer,
}

impl TexturedQuads {
    fn new(device: &wgpu::Device, scene: &Scene) -> Self {
        let data = collect_textured_quads(scene);
        let vertex_buffer = create_buffer_for(
            device, "a2-cockpit-textured-vertices", f32_bytes_len(&data.vertices),
        );
        let index_buffer = create_buffer_for(
            device, "a2-cockpit-textured-indices", u32_bytes_len(&data.indices),
        );
        Self { data, vertex_buffer, index_buffer }
    }

    fn replace(&mut self, device: &wgpu::Device, scene: &Scene) {
        *self = Self::new(device, scene);
    }
}

/// True for A2 baked draws replaced by the B1 texture pipeline. The geometry
/// only symbol overlay is suppressed as well: B1's raster already has symbols.
fn replaced_by_texture(name: &str) -> bool {
    CockpitScreenSlot::from_quad_name(name).is_some()
        || name == "cockpit/screens/symbol-overlay"
}

/// Draws one A2 [`Scene`] with A2's materials and sun shadows.
pub struct SceneDrawHook {
    device: wgpu::Device,
    material: MaterialData,
    /// Lighting baked into the scene when A2 built it (ambient ratio base).
    baked_lighting: Lighting,
    vertex_buffer: wgpu::Buffer,
    index_buffer: wgpu::Buffer,
    pipeline: wgpu::RenderPipeline,
    emissive_pipeline: wgpu::RenderPipeline,
    textured_quads: TexturedQuads,
}

impl SceneDrawHook {
    pub fn new(
        device: &wgpu::Device,
        camera_layout: &wgpu::BindGroupLayout,
        shadow: &ShadowMap,
        atlas_layout: &wgpu::BindGroupLayout,
        format: wgpu::TextureFormat,
        sample_count: u32,
        scene: Scene,
    ) -> Self {
        let lighting = scene.lighting().clone();
        let material = build_material_data(&scene);
        let vertex_buffer = create_buffer_for(
            device, "a2-material-vertices", f32_bytes_len(&material.vertices),
        );
        let index_buffer = create_buffer_for(
            device, "a2-material-indices", u32_bytes_len(&material.indices),
        );

        let module = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("a2-scene-shader"),
            source: wgpu::ShaderSource::Wgsl(SCENE_SHADER.into()),
        });
        let layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("a2-scene-pipeline-layout"),
            bind_group_layouts: &[
                Some(camera_layout),
                Some(shadow.main_layout()),
                Some(atlas_layout),
            ],
            immediate_size: 0,
        });
        let pipeline = build_scene_pipeline(
            device, &module, &layout, format, sample_count, false,
        );
        let emissive_pipeline = build_scene_pipeline(
            device, &module, &layout, format, sample_count, true,
        );
        let textured_quads = TexturedQuads::new(device, &scene);
        Self {
            device: device.clone(), material, baked_lighting: lighting, vertex_buffer,
            index_buffer, pipeline, emissive_pipeline, textured_quads,
        }
    }

    /// Replace the displayed scene. Buffers and lighting are rebuilt together.
    pub fn set_scene(&mut self, scene: Scene) {
        self.baked_lighting = scene.lighting().clone();
        self.material = build_material_data(&scene);
        self.vertex_buffer = create_buffer_for(
            &self.device, "a2-material-vertices", f32_bytes_len(&self.material.vertices),
        );
        self.index_buffer = create_buffer_for(
            &self.device, "a2-material-indices", u32_bytes_len(&self.material.indices),
        );
        self.textured_quads.replace(&self.device, &scene);
    }

    /// Read-only A2 material upload (headless inspection and tests).
    pub fn material(&self) -> &MaterialData {
        &self.material
    }
}

/// Apply the per-frame ambient ratio to lit vertices only. Emissive parts and
/// unlit sky keep their baked A2 colours. Pure and headless-testable.
fn ambient_adjusted_vertices(vertices: &[f32], scale: [f32; 3]) -> Vec<f32> {
    let mut out = Vec::with_capacity(vertices.len());
    for vertex in vertices.chunks_exact(MATERIAL_VERTEX_FLOATS) {
        let lit = vertex[6] > 0.5;
        for (index, &value) in vertex.iter().enumerate() {
            out.push(if lit && (3..6).contains(&index) {
                value * scale[index - 3]
            } else {
                value
            });
        }
    }
    out
}

/// Build the shared-geometry pipeline. `additive` switches to A2's light
/// parts: source + destination colour, no depth writes, so beacons glow on
/// top of the opaque scene without punching a hole in the depth buffer.
fn build_scene_pipeline(
    device: &wgpu::Device,
    module: &wgpu::ShaderModule,
    layout: &wgpu::PipelineLayout,
    format: wgpu::TextureFormat,
    sample_count: u32,
    additive: bool,
) -> wgpu::RenderPipeline {
    device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
        label: Some(if additive { "a2-emissive-pipeline" } else { "a2-scene-pipeline" }),
        layout: Some(layout),
        vertex: wgpu::VertexState {
            module,
            entry_point: Some("vs"),
            compilation_options: Default::default(),
            buffers: &[Some(wgpu::VertexBufferLayout {
                array_stride: MATERIAL_VERTEX_FLOATS as u64 * std::mem::size_of::<f32>() as u64,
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
                    wgpu::VertexAttribute {
                        format: wgpu::VertexFormat::Float32,
                        offset: 24,
                        shader_location: 2,
                    },
                    wgpu::VertexAttribute {
                        format: wgpu::VertexFormat::Float32x2,
                        offset: 28,
                        shader_location: 3,
                    },
                    wgpu::VertexAttribute {
                        format: wgpu::VertexFormat::Float32,
                        offset: 36,
                        shader_location: 4,
                    },
                ],
            })],
        },
        fragment: Some(wgpu::FragmentState {
            module,
            entry_point: Some("fs"),
            compilation_options: Default::default(),
            targets: &[Some(wgpu::ColorTargetState {
                format,
                blend: if additive {
                    Some(wgpu::BlendState {
                        color: wgpu::BlendComponent {
                            src_factor: wgpu::BlendFactor::One,
                            dst_factor: wgpu::BlendFactor::One,
                            operation: wgpu::BlendOperation::Add,
                        },
                        alpha: wgpu::BlendComponent {
                            src_factor: wgpu::BlendFactor::One,
                            dst_factor: wgpu::BlendFactor::One,
                            operation: wgpu::BlendOperation::Add,
                        },
                    })
                } else {
                    None
                },
                write_mask: wgpu::ColorWrites::ALL,
            })],
        }),
        primitive: wgpu::PrimitiveState {
            topology: wgpu::PrimitiveTopology::TriangleList,
            cull_mode: None,
            ..Default::default()
        },
        depth_stencil: Some(wgpu::DepthStencilState {
            format: DEPTH_FORMAT,
            depth_write_enabled: Some(!additive),
            depth_compare: Some(if additive {
                wgpu::CompareFunction::LessEqual
            } else {
                wgpu::CompareFunction::Less
            }),
            stencil: Default::default(),
            bias: Default::default(),
        }),
        multisample: wgpu::MultisampleState { count: sample_count.max(1), ..Default::default() },
        multiview_mask: None,
        cache: None,
    })
}

impl SceneHook for SceneDrawHook {
    fn record<'p>(&self, pass: &mut wgpu::RenderPass<'p>, ctx: &SceneContext<'_, '_>) {
        // Re-bake only the ambient term each frame: emissive lights and sky
        // keep their A2 colours, lit geometry follows time of day.
        let scale = ambient_scale(&self.baked_lighting, ctx.lighting);
        let vertices = ambient_adjusted_vertices(&self.material.vertices, scale);
        ctx.queue.write_buffer(&self.vertex_buffer, 0, &f32_bytes(&vertices));
        ctx.queue
            .write_buffer(&self.index_buffer, 0, &u32_bytes(&self.material.indices));
        let has_textured_quads = !self.textured_quads.data.draws.is_empty();
        pass.set_bind_group(0, ctx.camera_bind_group, &[]);
        pass.set_bind_group(1, ctx.shadow.main_bind_group(), &[]);
        pass.set_bind_group(2, ctx.scene_textures.bind_group(), &[]);
        pass.set_vertex_buffer(0, self.vertex_buffer.slice(..));
        pass.set_index_buffer(self.index_buffer.slice(..), wgpu::IndexFormat::Uint32);

        pass.set_pipeline(&self.pipeline);
        let mut using_additive = false;
        for range in &self.material.ranges {
            if has_textured_quads && replaced_by_texture(&range.name) {
                continue;
            }
            if range.emissive != using_additive {
                pass.set_pipeline(if range.emissive {
                    &self.emissive_pipeline
                } else {
                    &self.pipeline
                });
                using_additive = range.emissive;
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

    fn record_shadow<'p>(&self, pass: &mut wgpu::RenderPass<'p>, ctx: &SceneContext<'_, '_>) {
        pass.set_pipeline(ctx.shadow.depth_pipeline());
        pass.set_bind_group(0, ctx.shadow.light_bind_group(), &[]);
        pass.set_vertex_buffer(0, self.vertex_buffer.slice(..));
        pass.set_index_buffer(self.index_buffer.slice(..), wgpu::IndexFormat::Uint32);
        for range in &self.material.ranges {
            if !range.casts_shadow || range.emissive {
                continue;
            }
            pass.draw_indexed(
                range.first_index..range.first_index + range.index_count,
                0,
                0..1,
            );
        }
    }

    fn lighting(&self) -> Option<&Lighting> {
        Some(&self.baked_lighting)
    }
}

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
    fn material_upload_consumes_a2_materials_and_shadow_flags() {
        let state = sim_types::state::AircraftState::default();
        let scene = crate::scene::SceneBuilder::new().build(&state).unwrap();
        let data = build_material_data(&scene);
        assert_eq!(data.vertices.len() % MATERIAL_VERTEX_FLOATS, 0);
        assert!(data.vertices.iter().all(|f| f.is_finite()));
        assert_eq!(data.ranges.len(), scene.draw_commands().len());
        assert!(data.ranges.iter().any(|r| r.receive_shadow == 1.0), "lit receivers expected");
        assert!(data.ranges.iter().any(|r| r.receive_shadow == 0.0), "unlit/sky expected");
        assert!(data.ranges.iter().any(|r| r.casts_shadow), "casters expected");
        assert!(data.ranges.iter().any(|r| !r.casts_shadow), "non-casters expected");
        // A2's material atlas bindings and UVs survive into the GPU layout.
        let has_atlas = |v: &[f32]| v[9] > 0.5;
        assert!(data.vertices.chunks_exact(MATERIAL_VERTEX_FLOATS).any(has_atlas));
        assert!(data.vertices.chunks_exact(MATERIAL_VERTEX_FLOATS).any(|v| !has_atlas(v)));
        // Only atlas-bound parts need in-range UVs; sky/light meshes keep
        // their own (possibly metric) UVs and never sample the atlas.
        assert!(data.vertices.chunks_exact(MATERIAL_VERTEX_FLOATS)
            .all(|v| v[9] < 0.5
                || ((0.0..=1.0).contains(&v[7]) && (0.0..=1.0).contains(&v[8]))));
        let mut next = 0u32;
        let mut last_vertex = 0usize;
        for r in &data.ranges {
            assert_eq!(r.first_index, next);
            next += r.index_count;
            assert_eq!(r.name, scene.draw_commands()[last_vertex].name);
            last_vertex += 1;
        }
        assert_eq!(next as usize, data.indices.len());
        assert!(data.indices.iter().all(|&i| (i as usize) < data.vertices.len() / MATERIAL_VERTEX_FLOATS));
    }

    #[test]
    fn a2_screen_quad_slots_are_extracted_for_b1_textures() {
        let state = sim_types::state::AircraftState::default();
        let scene = crate::scene::Scene::from_cockpit(&state);
        let data = collect_textured_quads(&scene);
        assert_eq!(data.draws.len(), 3, "pfd/nd/ecam quads expected");
        assert_eq!(
            data.draws.iter().map(|d| d.slot).collect::<Vec<_>>(),
            vec![CockpitScreenSlot::Pfd, CockpitScreenSlot::Nd, CockpitScreenSlot::Ecam]
        );
        assert_eq!(data.vertices.len() / TEXTURED_VERTEX_FLOATS, 12);
        assert_eq!(data.indices.len(), 18);
        assert!(data.vertices.iter().all(|f| f.is_finite()));
        for draw in &data.draws {
            let end = (draw.first_index + draw.index_count) as usize;
            assert_eq!(draw.index_count, 6);
            let u = |axis: usize| {
                data.indices[draw.first_index as usize..end]
                    .iter()
                    .map(|&i| data.vertices[i as usize * TEXTURED_VERTEX_FLOATS + 3 + axis])
                    .fold((f32::INFINITY, f32::NEG_INFINITY), |(lo, hi), v| (lo.min(v), hi.max(v)))
            };
            assert_eq!(u(0), (0.0, 1.0));
            assert_eq!(u(1), (0.0, 1.0));
        }
        for slot in CockpitScreenSlot::ALL {
            assert!(replaced_by_texture(slot.quad_name()));
        }
        assert!(replaced_by_texture("cockpit/screens/symbol-overlay"));
        assert!(!replaced_by_texture("cockpit/screen/pfd/frame"));
    }

    #[test]
    fn real_device_records_shadow_and_material_passes_without_validation_errors() {
        let instance = wgpu::Instance::new(wgpu::InstanceDescriptor {
            backends: wgpu::Backends::PRIMARY,
            ..wgpu::InstanceDescriptor::new_without_display_handle()
        });
        let Some(adapter) = pollster::block_on(instance.request_adapter(
            &wgpu::RequestAdapterOptions::default(),
        ))
        .ok()
        else {
            eprintln!("[scene hook] skipped validation test: no adapter");
            return;
        };
        let (device, queue) = pollster::block_on(adapter.request_device(
            &wgpu::DeviceDescriptor::default(),
        ))
        .expect("device");
        let format = wgpu::TextureFormat::Rgba8Unorm;
        let state = sim_types::state::AircraftState::default();
        let lighting = crate::scene::lighting_from_state(&state, Some(43_200.0), None, 172);
        let scene = crate::scene::SceneBuilder::new().build(&state).unwrap();

        let camera_buffer = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("test-camera-uniform"),
            size: crate::backend::uniforms::CAMERA_UNIFORM_BYTES as u64,
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let camera_layout = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("test-camera-bgl"),
            entries: &[wgpu::BindGroupLayoutEntry {
                binding: 0,
                visibility: wgpu::ShaderStages::VERTEX | wgpu::ShaderStages::FRAGMENT,
                ty: wgpu::BindingType::Buffer {
                    ty: wgpu::BufferBindingType::Uniform,
                    has_dynamic_offset: false,
                    min_binding_size: None,
                },
                count: None,
            }],
        });
        let camera_bind_group = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("test-camera-bg"),
            layout: &camera_layout,
            entries: &[wgpu::BindGroupEntry {
                binding: 0,
                resource: camera_buffer.as_entire_binding(),
            }],
        });

        let mut shadow = ShadowMap::new(&device, &lighting.shadow);
        shadow.update(&queue, &lighting, [0.0, 0.0, 0.0]);
        let atlas = crate::backend::SceneTextures::new(&device, &queue);
        let cockpit = crate::backend::CockpitTextures::new(&device, &camera_layout, format, 1);
        let hook = SceneDrawHook::new(
            &device, &camera_layout, &shadow, atlas.layout(), format, 1, scene,
        );
        let frame = crate::renderer::FrameData {
            camera_mode: CameraMode::External,
            state,
            hud: "",
            debug_overlay: false,
        };
        let ctx = SceneContext {
            device: &device,
            queue: &queue,
            camera_bind_group: &camera_bind_group,
            cockpit_textures: &cockpit,
            shadow: &shadow,
            scene_textures: &atlas,
            lighting: &lighting,
            frame: &frame,
            width: 64,
            height: 64,
            sample_count: 1,
        };

        let colour = device.create_texture(&wgpu::TextureDescriptor {
            label: Some("test-colour"),
            size: wgpu::Extent3d { width: 64, height: 64, depth_or_array_layers: 1 },
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format,
            usage: wgpu::TextureUsages::RENDER_ATTACHMENT,
            view_formats: &[],
        });
        let colour_view = colour.create_view(&wgpu::TextureViewDescriptor::default());
        let depth = crate::backend::device::create_depth_texture(&device, 64, 64, 1);
        let depth_view = depth.create_view(&wgpu::TextureViewDescriptor::default());

        let mut encoder = device.create_command_encoder(&wgpu::CommandEncoderDescriptor {
            label: Some("test-scene-encoder"),
        });
        let scope = device.push_error_scope(wgpu::ErrorFilter::Validation);
        {
            let mut shadow_pass = shadow.begin_pass(&mut encoder);
            hook.record_shadow(&mut shadow_pass, &ctx);
        }
        {
            let mut pass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
                label: Some("test-main-pass"),
                color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                    view: &colour_view,
                    resolve_target: None,
                    depth_slice: None,
                    ops: wgpu::Operations {
                        load: wgpu::LoadOp::Clear(wgpu::Color::BLACK),
                        store: wgpu::StoreOp::Store,
                    },
                })],
                depth_stencil_attachment: Some(wgpu::RenderPassDepthStencilAttachment {
                    view: &depth_view,
                    depth_ops: Some(wgpu::Operations {
                        load: wgpu::LoadOp::Clear(1.0),
                        store: wgpu::StoreOp::Store,
                    }),
                    stencil_ops: None,
                }),
                timestamp_writes: None,
                occlusion_query_set: None,
                multiview_mask: None,
            });
            hook.record(&mut pass, &ctx);
        }
        queue.submit([encoder.finish()]);
        let error = pollster::block_on(scope.pop());
        assert!(error.is_none(), "wgpu validation error: {error:?}");
    }

    #[test]
    fn bytes_are_little_endian() {
        let out = f32_bytes(&[1.0, -2.5]);
        assert_eq!(&out[0..4], &1.0_f32.to_le_bytes());
        assert_eq!(&out[4..8], &(-2.5_f32).to_le_bytes());
        assert_eq!(u32_bytes(&[7]), 7_u32.to_le_bytes());
        assert_eq!(f32_bytes_len(&[1.0, 2.0]), 8);
    }
}
