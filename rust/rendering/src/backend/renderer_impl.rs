//! The real wgpu renderer: swap chain, MSAA/depth targets, camera uniform,
//! depth-tested clear-scene pipeline and a scene hook for role 2.
//!
//! Only compiled with the `gpu` feature. The struct owns all GPU resources so
//! it can be moved into the winit `ApplicationHandler` and present frames
//! without touching simulation state (INTERFACES.md §6).

use std::sync::Arc;

use sim_types::SimError;

use crate::backend::cockpit_textures::{screens_visible, CockpitTextures};
use crate::backend::device::{create_depth_texture, create_msaa_texture, surface_configuration};
use crate::backend::geometry::{clear_scene_vertices, clear_scene_vertex_count, VERTEX_STRIDE};
use crate::backend::scene_textures::SceneTextures;
use crate::backend::shadow::ShadowMap;
use crate::backend::uniforms::CameraUniform;
use crate::backend::DEPTH_FORMAT;
#[cfg(feature = "gpu-timer-query")]
use crate::backend::timer::GpuTimer;
use crate::camera::{camera_view_projection_toward, ned_to_render, rotate_body_to_ned, Camera, CameraMode};
use crate::renderer::{FrameData, Renderer};
use crate::scene::lighting::{lighting_from_state, Lighting, ShadowMapDescriptor};

const SHADER: &str = include_str!("shader.wgsl");
/// Hardware MSAA sample count used for the colour and depth attachments.
pub const DEFAULT_SAMPLE_COUNT: u32 = 4;

/// Resources a scene hook may need while recording extra draw calls.
///
/// Role 2 receives this alongside the live `wgpu::RenderPass` so it can bind
/// its own pipelines/buffers and issue draws into the same MSAA + depth pass.
pub struct SceneContext<'a, 'f> {
    pub device: &'a wgpu::Device,
    pub queue: &'a wgpu::Queue,
    /// The camera uniform bind group from this renderer (group 0).
    pub camera_bind_group: &'a wgpu::BindGroup,
    /// B1 screen textures for this frame, updated by the renderer before the
    /// pass. Scene hooks bind them to A2's cockpit screen-quad slots.
    pub cockpit_textures: &'a CockpitTextures,
    /// A2 descriptor-driven sun shadow map, updated for this frame.
    pub shadow: &'a ShadowMap,
    /// Uploaded A2 material atlas (group 2 of the shaded scene pipeline).
    pub scene_textures: &'a SceneTextures,
    /// A2 lighting for this frame, used for time-of-day ambient adjustment.
    pub lighting: &'a Lighting,
    pub frame: &'f FrameData<'f>,
    pub width: u32,
    pub height: u32,
    pub sample_count: u32,
}

/// Extension point for role 2's 3D geometry. `record` is called after the
/// built-in clear scene, inside the same render pass, before submission.
pub trait SceneHook: Send + Sync {
    fn record<'p>(&self, pass: &mut wgpu::RenderPass<'p>, ctx: &SceneContext<'_, '_>);

    /// Draw this scene's shadow casters into the sun's depth-only pass.
    /// Default is a no-op so older hooks keep working unchanged.
    fn record_shadow<'p>(&self, _pass: &mut wgpu::RenderPass<'p>, _ctx: &SceneContext<'_, '_>) {}

    /// A2's lighting snapshot for this scene. The renderer uses it to aim the
    /// sun shadow volume; `None` falls back to state-derived lighting.
    fn lighting(&self) -> Option<&Lighting> {
        None
    }

    /// True when this hook supplies a complete scene for `mode`. The renderer
    /// suppresses its built-in placeholder geometry for covered modes, so an
    /// A2 cockpit interior is not occluded by the schematic ground/marker.
    /// Override in mode-aware hooks; default `false` keeps older hooks working.
    fn covers_mode(&self, _mode: CameraMode) -> bool {
        false
    }
}

/// No-op hook used by the clear-scene-only default.
pub struct EmptySceneHook;
impl SceneHook for EmptySceneHook {
    fn record<'p>(&self, _pass: &mut wgpu::RenderPass<'p>, _ctx: &SceneContext<'_, '_>) {}
}

/// Owns a wgpu surface and everything needed to present one frame.
pub struct WgpuRenderer {
    device: wgpu::Device,
    queue: wgpu::Queue,
    surface: wgpu::Surface<'static>,
    config: wgpu::SurfaceConfiguration,
    sample_count: u32,

    msaa_texture: wgpu::Texture,
    msaa_view: wgpu::TextureView,
    depth_texture: wgpu::Texture,
    depth_view: wgpu::TextureView,

    uniform: CameraUniform,
    uniform_buffer: wgpu::Buffer,
    camera_bind_group_layout: wgpu::BindGroupLayout,
    camera_bind_group: wgpu::BindGroup,
    /// Per-frame B1 cockpit display textures and their sampling pipeline.
    cockpit_textures: CockpitTextures,
    /// Sun shadow map (depth target, light uniform, bind groups).
    shadow: ShadowMap,
    /// A2's uploaded procedural material atlas.
    scene_textures: SceneTextures,
    /// Number of depth-only shadow passes submitted.
    shadow_passes: u64,
    vertex_buffer: wgpu::Buffer,
    vertex_count: u32,
    pipeline: wgpu::RenderPipeline,

    scene_hook: Option<Arc<dyn SceneHook>>,
    camera: Camera,
    simulation_time: f64,
    /// Frames for which a swap-chain texture was acquired (may be skipped by
    /// the compositor without any drawing taking place).
    frames_presented: u64,
    /// Frames for which a render pass was actually recorded and submitted.
    /// This is the counter used by the bounded window self-test: a compositor
    /// timeout/occlusion must not be reported as a presented window frame.
    frames_drawn: u64,
    width: u32,
    height: u32,
    /// Optional render-pass timestamp queries (`gpu-timer-query` only).
    #[cfg(feature = "gpu-timer-query")]
    timer: Option<GpuTimer>,
}

impl std::fmt::Debug for WgpuRenderer {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("WgpuRenderer")
            .field("width", &self.width)
            .field("height", &self.height)
            .field("sample_count", &self.sample_count)
            .field("frames_presented", &self.frames_presented)
            .finish_non_exhaustive()
    }
}

impl WgpuRenderer {
    /// Build all GPU resources for `surface`. `width`/`height` are the initial
    /// physical (pixel) dimensions from `winit::window::Window::inner_size`.
    ///
    /// The adapter is passed explicitly because wgpu surface capabilities are
    /// queried against the adapter that will present to this surface.
    pub fn new(
        device: wgpu::Device,
        queue: wgpu::Queue,
        adapter: &wgpu::Adapter,
        surface: wgpu::Surface<'static>,
        width: u32,
        height: u32,
        sample_count: u32,
    ) -> Result<Self, SimError> {
        let config = surface_configuration(&surface, adapter, width, height)?;
        let sample_count = sample_count.max(1).min(8);
        surface.configure(&device, &config);

        let (msaa_texture, msaa_view, depth_texture, depth_view) =
            Self::create_targets(&device, &config, width, height, sample_count);

        let uniform_buffer = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("rendering-camera-uniform"),
            size: crate::backend::uniforms::CAMERA_UNIFORM_BYTES as u64,
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });

        let camera_bind_group_layout =
            device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
                label: Some("rendering-camera-bgl"),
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
            label: Some("rendering-camera-bg"),
            layout: &camera_bind_group_layout,
            entries: &[wgpu::BindGroupEntry {
                binding: 0,
                resource: uniform_buffer.as_entire_binding(),
            }],
        });

        // B1's PFD/ND/ECAM textures share this group-0 camera layout; the
        // backend owns them so a scene hook never needs a device of its own.
        let cockpit_textures = CockpitTextures::new(
            &device,
            &camera_bind_group_layout,
            config.format,
            sample_count,
        );
        // A2's default descriptor sizes the target; per-frame sun direction,
        // volume and biases are uploaded by `present_frame`.
        let shadow = ShadowMap::new(&device, &ShadowMapDescriptor::default());
        let scene_textures = SceneTextures::new(&device, &queue);

        let vertices = clear_scene_vertices();
        let vertex_buffer = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("rendering-clear-scene-vertices"),
            size: (vertices.len() * std::mem::size_of::<f32>()) as u64,
            usage: wgpu::BufferUsages::VERTEX | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        queue.write_buffer(&vertex_buffer, 0, &f32_slice_to_le_bytes(&vertices));

        let pipeline_layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("rendering-clear-pipeline-layout"),
            bind_group_layouts: &[Some(&camera_bind_group_layout)],
            immediate_size: 0,
        });
        let shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("rendering-clear-scene-wgsl"),
            source: wgpu::ShaderSource::Wgsl(SHADER.into()),
        });
        let pipeline = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("rendering-clear-depth-msaa-pipeline"),
            layout: Some(&pipeline_layout),
            vertex: wgpu::VertexState {
                module: &shader,
                entry_point: Some("vs_main"),
                compilation_options: Default::default(),
                buffers: &[Some(wgpu::VertexBufferLayout {
                    array_stride: VERTEX_STRIDE,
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
                    ],
                })],
            },
            primitive: wgpu::PrimitiveState {
                topology: wgpu::PrimitiveTopology::TriangleList,
                strip_index_format: None,
                front_face: wgpu::FrontFace::Ccw,
                cull_mode: None,
                unclipped_depth: false,
                polygon_mode: wgpu::PolygonMode::Fill,
                conservative: false,
            },
            depth_stencil: Some(wgpu::DepthStencilState {
                format: DEPTH_FORMAT,
                depth_write_enabled: Some(true),
                depth_compare: Some(wgpu::CompareFunction::Less),
                stencil: Default::default(),
                bias: Default::default(),
            }),
            multisample: wgpu::MultisampleState {
                count: sample_count,
                mask: !0,
                alpha_to_coverage_enabled: false,
            },
            fragment: Some(wgpu::FragmentState {
                module: &shader,
                entry_point: Some("fs_main"),
                compilation_options: Default::default(),
                targets: &[Some(wgpu::ColorTargetState {
                    format: config.format,
                    blend: None,
                    write_mask: wgpu::ColorWrites::ALL,
                })],
            }),
            multiview_mask: None,
            cache: None,
        });

        // Keep a valid uniform buffer before the first frame.
        let uniform = CameraUniform::default();
        queue.write_buffer(&uniform_buffer, 0, &uniform.to_le_bytes());

        #[cfg(feature = "gpu-timer-query")]
        let timer = GpuTimer::new(&device, adapter);

        Ok(Self {
            device,
            queue,
            surface,
            config,
            sample_count,
            msaa_texture,
            msaa_view,
            depth_texture,
            depth_view,
            uniform,
            uniform_buffer,
            camera_bind_group_layout,
            camera_bind_group,
            cockpit_textures,
            shadow,
            scene_textures,
            shadow_passes: 0,
            vertex_buffer,
            vertex_count: clear_scene_vertex_count(),
            pipeline,
            scene_hook: None,
            camera: Camera::default(),
            simulation_time: 0.0,
            frames_presented: 0,
            frames_drawn: 0,
            width,
            height,
            #[cfg(feature = "gpu-timer-query")]
            timer,
        })
    }

    fn create_targets(
        device: &wgpu::Device,
        config: &wgpu::SurfaceConfiguration,
        width: u32,
        height: u32,
        sample_count: u32,
    ) -> (wgpu::Texture, wgpu::TextureView, wgpu::Texture, wgpu::TextureView) {
        let msaa = create_msaa_texture(device, width, height, config.format, sample_count);
        let depth = create_depth_texture(device, width, height, sample_count);
        let msaa_view = msaa.create_view(&wgpu::TextureViewDescriptor::default());
        let depth_view = depth.create_view(&wgpu::TextureViewDescriptor::default());
        (msaa, msaa_view, depth, depth_view)
    }

    /// Stable backend label for diagnostics and telemetry.
    pub fn backend_name(&self) -> &'static str {
        "gpu-wgpu-30"
    }

    /// Supply the optional scene hook (role 2) called inside every render pass.
    pub fn set_scene_hook(&mut self, hook: Option<Arc<dyn SceneHook>>) {
        self.scene_hook = hook;
    }

    /// Camera bind group (group 0) shared with scene hooks.
    pub fn camera_bind_group(&self) -> &wgpu::BindGroup {
        &self.camera_bind_group
    }

    pub fn camera_bind_group_layout(&self) -> &wgpu::BindGroupLayout {
        &self.camera_bind_group_layout
    }

    /// Read-only view of the per-frame cockpit screen textures (diagnostics
    /// and bounded-window evidence).
    pub fn cockpit_textures(&self) -> &CockpitTextures {
        &self.cockpit_textures
    }

    /// Read-only view of the A2 descriptor-driven sun shadow map.
    pub fn shadow(&self) -> &ShadowMap {
        &self.shadow
    }

    /// Read-only view of the uploaded A2 material atlas.
    pub fn scene_textures(&self) -> &SceneTextures {
        &self.scene_textures
    }

    /// Number of depth-only shadow passes submitted so far.
    pub fn shadow_passes(&self) -> u64 {
        self.shadow_passes
    }

    pub fn device(&self) -> &wgpu::Device {
        &self.device
    }

    pub fn queue(&self) -> &wgpu::Queue {
        &self.queue
    }

    pub fn surface_format(&self) -> wgpu::TextureFormat {
        self.config.format
    }

    pub fn sample_count(&self) -> u32 {
        self.sample_count
    }

    pub fn frames_presented(&self) -> u64 {
        self.frames_presented
    }

    /// Number of frames that were really rendered and submitted, excluding
    /// compositor timeouts/occlusions where no draw call was issued.
    pub fn frames_drawn(&self) -> u64 {
        self.frames_drawn
    }

    /// GPU time of the most recently completed render pass in nanoseconds.
    /// Always compiles; returns `None` unless `gpu-timer-query` is enabled,
    /// supported by the adapter and a readback has completed.
    pub fn last_gpu_frame_ns(&self) -> Option<u64> {
        #[cfg(feature = "gpu-timer-query")]
        {
            self.timer.as_ref().and_then(|timer| timer.last_frame_ns())
        }
        #[cfg(not(feature = "gpu-timer-query"))]
        {
            None
        }
    }

    /// True when this build has an active render-pass timestamp-query timer.
    pub fn gpu_timer_available(&self) -> bool {
        #[cfg(feature = "gpu-timer-query")]
        {
            self.timer.is_some()
        }
        #[cfg(not(feature = "gpu-timer-query"))]
        {
            false
        }
    }

    /// Simulation time in seconds (drives shader animation deterministically).
    pub fn set_simulation_time(&mut self, seconds: f64) {
        self.simulation_time = seconds;
    }

    /// The uniform buffer contents last uploaded to the GPU.
    pub fn last_uniform(&self) -> &CameraUniform {
        &self.uniform
    }

    /// Resize the swap chain and all depth/MSAA attachments.
    pub fn resize_targets(&mut self, width: u32, height: u32) {
        let width = width.max(1);
        let height = height.max(1);
        if width == self.width && height == self.height {
            return;
        }
        self.config.width = width;
        self.config.height = height;
        self.surface.configure(&self.device, &self.config);
        let (msaa, msaa_view, depth, depth_view) = Self::create_targets(
            &self.device,
            &self.config,
            width,
            height,
            self.sample_count,
        );
        self.msaa_texture = msaa;
        self.msaa_view = msaa_view;
        self.depth_texture = depth;
        self.depth_view = depth_view;
        self.width = width;
        self.height = height;
    }

    fn update_uniform(&mut self, frame: &FrameData<'_>) {
        let aspect = self.width as f64 / self.height.max(1) as f64;
        let look_ned = if self.camera.mode == CameraMode::Cockpit {
            let forward = rotate_body_to_ned(frame.state.physics.quat, [1.0, 0.0, 0.0]);
            [
                self.camera.eye_ned[0] + forward[0] * 800.0,
                self.camera.eye_ned[1] + forward[1] * 800.0,
                self.camera.eye_ned[2] + forward[2] * 800.0,
            ]
        } else {
            frame.state.physics.position_ned
        };
        let view_proj = camera_view_projection_toward(&self.camera, look_ned, aspect);
        let eye = ned_to_render(self.camera.eye_ned);
        let origin = ned_to_render(frame.state.physics.position_ned);
        let mut uniform = CameraUniform {
            view_proj,
            camera_pos: [eye[0], eye[1], eye[2], self.simulation_time as f32],
            scene_origin: [origin[0], origin[1], origin[2], 0.0],
            params: [
                self.simulation_time as f32,
                aspect as f32,
                0.0,
                self.camera.fov_deg.to_radians() as f32,
            ],
        };
        uniform.set_debug_flag(frame.debug_overlay);
        self.queue.write_buffer(&self.uniform_buffer, 0, &uniform.to_le_bytes());
        self.uniform = uniform;
    }

    /// Render one frame. The camera is the most recent value supplied via
    /// [`Renderer::camera`]. The built-in schematic scene is drawn only when no
    /// scene hook covers the frame's camera mode: an A2 cockpit interior or
    /// exterior scene fully replaces the placeholder. Other hooks are appended
    /// after the built-in scene, as before.
    pub fn present_frame(&mut self, frame: &FrameData<'_>) -> Result<(), SimError> {
        self.update_uniform(frame);

        // B1 display textures are a pure function of the read-only frame
        // state. Upload every cockpit frame before the pass, so the A2 quads
        // always sample the newest readings. Exterior modes skip the work.
        if screens_visible(frame.camera_mode) {
            self.cockpit_textures.upload_frame(&self.queue, &frame.state)?;
        }

        // A2's state-derived lighting is recomputed every frame, so the sun
        // shadow volume and the ambient adjustment follow time of day even
        // when the scene geometry was built earlier. A mode-aware hook only
        // tells us whether A2 casters exist (and carries its baked lighting
        // for the hook's ambient ratio).
        let current_lighting = lighting_from_state(&frame.state, None, None, 172);
        let has_shadow_casters = self.scene_hook.as_ref().and_then(|hook| hook.lighting()).is_some();
        let lighting: &Lighting = &current_lighting;
        let light_center = ned_to_render(frame.state.physics.position_ned);
        self.shadow.update(&self.queue, lighting, light_center);

        // Collect completed timestamp readbacks without waiting on the GPU.
        #[cfg(feature = "gpu-timer-query")]
        if let Some(timer) = self.timer.as_mut() {
            timer.poll(&self.device);
        }

        let surface_texture = match self.surface.get_current_texture() {
            wgpu::CurrentSurfaceTexture::Success(texture)
            | wgpu::CurrentSurfaceTexture::Suboptimal(texture) => texture,
            wgpu::CurrentSurfaceTexture::Timeout | wgpu::CurrentSurfaceTexture::Occluded => {
                return Ok(()) // nothing to draw this frame
            }
            wgpu::CurrentSurfaceTexture::Outdated => {
                // Reconfigure for the new surface geometry; next frame will draw.
                self.surface.configure(&self.device, &self.config);
                return Ok(());
            }
            wgpu::CurrentSurfaceTexture::Lost | wgpu::CurrentSurfaceTexture::Validation => {
                return Err(SimError::InvalidConfiguration(
                    "wgpu surface lost or invalid during frame acquisition".into(),
                ))
            }
        };

        let surface_view = surface_texture
            .texture
            .create_view(&wgpu::TextureViewDescriptor::default());
        let mut encoder = self
            .device
            .create_command_encoder(&wgpu::CommandEncoderDescriptor {
                label: Some("rendering-frame-encoder"),
            });

        // Camera-mode-aware scene: a mode-aware hook (cockpit interior vs
        // outside scenery) owns the picture and suppresses the placeholder.
        let hook_covers_mode = self
            .scene_hook
            .as_ref()
            .map_or(false, |hook| hook.covers_mode(frame.camera_mode));

        // Depth-only sun pass. Only an A2 scene hook contributes casters; the
        // built-in schematic preview deliberately casts no shadows. The same
        // encoder is used for both passes, so the target is sampled only after
        // its writes have completed.
        if has_shadow_casters && lighting.shadow.enabled && lighting.sun.intensity > 0.0 {
            let ctx = SceneContext {
                device: &self.device,
                queue: &self.queue,
                camera_bind_group: &self.camera_bind_group,
                cockpit_textures: &self.cockpit_textures,
                shadow: &self.shadow,
                scene_textures: &self.scene_textures,
                lighting,
                frame,
                width: self.width,
                height: self.height,
                sample_count: self.sample_count,
            };
            let mut shadow_pass = self.shadow.begin_pass(&mut encoder);
            shadow_pass.set_pipeline(self.shadow.depth_pipeline());
            shadow_pass.set_bind_group(0, self.shadow.light_bind_group(), &[]);
            if let Some(hook) = &self.scene_hook {
                hook.record_shadow(&mut shadow_pass, &ctx);
            }
            drop(shadow_pass);
            self.shadow_passes += 1;
        }

        {
            let mut pass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
                label: Some("rendering-depth-msaa-pass"),
                color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                    view: &self.msaa_view,
                    resolve_target: Some(&surface_view),
                    depth_slice: None,
                    ops: wgpu::Operations {
                        load: wgpu::LoadOp::Clear(wgpu::Color {
                            r: 0.04,
                            g: 0.07,
                            b: 0.12,
                            a: 1.0,
                        }),
                        store: wgpu::StoreOp::Store,
                    },
                })],
                depth_stencil_attachment: Some(wgpu::RenderPassDepthStencilAttachment {
                    view: &self.depth_view,
                    depth_ops: Some(wgpu::Operations {
                        load: wgpu::LoadOp::Clear(1.0),
                        store: wgpu::StoreOp::Store,
                    }),
                    stencil_ops: None,
                }),
                timestamp_writes: {
                    #[cfg(feature = "gpu-timer-query")]
                    {
                        self.timer.as_ref().and_then(|timer| timer.timestamp_writes())
                    }
                    #[cfg(not(feature = "gpu-timer-query"))]
                    {
                        None
                    }
                },
                occlusion_query_set: None,
                multiview_mask: None,
            });

            if !hook_covers_mode {
                pass.set_pipeline(&self.pipeline);
                pass.set_bind_group(0, &self.camera_bind_group, &[]);
                pass.set_vertex_buffer(0, self.vertex_buffer.slice(..));
                pass.draw(0..self.vertex_count, 0..1);
            }

            if let Some(hook) = &self.scene_hook {
                let ctx = SceneContext {
                    device: &self.device,
                    queue: &self.queue,
                    camera_bind_group: &self.camera_bind_group,
                    cockpit_textures: &self.cockpit_textures,
                    shadow: &self.shadow,
                    scene_textures: &self.scene_textures,
                    lighting,
                    frame,
                    width: self.width,
                    height: self.height,
                    sample_count: self.sample_count,
                };
                hook.record(&mut pass, &ctx);
            }
        }

        #[cfg(feature = "gpu-timer-query")]
        if let Some(timer) = self.timer.as_mut() {
            timer.resolve_queries(&mut encoder);
        }

        self.queue.submit([encoder.finish()]);
        #[cfg(feature = "gpu-timer-query")]
        if let Some(timer) = self.timer.as_mut() {
            timer.after_submit();
        }
        self.queue.present(surface_texture);
        self.frames_presented += 1;
        self.frames_drawn += 1;
        Ok(())
    }
}

impl Renderer for WgpuRenderer {
    fn present(&mut self, frame: &FrameData<'_>) -> Result<(), SimError> {
        self.present_frame(frame)
    }

    fn resize(&mut self, w: u32, h: u32) {
        self.resize_targets(w, h);
    }

    fn camera(&mut self, cam: Camera) {
        self.camera = cam;
    }
}

/// Safe f32 -> little-endian u8 conversion. `queue.write_buffer` takes
/// `&[u8]`; building a temporary byte buffer avoids any `unsafe` cast and
/// keeps the crate's `#![forbid(unsafe_code)]` guarantee.
fn f32_slice_to_le_bytes(values: &[f32]) -> Vec<u8> {
    let mut bytes = Vec::with_capacity(values.len() * 4);
    for value in values {
        bytes.extend_from_slice(&value.to_le_bytes());
    }
    bytes
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn f32_to_bytes_is_little_endian_and_exact() {
        let bytes = f32_slice_to_le_bytes(&[1.0, -2.5]);
        assert_eq!(bytes.len(), 8);
        assert_eq!(&bytes[0..4], &1.0_f32.to_le_bytes());
        assert_eq!(&bytes[4..8], &(-2.5_f32).to_le_bytes());
    }

    #[test]
    fn default_sample_count_is_four() {
        assert_eq!(DEFAULT_SAMPLE_COUNT, 4);
    }
}
