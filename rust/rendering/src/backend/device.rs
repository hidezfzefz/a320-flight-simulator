//! wgpu device/adapter/queue acquisition and swap-chain target helpers.
//!
//! Only compiled with the `gpu` feature. Async setup is driven by `pollster`
//! from the winit handler; on native targets these futures complete without a
//! reactor, so no GPU work happens on a background thread.

use sim_types::SimError;

use crate::backend::DEPTH_FORMAT;

/// Owned adapter/device/queue bundle plus the instance used to create surfaces.
pub struct GpuContext {
    pub instance: wgpu::Instance,
    pub adapter: wgpu::Adapter,
    pub device: wgpu::Device,
    pub queue: wgpu::Queue,
}

impl GpuContext {
    /// Request an instance, a hardware adapter and a device/queue pair.
    pub async fn new() -> Result<Self, SimError> {
        let instance = wgpu::Instance::new(wgpu::InstanceDescriptor {
            backends: wgpu::Backends::PRIMARY,
            ..wgpu::InstanceDescriptor::new_without_display_handle()
        });
        let adapter = instance
            .request_adapter(&wgpu::RequestAdapterOptions {
                power_preference: wgpu::PowerPreference::HighPerformance,
                compatible_surface: None,
                force_fallback_adapter: false,
                ..Default::default()
            })
            .await
            .map_err(|e| SimError::InvalidConfiguration(format!("no wgpu adapter: {e}")))?;

        #[allow(unused_mut)] // mutated only in the `gpu-timer-query` build
        let mut descriptor = wgpu::DeviceDescriptor::default();
        // Only the optional `gpu-timer-query` build asks for timestamp queries,
        // and only when the adapter actually advertises them. Plain `gpu` and
        // default builds keep the minimal device descriptor.
        #[cfg(feature = "gpu-timer-query")]
        if adapter.features().contains(wgpu::Features::TIMESTAMP_QUERY) {
            descriptor.required_features |= wgpu::Features::TIMESTAMP_QUERY;
        }
        let (device, queue) = adapter
            .request_device(&descriptor)
            .await
            .map_err(|e| SimError::InvalidConfiguration(format!("wgpu device request failed: {e}")))?;

        Ok(Self { instance, adapter, device, queue })
    }

    /// Human-readable adapter info, useful in `--gui` diagnostics.
    pub fn adapter_summary(&self) -> String {
        let info = self.adapter.get_info();
        format!(
            "{} / {} ({:?}, backend {:?})",
            info.vendor, info.device, info.device_type, info.backend
        )
    }
}

/// Choose a swap-chain format, present mode and usage from the surface caps.
pub fn surface_configuration(
    surface: &wgpu::Surface<'_>,
    adapter: &wgpu::Adapter,
    width: u32,
    height: u32,
) -> Result<wgpu::SurfaceConfiguration, SimError> {
    let caps = surface.get_capabilities(adapter);
    let format = caps
        .formats
        .iter()
        .copied()
        .find(|f| matches!(f, wgpu::TextureFormat::Bgra8Unorm | wgpu::TextureFormat::Rgba8Unorm))
        .or_else(|| caps.formats.first().copied())
        .ok_or_else(|| SimError::InvalidConfiguration("surface has no supported texture format".into()))?;
    let present_mode = if caps.present_modes.contains(&wgpu::PresentMode::AutoVsync) {
        wgpu::PresentMode::AutoVsync
    } else {
        *caps.present_modes.first().ok_or_else(|| {
            SimError::InvalidConfiguration("surface has no supported present mode".into())
        })?
    };
    Ok(wgpu::SurfaceConfiguration {
        usage: wgpu::TextureUsages::RENDER_ATTACHMENT,
        format,
        width: width.max(1),
        height: height.max(1),
        present_mode,
        alpha_mode: caps.alpha_modes.first().copied().unwrap_or(wgpu::CompositeAlphaMode::Auto),
        view_formats: vec![],
        color_space: wgpu::SurfaceColorSpace::Auto,
        desired_maximum_frame_latency: 2,
    })
}

/// Create (or recreate) the depth-stencil attachment.
pub fn create_depth_texture(
    device: &wgpu::Device,
    width: u32,
    height: u32,
    sample_count: u32,
) -> wgpu::Texture {
    device.create_texture(&wgpu::TextureDescriptor {
        label: Some("rendering-depth"),
        size: wgpu::Extent3d { width: width.max(1), height: height.max(1), depth_or_array_layers: 1 },
        mip_level_count: 1,
        sample_count,
        dimension: wgpu::TextureDimension::D2,
        format: DEPTH_FORMAT,
        usage: wgpu::TextureUsages::RENDER_ATTACHMENT,
        view_formats: &[],
    })
}

/// Create (or recreate) the multisampled color attachment that resolves into
/// the swap-chain texture.
pub fn create_msaa_texture(
    device: &wgpu::Device,
    width: u32,
    height: u32,
    format: wgpu::TextureFormat,
    sample_count: u32,
) -> wgpu::Texture {
    device.create_texture(&wgpu::TextureDescriptor {
        label: Some("rendering-msaa-color"),
        size: wgpu::Extent3d { width: width.max(1), height: height.max(1), depth_or_array_layers: 1 },
        mip_level_count: 1,
        sample_count,
        dimension: wgpu::TextureDimension::D2,
        format,
        usage: wgpu::TextureUsages::RENDER_ATTACHMENT,
        view_formats: &[],
    })
}
