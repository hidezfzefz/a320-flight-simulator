//! Optional GPU timestamp queries (feature `gpu-timer-query`).
//!
//! Records begin/end timestamps for the backend's render pass, resolves them
//! into a buffer and reads the result back through a small ring of staging
//! buffers. Nothing blocks inside the frame: `poll` advances the map callbacks
//! and a completed read becomes [`GpuTimer::last_frame_ns`].
//!
//! GPU timestamp values are opaque nanosecond counters. Only the difference
//! between the pass begin/end values is meaningful, and some drivers quantise
//! it. The feature never changes the rendered image and is entirely absent
//! from default and plain `gpu` builds.

use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;

use crate::backend::timestamp_delta_ns;

/// Two `u64` timestamps (begin + end of pass).
const READBACK_BYTES: u64 = 16;
/// Staging buffers, so a frame never waits for the previous readback.
const READBACK_SLOTS: usize = 4;

struct Readback {
    buffer: wgpu::Buffer,
    ready: Arc<AtomicBool>,
    pending: bool,
}

/// Render-pass GPU timer. `None` from [`GpuTimer::new`] means the adapter or
/// device does not expose `TIMESTAMP_QUERY`; the renderer just reports no time.
pub struct GpuTimer {
    query_set: wgpu::QuerySet,
    resolve_buffer: wgpu::Buffer,
    readbacks: Vec<Readback>,
    active: Option<usize>,
    last_ns: Option<u64>,
}

impl std::fmt::Debug for GpuTimer {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("GpuTimer")
            .field("readback_slots", &self.readbacks.len())
            .field("last_ns", &self.last_ns)
            .finish_non_exhaustive()
    }
}

impl GpuTimer {
    /// Create the query set and readback ring, or return `None` when the
    /// feature is unavailable. Requesting the device feature happens in
    /// [`crate::backend::device::GpuContext::new`].
    pub fn new(device: &wgpu::Device, adapter: &wgpu::Adapter) -> Option<Self> {
        let required = wgpu::Features::TIMESTAMP_QUERY;
        if !adapter.features().contains(required) || !device.features().contains(required) {
            return None;
        }
        let query_set = device.create_query_set(&wgpu::QuerySetDescriptor {
            label: Some("rendering-pass-timestamps"),
            ty: wgpu::QueryType::Timestamp,
            count: 2,
        });
        let resolve_buffer = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("rendering-timestamp-resolve"),
            size: wgpu::QUERY_RESOLVE_BUFFER_ALIGNMENT.max(READBACK_BYTES),
            usage: wgpu::BufferUsages::QUERY_RESOLVE | wgpu::BufferUsages::COPY_SRC,
            mapped_at_creation: false,
        });
        let readbacks = (0..READBACK_SLOTS)
            .map(|_| Readback {
                buffer: device.create_buffer(&wgpu::BufferDescriptor {
                    label: Some("rendering-timestamp-readback"),
                    size: READBACK_BYTES,
                    usage: wgpu::BufferUsages::MAP_READ | wgpu::BufferUsages::COPY_DST,
                    mapped_at_creation: false,
                }),
                ready: Arc::new(AtomicBool::new(false)),
                pending: false,
            })
            .collect();
        Some(Self {
            query_set,
            resolve_buffer,
            readbacks,
            active: None,
            last_ns: None,
        })
    }

    /// Descriptor payload for the render pass. The borrow of `&self` ends when
    /// the pass ends, before [`Self::resolve_queries`] mutably borrows the timer.
    pub fn timestamp_writes(&self) -> Option<wgpu::RenderPassTimestampWrites<'_>> {
        Some(wgpu::RenderPassTimestampWrites {
            query_set: &self.query_set,
            beginning_of_pass_write_index: Some(0),
            end_of_pass_write_index: Some(1),
        })
    }

    /// Resolve this frame's queries and copy them into a free staging buffer.
    /// Skipped if a previous copy is still in flight without a free slot.
    pub fn resolve_queries(&mut self, encoder: &mut wgpu::CommandEncoder) {
        if self.active.is_some() {
            return;
        }
        let Some(slot) = self.readbacks.iter().position(|r| !r.pending) else {
            return;
        };
        encoder.resolve_query_set(&self.query_set, 0..2, &self.resolve_buffer, 0);
        encoder.copy_buffer_to_buffer(
            &self.resolve_buffer,
            0,
            &self.readbacks[slot].buffer,
            0,
            READBACK_BYTES,
        );
        self.readbacks[slot].ready.store(false, Ordering::Release);
        self.readbacks[slot].pending = true;
        self.active = Some(slot);
    }

    /// Start the asynchronous map after the frame's commands were submitted.
    pub fn after_submit(&mut self) {
        let Some(slot) = self.active.take() else { return; };
        let flag = Arc::clone(&self.readbacks[slot].ready);
        self.readbacks[slot]
            .buffer
            .slice(..)
            .map_async(wgpu::MapMode::Read, move |result| {
                if result.is_ok() {
                    flag.store(true, Ordering::Release);
                }
            });
    }

    /// Advance map callbacks and collect any completed frame timing.
    pub fn poll(&mut self, device: &wgpu::Device) {
        let _ = device.poll(wgpu::PollType::Poll);
        for slot in &mut self.readbacks {
            if !slot.pending || !slot.ready.load(Ordering::Acquire) {
                continue;
            }
            slot.pending = false;
            slot.ready.store(false, Ordering::Release);
            if let Ok(view) = slot.buffer.slice(..).get_mapped_range() {
                if view.len() >= READBACK_BYTES as usize {
                    let mut start = [0_u8; 8];
                    let mut end = [0_u8; 8];
                    start.copy_from_slice(&view[0..8]);
                    end.copy_from_slice(&view[8..16]);
                    self.last_ns = Some(timestamp_delta_ns(
                        u64::from_le_bytes(start),
                        u64::from_le_bytes(end),
                    ));
                }
            }
            slot.buffer.unmap();
        }
    }

    /// Duration of the most recently completed render pass in nanoseconds.
    pub fn last_frame_ns(&self) -> Option<u64> {
        self.last_ns
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn delta_is_monotonic_and_saturates() {
        assert_eq!(crate::backend::timestamp_delta_ns(1_000, 3_500), 2_500);
        assert_eq!(crate::backend::timestamp_delta_ns(9, 3), 0);
        assert_eq!(crate::backend::timestamp_delta_ns(u64::MAX, u64::MAX), 0);
    }

    /// Real device test, skipped truthfully when no timestamp-capable adapter
    /// exists. It proves the query set -> resolve -> staging -> map path works.
    #[test]
    fn timestamp_query_readback_completes_when_supported() {
        let instance = wgpu::Instance::new(wgpu::InstanceDescriptor {
            backends: wgpu::Backends::PRIMARY,
            ..wgpu::InstanceDescriptor::new_without_display_handle()
        });
        let adapter = pollster::block_on(instance.request_adapter(
            &wgpu::RequestAdapterOptions::default(),
        ))
        .ok();
        let Some(adapter) = adapter else {
            eprintln!("[gpu timer] skipped: no wgpu adapter");
            return;
        };
        if !adapter.features().contains(wgpu::Features::TIMESTAMP_QUERY) {
            eprintln!("[gpu timer] skipped: adapter lacks TIMESTAMP_QUERY");
            return;
        }
        let (device, queue) = pollster::block_on(adapter.request_device(
            &wgpu::DeviceDescriptor {
                required_features: wgpu::Features::TIMESTAMP_QUERY,
                ..Default::default()
            },
        ))
        .expect("timestamp-capable device");
        let mut timer = GpuTimer::new(&device, &adapter).expect("timer");

        let texture = device.create_texture(&wgpu::TextureDescriptor {
            label: Some("timer-test-target"),
            size: wgpu::Extent3d { width: 4, height: 4, depth_or_array_layers: 1 },
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format: wgpu::TextureFormat::Rgba8Unorm,
            usage: wgpu::TextureUsages::RENDER_ATTACHMENT,
            view_formats: &[],
        });
        let view = texture.create_view(&wgpu::TextureViewDescriptor::default());
        let mut encoder = device.create_command_encoder(&wgpu::CommandEncoderDescriptor {
            label: Some("timer-test-encoder"),
        });
        {
            let pass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
                label: Some("timer-test-pass"),
                color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                    view: &view,
                    resolve_target: None,
                    depth_slice: None,
                    ops: wgpu::Operations {
                        load: wgpu::LoadOp::Clear(wgpu::Color { r: 0.0, g: 0.0, b: 0.0, a: 1.0 }),
                        store: wgpu::StoreOp::Store,
                    },
                })],
                depth_stencil_attachment: None,
                timestamp_writes: timer.timestamp_writes(),
                occlusion_query_set: None,
                multiview_mask: None,
            });
            drop(pass);
        }
        timer.resolve_queries(&mut encoder);
        queue.submit([encoder.finish()]);
        timer.after_submit();
        let _ = device.poll(wgpu::PollType::wait_indefinitely());
        timer.poll(&device);
        assert!(timer.last_frame_ns().is_some(), "timestamp readback did not complete");
    }
}
