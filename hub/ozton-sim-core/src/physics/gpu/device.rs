//! Persistent device and grow-only storage. Read back only the velocities
//! and impulse cache needed by the next sensor and traction update.
use wgpu::{Buffer, BufferUsages as Usage};

use super::constraints::System;

pub(super) struct Compute {
    device: wgpu::Device,
    queue: wgpu::Queue,
    pipeline: wgpu::ComputePipeline,
    buffers: Option<Buffers>,
}

struct Buffers {
    data: [Buffer; 6],
    bindings: wgpu::BindGroup,
    staging: Buffer,
}

impl Compute {
    pub async fn open() -> Result<Self, String> {
        let adapter = wgpu::Instance::default()
            .request_adapter(&wgpu::RequestAdapterOptions {
                power_preference: wgpu::PowerPreference::HighPerformance,
                ..Default::default()
            })
            .await
            .map_err(|e| format!("GPU physics needs a compute adapter: {e}"))?;
        let info = adapter.get_info();
        if info.device_type == wgpu::DeviceType::Cpu {
            return Err(format!(
                "GPU physics requires hardware, found {}",
                info.name
            ));
        }
        let (device, queue) = adapter
            .request_device(&Default::default())
            .await
            .map_err(|e| format!("Cannot start GPU physics on {}: {e}", info.name))?;
        let scope = device.push_error_scope(wgpu::ErrorFilter::Validation);
        let shader = device.create_shader_module(wgpu::include_wgsl!("solve.wgsl"));
        let pipeline = device.create_compute_pipeline(&wgpu::ComputePipelineDescriptor {
            label: Some("Ozton constraint solver"),
            layout: None,
            module: &shader,
            entry_point: Some("solve"),
            compilation_options: Default::default(),
            cache: None,
        });
        if let Some(e) = scope.pop().await {
            return Err(format!("GPU physics pipeline: {e}"));
        }
        #[cfg(test)]
        eprintln!("GPU physics on {}", info.name);
        Ok(Self {
            device,
            queue,
            pipeline,
            buffers: None,
        })
    }

    fn allocate(&self, sizes: [u64; 6]) -> Result<Buffers, String> {
        let limit = self.device.limits().max_storage_buffer_binding_size;
        if sizes.into_iter().any(|s| s > limit) {
            return Err("Physics scene exceeds GPU storage limits".into());
        }
        let create = |size, usage| {
            self.device.create_buffer(&wgpu::BufferDescriptor {
                label: Some("Ozton physics"),
                size,
                usage,
                mapped_at_creation: false,
            })
        };
        let data: [Buffer; 6] = std::array::from_fn(|i| {
            let usage = match i {
                0 | 4 => Usage::STORAGE | Usage::COPY_SRC,
                5 => Usage::UNIFORM,
                _ => Usage::STORAGE,
            };
            let previous = self.buffers.as_ref().map_or(0, |b| b.data[i].size());
            create(
                previous.max(sizes[i].next_power_of_two().min(limit)),
                usage | Usage::COPY_DST,
            )
        });
        let staging = create(
            data[0].size() + data[4].size(),
            Usage::MAP_READ | Usage::COPY_DST,
        );
        let entries: [_; 6] = std::array::from_fn(|i| wgpu::BindGroupEntry {
            binding: i as u32,
            resource: data[i].as_entire_binding(),
        });
        let bindings = self.device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: None,
            layout: &self.pipeline.get_bind_group_layout(0),
            entries: &entries,
        });
        Ok(Buffers {
            data,
            staging,
            bindings,
        })
    }

    pub fn solve(&mut self, s: &mut System, iterations: u32) -> Result<(), String> {
        if s.rows.is_empty() {
            return Ok(());
        }
        let params = [iterations, s.ranges.len() as u32, 0, 0];
        let inputs: [&[u8]; 6] = [
            bytemuck::cast_slice(&s.velocities),
            bytemuck::cast_slice(&s.rows),
            bytemuck::cast_slice(&s.blocks),
            bytemuck::cast_slice(&s.ranges),
            bytemuck::cast_slice(&s.impulses),
            bytemuck::cast_slice(&params),
        ];
        let sizes = inputs.map(|input| input.len() as u64);
        if self
            .buffers
            .as_ref()
            .is_none_or(|b| b.data.iter().zip(sizes).any(|(buf, n)| buf.size() < n))
        {
            self.buffers = Some(self.allocate(sizes)?);
        }
        let b = self.buffers.as_ref().unwrap();
        for (i, input) in inputs.iter().enumerate() {
            if i != 4 {
                self.queue.write_buffer(&b.data[i], 0, input);
            }
        }
        let mut encoder = self.device.create_command_encoder(&Default::default());
        encoder.clear_buffer(&b.data[4], 0, Some(sizes[4]));
        {
            let mut pass = encoder.begin_compute_pass(&Default::default());
            pass.set_pipeline(&self.pipeline);
            pass.set_bind_group(0, &b.bindings, &[]);
            pass.dispatch_workgroups(1, 1, 1);
        }
        encoder.copy_buffer_to_buffer(&b.data[0], 0, &b.staging, 0, sizes[0]);
        encoder.copy_buffer_to_buffer(&b.data[4], 0, &b.staging, sizes[0], sizes[4]);
        self.queue.submit([encoder.finish()]);
        let output = b.staging.slice(..sizes[0] + sizes[4]);
        let (tx, rx) = std::sync::mpsc::sync_channel(1);
        output.map_async(wgpu::MapMode::Read, move |result| {
            let _ = tx.send(result);
        });
        self.device
            .poll(wgpu::PollType::wait_indefinitely())
            .map_err(|e| e.to_string())?;
        rx.recv()
            .map_err(|e| e.to_string())?
            .map_err(|e| e.to_string())?;
        {
            let bytes = output.get_mapped_range().map_err(|e| e.to_string())?;
            let (velocities, impulses) = bytes.split_at(sizes[0] as usize);
            bytemuck::cast_slice_mut(&mut s.velocities).copy_from_slice(velocities);
            bytemuck::cast_slice_mut(&mut s.impulses).copy_from_slice(impulses);
        }
        b.staging.unmap();
        Ok(())
    }
}
