pub(super) struct ResizableBuffer {
    buf: Option<wgpu::Buffer>,
    capacity: usize,
    usage: wgpu::BufferUsages,
    label: &'static str,
}

impl ResizableBuffer {
    pub(super) fn new(label: &'static str, usage: wgpu::BufferUsages) -> Self {
        Self {
            buf: None,
            capacity: 0,
            usage: usage | wgpu::BufferUsages::COPY_DST,
            label,
        }
    }

    pub(super) fn write(&mut self, device: &wgpu::Device, queue: &wgpu::Queue, bytes: &[u8]) {
        if bytes.is_empty() {
            return;
        }
        if bytes.len() > self.capacity {
            let cap = bytes.len().next_power_of_two().max(4096);
            self.buf = Some(device.create_buffer(&wgpu::BufferDescriptor {
                label: Some(self.label),
                size: cap as u64,
                usage: self.usage,
                mapped_at_creation: false,
            }));
            self.capacity = cap;
        }
        if let Some(buf) = &self.buf {
            queue.write_buffer(buf, 0, bytes);
        }
    }

    pub(super) fn buffer(&self) -> Option<&wgpu::Buffer> {
        self.buf.as_ref()
    }
}
