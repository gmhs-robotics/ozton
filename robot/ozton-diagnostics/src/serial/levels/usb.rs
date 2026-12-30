//! The simulator writes canonical records. The V5 drains a limited hardware FIFO.
#[cfg(not(target_os = "vexos"))]
mod host;
#[cfg(any(test, target_os = "vexos"))]
mod transmit;

#[cfg(not(target_os = "vexos"))]
pub(super) use host::{enqueue, flush};

#[cfg(target_os = "vexos")]
static QUEUE: std::sync::Mutex<transmit::Queue> = std::sync::Mutex::new(transmit::Queue::new());

#[cfg(target_os = "vexos")]
pub(super) fn enqueue(frame: &[u8], kind: &str, priority: bool) {
    if let Ok(mut queue) = QUEUE.try_lock() {
        let now = super::now();
        let interval = crate::serial::USB_PREVIEW_MS.load(std::sync::atomic::Ordering::Relaxed);
        if interval == 0 || !super::sd_enabled() || queue.preview(kind, priority, now, interval) {
            queue.push(frame, kind, priority, now);
        }
    }
}

#[cfg(target_os = "vexos")]
pub(super) fn flush() {
    if let Ok(mut queue) = QUEUE.try_lock() {
        // SAFETY: channel 1 is the user USB FIFO. Never wait for buffer space.
        let free = unsafe { vex_sdk::vexSerialWriteFree(1) }.max(0) as usize;
        queue.drain(super::now(), free, |bytes| {
            // SAFETY: the slice lives through this nonblocking write.
            unsafe { vex_sdk::vexSerialWriteBuffer(1, bytes.as_ptr(), bytes.len() as u32) }.max(0)
                as usize
        });
    }
}
