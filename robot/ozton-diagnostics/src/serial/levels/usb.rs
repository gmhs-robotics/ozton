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
        queue.push(frame, kind, priority, super::now());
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
