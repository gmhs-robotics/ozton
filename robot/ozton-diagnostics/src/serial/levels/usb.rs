//! Queue complete records, applying USB framing only on the Brain.
use std::{collections::VecDeque, sync::Mutex};

use ozton_log::{self as wire, Value};

const CAPACITY: usize = 64 * 1024;

#[derive(Default)]
struct Queue {
    bytes: VecDeque<u8>,
    #[cfg(target_os = "vexos")]
    scratch: Vec<u8>,
    dropped: u64,
}

static QUEUE: Mutex<Queue> = Mutex::new(Queue {
    bytes: VecDeque::new(),
    #[cfg(target_os = "vexos")]
    scratch: Vec::new(),
    dropped: 0,
});

impl Queue {
    fn push(&mut self, frame: &[u8]) -> bool {
        #[cfg(target_os = "vexos")]
        let frame = {
            crate::transport::wrap(frame, &mut self.scratch);
            self.scratch.as_slice()
        };
        if self.bytes.len() + frame.len() > CAPACITY {
            return false;
        }
        self.bytes.extend(frame.iter().copied());
        true
    }
}

pub(super) fn enqueue(frame: &[u8]) {
    if let Ok(mut queue) = QUEUE.try_lock() {
        if queue.dropped != 0 {
            let mut gap = Vec::new();
            if wire::encode(
                &mut gap,
                "TELEMETRY_GAP",
                Some(super::now()),
                [("dropped_rows", Value::Unsigned(queue.dropped))],
            )
            .is_ok()
                && queue.push(&gap)
            {
                queue.dropped = 0;
            }
        }
        if !queue.push(frame) {
            queue.dropped = queue.dropped.saturating_add(1);
        }
    }
}

#[cfg(not(target_os = "vexos"))]
pub(super) fn flush() {
    let Ok(mut queue) = QUEUE.try_lock() else {
        return;
    };
    if queue.bytes.is_empty() {
        return;
    }
    use std::io::Write;

    let mut stdout = std::io::stdout().lock();
    let bytes = queue.bytes.make_contiguous();
    if let Ok(written) = stdout.write(bytes) {
        queue.bytes.drain(..written);
        let _ = stdout.flush();
    }
}

#[cfg(target_os = "vexos")]
pub(super) fn flush() {
    if let Ok(mut queue) = QUEUE.try_lock() {
        let bytes = queue.bytes.as_slices().0;
        // Respect FIFO capacity. Never wait for a host or for buffer space.
        // SAFETY: querying channel 1 USB FIFO capacity has no memory safety preconditions.
        let free = unsafe { vex_sdk::vexSerialWriteFree(1) }.max(0) as usize;
        let len = bytes.len().min(free).min(4096);
        if len == 0 {
            return;
        }
        let written = {
            // SAFETY: `bytes.as_ptr()` is valid for `len` bytes.
            unsafe { vex_sdk::vexSerialWriteBuffer(1, bytes.as_ptr(), len as u32) }
        };
        if written > 0 {
            queue.bytes.drain(..(written as usize).min(len));
        }
    }
}

#[cfg(all(test, not(target_os = "vexos")))]
mod tests;
