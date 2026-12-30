//! Native simulator output is unframed and lossless under normal load.
use std::{collections::VecDeque, sync::Mutex};

use ozton_log::{self as wire, Value};

const CAPACITY: usize = 64 * 1024;

#[derive(Default)]
struct Queue {
    bytes: VecDeque<u8>,
    dropped: u64,
}

static QUEUE: Mutex<Queue> = Mutex::new(Queue {
    bytes: VecDeque::new(),
    dropped: 0,
});

impl Queue {
    fn push(&mut self, frame: &[u8]) -> bool {
        if self.bytes.len() + frame.len() > CAPACITY {
            return false;
        }
        self.bytes.extend(frame.iter().copied());
        true
    }
}

pub(in super::super) fn enqueue(frame: &[u8], _kind: &str, _priority: bool) {
    if let Ok(mut queue) = QUEUE.try_lock() {
        if queue.dropped != 0 {
            let mut gap = Vec::new();
            if wire::encode(
                &mut gap,
                "TELEMETRY_GAP",
                Some(super::super::now()),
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

pub(in super::super) fn flush() {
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

#[cfg(test)]
mod tests;
