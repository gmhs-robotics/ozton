//! Nonblocking V5 output. Switch priorities only at envelope boundaries.
use std::{collections::VecDeque, time::Duration};

use ozton_log::{MAX_FRAME_LEN, Value, shaft};

// A hardware poll can enqueue all 21 motor reports (~17 KiB), range
// observations and a profile summary before the next USB write.
const DETAIL_BUDGET: usize = 32 * 1024;

struct Pending {
    at: Duration,
    bytes: Vec<u8>,
}

struct Lane {
    frames: VecDeque<Pending>,
    bytes: usize,
    max_age: Duration,
    capacity: usize,
}

impl Lane {
    const fn new(max_age: Duration, capacity: usize) -> Self {
        Self {
            frames: VecDeque::new(),
            bytes: 0,
            max_age,
            capacity,
        }
    }

    fn expire(&mut self, now: Duration, dropped: &mut u64) {
        while self
            .frames
            .front()
            .is_some_and(|p| now.saturating_sub(p.at) > self.max_age)
        {
            self.pop();
            *dropped += 1;
        }
    }

    fn pop(&mut self) -> Option<Pending> {
        let frame = self.frames.pop_front()?;
        self.bytes -= frame.bytes.len();
        Some(frame)
    }
}

pub(super) struct Queue {
    events: Lane,
    motion: Lane,
    detail: Lane,
    envelope: Vec<u8>,
    sent: usize,
    dropped: u64,
    last_gap: Duration,
    last_preview: Option<Duration>,
}

impl Queue {
    pub(super) const fn new() -> Self {
        Self {
            events: Lane::new(Duration::MAX, MAX_FRAME_LEN),
            motion: Lane::new(shaft::PERIOD.saturating_mul(2), MAX_FRAME_LEN),
            detail: Lane::new(Duration::from_millis(100), DETAIL_BUDGET),
            envelope: Vec::new(),
            sent: 0,
            dropped: 0,
            last_gap: Duration::ZERO,
            last_preview: None,
        }
    }

    pub(super) fn preview(
        &mut self,
        kind: &str,
        priority: bool,
        now: Duration,
        interval_ms: u32,
    ) -> bool {
        if priority {
            return true;
        }
        if kind != "ROBOT_POSE"
            || self
                .last_preview
                .and_then(|last| now.checked_sub(last))
                .is_some_and(|elapsed| elapsed < Duration::from_millis(interval_ms.into()))
        {
            return false;
        }
        self.last_preview = Some(now);
        true
    }

    pub(super) fn push(&mut self, frame: &[u8], kind: &str, priority: bool, now: Duration) {
        let lane = if priority {
            &mut self.events
        } else if matches!(kind, shaft::KIND | "ROBOT_POSE" | "JOINT_POSITION") {
            &mut self.motion
        } else {
            &mut self.detail
        };
        // After a disconnect, keep the declarations that describe the run,
        // but make room for fresh samples before the first drain.
        lane.expire(now, &mut self.dropped);
        if lane.bytes + frame.len() > lane.capacity {
            self.dropped += 1;
            return;
        }
        lane.frames.push_back(Pending {
            at: now,
            bytes: frame.to_vec(),
        });
        lane.bytes += frame.len();
    }

    fn next(&mut self, now: Duration) -> Option<Vec<u8>> {
        if let Some(event) = self.events.pop() {
            return Some(event.bytes);
        }
        // A loss report per rejected sample would use the bandwidth it reports.
        if self.dropped > 0 && now.saturating_sub(self.last_gap) >= Duration::from_secs(1) {
            let mut gap = Vec::new();
            if ozton_log::encode(
                &mut gap,
                "TELEMETRY_GAP",
                Some(now),
                [("dropped_rows", Value::Unsigned(self.dropped))],
            )
            .is_ok()
            {
                self.dropped = 0;
                self.last_gap = now;
                return Some(gap);
            }
        }
        for lane in [&mut self.motion, &mut self.detail] {
            lane.expire(now, &mut self.dropped);
            if let Some(record) = lane.pop() {
                return Some(record.bytes);
            }
        }
        None
    }

    pub(super) fn drain(
        &mut self,
        now: Duration,
        mut free: usize,
        mut write: impl FnMut(&[u8]) -> usize,
    ) {
        while free > 0 {
            if self.sent == self.envelope.len() {
                let Some(frame) = self.next(now) else { break };
                crate::transport::wrap(&frame, &mut self.envelope);
                self.sent = 0;
            }
            let len = free.min(self.envelope.len() - self.sent);
            let n = write(&self.envelope[self.sent..self.sent + len]).min(len);
            self.sent += n;
            free -= n;
            if n < len {
                break;
            }
        }
    }
}

#[cfg(test)]
mod tests;
