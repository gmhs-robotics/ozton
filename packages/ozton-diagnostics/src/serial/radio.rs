//! Controller radio is bandwidth-limited. Keep the newest pose instead of
//! queueing thousands of stale samples; full SD records are unaffected.
use std::{collections::VecDeque, time::Duration};
use crate::wire::{self, Value};

const BYTES_PER_SECOND: u64 = 360;
const BURST: u64 = 64;
const POSE_PERIOD: Duration = Duration::from_millis(200);
const EVENT_CAP: usize = 2048;
const MAX_EVENT: usize = 320;

pub(super) struct RadioQueue {
    pose: Vec<u8>,
    events: VecDeque<Vec<u8>>,
    event_bytes: usize,
    active: Vec<u8>,
    offset: usize,
    last_pose: Option<Duration>,
    last_refill: Option<Duration>,
    last_gap: Option<Duration>,
    credit_milli: u64,
    omitted: u64,
}
impl RadioQueue {
    pub(super) const fn new() -> Self {
        Self {
            pose: Vec::new(), events: VecDeque::new(), event_bytes: 0,
            active: Vec::new(), offset: 0, last_pose: None, last_refill: None,
            last_gap: None, credit_milli: BURST * 1000, omitted: 0,
        }
    }

    pub(super) fn enqueue(&mut self, frame: &[u8], kind: &str, priority: bool) {
        if kind == "LIVE_POSE" {
            wire::transport::wrap(frame, &mut self.pose);
            return;
        }
        // Retain route boundaries and faults, not high-rate tracking/motor rows.
        if !(matches!(kind, "BUILD" | "LOCALIZATION_REGISTER" | "PATH_RESULT" | "MOTION_CHECKPOINT" | "MODE")
            || (kind == "EVENT" && priority))
        {
            self.omitted = self.omitted.saturating_add(1);
            return;
        }
        let mut bytes = Vec::new();
        wire::transport::wrap(frame, &mut bytes);
        if bytes.len() > MAX_EVENT || bytes.len() + self.event_bytes > EVENT_CAP {
            self.omitted = self.omitted.saturating_add(1);
            return;
        }
        self.event_bytes += bytes.len();
        self.events.push_back(bytes);
    }

    // Never interrupt an envelope midway; newer poses replace only unsent poses.
    // Credit is charged on successful writes, including partial SDK writes.
    pub(super) fn flush(&mut self, now: Duration, free: usize, mut write: impl FnMut(&[u8]) -> usize) {
        let elapsed_ms = self.last_refill.replace(now).map_or(0, |last| {
            now.saturating_sub(last).as_millis().min(1000) as u64
        });
        self.credit_milli = (self.credit_milli + elapsed_ms * BYTES_PER_SECOND).min(BURST * 1000);
        let allowance = free.min((self.credit_milli / 1000) as usize);
        if allowance == 0 { return; }
        if self.offset == self.active.len() {
            self.active.clear();
            self.offset = 0;
            if !self.pose.is_empty() && self.last_pose.is_none_or(|last| now.saturating_sub(last) >= POSE_PERIOD) {
                std::mem::swap(&mut self.active, &mut self.pose);
                self.last_pose = Some(now);
            } else if let Some(frame) = self.events.pop_front() {
                self.event_bytes -= frame.len();
                self.active = frame;
            } else if self.omitted != 0 && self.last_gap.is_none_or(|last| now.saturating_sub(last) >= Duration::from_secs(5)) {
                let mut frame = Vec::new();
                if wire::encode(&mut frame, "USB_GAP", Some(now), [("dropped_rows", Value::Unsigned(self.omitted))]).is_ok() {
                    wire::transport::wrap(&frame, &mut self.active);
                    self.last_gap = Some(now);
                    self.omitted = 0;
                }
            }
        }
        let end = (self.offset + allowance).min(self.active.len());
        if end > self.offset {
            let written = write(&self.active[self.offset..end]).min(end - self.offset);
            self.offset += written;
            self.credit_milli -= written as u64 * 1000;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn latest_pose_and_partial_writes_preserve_frames() {
        let mut q = RadioQueue::new();
        let mut frame = Vec::new();
        for x in 0..100 {
            wire::encode(&mut frame, "LIVE_POSE", None, [("x_m", Value::Unsigned(x))]).unwrap();
            q.enqueue(&frame, "LIVE_POSE", false);
            q.enqueue(&frame, "MOTOR", false);
        }
        let mut output = Vec::new();
        for i in 0..100 {
            q.flush(Duration::from_millis(i * 25), 7, |bytes| {
                let n = bytes.len().min(3);
                output.extend_from_slice(&bytes[..n]);
                n
            });
        }
        let mut rx = wire::transport::Receiver::default();
        let mut positions = Vec::new();
        rx.push(&output, |p| if p.kind() == "LIVE_POSE" {
            positions.extend(p.fields().filter_map(|(key, value)| (key == "x_m").then_some(value.as_number().unwrap())));
        });
        assert_eq!(positions, [99.0]);
        assert_eq!(rx.rejected, 0);
        assert!(output.len() <= 360 * 3 + 64);
    }
    #[test]
    fn no_fifo_room_does_not_consume_pose() {
        let mut q = RadioQueue::new();
        q.enqueue(&[1,2,3], "LIVE_POSE", false);
        q.flush(Duration::ZERO, 0, |_| panic!("write without room"));
        assert!(!q.pose.is_empty());
    }
}
