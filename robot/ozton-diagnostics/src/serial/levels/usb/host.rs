//! The mock USB serial channel accepts complete OZLOG frames.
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
    let bytes = queue.bytes.make_contiguous();
    // SAFETY: Channel 1 is USB serial and the slice lives through the write.
    let written = unsafe { vex_sdk::vexSerialWriteBuffer(1, bytes.as_ptr(), bytes.len() as u32) };
    if let Ok(written) = usize::try_from(written) {
        let written = written.min(queue.bytes.len());
        queue.bytes.drain(..written);
    }
}

#[cfg(test)]
mod tests {
    use std::time::Duration;

    use ozton_log::{Decoder, JointPosition, JointSource, JointUnit, PoseMethod, RobotPose, Value};

    use super::{CAPACITY, QUEUE, Queue};
    use crate::serial::{self, FaultLog, Frame, Level};

    #[test]
    fn host_queue_contains_only_selected_records_and_safety_edges() -> Result<(), &'static str> {
        let frame = Frame {
            sequence: 7,
            time: Duration::ZERO,
        };
        let particles = [0xff; 2304];
        frame.typed(
            Level::Trace,
            "MCL_PARTICLES",
            [("particles", Value::Bytes(&particles))],
        );
        frame.record(Level::Trace, "LOCALIZATION", format_args!("count=1"));
        serial::row_typed(
            Level::Debug,
            frame.time,
            "MY_SENSOR",
            [("count", Value::Unsigned(1))],
        );
        serial::row(
            Level::Info,
            frame.time,
            "STREAM_CONTEXT",
            format_args!("clock=test"),
        );
        serial::robot_pose(
            frame,
            RobotPose::new(PoseMethod::Estimated, [0.; 3]),
            true,
            true,
        );
        serial::joint_position(
            frame.time,
            JointPosition {
                source: JointSource::Robot,
                name: "lift",
                unit: JointUnit::Metres,
                position: 0.5,
                velocity: None,
            },
        );
        crate::log_event!(Info, "test", "routine");
        crate::log_event!(Warn, "test", "warning");
        let mut fault = FaultLog::new("test", || Duration::ZERO);
        fault.fault("lost");
        fault.fault("lost");
        fault.recovered();

        let mut queue = QUEUE.lock().map_err(|_| "queue poisoned")?;
        let mut decoder = Decoder::default();
        decoder.push(queue.bytes.make_contiguous());
        let packets: Vec<_> = decoder.by_ref().collect();
        assert_eq!(decoder.corrupt(), 0);
        let mut expected: Vec<_> = [
            "MCL_PARTICLES",
            "LOCALIZATION",
            "MY_SENSOR",
            "STREAM_CONTEXT",
            "ROBOT_POSE",
            "JOINT_POSITION",
            "EVENT",
        ]
        .into_iter()
        .filter(|kind| crate::channel_enabled(kind))
        .collect();
        expected.extend(["EVENT"; 3]);
        assert_eq!(
            packets
                .iter()
                .map(ozton_log::Packet::kind)
                .collect::<Vec<_>>(),
            expected
        );
        if cfg!(feature = "log-mcl-particles") {
            assert!(
                packets[0]
                    .fields()
                    .any(|field| field == ("particles", Value::Bytes(&particles)))
            );
            let mut wrapped = Vec::new();
            crate::transport::wrap(packets[0].bytes(), &mut wrapped);
            let mut receiver = crate::transport::Receiver::default();
            let mut received = Vec::new();
            for chunk in wrapped.chunks(4096) {
                receiver.push(chunk, |packet| received.extend_from_slice(packet.bytes()));
            }
            assert_eq!(received, packets[0].bytes());
        }
        Ok(())
    }

    #[test]
    fn queue_rejects_whole_frames_at_capacity() {
        let mut queue = Queue::default();
        let record = [0u8; 2304];
        for _ in 0..CAPACITY / record.len() {
            assert!(queue.push(&record));
        }
        let before = queue.bytes.len();
        assert!(!queue.push(&record));
        assert_eq!(queue.bytes.len(), before);
    }
}
