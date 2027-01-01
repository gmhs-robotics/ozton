//! Bounded telemetry shared between firmware and host tools.

use std::{
    collections::VecDeque,
    io::{self, Write},
    time::Duration,
};

mod channels {
    //! The firmware and application share a single, additive Cargo feature selection.

    /// Whether a diagnostic kind is enabled in this build, independent of sink availability.
    ///
    /// Use `if const { channel_enabled("ROBOT_POSE") }` around expensive sample preparation.
    /// Literal kinds in `log_row!` and `log_fields!` already guard their arguments.
    /// The stream context, build, competition status and gap records accompany any recording.
    /// Fault and warning messages are retained separately from ordinary `EVENT` messages.
    #[inline(always)]
    pub const fn channel_enabled(kind: &str) -> bool {
        if !cfg!(feature = "logging") {
            return false;
        }
        match kind.as_bytes() {
            b"BUILD"
            | b"STREAM_SOURCE"
            | b"STREAM_CONTEXT"
            | b"COMPETITION_STATUS"
            | b"ROUTE_START"
            | b"ROUTE_END"
            | b"TELEMETRY_GAP" => true,
            b"ROBOT_POSE" => cfg!(feature = "log-robot-pose"),
            // Field playback needs the surveyed start to interpret a pose in world coordinates.
            b"LOCALIZATION_REGISTER" => cfg!(any(
                feature = "log-robot-pose",
                feature = "log-localization"
            )),
            b"MCL_PARTICLES" => cfg!(feature = "log-mcl-particles"),
            b"MCL" | b"MCL_BEAMS" => cfg!(feature = "log-mcl"),
            b"DISTANCE" | b"DISTANCE_PACKET" | b"LOCALIZATION_RANGE" | b"DSR" => {
                cfg!(feature = "log-ranges")
            }
            b"LOCALIZATION"
            | b"LOCALIZATION_ESTIMATOR"
            | b"LOCALIZATION_POSE"
            | b"VELOCITY_UNCERTAINTY" => cfg!(feature = "log-localization"),
            b"TRACKING_INPUT" | b"TRACKING_UPDATE" | b"TRACKING_WHEEL" | b"TRACK" | b"DRIVE"
            | b"IMU" | b"ROTATION" => cfg!(feature = "log-tracking"),
            b"SHAFTS" => cfg!(any(feature = "log-motors", feature = "log-tracking")),
            b"MOTOR" => cfg!(feature = "log-motors"),
            b"JOINT_POSITION" => cfg!(feature = "log-joints"),
            b"MOTION_COMMAND" | b"MOTION_GUIDANCE" | b"MOTION_PID" | b"MOTION_STEP"
            | b"MOTION_TARGET" | b"COAST_RELEASE" => cfg!(feature = "log-motion"),
            b"PATH_END" | b"PATH_PLAN" | b"PATH_RESULT" | b"PATH_SAMPLE" | b"PATH_TICK"
            | b"PATH_TIMING" => cfg!(feature = "log-path"),
            b"BATTERY" | b"SMART_PORT" | b"HARDWARE_SKIPPED" | b"SD_QUEUE" => {
                cfg!(feature = "log-hardware")
            }
            b"PROFILE" => cfg!(feature = "log-profile"),
            b"EVENT" => cfg!(feature = "log-events"),
            _ => cfg!(feature = "log-custom"),
        }
    }
}
pub use channels::channel_enabled;
pub use ozton_log as wire;

pub mod profile;
#[cfg(any(test, all(feature = "logging", target_os = "vexos")))]
pub mod sd;
pub mod serial;
pub mod transport;

pub const CSV_HEADER: &str = "version,time_us,kind,name,a,b,c,d,e";

/// Numeric event with a stable, comma-free kind and name. Missing values are empty.
#[derive(Debug, Clone, Copy)]
pub struct Event {
    pub time: Duration,
    pub kind: &'static str,
    pub name: &'static str,
    pub values: [Option<f64>; 5],
}

impl Event {
    pub fn new(time: Duration, kind: &'static str, name: &'static str, values: [f64; 5]) -> Self {
        Self {
            time,
            kind,
            name,
            values: values.map(|value| value.is_finite().then_some(value)),
        }
    }
}

/// Stores the newest events in bounded memory. Use a zero capacity to disable logging.
pub struct Journal {
    events: VecDeque<Event>,
    capacity: usize,
    dropped: u64,
}

impl Journal {
    pub fn new(capacity: usize) -> Self {
        let capacity = if cfg!(feature = "logging") {
            capacity
        } else {
            0
        };
        Self {
            events: VecDeque::with_capacity(capacity),
            capacity,
            dropped: 0,
        }
    }

    pub fn enabled(&self) -> bool {
        self.capacity != 0
    }

    pub fn is_empty(&self) -> bool {
        self.events.is_empty()
    }

    /// Store a valid row. Disabled journals and malformed labels return false.
    pub fn push(&mut self, event: Event) -> bool {
        if !self.enabled() || !channel_enabled(event.kind) {
            return false;
        }
        if [event.kind, event.name]
            .iter()
            .any(|label| label.contains([',', '\r', '\n', '"']))
        {
            self.dropped = self.dropped.saturating_add(1);
            return false;
        }
        if self.events.len() == self.capacity {
            self.events.pop_front();
            self.dropped = self.dropped.saturating_add(1);
        }
        self.events.push_back(event);
        true
    }

    pub fn dropped(&self) -> u64 {
        self.dropped
    }

    pub fn clear(&mut self) {
        self.events.clear();
        self.dropped = 0;
    }

    /// Exports a snapshot to an SD file or serial writer after the robot stops.
    /// The buffer remains available if the sink fails.
    pub fn write_csv(&self, mut writer: impl Write) -> io::Result<()> {
        if !self.enabled() {
            return Ok(());
        }
        writeln!(writer, "{CSV_HEADER}")?;
        if self.dropped > 0 {
            writeln!(writer, "1,0,journal,dropped,{},,,,", self.dropped)?;
        }
        for event in &self.events {
            write!(
                writer,
                "1,{},{},{}",
                event.time.as_micros(),
                event.kind,
                event.name
            )?;
            for value in event.values {
                write!(writer, ",")?;
                if let Some(value) = value.filter(|value| value.is_finite()) {
                    write!(writer, "{value}")?;
                }
            }
            writeln!(writer)?;
        }
        writer.flush()
    }
}
