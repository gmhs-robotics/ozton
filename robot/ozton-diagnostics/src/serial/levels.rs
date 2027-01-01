//! Level routing and the on-disk event encoding.

use std::{fmt, time::Duration};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Level {
    Error,
    Warn,
    Info,
    Debug,
    Trace,
}

impl Level {
    pub(super) fn label(self) -> &'static str {
        match self {
            Self::Error => "ERROR",
            Self::Warn => "WARN",
            Self::Info => "INFO",
            Self::Debug => "DEBUG",
            Self::Trace => "TRACE",
        }
    }

    fn priority(self) -> bool {
        matches!(self, Self::Error | Self::Warn | Self::Info)
    }
}

/// Whether the SD sink opened successfully at startup.
pub fn sd_enabled() -> bool {
    #[cfg(target_os = "vexos")]
    return crate::sd::enabled();
    #[cfg(not(target_os = "vexos"))]
    false
}

#[doc(hidden)]
pub const fn enabled(level: Level) -> bool {
    crate::channel_enabled("EVENT") || matches!(level, Level::Error | Level::Warn)
}

/// Logging is independent of the SD card; USB remains available without it.
pub const fn recording_enabled() -> bool {
    true
}

// Hardware runtimes can register their existing monotonic clock. Host users
// do not need a hardware SDK to enable diagnostics.
static CLOCK: std::sync::OnceLock<fn() -> Duration> = std::sync::OnceLock::new();

/// Install a clock before emitting records; subsequent calls keep its epoch.
pub fn set_clock(clock: fn() -> Duration) {
    let _ = CLOCK.set(clock);
}

#[doc(hidden)]
pub fn now() -> Duration {
    static START: std::sync::OnceLock<std::time::Instant> = std::sync::OnceLock::new();
    CLOCK.get().map_or_else(
        || START.get_or_init(std::time::Instant::now).elapsed(),
        |clock| clock(),
    )
}

/// Escape one string for the diagnostic formatting adapter.
pub fn field(value: impl fmt::Display) -> impl fmt::Display {
    Escaped(value)
}

/// Protect delimiters until the formatted fields are encoded as a binary frame.
pub(super) struct Escaped<T>(pub T);

impl<T: fmt::Display> fmt::Display for Escaped<T> {
    fn fmt(&self, out: &mut fmt::Formatter<'_>) -> fmt::Result {
        use fmt::Write as _;
        struct Encoder<'a, 'b>(&'a mut fmt::Formatter<'b>);
        impl fmt::Write for Encoder<'_, '_> {
            fn write_str(&mut self, text: &str) -> fmt::Result {
                let mut start = 0;
                for (index, character) in text.char_indices() {
                    if character.is_ascii_control() || matches!(character, '%' | ',' | '=') {
                        self.0.write_str(&text[start..index])?;
                        write!(self.0, "%{:02X}", u32::from(character))?;
                        start = index + 1;
                    }
                }
                self.0.write_str(&text[start..])
            }
        }
        write!(Encoder(out), "{}", self.0)
    }
}

#[doc(hidden)]
pub fn message(level: Level, time: Duration, source: &str, message: fmt::Arguments<'_>) {
    if enabled(level) {
        emit_message(level, time, source, message);
    }
}

pub(super) fn emit_message(
    level: Level,
    time: Duration,
    source: &str,
    message: fmt::Arguments<'_>,
) {
    let source_field = Escaped(source);
    let message_field = Escaped(message);
    enqueue(
        level,
        time,
        "EVENT",
        None,
        format_args!("source={source_field},message={message_field}"),
    );
}

#[doc(hidden)]
#[inline(always)]
pub fn row(level: Level, time: Duration, kind: &str, fields: fmt::Arguments<'_>) {
    if crate::channel_enabled(kind) {
        enqueue(level, time, kind, None, fields);
    }
}

pub(super) fn enqueue(
    level: Level,
    time: Duration,
    kind: &str,
    sequence: Option<u64>,
    fields: fmt::Arguments<'_>,
) {
    use fmt::Write as _;
    static SCRATCH: std::sync::Mutex<(String, Vec<u8>)> =
        std::sync::Mutex::new((String::new(), Vec::new()));
    if let Ok(mut scratch) = SCRATCH.try_lock() {
        let (text, packet) = &mut *scratch;
        text.clear();
        if text.write_fmt(fields).is_ok()
            && super::formatted(packet, kind, time, sequence, Some(level.label()), text).is_ok()
        {
            publish(packet, kind, level.priority());
        }
    }
}

/// Emit an independently timestamped native typed row.
#[inline(always)]
pub fn row_typed<'a, I>(level: Level, time: Duration, kind: &str, fields: I)
where
    I: IntoIterator<Item = (&'a str, ozton_log::Value<'a>)>,
    I::IntoIter: Clone,
{
    if crate::channel_enabled(kind) {
        enqueue_typed(level, time, kind, None, fields);
    }
}

/// Native numeric path for high-rate telemetry.
pub(super) fn enqueue_typed<'a, I>(
    level: Level,
    time: Duration,
    kind: &str,
    sequence: Option<u64>,
    fields: I,
) where
    I: IntoIterator<Item = (&'a str, ozton_log::Value<'a>)>,
    I::IntoIter: Clone,
{
    use ozton_log::{self as wire, Value};
    static FRAME: std::sync::Mutex<Vec<u8>> = std::sync::Mutex::new(Vec::new());
    if let Ok(mut packet) = FRAME.try_lock() {
        let prefix = sequence
            .map(|v| ("seq", Value::Unsigned(v)))
            .into_iter()
            .chain([("level", Value::Text(level.label()))]);
        if wire::encode_typed(&mut packet, kind, Some(time), prefix.chain(fields)).is_ok() {
            publish(&packet, kind, level.priority());
        }
    }
}

/// Every canonical frame is encoded once and offered independently to both sinks.
fn publish(packet: &[u8], kind: &str, priority: bool) {
    #[cfg(target_os = "vexos")]
    {
        static SOURCE: std::sync::Once = std::sync::Once::new();
        SOURCE.call_once(|| {
            let mut declaration = Vec::new();
            if ozton_log::Source::PhysicalHardware
                .encode(&mut declaration, 0)
                .is_ok()
            {
                usb::enqueue(&declaration, "STREAM_SOURCE", true);
            }
        });
    }
    #[cfg(target_os = "vexos")]
    if sd_enabled() {
        crate::sd::enqueue(packet, priority);
    }
    usb::enqueue(packet, kind, priority);
}

mod samples {
    //! Schema-specific telemetry follows the same selection as generic rows.

    use std::time::Duration;

    use super::publish;
    use crate::serial::Frame;

    /// Record the robot's pose from one estimator update.
    #[inline]
    pub fn robot_pose(frame: Frame, pose: ozton_log::RobotPose, registered: bool, trusted: bool) {
        if !const { crate::channel_enabled("ROBOT_POSE") } {
            return;
        }
        use ozton_log::Value;
        static FRAME: std::sync::Mutex<Vec<u8>> = std::sync::Mutex::new(Vec::new());
        if let Ok(mut packet) = FRAME.try_lock()
            && pose
                .encode(
                    &mut packet,
                    frame.time,
                    [
                        ("seq", Value::Unsigned(frame.sequence)),
                        ("registered", Value::Bool(registered)),
                        ("trusted", Value::Bool(trusted)),
                    ],
                )
                .is_ok()
        {
            publish(&packet, "ROBOT_POSE", false);
        }
    }

    /// Publish a measured mechanism coordinate to the same sinks as robot pose.
    #[inline]
    pub fn joint_position(time: Duration, joint: ozton_log::JointPosition<'_>) {
        if !const { crate::channel_enabled("JOINT_POSITION") } {
            return;
        }
        static FRAME: std::sync::Mutex<Vec<u8>> = std::sync::Mutex::new(Vec::new());
        if let Ok(mut packet) = FRAME.try_lock()
            && joint.encode(&mut packet, time).is_ok()
        {
            publish(&packet, "JOINT_POSITION", false);
        }
    }
}
mod usb;
pub use samples::{joint_position, robot_pose};

/// Drain the bounded USB queue from the background diagnostics task.
pub fn flush_usb() {
    usb::flush();
}
