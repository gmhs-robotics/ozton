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
pub fn enabled(_level: Level) -> bool {
    recording_enabled()
}

/// Logging is independent of the SD card; USB remains available without it.
pub fn recording_enabled() -> bool {
    cfg!(target_os = "vexos") || !cfg!(test)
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
    let source_field = Escaped(source);
    let message_field = Escaped(message);
    row(
        level,
        time,
        "EVENT",
        format_args!("source={source_field},message={message_field}"),
    );
}

#[doc(hidden)]
pub fn row(level: Level, time: Duration, kind: &str, fields: fmt::Arguments<'_>) {
    enqueue(level, time, kind, None, fields);
}

pub(super) fn enqueue(
    level: Level,
    time: Duration,
    kind: &str,
    sequence: Option<u64>,
    fields: fmt::Arguments<'_>,
) {
    if recording_enabled() {
        use fmt::Write as _;
        static SCRATCH: std::sync::Mutex<(String, Vec<u8>)> =
            std::sync::Mutex::new((String::new(), Vec::new()));
        if let Ok(mut scratch) = SCRATCH.try_lock() {
            let (text, packet) = &mut *scratch;
            text.clear();
            if text.write_fmt(fields).is_ok()
                && super::formatted(packet, kind, time, sequence, Some(level.label()), text).is_ok()
            {
                publish(packet, level.priority());
            }
        }
    }
}

/// Emit an independently timestamped native typed row.
pub fn row_typed<'a, I>(level: Level, time: Duration, kind: &str, fields: I)
where
    I: IntoIterator<Item = (&'a str, ozton_log::Value<'a>)>,
    I::IntoIter: Clone,
{
    enqueue_typed(level, time, kind, None, fields);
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
    if !recording_enabled() {
        return;
    }
    use ozton_log::{self as wire, Value};
    static FRAME: std::sync::Mutex<Vec<u8>> = std::sync::Mutex::new(Vec::new());
    if let Ok(mut packet) = FRAME.try_lock() {
        let prefix = sequence
            .map(|v| ("seq", Value::Unsigned(v)))
            .into_iter()
            .chain([("level", Value::Text(level.label()))]);
        if wire::encode_typed(&mut packet, kind, Some(time), prefix.chain(fields)).is_ok() {
            publish(&packet, level.priority());
        }
    }
}

/// Every canonical frame is encoded once and offered independently to both sinks.
fn publish(packet: &[u8], priority: bool) {
    #[cfg(target_os = "vexos")]
    {
        static SOURCE: std::sync::Once = std::sync::Once::new();
        SOURCE.call_once(|| {
            let mut declaration = Vec::new();
            if ozton_log::Source::PhysicalHardware
                .encode(&mut declaration, 0)
                .is_ok()
            {
                usb::enqueue(&declaration);
            }
        });
    }
    #[cfg(target_os = "vexos")]
    if sd_enabled() {
        crate::sd::enqueue(packet, priority);
    }
    #[cfg(not(target_os = "vexos"))]
    let _ = priority;
    usb::enqueue(packet);
}

mod usb {
    use std::{collections::VecDeque, sync::Mutex};

    use ozton_log::{self as wire, Value};
    const CAPACITY: usize = 64 * 1024;
    struct Queue {
        bytes: VecDeque<u8>,
        #[cfg(not(all(feature = "sim", not(target_os = "vexos"))))]
        scratch: Vec<u8>,
        dropped: u64,
    }
    static QUEUE: Mutex<Queue> = Mutex::new(Queue {
        bytes: VecDeque::new(),
        #[cfg(not(all(feature = "sim", not(target_os = "vexos"))))]
        scratch: Vec::new(),
        dropped: 0,
    });
    impl Queue {
        fn push(&mut self, frame: &[u8]) -> bool {
            #[cfg(not(all(feature = "sim", not(target_os = "vexos"))))]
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
    #[cfg(all(feature = "sim", not(target_os = "vexos")))]
    pub(super) fn flush() {
        let Ok(mut queue) = QUEUE.try_lock() else {
            return;
        };
        if queue.bytes.is_empty() {
            return;
        }
        unsafe extern "C" {
            fn oztonSimWriteOZLOG(data: *const u8, len: usize) -> i32;
        }
        // Simulator IPC accepts the whole bounded batch. A hardware FIFO-sized
        // write here leaves old pose records queued behind newer physics frames.
        let bytes = queue.bytes.make_contiguous();
        let len = bytes.len();
        // SAFETY: the queue slice remains initialized for the duration of the call.
        let written = unsafe { oztonSimWriteOZLOG(bytes.as_ptr(), len) };
        if written > 0 {
            queue.bytes.drain(..(written as usize).min(len));
        }
    }

    #[cfg(not(all(feature = "sim", not(target_os = "vexos"))))]
    pub(super) fn flush() {
        if let Ok(mut queue) = QUEUE.try_lock() {
            let bytes = queue.bytes.as_slices().0;
            // Respect FIFO capacity. Never wait for a host or for buffer space.
            #[cfg(target_os = "vexos")]
            // SAFETY: querying channel 1 USB FIFO capacity has no memory safety preconditions.
            let free = unsafe { vex_sdk::vexSerialWriteFree(1) }.max(0) as usize;
            #[cfg(not(target_os = "vexos"))]
            // SAFETY: host simulator (`vex-sdk-mock`) exports this C ABI symbol.
            let free = {
                unsafe extern "C" {
                    fn vexSerialWriteFree(channel: u32) -> i32;
                }
                // SAFETY: querying channel 1 has no pointer or lifetime preconditions.
                unsafe { vexSerialWriteFree(1) }.max(0) as usize
            };
            let len = bytes.len().min(free).min(4096);
            if len == 0 {
                return;
            }
            #[cfg(target_os = "vexos")]
            let written = {
                // SAFETY: `bytes.as_ptr()` is valid for `len` bytes.
                unsafe { vex_sdk::vexSerialWriteBuffer(1, bytes.as_ptr(), len as u32) }
            };
            #[cfg(not(target_os = "vexos"))]
            let written = {
                unsafe extern "C" {
                    fn vexSerialWriteChar(channel: u32, c: u8) -> i32;
                }
                let mut count = 0i32;
                for &byte in &bytes[..len] {
                    // SAFETY: writing one byte to USB channel 1 has no pointer preconditions.
                    if unsafe { vexSerialWriteChar(1, byte) } < 0 {
                        break;
                    }
                    count += 1;
                }
                count
            };
            if written > 0 {
                queue.bytes.drain(..(written as usize).min(len));
            }
        }
    }
}

/// Drain the bounded USB queue from the background diagnostics task.
pub fn flush_usb() {
    usb::flush();
}

/// Record the robot's pose from one estimator update.
pub fn robot_pose(
    frame: super::Frame,
    pose: ozton_log::RobotPose,
    registered: bool,
    trusted: bool,
) {
    if !recording_enabled() {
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
        publish(&packet, false);
    }
}

/// Publish a measured mechanism coordinate to the same sinks as robot pose.
pub fn joint_position(time: Duration, joint: ozton_log::JointPosition<'_>) {
    if !recording_enabled() {
        return;
    }
    static FRAME: std::sync::Mutex<Vec<u8>> = std::sync::Mutex::new(Vec::new());
    if let Ok(mut packet) = FRAME.try_lock()
        && joint.encode(&mut packet, time).is_ok()
    {
        publish(&packet, false);
    }
}
