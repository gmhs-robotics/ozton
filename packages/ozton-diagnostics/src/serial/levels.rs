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

#[cfg(target_os = "vexos")]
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
    cfg!(target_os = "vexos")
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
    #[cfg(target_os = "vexos")]
    if recording_enabled() {
        use fmt::Write as _;
        static SCRATCH: std::sync::Mutex<(String, Vec<u8>)> =
            std::sync::Mutex::new((String::new(), Vec::new()));
        if let Ok(mut scratch) = SCRATCH.try_lock() {
            let (text, packet) = &mut *scratch;
            text.clear();
            if text.write_fmt(fields).is_ok() {
                if super::formatted(packet, kind, time, sequence, Some(level.label()), text).is_ok()
                {
                    publish(packet, kind, level.priority());
                }
            }
        }
    }
    #[cfg(not(target_os = "vexos"))]
    let _ = (level, time, kind, sequence, fields);
}

/// Emit an independently timestamped native typed row.
pub fn row_typed<'a, I>(level: Level, time: Duration, kind: &str, fields: I)
where
    I: IntoIterator<Item = (&'a str, crate::wire::Value<'a>)>,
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
    I: IntoIterator<Item = (&'a str, crate::wire::Value<'a>)>,
    I::IntoIter: Clone,
{
    #[cfg(target_os = "vexos")]
    {
        use crate::wire::{self, Value};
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
    #[cfg(not(target_os = "vexos"))]
    let _ = (level, time, kind, sequence, fields);
}

/// Every canonical frame is encoded once and offered independently to both sinks.
#[cfg(target_os = "vexos")]
fn publish(packet: &[u8], kind: &str, priority: bool) {
    if sd_enabled() {
        crate::sd::enqueue(packet, priority);
    }
    usb::enqueue(packet, kind, priority);
}

// The radio profile is opt-in, and independent of the SD recording sink.
#[cfg(all(feature = "usb-radio", not(feature = "usb-full"), any(target_os = "vexos", test)))]
#[path = "radio.rs"]
mod radio;

#[cfg(all(target_os = "vexos", feature = "usb-radio", not(feature = "usb-full")))]
mod usb {
    use std::sync::Mutex;
    use super::radio::RadioQueue;
    static QUEUE: Mutex<RadioQueue> = Mutex::new(RadioQueue::new());
    pub(super) fn enqueue(frame: &[u8], kind: &str, priority: bool) {
        if let Ok(mut queue) = QUEUE.try_lock() {
            queue.enqueue(frame, kind, priority);
        }
    }
    pub(super) fn flush() {
        if let Ok(mut queue) = QUEUE.try_lock() {
            let free = unsafe { vex_sdk::vexSerialWriteFree(1) }.max(0) as usize;
            // Keep at most 96 bytes in the SDK's 2048-byte output FIFO.
            let available = free.saturating_sub(2048 - 96);
            queue.flush(super::now(), available, |bytes| {
                unsafe { vex_sdk::vexSerialWriteBuffer(1, bytes.as_ptr(), bytes.len() as u32) }
                    .max(0) as usize
            });
        }
    }
}

#[cfg(all(target_os = "vexos", any(not(feature = "usb-radio"), feature = "usb-full")))]
mod usb {
    use std::{collections::VecDeque, sync::Mutex};

    use crate::wire::{self, Value};
    const CAPACITY: usize = 64 * 1024;
    struct Queue {
        bytes: VecDeque<u8>,
        scratch: Vec<u8>,
        dropped: u64,
    }
    static QUEUE: Mutex<Queue> = Mutex::new(Queue {
        bytes: VecDeque::new(),
        scratch: Vec::new(),
        dropped: 0,
    });
    impl Queue {
        fn push(&mut self, frame: &[u8]) -> bool {
            wire::transport::wrap(frame, &mut self.scratch);
            if self.bytes.len() + self.scratch.len() > CAPACITY {
                return false;
            }
            self.bytes.extend(self.scratch.iter().copied());
            true
        }
    }
    pub(super) fn enqueue(frame: &[u8], _kind: &str, _priority: bool) {
        if let Ok(mut queue) = QUEUE.try_lock() {
            if queue.dropped != 0 {
                let mut gap = Vec::new();
                if wire::encode(
                    &mut gap,
                    "USB_GAP",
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
    pub(super) fn flush() {
        if let Ok(mut queue) = QUEUE.try_lock() {
            let bytes = queue.bytes.as_slices().0;
            // Respect FIFO capacity. Never wait for a host or for buffer space.
            let free = unsafe { vex_sdk::vexSerialWriteFree(1) }.max(0) as usize;
            let len = bytes.len().min(free).min(4096);
            if len == 0 {
                return;
            }
            let written = unsafe { vex_sdk::vexSerialWriteBuffer(1, bytes.as_ptr(), len as u32) };
            if written > 0 {
                queue.bytes.drain(..(written as usize).min(len));
            }
        }
    }
}

/// Drain the bounded USB queue from the background diagnostics task.
pub fn flush_usb() {
    #[cfg(target_os = "vexos")]
    usb::flush();
}

/// The live pose is a normal canonical record, present in both recordings.
pub fn live_pose(time: Duration, position: [f64; 3], trusted: bool) {
    #[cfg(target_os = "vexos")]
    {
        use crate::wire::{self, Value};
        static FRAME: std::sync::Mutex<Vec<u8>> = std::sync::Mutex::new(Vec::new());
        if let Ok(mut packet) = FRAME.try_lock() {
            let [x, y, heading] = position;
            if wire::encode_typed(
                &mut packet,
                "LIVE_POSE",
                Some(time),
                [
                    ("x_m", Value::measurement(x)),
                    ("y_m", Value::measurement(y)),
                    ("heading_rad", Value::measurement(heading)),
                    ("trusted", Value::Bool(trusted)),
                ],
            )
            .is_ok()
            {
                publish(&packet, "LIVE_POSE", false);
            }
        }
    }
    #[cfg(not(target_os = "vexos"))]
    let _ = (time, position, trusted);
}
