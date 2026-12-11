//! Level routing and the on-disk event encoding.

use std::{
    fmt,
    io::{self, Write},
    time::Duration,
};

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

    fn usb(self) -> bool {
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
pub fn enabled(level: Level) -> bool {
    level.usb() || sd_enabled()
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
    if level.usb() {
        let ms = time.as_millis();
        let _ = writeln!(
            io::stdout().lock(),
            "[{:>6}.{:03}s] {:<5} [{source}] {message}",
            ms / 1000,
            ms % 1000,
            level.label(),
        );
    }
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
    if sd_enabled() {
        use fmt::Write as _;
        static SCRATCH: std::sync::Mutex<(String, Vec<u8>)> =
            std::sync::Mutex::new((String::new(), Vec::new()));
        if let Ok(mut scratch) = SCRATCH.try_lock() {
            let (text, packet) = &mut *scratch;
            text.clear();
            if text.write_fmt(fields).is_ok() {
                let _ = super::formatted(packet, kind, time, sequence, Some(level.label()), text);
                crate::sd::enqueue(packet, level.usb());
            }
        }
    }
    #[cfg(not(target_os = "vexos"))]
    let _ = (level, time, kind, sequence, fields);
}

/// Publish low-rate localization to the controller's existing stdout FIFO.
pub fn live_pose(time: Duration, position: [f64; 3], trusted: bool) {
    #[cfg(target_os = "vexos")]
    {
        use crate::wire::{self, Value};
        static FRAME: std::sync::Mutex<(Vec<u8>, Vec<u8>)> =
            std::sync::Mutex::new((Vec::new(), Vec::new()));
        let Ok(mut scratch) = FRAME.try_lock() else {
            return;
        };
        let (packet, bytes) = &mut *scratch;
        let [x, y, heading] = position;
        if wire::encode(
            packet,
            "LIVE_POSE",
            Some(time),
            [
                ("x_m", Value::Number(x)),
                ("y_m", Value::Number(y)),
                ("heading_rad", Value::Number(heading)),
                ("trusted", Value::Bool(trusted)),
            ],
        )
        .is_ok()
        {
            // The controller FIFO returns NUL-terminated UTF-8.
            const HEX: &[u8; 16] = b"0123456789abcdef";
            bytes.clear();
            bytes.extend_from_slice(wire::USB_PREFIX.as_bytes());
            for &byte in packet.iter() {
                bytes.extend_from_slice(&[HEX[(byte >> 4) as usize], HEX[(byte & 15) as usize]]);
            }
            bytes.push(b'\n');
            // Channel 1 is terminal stdout. Only submit a full frame if the
            // FIFO can take it. Never wait for a host in the localization loop.
            // SAFETY: bytes remains alive across the call and the SDK reads
            // exactly the length of this initialized slice.
            unsafe {
                if vex_sdk::vexSerialWriteFree(1) >= bytes.len() as i32 {
                    let _ = vex_sdk::vexSerialWriteBuffer(1, bytes.as_ptr(), bytes.len() as u32);
                }
            }
        }
    }
    #[cfg(not(target_os = "vexos"))]
    let _ = (time, position, trusted);
}
