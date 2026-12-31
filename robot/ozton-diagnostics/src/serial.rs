//! Serial records with a common timestamp and sequence, independent of hardware.

use std::{
    fmt,
    io::{self, Write},
    time::Duration,
};

/// Limit V5 USB to priority events and sampled poses while recording to SD.
/// Pass `None` to restore the full stream. Host recordings are unaffected.
pub fn set_usb_preview(interval: Option<Duration>) {
    #[cfg(all(feature = "logging", target_os = "vexos"))]
    USB_PREVIEW_MS.store(
        interval.map_or(0, |value| {
            value.as_millis().clamp(1, u32::MAX as u128) as u32
        }),
        std::sync::atomic::Ordering::Relaxed,
    );
    #[cfg(not(all(feature = "logging", target_os = "vexos")))]
    let _ = interval;
}

#[cfg(all(feature = "logging", target_os = "vexos"))]
static USB_PREVIEW_MS: std::sync::atomic::AtomicU32 = std::sync::atomic::AtomicU32::new(0);

#[cfg(feature = "logging")]
mod levels;
mod macros;
#[cfg(feature = "logging")]
pub use levels::{
    Level, enabled, field, message, now, recording_enabled, row, row_typed, sd_enabled, set_clock,
};

/// Stamp shared by every row in one diagnostic sample.
#[derive(Clone, Copy, Debug)]
pub struct Frame {
    pub sequence: u64,
    pub time: Duration,
}

impl Frame {
    /// Write an enabled binary frame to any sink.
    #[inline]
    pub fn write_row(
        &self,
        mut sink: impl Write,
        kind: &str,
        fields: fmt::Arguments<'_>,
    ) -> io::Result<()> {
        if !crate::channel_enabled(kind) {
            return Ok(());
        }
        let mut bytes = Vec::new();
        formatted(
            &mut bytes,
            kind,
            self.time,
            Some(self.sequence),
            None,
            &fields.to_string(),
        )?;
        sink.write_all(&bytes)
    }

    /// Record a debug sample on SD.
    #[inline(always)]
    pub fn row(&self, kind: &str, fields: fmt::Arguments<'_>) {
        #[cfg(feature = "logging")]
        self.record(Level::Debug, kind, fields);
        #[cfg(not(feature = "logging"))]
        let _ = (kind, fields);
    }

    /// Native typed telemetry, with no formatting or numeric parsing.
    #[cfg(feature = "logging")]
    #[inline(always)]
    pub fn typed<'a, I>(&self, level: Level, kind: &str, fields: I)
    where
        I: IntoIterator<Item = (&'a str, ozton_log::Value<'a>)>,
        I::IntoIter: Clone,
    {
        if crate::channel_enabled(kind) {
            levels::enqueue_typed(level, self.time, kind, Some(self.sequence), fields);
        }
    }

    /// Call once per observed packet. Both timestamps must use one clock.
    /// Only provide a sequence when the sender numbers every report.
    #[cfg(feature = "logging")]
    pub fn smart_port_receipt(
        &self,
        port: u8,
        sampled: Duration,
        delivered: Duration,
        packet_sequence: Option<u32>,
    ) {
        use ozton_log::Value;
        self.typed(
            Level::Debug,
            "SMART_PORT",
            [
                ("port", Value::Number(f64::from(port))),
                ("sample_us", Value::Number(sampled.as_micros() as f64)),
                ("delivery_us", Value::Number(delivered.as_micros() as f64)),
            ]
            .into_iter()
            .chain(
                packet_sequence
                    .map(|sequence| ("packet_sequence", Value::Number(f64::from(sequence)))),
            ),
        );
    }

    /// Record a sample at an explicit level on SD.
    #[cfg(feature = "logging")]
    #[inline(always)]
    pub fn record(&self, level: Level, kind: &str, fields: fmt::Arguments<'_>) {
        if crate::channel_enabled(kind) {
            levels::enqueue(level, self.time, kind, Some(self.sequence), fields);
        }
    }
}

fn formatted(
    output: &mut Vec<u8>,
    kind: &str,
    time: Duration,
    sequence: Option<u64>,
    level: Option<&str>,
    fields: &str,
) -> io::Result<()> {
    use ozton_log::{FormattedField, Value, encode};
    let sequence = sequence.map(|value| FormattedField::Typed("seq", Value::Unsigned(value)));
    let level = level.map(|value| FormattedField::Typed("level", Value::Text(value)));
    encode(
        output,
        kind,
        Some(time),
        sequence
            .into_iter()
            .chain(level)
            .chain(fields.split(',').filter_map(|item| {
                let (key, value) = item.split_once('=')?;
                Some(FormattedField::Raw(
                    key,
                    value,
                    matches!(kind, "BUILD" | "EVENT"),
                ))
            })),
    )
}

#[cfg(feature = "logging")]
pub use levels::{flush_usb, joint_position, robot_pose};

/// Unlogged builds retain the typed call site without linking a recorder.
#[cfg(not(feature = "logging"))]
#[inline(always)]
pub fn joint_position(_: Duration, _: ozton_log::JointPosition<'_>) {}

/// An informational event independent of periodic sampling.
pub fn event(time: Duration, fields: fmt::Arguments<'_>) {
    #[cfg(feature = "logging")]
    message(Level::Info, time, "diagnostics", fields);
    #[cfg(not(feature = "logging"))]
    let _ = (time, fields);
}

/// Persistent status for outputs or controllers. Emits only fault/recovery
/// edges while counting every observed failure. The clock runs only on edges.
pub struct FaultLog {
    #[cfg(feature = "logging")]
    source: &'static str,
    #[cfg(feature = "logging")]
    clock: fn() -> Duration,
    code: Option<&'static str>,
    count: u64,
}

impl FaultLog {
    pub const fn new(source: &'static str, clock: fn() -> Duration) -> Self {
        #[cfg(not(feature = "logging"))]
        let _ = (source, clock);
        Self {
            #[cfg(feature = "logging")]
            source,
            #[cfg(feature = "logging")]
            clock,
            code: None,
            count: 0,
        }
    }

    pub fn code(&self) -> Option<&'static str> {
        self.code
    }

    pub fn count(&self) -> u64 {
        self.count
    }

    pub fn fault(&mut self, code: &'static str) {
        self.fail(code, format_args!(""));
    }

    pub fn fail(&mut self, code: &'static str, details: fmt::Arguments<'_>) {
        self.count = self.count.saturating_add(1);
        let previous = self.code.replace(code);
        #[cfg(not(feature = "logging"))]
        let _ = (previous, details);
        #[cfg(feature = "logging")]
        if previous != Some(code) {
            message(
                Level::Error,
                (self.clock)(),
                self.source,
                format_args!("Fault {code} (count {}){details}", self.count),
            );
        }
    }

    pub fn recovered(&mut self) {
        let previous = self.code.take();
        #[cfg(not(feature = "logging"))]
        let _ = previous;
        #[cfg(feature = "logging")]
        if let Some(previous) = previous {
            // Pair the fault edge even when routine informational events are off.
            levels::emit_message(
                Level::Info,
                (self.clock)(),
                self.source,
                format_args!("Recovered from {previous} (fault count {})", self.count),
            );
        }
    }
}
