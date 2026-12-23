//! Versioned binary telemetry shared by the V5 recorder, USB receiver and Hub.
//! File header followed by independent frames: sync, LE payload length, payload,
//! CRC-16/CCITT-FALSE. Payload uses varint clocks, fixed symbol IDs and packed field/type headers.

use std::{io, time::Duration};

mod competition;
mod joint;
mod packed;
mod pose;
pub mod schema;
mod source;

pub const SCHEMA: u8 = 5;
pub const FILE_HEADER: &[u8; 6] = b"OZLOG\x05";
pub const SIMULATION_CLOCK: &str = "simulation_elapsed_microseconds";
pub const TRACKING_CLOCK: &str = "tracking_monotonic_microseconds";
const SYNC: [u8; 2] = [0xD3, SCHEMA];
const PREFIX: usize = SYNC.len() + 2;
pub const MAX_PAYLOAD: usize = 4096;
pub const MAX_FRAME_LEN: usize = PREFIX + MAX_PAYLOAD + 2;

mod decode;
pub use competition::{CompetitionMode, CompetitionSource, CompetitionStatus, CompetitionSystem};
pub use decode::{Decoder, Packet};
pub use joint::{JointPosition, JointSource, JointUnit};
pub use packed::{encode_typed, encode_typed_in};
pub use source::Source;

/// A channel local to a recording. Stream zero is the single-producer default.
pub type StreamId = u64;
pub use pose::{PoseMethod, PoseUncertainty, RobotPose};

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Value<'a> {
    Text(&'a str),
    Bytes(&'a [u8]),
    Bool(bool),
    Unsigned(u64),
    Signed(i64),
    Number(f64),
}

impl Value<'_> {
    /// Physical measurements use f32 precision; retain f64 for coefficients
    /// or any value whose exact representation matters.
    pub fn measurement(value: f64) -> Self {
        Self::Number(f64::from(value as f32))
    }

    /// Numeric projection for graphs, without formatting and reparsing strings.
    pub fn as_number(self) -> Option<f64> {
        let value = match self {
            Self::Bool(v) => {
                if v {
                    1.0
                } else {
                    0.0
                }
            }
            Self::Unsigned(v) => v as f64,
            Self::Signed(v) => v as f64,
            Self::Number(v) => v,
            Self::Text(_) | Self::Bytes(_) => return None,
        };
        value.is_finite().then_some(value)
    }
}

impl std::fmt::Display for Value<'_> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Text(value) => f.write_str(value),
            Self::Bytes(value) => write!(f, "{} bytes", value.len()),
            Self::Bool(value) => value.fmt(f),
            Self::Unsigned(value) => value.fmt(f),
            Self::Signed(value) => value.fmt(f),
            Self::Number(value) => value.fmt(f),
        }
    }
}

/// Reuse the buffer between records. An invalid/oversized frame leaves no bytes.
pub fn encode(
    output: &mut Vec<u8>,
    kind: &str,
    time: Option<Duration>,
    fields: impl IntoIterator<Item = impl Field>,
) -> io::Result<()> {
    encode_in(output, 0, kind, time, fields)
}

pub fn encode_in(
    output: &mut Vec<u8>,
    stream: StreamId,
    kind: &str,
    time: Option<Duration>,
    fields: impl IntoIterator<Item = impl Field>,
) -> io::Result<()> {
    output.clear();
    let result = (|| {
        output.extend_from_slice(&SYNC);
        output.extend_from_slice(&[0; 2]);
        put_varint(output, stream);
        let micros = time.map_or(0, |t| {
            t.as_micros().min(u128::from(u64::MAX - 1)) as u64 + 1
        });
        put_varint(output, micros);
        let id = schema::kind_id(kind);
        put_varint(output, id);
        if id == 0 {
            label(output, kind)?;
        }
        for field in fields {
            field.encode(output)?;
            if output.len() > MAX_PAYLOAD + PREFIX {
                return Err(invalid("telemetry frame exceeds maximum size"));
            }
        }
        finish(output)
    })();
    if result.is_err() {
        output.clear();
    }
    result
}

fn finish(output: &mut Vec<u8>) -> io::Result<()> {
    let len = output.len() - PREFIX;
    if len > MAX_PAYLOAD {
        return Err(invalid("telemetry frame exceeds maximum size"));
    }
    output[SYNC.len()..PREFIX].copy_from_slice(&(len as u16).to_le_bytes());
    let checksum = crc(&output[SYNC.len()..]);
    output.extend_from_slice(&checksum.to_le_bytes());
    Ok(())
}

pub trait Field {
    #[doc(hidden)]
    fn encode(self, output: &mut Vec<u8>) -> io::Result<()>;
}

impl Field for (&str, Value<'_>) {
    fn encode(self, output: &mut Vec<u8>) -> io::Result<()> {
        let tag = match self.1 {
            Value::Text(text) if schema::symbol_id(text) != 0 => 7,
            Value::Text(_) => 0,
            Value::Bytes(_) => 7,
            Value::Bool(false) => 1,
            Value::Bool(true) => 2,
            Value::Unsigned(_) => 3,
            Value::Signed(_) => 4,
            Value::Number(value) if f64::from(value as f32).to_bits() == value.to_bits() => 6,
            Value::Number(_) => 5,
        };
        field_header(output, self.0, tag)?;
        match self.1 {
            Value::Text(text) if tag == 7 => put_varint(output, schema::symbol_id(text)),
            Value::Text(text) => push_text(output, text, false)?,
            Value::Bytes(bytes) => {
                // Symbol zero extends this tag with a length-prefixed byte string.
                if bytes.len() > MAX_PAYLOAD {
                    return Err(invalid("telemetry byte string exceeds maximum size"));
                }
                put_varint(output, 0);
                put_varint(output, bytes.len() as u64);
                output.extend_from_slice(bytes);
            }
            Value::Bool(_) => {}
            Value::Unsigned(value) => put_varint(output, value),
            Value::Signed(value) => {
                put_varint(output, ((value as u64) << 1) ^ ((value >> 63) as u64));
            }
            Value::Number(value) if tag == 6 => {
                output.extend_from_slice(&(value as f32).to_le_bytes());
            }
            Value::Number(value) => output.extend_from_slice(&value.to_le_bytes()),
        }
        Ok(())
    }
}

/// Adapter for the existing allocation-free format_args diagnostic call sites.
/// Percent escaping is an internal formatting convention and never reaches disk.
#[doc(hidden)]
pub enum FormattedField<'a> {
    Typed(&'a str, Value<'a>),
    Raw(&'a str, &'a str, bool),
}

impl Field for FormattedField<'_> {
    fn encode(self, output: &mut Vec<u8>) -> io::Result<()> {
        let (key, raw, force_text) = match self {
            Self::Typed(key, value) => return (key, value).encode(output),
            Self::Raw(key, raw, force_text) => (key, raw, force_text),
        };
        if !force_text {
            let number = match raw {
                "true" => Some(Value::Bool(true)),
                "false" => Some(Value::Bool(false)),
                _ => raw
                    .parse::<u64>()
                    .ok()
                    .map(Value::Unsigned)
                    .or_else(|| raw.parse::<i64>().ok().map(Value::Signed))
                    .or_else(|| raw.parse::<f64>().ok().map(Value::Number)),
            };
            if let Some(value) = number {
                return (key, value).encode(output);
            }
        }
        if !raw.contains('%') {
            return (key, Value::Text(raw)).encode(output);
        }
        field_header(output, key, 0)?;
        push_text(output, raw, true)
    }
}

fn push_text(output: &mut Vec<u8>, text: &str, escaped: bool) -> io::Result<()> {
    if text.len() > MAX_PAYLOAD {
        return Err(invalid("telemetry string exceeds maximum size"));
    }
    if !escaped {
        put_varint(output, text.len() as u64);
        output.extend_from_slice(text.as_bytes());
        return Ok(());
    }
    let size = output.len();
    output.extend_from_slice(&[0; 2]);
    let mut bytes = text.as_bytes().iter().copied().peekable();
    while let Some(byte) = bytes.next() {
        if escaped && byte == b'%' {
            let hex = |value| char::from(value).to_digit(16).map(|v| v as u8);
            let mut peek = bytes.clone();
            if let Some((hi, lo)) = peek.next().and_then(hex).zip(peek.next().and_then(hex)) {
                output.push(hi << 4 | lo);
                bytes = peek;
            } else {
                output.push(byte);
            }
        } else {
            output.push(byte);
        }
    }
    let len = output.len() - size - 2;
    if len < 128 {
        output[size] = len as u8;
        output.copy_within(size + 2.., size + 1);
        output.pop();
    } else {
        output[size] = (len as u8 & 0x7f) | 0x80;
        output[size + 1] = (len >> 7) as u8;
    }
    Ok(())
}

fn field_header(output: &mut Vec<u8>, key: &str, tag: u64) -> io::Result<()> {
    let id = schema::key_id(key);
    put_varint(output, (id << 3) | tag);
    if id == 0 {
        label(output, key)?;
    }
    Ok(())
}

fn put_varint(output: &mut Vec<u8>, mut value: u64) {
    while value >= 128 {
        output.push((value as u8 & 0x7f) | 0x80);
        value >>= 7;
    }
    output.push(value as u8);
}

fn label(output: &mut Vec<u8>, label: &str) -> io::Result<()> {
    if label.is_empty() || label.len() > u8::MAX as usize {
        return Err(invalid("invalid telemetry label length"));
    }
    output.push(label.len() as u8);
    output.extend_from_slice(label.as_bytes());
    Ok(())
}

fn invalid(reason: &str) -> io::Error {
    io::Error::new(io::ErrorKind::InvalidData, reason)
}

fn crc(bytes: &[u8]) -> u16 {
    let mut crc = 0xFFFF_u16;
    for &byte in bytes {
        let mixed = (crc >> 8) ^ u16::from(byte);
        let mixed = mixed ^ (mixed >> 4);
        crc = (crc << 8) ^ (mixed << 12) ^ (mixed << 5) ^ mixed;
    }
    crc
}
