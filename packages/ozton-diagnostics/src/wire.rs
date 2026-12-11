//! Versioned binary telemetry shared by the V5 recorder, USB receiver and Hub.
//! File header followed by independent frames: sync, LE payload length, payload,
//! CRC-16/CCITT-FALSE. A payload holds a microsecond clock, kind and typed fields.

use std::{io, time::Duration};

pub const USB_PREFIX: &str = "!OZ1:";

pub const FILE_HEADER: &[u8; 8] = b"OZTLOG\x01\r";
const SYNC: [u8; 4] = [0xD3, b'O', b'Z', 0xA1];
const PREFIX: usize = SYNC.len() + 2;
pub const MAX_PAYLOAD: usize = 4096;

mod decode;
pub use decode::{Decoder, Packet};

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Value<'a> {
    Text(&'a str),
    Bool(bool),
    Unsigned(u64),
    Signed(i64),
    Number(f64),
}

impl std::fmt::Display for Value<'_> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Text(value) => f.write_str(value),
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
    output.clear();
    let result = (|| {
        output.extend_from_slice(&SYNC);
        output.extend_from_slice(&[0; 2]);
        let micros = time.map_or(u64::MAX, |t| {
            t.as_micros().min(u128::from(u64::MAX - 1)) as u64
        });
        output.extend_from_slice(&micros.to_le_bytes());
        label(output, kind)?;
        for field in fields {
            field.encode(output)?;
            if output.len() > MAX_PAYLOAD + PREFIX {
                return Err(invalid("telemetry frame exceeds maximum size"));
            }
        }
        let size = (output.len() - PREFIX) as u16;
        output[SYNC.len()..PREFIX].copy_from_slice(&size.to_le_bytes());
        let checksum = crc(&output[SYNC.len()..]);
        output.extend_from_slice(&checksum.to_le_bytes());
        Ok(())
    })();
    if result.is_err() {
        output.clear();
    }
    result
}

pub trait Field {
    #[doc(hidden)]
    fn encode(self, output: &mut Vec<u8>) -> io::Result<()>;
}

impl Field for (&str, Value<'_>) {
    fn encode(self, output: &mut Vec<u8>) -> io::Result<()> {
        label(output, self.0)?;
        match self.1 {
            Value::Text(text) => push_text(output, text, false)?,
            Value::Bool(false) => output.push(1),
            Value::Bool(true) => output.push(2),
            Value::Unsigned(value) => {
                output.push(3);
                output.extend_from_slice(&value.to_le_bytes());
            }
            Value::Signed(value) => {
                output.push(4);
                output.extend_from_slice(&value.to_le_bytes());
            }
            Value::Number(value) => {
                output.push(5);
                output.extend_from_slice(&value.to_le_bytes());
            }
        }
        Ok(())
    }
}

/// Adapter for the existing allocation-free format_args diagnostic call sites.
/// Percent escaping is an internal formatting convention and never reaches disk.
pub(crate) enum FormattedField<'a> {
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
        label(output, key)?;
        push_text(output, raw, true)
    }
}

fn push_text(output: &mut Vec<u8>, text: &str, escaped: bool) -> io::Result<()> {
    if text.len() > MAX_PAYLOAD {
        return Err(invalid("telemetry string exceeds maximum size"));
    }
    output.push(0);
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
    let len = (output.len() - size - 2) as u16;
    output[size..size + 2].copy_from_slice(&len.to_le_bytes());
    Ok(())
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
