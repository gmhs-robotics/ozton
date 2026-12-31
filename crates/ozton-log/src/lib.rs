//! Versioned binary telemetry shared by the V5 recorder, USB receiver and Hub.
//! File header followed by independent frames: sync, LE payload length, payload,
//! CRC-16/CCITT-FALSE. Each payload is a FlatBuffers Record from schema/ozlog.fbs.

use std::io;

pub mod competition;
pub mod display;
mod object;
pub mod observation;
pub use object::FieldObject;
mod encode;
mod field;
mod joint;
pub mod mcl;
pub mod mixed;
#[rustfmt::skip]
#[allow(warnings, clippy::all, clippy::undocumented_unsafe_blocks, clippy::unwrap_used)]
mod ozlog_generated;
mod pose;
pub mod shaft;
mod source;
mod view;

pub const SCHEMA: u8 = 5;
pub const FILE_HEADER: &[u8; 7] = b"OZLOG\x05\xfb";
pub const ELAPSED_CLOCK: &str = "elapsed_microseconds";
pub const TRACKING_CLOCK: &str = "tracking_monotonic_microseconds";
const SYNC: [u8; 2] = [0xD3, 0xFB];
const PREFIX: usize = SYNC.len() + 2;
pub const MAX_PAYLOAD: usize = 8192;
pub const MAX_FRAME_LEN: usize = PREFIX + MAX_PAYLOAD + 2;

mod decode;
pub use competition::{CompetitionMode, CompetitionSource, CompetitionStatus, CompetitionSystem};
pub use decode::Decoder;
pub use encode::{
    encode, encode as encode_typed, encode_in, encode_in as encode_typed_in, encode_record,
    remap_stream,
};
pub use field::{Field, FormattedField};
pub use flatbuffers;
pub use joint::{JointPosition, JointSource, JointUnit};
pub use ozlog_generated::oz_log as flat;
pub use source::Source;
pub use view::Packet;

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
