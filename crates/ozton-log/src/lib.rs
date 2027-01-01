//! Versioned binary telemetry shared by the V5 recorder, USB receiver and Hub.
//! File header followed by independent frames: sync, LE payload length, payload,
//! CRC-16/CCITT-FALSE. Each payload contains a stream, optional timestamp, kind, and typed fields.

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
mod pose;
pub mod shaft;
mod source {
    //! Provenance belongs to the stream independently of its clock and record types.

    use std::io;

    use crate::{Packet, StreamId, Value, encode_in};

    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    pub enum Source {
        PhysicalHardware,
        Simulation,
        ExternalObservation,
    }

    impl Source {
        pub const KIND: &str = "STREAM_SOURCE";

        pub const fn label(self) -> &'static str {
            match self {
                Self::PhysicalHardware => "physical_hardware",
                Self::Simulation => "simulation",
                Self::ExternalObservation => "external_observation",
            }
        }

        pub fn parse(label: &str) -> Option<Self> {
            match label {
                "physical_hardware" => Some(Self::PhysicalHardware),
                "simulation" => Some(Self::Simulation),
                "external_observation" => Some(Self::ExternalObservation),
                _ => None,
            }
        }

        pub fn encode(self, out: &mut Vec<u8>, stream: StreamId) -> io::Result<()> {
            encode_in(
                out,
                stream,
                Self::KIND,
                None,
                [("category", Value::Text(self.label()))],
            )
        }

        pub fn from_packet(packet: &Packet) -> Option<Self> {
            if packet.kind() != Self::KIND || packet.micros().is_some() {
                return None;
            }
            Self::from_fields(packet.fields())
        }

        pub fn from_fields<'a>(
            mut fields: impl Iterator<Item = (&'a str, Value<'a>)>,
        ) -> Option<Self> {
            let Some(("category", Value::Text(label))) = fields.next() else {
                return None;
            };
            if fields.next().is_some() {
                return None;
            }
            Self::parse(label)
        }
    }
}
mod view;

pub const SCHEMA: u8 = 6;
pub const FILE_HEADER: &[u8; 7] = b"OZLOG\x06\xfb";
pub const ELAPSED_CLOCK: &str = "elapsed_microseconds";
pub const TRACKING_CLOCK: &str = "tracking_monotonic_microseconds";
const SYNC: [u8; 2] = [0xD3, 0xFC];
const PREFIX: usize = SYNC.len() + 2;
pub const MAX_PAYLOAD: usize = 8192;
pub const MAX_FRAME_LEN: usize = PREFIX + MAX_PAYLOAD + 2;

mod decode;
pub use competition::{CompetitionMode, CompetitionSource, CompetitionStatus, CompetitionSystem};
pub use decode::Decoder;
pub use encode::{
    encode, encode as encode_typed, encode_in, encode_in as encode_typed_in, remap_stream,
};
pub use field::{Field, FormattedField};
pub use joint::{JointPosition, JointSource, JointUnit};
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

#[cfg(test)]
mod tests {
    use std::time::Duration;

    use super::*;

    #[test]
    fn wire_vector_and_stream_remap_preserve_all_field_types() {
        let fields = [
            ("b", Value::Bool(false)),
            ("u", Value::Unsigned(128)),
            ("i", Value::Signed(-1)),
            ("f", Value::Number(1.5)),
            ("d", Value::Number(f64::from_bits(1.0_f64.to_bits() + 1))),
            ("t", Value::Text("é")),
            ("x", Value::Bytes(&[0xd3, 0xfc])),
        ];
        let expected = [
            0xd3, 0xfc, 0x31, 0x00, 0xac, 0x02, 0x01, 0x80, 0x01, 0x01, 0x54, 0x01, 0x62, 0x00,
            0x01, 0x75, 0x02, 0x80, 0x01, 0x01, 0x69, 0x03, 0x01, 0x01, 0x66, 0x04, 0x00, 0x00,
            0xc0, 0x3f, 0x01, 0x64, 0x05, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0xf0, 0x3f, 0x01,
            0x74, 0x06, 0x02, 0xc3, 0xa9, 0x01, 0x78, 0x07, 0x02, 0xd3, 0xfc, 0xdd, 0x25,
        ];
        let mut frame = Vec::new();
        encode_in(
            &mut frame,
            300,
            "T",
            Some(Duration::from_micros(128)),
            fields,
        )
        .unwrap();
        assert_eq!(frame, expected);

        let packet = Packet::from_frame(&frame).unwrap();
        remap_stream(&mut frame, &packet, u64::MAX).unwrap();
        let remapped = Packet::from_frame(&frame).unwrap();
        assert_eq!(remapped.stream_id(), u64::MAX);
        assert_eq!(remapped.micros(), Some(128));
        assert_eq!(remapped.kind(), "T");
        assert!(remapped.fields().eq(fields));
        assert_eq!(remapped.after_stream(), packet.after_stream());
    }

    #[test]
    fn decoder_recovers_after_bad_frames_and_preserves_integer_extremes() {
        let mut bad = Vec::new();
        encode(&mut bad, "T", None, [("v", Value::Unsigned(5))]).unwrap();
        let checksum = bad.len() - 2;
        bad[checksum - 2] = 8;
        let crc = crc(&bad[2..checksum]);
        bad[checksum..].copy_from_slice(&crc.to_le_bytes());
        assert!(Packet::from_frame(&bad).is_none());

        let mut good = Vec::new();
        let fields = [
            ("min", Value::Signed(i64::MIN)),
            ("max", Value::Unsigned(u64::MAX)),
            ("zero", Value::Number(-0.0)),
        ];
        encode(&mut good, "T", None, fields).unwrap();
        let mut decoder = Decoder::default();
        decoder.push(&bad);
        decoder.push(&good[..3]);
        assert!(decoder.next().is_none());
        decoder.push(&good[3..]);
        let packet = decoder.next().unwrap();
        assert!(packet.fields().eq(fields));
        assert!(
            matches!(packet.value("zero"), Some(Value::Number(value)) if value.is_sign_negative())
        );
        assert_eq!(decoder.corrupt(), 1);
    }
}
