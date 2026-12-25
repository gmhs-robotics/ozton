//! Provenance belongs to the stream independently of its clock and record types.

use std::io;

use crate::{Packet, StreamId, Value, encode_record, flat};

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

    pub(super) fn from_flat(category: flat::SourceCategory) -> Option<Self> {
        Some(match category {
            flat::SourceCategory::PhysicalHardware => Self::PhysicalHardware,
            flat::SourceCategory::Simulation => Self::Simulation,
            flat::SourceCategory::ExternalObservation => Self::ExternalObservation,
            _ => return None,
        })
    }

    pub fn encode(self, out: &mut Vec<u8>, stream: StreamId) -> io::Result<()> {
        let category = match self {
            Self::PhysicalHardware => flat::SourceCategory::PhysicalHardware,
            Self::Simulation => flat::SourceCategory::Simulation,
            Self::ExternalObservation => flat::SourceCategory::ExternalObservation,
        };
        encode_record(out, stream, None, |builder| {
            let source = flat::StreamSource::create(builder, &flat::StreamSourceArgs { category });
            Ok((flat::Payload::StreamSource, source.as_union_value()))
        })
    }

    pub fn from_packet(packet: &Packet) -> Option<Self> {
        if packet.micros().is_some() {
            return None;
        }
        Self::from_flat(packet.record().payload_as_stream_source()?.category())
    }

    pub fn from_fields<'a>(mut fields: impl Iterator<Item = (&'a str, Value<'a>)>) -> Option<Self> {
        let Some(("category", Value::Text(label))) = fields.next() else {
            return None;
        };
        if fields.next().is_some() {
            return None;
        }
        Self::parse(label)
    }
}
