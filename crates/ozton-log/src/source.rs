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
