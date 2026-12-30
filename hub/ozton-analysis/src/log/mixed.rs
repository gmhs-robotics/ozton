use std::{
    collections::{BTreeMap, BTreeSet},
    io,
};

use ozton_log::{mixed, Packet};

use super::{incremental::IncrementalSession, RecordingIntegrity, Row, Session};
use crate::recording::InputInfo;

fn invalid(message: impl ToString) -> io::Error {
    io::Error::new(io::ErrorKind::InvalidData, message.to_string())
}

/// Demultiplex before applying any legacy clock or stream conventions.
#[derive(Default)]
pub(super) struct Mixed {
    inputs: Vec<(InputInfo, IncrementalSession)>,
    associations: crate::recording::Associations,
    identities: BTreeSet<(String, u64)>,
    streams: BTreeMap<u64, (usize, u64)>,
    original: mixed::OriginalFrame,
    pub(super) rows: usize,
}

impl Mixed {
    pub(super) fn start(packet: &Packet) -> io::Result<Self> {
        if packet.micros().is_some()
            || Row::from_packet(packet, 0).unsigned("version") != Some(mixed::VERSION)
        {
            return Err(invalid("Unsupported mixed recording version"));
        }
        Ok(Self::default())
    }

    pub(super) fn push(&mut self, packet: &Packet) -> io::Result<()> {
        if self.original.pending_bytes() != 0 && packet.kind() != mixed::ORIGINAL {
            return Err(invalid("Interrupted original packet"));
        }
        let stream = packet.stream_id();
        if stream == 0 {
            return self.context(Row::from_packet(packet, 0));
        }
        let &(index, local) = self
            .streams
            .get(&stream)
            .ok_or_else(|| invalid("Undeclared recording stream"))?;
        let (info, builder) = &mut self.inputs[index];
        let ordinal = builder.row_count() + 1;
        let mut row = if packet.kind() == mixed::ORIGINAL {
            let Some(original) = self.original.push(packet)? else {
                return Ok(());
            };
            if original.stream_id() != local {
                return Err(invalid("Original stream ID does not match its declaration"));
            }
            Row::from_packet(&original, ordinal)
        } else {
            Row::from_packet(packet, ordinal)
        };
        row.stream_id = local;
        self.associations
            .observe(&info.entity, &row)
            .map_err(invalid)?;
        builder.push_row(row);
        self.rows += 1;
        Ok(())
    }

    fn context(&mut self, row: Row) -> io::Result<()> {
        if row.timestamp_us.is_some() {
            return Err(invalid("Timed recording declaration"));
        }
        let number = |key| {
            row.unsigned(key)
                .ok_or_else(|| invalid("Missing recording declaration field"))
        };
        match row.kind.as_str() {
            mixed::INPUT => {
                if number("index")? != self.inputs.len() as u64 {
                    return Err(invalid("Invalid recording input index"));
                }
                let info: InputInfo = serde_json::from_slice(
                    row.bytes("context")
                        .ok_or_else(|| invalid("Missing recording input context"))?,
                )
                .map_err(invalid)?;
                info.validate().map_err(invalid)?;
                if !self.identities.insert((info.id.clone(), info.epoch)) {
                    return Err(invalid("Duplicate recording input epoch"));
                }
                self.inputs.push((info, IncrementalSession::default()));
            }
            mixed::ALIGNMENT => {
                let index = usize::try_from(number("index")?).map_err(invalid)?;
                let (info, _) = self
                    .inputs
                    .get_mut(index)
                    .ok_or_else(|| invalid("Unknown recording input"))?;
                let segment = serde_json::from_slice(
                    row.bytes("segment")
                        .ok_or_else(|| invalid("Missing clock segment"))?,
                )
                .map_err(invalid)?;
                *info = info.aligned(segment).map_err(invalid)?;
            }
            mixed::STREAM => {
                let index = usize::try_from(number("index")?).map_err(invalid)?;
                let (info, _) = self
                    .inputs
                    .get_mut(index)
                    .ok_or_else(|| invalid("Unknown recording input"))?;
                let local = number("local")?;
                let stream = number("stream")?;
                if stream == 0
                    || self.streams.contains_key(&stream)
                    || info.streams.contains_key(&local)
                {
                    return Err(invalid("Duplicate or reserved recording stream"));
                }
                info.streams.insert(local, stream);
                self.streams.insert(stream, (index, local));
            }
            mixed::SESSION => return Err(invalid("Repeated recording header")),
            _ => {} // Optional session metadata from newer producers.
        }
        Ok(())
    }

    pub(super) fn snapshot(&mut self, integrity: RecordingIntegrity) -> Vec<Session> {
        self.inputs
            .iter_mut()
            .map(|(info, builder)| restore(builder.snapshot(integrity), info.clone()))
            .collect()
    }

    pub(super) fn finish(self, mut integrity: RecordingIntegrity) -> io::Result<Vec<Session>> {
        if self.inputs.is_empty() {
            return Err(invalid("Recording has no complete input declarations"));
        }
        integrity.trailing_bytes += self.original.pending_bytes();
        Ok(self
            .inputs
            .into_iter()
            .map(|(info, builder)| restore(builder.finish(integrity), info))
            .collect())
    }
}

fn restore(mut session: Session, info: InputInfo) -> Session {
    session.skipped = session.skipped.saturating_add(info.source_skipped);
    session.input = Some(info);
    session
}
