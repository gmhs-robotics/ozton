//! Native events for a multi-input recording. Only the initial SESSION on
//! stream zero opts in. INPUT and STREAM on zero precede first use of a mapped
//! stream. All observation timestamps remain in the original source domain.
//! ORIGINAL carries an intact producer frame when the analysis field projection
//! is lossy (e.g. repeated field names), or remapping would exceed the frame limit.
use std::{io, time::Duration};

use crate::{
    MAX_FRAME_LEN, Packet, StreamId, Value, encode_in, invalid, observation::RECORDING_CHUNK_BYTES,
};

pub const SESSION: &str = "OZLOG_SESSION";
pub const VERSION: u64 = 1;
pub const INPUT: &str = "OZLOG_INPUT";
pub const STREAM: &str = "OZLOG_STREAM";
pub const ALIGNMENT: &str = "OZLOG_ALIGNMENT";
pub const ORIGINAL: &str = "OZLOG_ORIGINAL";

pub fn encode_original(out: &mut Vec<u8>, stream: StreamId, packet: &Packet) -> io::Result<()> {
    out.clear();
    let mut frame = Vec::new();
    let chunks = packet.bytes().chunks(RECORDING_CHUNK_BYTES);
    let count = chunks.len();
    for (index, payload) in chunks.enumerate() {
        encode_in(
            &mut frame,
            stream,
            ORIGINAL,
            packet.micros().map(Duration::from_micros),
            [
                ("chunk", Value::Unsigned(index as u64)),
                ("chunks", Value::Unsigned(count as u64)),
                ("payload", Value::Bytes(payload)),
            ],
        )?;
        out.extend_from_slice(&frame);
    }
    Ok(())
}

/// At most one native frame in flight. Chunks must be contiguous and in order.
#[derive(Default)]
pub struct OriginalFrame {
    bytes: Vec<u8>,
    key: Option<(StreamId, Option<u64>, u64)>,
}

impl OriginalFrame {
    pub fn pending_bytes(&self) -> usize {
        self.bytes.len()
    }

    pub fn push(&mut self, packet: &Packet) -> io::Result<Option<Packet>> {
        let mut fields = packet.fields();
        let (
            Some(("chunk", Value::Unsigned(index))),
            Some(("chunks", Value::Unsigned(count))),
            Some(("payload", Value::Bytes(payload))),
        ) = (fields.next(), fields.next(), fields.next())
        else {
            return Err(invalid("invalid original frame chunk"));
        };
        let key = (packet.stream_id(), packet.micros(), count);
        if packet.kind() != ORIGINAL
            || fields.next().is_some()
            || index >= count
            || count > MAX_FRAME_LEN.div_ceil(RECORDING_CHUNK_BYTES) as u64
            || index != (self.bytes.len() / RECORDING_CHUNK_BYTES) as u64
            || (index != 0 && self.key != Some(key))
            || payload.is_empty()
            || payload.len() > RECORDING_CHUNK_BYTES
            || (index + 1 < count && payload.len() != RECORDING_CHUNK_BYTES)
            || self.bytes.len() + payload.len() > MAX_FRAME_LEN
        {
            return Err(invalid("inconsistent original frame chunks"));
        }
        self.bytes.extend_from_slice(payload);
        self.key = Some(key);
        if index + 1 != count {
            return Ok(None);
        }
        let original = Packet::from_frame(&self.bytes)
            .filter(|original| original.micros() == packet.micros())
            .ok_or_else(|| invalid("invalid original frame"))?;
        self.bytes.clear();
        self.key = None;
        Ok(Some(original))
    }
}
