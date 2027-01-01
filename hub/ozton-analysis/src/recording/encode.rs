use std::{io, time::Duration};

use ozton_log::{self as wire, StreamId};

use crate::log::Row;

/// Rebuild native payloads without injecting computed playback time or t_ms.
pub(super) fn encode_row(out: &mut Vec<u8>, stream: StreamId, row: &Row) -> io::Result<()> {
    if let Some(original) = &row.original {
        if original.stream_id() != row.stream_id {
            return wire::remap_stream(out, original, stream);
        }
        return wire::mixed::encode_original(out, stream, original);
    }
    let time = row.timestamp_us.map(Duration::from_micros);
    let fields = row
        .fields()
        .filter(|(key, _)| *key != "t_ms" || time.is_none());
    wire::encode_in(out, stream, &row.kind, time, fields)
}
