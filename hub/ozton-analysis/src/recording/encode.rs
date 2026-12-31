use std::{io, time::Duration};

use ozton_log::{self as wire, Source, StreamId};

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
    match row.kind.as_str() {
        Source::KIND => Source::from_fields(fields)
            .ok_or_else(|| io::Error::other("invalid stream source"))?
            .encode(out, stream),
        "ROBOT_POSE" => {
            let pose = row
                .robot_pose()
                .ok_or_else(|| io::Error::other("invalid pose"))?;
            let time = time.ok_or_else(|| io::Error::other("missing pose timestamp"))?;
            pose.encode_in(
                out,
                stream,
                time,
                fields.filter(|(key, _)| {
                    !matches!(
                        *key,
                        "method"
                            | "x_m"
                            | "y_m"
                            | "heading_rad"
                            | "x_std_m"
                            | "y_std_m"
                            | "heading_std_rad"
                    )
                }),
            )
        }
        kind => wire::encode_in(out, stream, kind, time, fields),
    }
}
