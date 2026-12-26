//! Optional observations carried in native OZLOG events from any producer.
use std::time::Duration;

use crate::{StreamId, Value};

#[cfg(feature = "geometry")]
mod geometry;
#[cfg(feature = "geometry")]
pub use geometry::{BodyPose, ScreenPlane, TreadPatch};

pub const FIELD_OBJECTS: &str = "FIELD_OBJECTS";
pub const FIELD_SCORE: &str = "FIELD_SCORE";
pub const DISPLAY_FRAME: &str = "DISPLAY_FRAME";
pub const BODY_POSES: &str = "BODY_POSES";
pub const RECORDING_CHUNK_BYTES: usize = 4_000;

pub fn encode_in(
    stream: StreamId,
    out: &mut Vec<u8>,
    kind: &str,
    time_us: u64,
    payload: &[u8],
) -> std::io::Result<()> {
    out.clear();
    let chunks = payload.chunks(RECORDING_CHUNK_BYTES);
    let count = chunks.len();
    if count == 0 {
        return Err(std::io::Error::new(
            std::io::ErrorKind::InvalidData,
            "empty observation",
        ));
    }
    // The packet encoder rewrites its buffer, so append each packet to the capture separately.
    let mut packet = Vec::new();
    for (i, chunk) in chunks.enumerate() {
        crate::encode_in(
            &mut packet,
            stream,
            kind,
            Some(Duration::from_micros(time_us)),
            [
                ("chunk", Value::Unsigned(i as u64)),
                ("chunks", Value::Unsigned(count as u64)),
                ("payload", Value::Bytes(chunk)),
            ],
        )?;
        out.extend_from_slice(&packet);
    }
    Ok(())
}
