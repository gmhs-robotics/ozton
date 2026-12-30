//! Recording metadata and decoding for simulator observations.
use ozton_log as wire;
pub use ozton_simulator::recording::*;
mod association;
pub(crate) use association::Associations;
mod encode;
mod input;
mod mixed;
pub use input::{InputInfo, MixedInput};
pub use mixed::{save_mixed, MixedWriter};
mod clock;
pub use clock::SimulationClock;

pub const TRUTH_POSE_STREAM: &str = "ROBOT_POSE [source=truth]";
pub fn decode_display_chunks<'a>(
    chunks: impl IntoIterator<Item = &'a [u8]>,
) -> Option<(u16, u16, Vec<u8>)> {
    wire::display::decode_display_rgba(&decode_chunks(chunks)?)
}

pub fn decode_chunks<'a>(chunks: impl IntoIterator<Item = &'a [u8]>) -> Option<Vec<u8>> {
    let mut bytes = Vec::new();
    for chunk in chunks {
        if chunk.len() > RECORDING_CHUNK_BYTES {
            return None;
        }
        bytes.extend_from_slice(chunk);
    }
    Some(bytes)
}

#[cfg(test)]
mod tests;
