use std::io::Write;

use flate2::{Compression, GzBuilder};

use super::{V5Error, V5Result};

pub(super) const DIFF_MAX_SIZE: usize = 0x0020_0000;

/// Builds a vexide differential patch with the 12-byte offset-8 header splice.
pub fn build_patch(old: &[u8], new: &[u8]) -> V5Result<Vec<u8>> {
    let mut patch = Vec::new();
    bidiff::simple_diff(old, new, &mut patch)?;
    let total_len = u32::try_from(patch.len().saturating_add(12))
        .map_err(|_| V5Error::PatchTooLarge(patch.len()))?;
    let old_len = u32::try_from(old.len()).map_err(|_| V5Error::ProgramTooLarge(old.len()))?;
    let new_len = u32::try_from(new.len()).map_err(|_| V5Error::ProgramTooLarge(new.len()))?;
    patch.reserve(12);
    patch.splice(8..8, total_len.to_le_bytes());
    patch.splice(12..12, old_len.to_le_bytes());
    patch.splice(16..16, new_len.to_le_bytes());
    Ok(patch)
}

pub(super) fn gzip_compress(data: &[u8]) -> V5Result<Vec<u8>> {
    let mut encoder = GzBuilder::new().write(Vec::new(), Compression::best());
    encoder.write_all(data)?;
    Ok(encoder.finish()?)
}

pub(super) fn validate_diff_size(base_len: usize, new_len: usize) -> V5Result<()> {
    if base_len > DIFF_MAX_SIZE {
        return Err(V5Error::ProgramTooLarge(base_len));
    }
    if new_len > DIFF_MAX_SIZE {
        return Err(V5Error::ProgramTooLarge(new_len));
    }
    Ok(())
}
