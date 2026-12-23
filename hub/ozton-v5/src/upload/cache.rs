use std::path::Path;

use super::V5Result;

pub(super) async fn read_cached_base(path: &Path) -> Option<(Vec<u8>, u32)> {
    let mut bytes = tokio::fs::read(path).await.ok()?;
    if bytes.len() < 4 {
        return None;
    }
    let crc_bytes: [u8; 4] = bytes.split_off(bytes.len() - 4).try_into().ok()?;
    Some((bytes, u32::from_le_bytes(crc_bytes)))
}

pub(super) async fn save_cached_base(path: &Path, raw: &[u8], uploaded_crc: u32) -> V5Result<()> {
    let mut out = Vec::with_capacity(raw.len() + 4);
    out.extend_from_slice(raw);
    out.extend_from_slice(&uploaded_crc.to_le_bytes());
    tokio::fs::write(path, out).await?;
    Ok(())
}
