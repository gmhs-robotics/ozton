//! Replace a JSON document only after the full write succeeds.
use std::path::Path;

use serde::Serialize;

pub(crate) fn write_json(path: &Path, value: &impl Serialize) -> Result<(), crate::HubError> {
    let mut temp = tempfile::NamedTempFile::new_in(path.parent().unwrap_or(Path::new(".")))?;
    serde_json::to_writer_pretty(temp.as_file_mut(), value)?;
    temp.as_file().sync_all()?;
    temp.persist(path)?;
    Ok(())
}
