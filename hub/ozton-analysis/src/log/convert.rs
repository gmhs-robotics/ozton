//! Repackage an existing recording without re-encoding its packets.
use std::{
    fs::File,
    io::{self, BufReader},
    path::Path,
};

use super::{reader::scan, RecordingFile};

pub fn convert(input: &Path, destination: &Path, compact: bool) -> io::Result<u64> {
    let source = BufReader::new(File::open(input)?);
    let parent = destination
        .parent()
        .filter(|p| !p.as_os_str().is_empty())
        .unwrap_or(Path::new("."));
    let staging = tempfile::tempdir_in(parent)?;
    let path = staging.path().join("recording");
    let mut writer = if compact {
        RecordingFile::compact(&path, &[])?
    } else {
        RecordingFile::create(&path, &[])?
    };
    let integrity = scan(source, |packet| writer.append(packet.bytes()))?;
    if integrity.is_damaged() {
        return Err(io::Error::new(
            io::ErrorKind::InvalidData,
            "Input has incomplete or corrupt data. No copy was saved.",
        ));
    }
    writer.sync()?;
    let len = writer.committed_bytes();
    drop(writer);
    tempfile::TempPath::try_from_path(path)?
        .persist_noclobber(destination)
        .map_err(|e| e.error)?;
    Ok(len)
}
