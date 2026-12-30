use std::{
    fs::File,
    io::{self, Seek, SeekFrom, Write},
    path::Path,
};

use ozton_log as wire;
use tempfile::NamedTempFile;

use super::blocks;

/// Writes batches of complete OZLOG frames. A failed disk write is rolled back
/// to the end of the last successful batch before further writes can proceed.
pub struct RecordingFile {
    output: Output,
    pending: Vec<u8>,
    encoder: Option<blocks::Encoder>,
}

impl RecordingFile {
    /// A producer may batch whole frames up to this size before handing them to storage.
    pub const COMPACT_BLOCK_BYTES: usize = blocks::BLOCK;

    /// Publish a new recording with its header and initial metadata in place.
    pub fn create(path: &Path, metadata_frames: &[u8]) -> io::Result<Self> {
        Self::start(path, metadata_frames, None)
    }

    /// Store complete native batches as independent checksummed blocks.
    pub fn compact(path: &Path, metadata: &[u8]) -> io::Result<Self> {
        Self::start(path, metadata, Some(blocks::Encoder::new()?))
    }

    pub fn committed_bytes(&self) -> u64 {
        self.output.committed
    }

    fn start(
        path: &Path,
        metadata_frames: &[u8],
        mut encoder: Option<blocks::Encoder>,
    ) -> io::Result<Self> {
        let parent = path
            .parent()
            .filter(|p| !p.as_os_str().is_empty())
            .unwrap_or_else(|| Path::new("."));
        let mut temporary = NamedTempFile::new_in(parent)?;
        if let Some(codec) = &mut encoder {
            temporary.write_all(codec.encode(wire::FILE_HEADER)?)?;
            temporary.write_all(codec.encode(metadata_frames)?)?;
        } else {
            temporary.write_all(wire::FILE_HEADER)?;
            temporary.write_all(metadata_frames)?;
        }
        let committed = temporary.stream_position()?;
        let file = temporary.persist_noclobber(path).map_err(|err| err.error)?;
        Ok(Self {
            output: Output {
                file,
                committed,
                poisoned: false,
            },
            pending: Vec::new(),
            encoder,
        })
    }

    /// Queue whole frames for the next flush. Oversize batches go straight to disk.
    pub fn append(&mut self, frames: &[u8]) -> io::Result<()> {
        self.output.check()?;
        let limit = if self.encoder.is_some() {
            Self::COMPACT_BLOCK_BYTES
        } else {
            64 * 1024
        };
        if frames.len() > limit - self.pending.len() {
            self.flush()?;
        }
        if frames.len() > limit {
            self.output.write(frames, &mut self.encoder)
        } else {
            self.pending.extend_from_slice(frames);
            Ok(())
        }
    }

    /// Write whole frames before returning, for producers that acknowledge each batch.
    pub fn append_now(&mut self, frames: &[u8]) -> io::Result<()> {
        self.flush()?;
        self.output.write(frames, &mut self.encoder)
    }

    /// Commit the pending frames. On failure they stay in memory for retry.
    pub fn flush(&mut self) -> io::Result<()> {
        self.output.check()?;
        if !self.pending.is_empty() {
            self.output.write(&self.pending, &mut self.encoder)?;
            self.pending.clear();
        }
        Ok(())
    }

    /// Flush the pending frames and request durable storage of the file contents.
    pub fn sync(&mut self) -> io::Result<()> {
        self.flush()?;
        self.output.file.sync_data()
    }
}

struct Output {
    file: File,
    committed: u64,
    poisoned: bool,
}

impl Output {
    fn check(&self) -> io::Result<()> {
        if self.poisoned {
            return Err(io::Error::other("recording rollback failed"));
        }
        Ok(())
    }

    fn write(&mut self, frames: &[u8], encoder: &mut Option<blocks::Encoder>) -> io::Result<()> {
        let frames = match encoder {
            Some(codec) => codec.encode(frames)?,
            None => frames,
        };
        self.commit(frames.len(), |file| file.write_all(frames))
    }

    fn commit(
        &mut self,
        len: usize,
        write: impl FnOnce(&mut File) -> io::Result<()>,
    ) -> io::Result<()> {
        if let Err(error) = write(&mut self.file) {
            let rollback = self
                .file
                .set_len(self.committed)
                .and_then(|()| self.file.seek(SeekFrom::Start(self.committed)));
            if let Err(rollback) = rollback {
                self.poisoned = true;
                return Err(io::Error::other(format!(
                    "recording write failed ({error}) and rollback failed ({rollback})"
                )));
            }
            return Err(error);
        }
        self.committed += len as u64;
        Ok(())
    }
}

#[test]
fn failed_partial_write_keeps_the_published_prefix_retryable() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("write.log");
    let mut frame = Vec::new();
    wire::Source::PhysicalHardware
        .encode(&mut frame, 0)
        .unwrap();
    let mut file = RecordingFile::create(&path, &frame).unwrap();
    let committed = file.committed_bytes();
    let error = file
        .output
        .commit(frame.len(), |output| {
            output.write_all(&frame[..frame.len() / 2])?;
            Err(io::ErrorKind::StorageFull.into())
        })
        .unwrap_err();
    assert_eq!(error.kind(), io::ErrorKind::StorageFull);
    assert_eq!(std::fs::metadata(&path).unwrap().len(), committed);
    file.append_now(&frame).unwrap();
    let session = super::read(&path).unwrap().remove(0);
    assert_eq!(session.rows.len(), 2);
    assert!(!session.recording_integrity.unwrap().is_damaged());
}
