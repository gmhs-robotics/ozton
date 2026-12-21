use std::{
    fs::File,
    io::{self, Seek, SeekFrom, Write},
    path::Path,
};

use ozton_diagnostics::wire;
use tempfile::NamedTempFile;

const BUFFER_BYTES: usize = 64 * 1024;

/// Writes batches of complete OZLOG frames. A failed disk write is rolled back
/// to the end of the last successful batch before further writes can proceed.
pub struct RecordingFile {
    output: Output,
    pending: Vec<u8>,
}

impl RecordingFile {
    /// Publish a new recording with its header and initial metadata in place.
    pub fn create(path: &Path, metadata_frames: &[u8]) -> io::Result<Self> {
        let parent = path
            .parent()
            .filter(|p| !p.as_os_str().is_empty())
            .unwrap_or_else(|| Path::new("."));
        let mut temporary = NamedTempFile::new_in(parent)?;
        temporary.write_all(wire::FILE_HEADER)?;
        temporary.write_all(metadata_frames)?;
        let file = temporary.persist_noclobber(path).map_err(|err| err.error)?;
        Ok(Self {
            output: Output {
                file,
                committed: (wire::FILE_HEADER.len() + metadata_frames.len()) as u64,
                poisoned: false,
            },
            pending: Vec::new(),
        })
    }

    /// Queue whole frames for the next flush. Oversize batches go straight to disk.
    pub fn append(&mut self, frames: &[u8]) -> io::Result<()> {
        self.output.check()?;
        if frames.len() > BUFFER_BYTES - self.pending.len() {
            self.flush()?;
        }
        if frames.len() > BUFFER_BYTES {
            self.output.write(frames)
        } else {
            self.pending.extend_from_slice(frames);
            Ok(())
        }
    }

    /// Write whole frames before returning, for producers that acknowledge each batch.
    pub fn append_now(&mut self, frames: &[u8]) -> io::Result<()> {
        self.flush()?;
        self.output.write(frames)
    }

    /// Commit the pending frames. On failure they stay in memory for retry.
    pub fn flush(&mut self) -> io::Result<()> {
        self.output.check()?;
        if !self.pending.is_empty() {
            self.output.write(&self.pending)?;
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

    fn write(&mut self, frames: &[u8]) -> io::Result<()> {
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

#[cfg(test)]
mod tests;
