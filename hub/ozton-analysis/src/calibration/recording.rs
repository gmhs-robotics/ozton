use std::path::Path;

use ozton_log::Source;

use super::{Dataset, Run};
use crate::log::{self, Session};

impl Run {
    pub(super) fn recording(path: &Path) -> Result<(Session, [u8; 32]), String> {
        use sha2::{Digest, Sha256};
        struct Recording {
            file: std::fs::File,
            digest: Sha256,
        }
        impl std::io::Read for Recording {
            fn read(&mut self, buf: &mut [u8]) -> std::io::Result<usize> {
                let n = self.file.read(buf)?;
                self.digest.update(&buf[..n]);
                Ok(n)
            }
        }
        let file = std::fs::File::open(path).map_err(|e| e.to_string())?;
        let mut input = Recording {
            file,
            digest: Sha256::new(),
        };
        let mut sessions =
            log::parse(std::io::BufReader::new(&mut input)).map_err(|e| e.to_string())?;
        let session = sessions.pop().ok_or("Empty recording")?;
        if !sessions.is_empty() {
            return Err("Choose a single recording session.".into());
        }
        if session.recording_integrity.is_some_and(|i| i.is_damaged()) {
            return Err("Damaged or incomplete recording. Finish capture and retry.".into());
        }
        Ok((session, input.digest.finalize().into()))
    }
}

impl Dataset {
    /// Keep independent observations unpaired until the operator identifies
    /// their corresponding run, even if multiple executions look identical.
    pub fn import(&mut self, path: &Path) -> Result<(), String> {
        let (session, digest) = Run::recording(path)?;
        if session
            .stream_sources
            .values()
            .any(|s| *s == Some(Source::ExternalObservation))
            && !session
                .stream_sources
                .values()
                .any(|s| matches!(s, Some(Source::PhysicalHardware | Source::Simulation)))
        {
            if !session
                .rows
                .iter()
                .any(|row| row.pose_role() == Some("camera"))
            {
                return Err(
                    "No robot-tag observations. Keep the robot tag visible while recording.".into(),
                );
            }
            if self.pending.iter().any(|p| p == path)
                || self.runs.iter().any(|r| r.camera_path() == Some(path))
            {
                return Err("Phone recording already included.".into());
            }
            self.pending.push(path.into());
            return Ok(());
        }
        self.add(Run::from_session(path, session, digest)?)
    }

    pub fn pending_cameras(&self) -> &[std::path::PathBuf] {
        &self.pending
    }

    pub fn dismiss_camera(&mut self, path: &Path) {
        self.pending.retain(|p| p != path);
    }
}
