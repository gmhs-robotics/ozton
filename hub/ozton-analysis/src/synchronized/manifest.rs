use std::{
    collections::BTreeMap,
    fs::File,
    io::{self, BufRead},
    path::{Path, PathBuf},
};

use serde::{Deserialize, Serialize};

use super::{ClockMap, SynchronizedSession};
use crate::log;

#[derive(Debug, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct Manifest {
    pub inputs: BTreeMap<String, Input>,
}

#[derive(Debug, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct Input {
    pub path: PathBuf,
    #[serde(default)]
    pub session: usize,
    pub clock: ClockMap,
}

impl SynchronizedSession {
    /// Open a snapshot, including the committed prefix of any live recording.
    /// Reopen the same manifest to refresh those inputs.
    pub fn open(path: &Path) -> Result<Self, crate::AnalysisError> {
        let file = File::open(path).map_err(|e| format!("{}: {e}", path.display()))?;
        let mut reader = io::BufReader::new(file);
        if log::has_recording_header(reader.fill_buf()?) {
            return Self::from_sessions(path, log::parse(reader)?);
        }
        let manifest: Manifest =
            serde_json::from_reader(reader).map_err(|e| format!("{}: {e}", path.display()))?;
        let root = path.parent().unwrap_or_else(|| Path::new("."));
        let mut combined = Self::new();
        for (id, input) in manifest.inputs {
            let path = root.join(input.path);
            let capture = log::read(&path)
                .map_err(|e| format!("{}: {e}", path.display()))?
                .into_iter()
                .nth(input.session)
                .ok_or_else(|| format!("{} has no session {}", path.display(), input.session))?;
            combined.set_input(
                id,
                path.display().to_string(),
                input.session,
                input.clock,
                capture,
            )?;
        }
        if combined.inputs.is_empty() {
            return Err("A synchronized session needs at least one input".into());
        }
        Ok(combined)
    }
}
