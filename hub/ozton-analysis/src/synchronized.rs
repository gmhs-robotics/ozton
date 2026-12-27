//! A common timeline over independent inputs. Packet timestamps and source files are preserved.
use std::{
    collections::BTreeMap,
    fs::File,
    io,
    path::{Path, PathBuf},
};

use serde::{Deserialize, Serialize};

use crate::{
    log::{self, Row, Session},
    pose_comparison::Recording,
};

mod clock;
pub use clock::{Anchor, ClockMap};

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

pub struct SynchronizedSession {
    inputs: BTreeMap<String, Mounted>,
}

struct Mounted {
    path: String,
    index: usize,
    clock: ClockMap,
    session: Session,
}

pub struct TimedRow<'a> {
    pub input: &'a str,
    pub session_us: i64,
    pub row: &'a Row,
}

impl SynchronizedSession {
    /// Open a snapshot, including the committed prefix of any live recording.
    /// Reopen the same manifest to refresh those inputs.
    pub fn open(path: &Path) -> Result<Self, crate::AnalysisError> {
        let file = File::open(path).map_err(|e| format!("{}: {e}", path.display()))?;
        let manifest: Manifest = serde_json::from_reader(io::BufReader::new(file))
            .map_err(|e| format!("{}: {e}", path.display()))?;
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

    pub fn new() -> Self {
        Self {
            inputs: BTreeMap::new(),
        }
    }

    /// Mount a recording or replace an input with a fresh snapshot of a live source.
    pub fn set_input(
        &mut self,
        id: String,
        path: String,
        index: usize,
        clock: ClockMap,
        session: Session,
    ) -> Result<(), crate::AnalysisError> {
        if id.trim().is_empty() {
            return Err("A synchronized input needs a nonempty ID".into());
        }
        clock.validate()?;
        self.inputs.insert(
            id,
            Mounted {
                path,
                index,
                clock,
                session,
            },
        );
        Ok(())
    }

    pub fn sources(&self) -> impl Iterator<Item = (&str, &Session, ClockMap)> {
        self.inputs
            .iter()
            .map(|(id, input)| (id.as_str(), &input.session, input.clock))
    }

    pub fn pose<'a>(
        &'a self,
        id: &str,
        selector: &'a str,
    ) -> Result<(Recording<'a>, ClockMap), crate::AnalysisError> {
        let input = self
            .inputs
            .get(id)
            .ok_or_else(|| format!("No synchronized input {id}"))?;
        Ok((
            Recording {
                path: &input.path,
                session_index: input.index,
                session: &input.session,
                source: selector,
            },
            input.clock,
        ))
    }

    pub fn rows(&self, first_us: i64, last_us: i64) -> Vec<TimedRow<'_>> {
        let mut result = Vec::new();
        for (id, input) in &self.inputs {
            let rows = &input.session.rows;
            let first = (input.clock.elapsed_us(first_us) - 1.0) / 1_000_000.0;
            let start = rows.partition_point(|row| row.time.is_none_or(|time| time < first));
            for row in &rows[start..] {
                let Some(time) = row.time else { continue };
                let Some(session_us) = input.clock.session_us((time * 1_000_000.0).round() as i64)
                else {
                    continue;
                };
                if session_us > last_us {
                    break;
                }
                if session_us >= first_us {
                    result.push(TimedRow {
                        input: id,
                        session_us,
                        row,
                    });
                }
            }
        }
        result.sort_unstable_by_key(|row| (row.session_us, row.input, row.row.line));
        result
    }
}

impl Default for SynchronizedSession {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests;
