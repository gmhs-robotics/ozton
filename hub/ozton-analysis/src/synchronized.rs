//! A common timeline over independent inputs. Packet timestamps and source files are preserved.
use std::{collections::BTreeMap, path::Path, sync::Arc};

use crate::{
    log::{Row, Session},
    pose_comparison::Recording,
    recording::InputInfo,
};

mod clock;
pub use clock::{Anchor, ClockMap, ClockSegment};

#[derive(Clone)]
pub struct SynchronizedSession {
    inputs: BTreeMap<(String, u64), Mounted>,
}

#[derive(Clone)]
struct Mounted {
    path: String,
    index: usize,
    info: InputInfo,
    session: Arc<Session>,
}

pub struct TimedRow<'a> {
    pub input: &'a str,
    pub entity: &'a str,
    pub epoch: u64,
    pub uncertainty_us: Option<u64>,
    pub session_us: i64,
    pub row: &'a Row,
}

impl SynchronizedSession {
    pub fn open(path: &Path) -> Result<Self, crate::AnalysisError> {
        Self::from_sessions(path, crate::log::read(path)?)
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
        self.mount(
            InputInfo::new(&id, &id, Some(clock)),
            path,
            index,
            Arc::new(session),
        )
    }

    /// Reuse already decoded inputs. A single recording defines its own zero.
    pub fn from_sessions(
        path: &Path,
        sessions: Vec<Session>,
    ) -> Result<Self, crate::AnalysisError> {
        let mut combined = Self::new();
        let single = sessions.len() == 1;
        for (index, session) in sessions.into_iter().enumerate() {
            let info = session.input.clone().unwrap_or_else(|| {
                let id = index.to_string();
                InputInfo::new(&id, &id, single.then_some(ClockMap::identity()))
            });
            if combined.inputs.contains_key(&(info.id.clone(), info.epoch)) {
                return Err("Duplicate synchronized input epoch".into());
            }
            combined.mount(info, path.display().to_string(), index, Arc::new(session))?;
        }
        if combined.inputs.is_empty() {
            return Err("No recording inputs".into());
        }
        Ok(combined)
    }

    /// Refresh only one epoch. Older epochs stay independently addressable.
    pub fn mount(
        &mut self,
        info: InputInfo,
        path: String,
        index: usize,
        session: Arc<Session>,
    ) -> Result<(), crate::AnalysisError> {
        info.validate()?;
        let mut associations = crate::recording::Associations::default();
        associations.session(&info.entity, &session)?;
        for (other, source) in self
            .inputs()
            .filter(|(other, _)| other.entity == info.entity)
        {
            associations.session(&other.entity, source)?;
        }
        self.inputs.insert(
            (info.id.clone(), info.epoch),
            Mounted {
                path,
                index,
                info,
                session,
            },
        );
        Ok(())
    }

    pub fn inputs(&self) -> impl Iterator<Item = (&InputInfo, &Session)> {
        self.inputs
            .values()
            .map(|input| (&input.info, input.session.as_ref()))
    }

    pub fn sources(&self) -> impl Iterator<Item = (&str, &Session, ClockMap)> {
        self.inputs()
            .filter_map(|(info, session)| Some((info.id.as_str(), session, info.clock?)))
    }

    pub fn pose<'a>(
        &'a self,
        id: &str,
        selector: &'a str,
    ) -> Result<(Recording<'a>, ClockMap), crate::AnalysisError> {
        self.pose_epoch(id, None, selector)
    }

    pub fn pose_epoch<'a>(
        &'a self,
        id: &str,
        epoch: Option<u64>,
        selector: &'a str,
    ) -> Result<(Recording<'a>, ClockMap), crate::AnalysisError> {
        let mut matching = self.inputs.values().filter(|input| {
            input.info.id == id && epoch.is_none_or(|value| value == input.info.epoch)
        });
        let input = matching
            .next()
            .ok_or_else(|| format!("No synchronized input {id}"))?;
        if matching.next().is_some() || !input.info.segments.is_empty() {
            return Err("Select a single continuous clock segment for pose comparison".into());
        }
        Ok((
            Recording {
                path: &input.path,
                session_index: input.index,
                session: &input.session,
                source: selector,
            },
            input.info.clock.ok_or("Input has no session clock")?,
        ))
    }

    pub fn rows(&self, first_us: i64, last_us: i64) -> Vec<TimedRow<'_>> {
        let mut result = Vec::new();
        for (info, session) in self.inputs() {
            if info.clock.is_none() {
                continue;
            }
            let mapped = |row: &Row| {
                let elapsed = (row.time? * 1_000_000.0).round() as i64;
                let clock = info.clock_at(elapsed)?;
                Some((clock.session_us(elapsed)?, clock.uncertainty_us(elapsed)))
            };
            let start = session.rows.partition_point(|row| {
                let Some(time) = row.time else { return true };
                let elapsed = (time * 1_000_000.0).round() as i64;
                info.clock_at(elapsed).is_some_and(|clock| {
                    clock
                        .session_us(elapsed)
                        .map_or(elapsed < clock.first.elapsed_us, |at| at < first_us)
                })
            });
            for row in &session.rows[start..] {
                let Some((session_us, uncertainty_us)) = mapped(row) else {
                    continue;
                };
                if session_us > last_us {
                    break;
                }
                result.push(TimedRow {
                    input: &info.id,
                    entity: &info.entity,
                    epoch: info.epoch,
                    session_us,
                    uncertainty_us,
                    row,
                });
            }
        }
        result.sort_unstable_by_key(|row| (row.session_us, row.input, row.epoch, row.row.line));
        result
    }
}

impl Default for SynchronizedSession {
    fn default() -> Self {
        Self::new()
    }
}
