use std::collections::BTreeMap;

use serde::{Deserialize, Serialize};

use crate::{
    log::{RecordingIntegrity, Session},
    synchronized::{ClockMap, ClockSegment},
    AnalysisError,
};

/// One continuous producer epoch. A new epoch can reuse all local stream IDs.
/// Additional anchors handle pauses and rate changes within a continuous clock.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct InputInfo {
    pub id: String,
    pub epoch: u64,
    pub entity: String,
    pub clock: Option<ClockMap>,
    #[serde(default)]
    pub segments: Vec<ClockSegment>,
    /// Application-owned model/asset hashes, calibration and field references.
    #[serde(default)]
    pub references: BTreeMap<String, String>,
    #[serde(default)]
    pub source_integrity: Option<RecordingIntegrity>,
    #[serde(default)]
    pub source_skipped: usize,
    /// Producer-local stream ID to file-local stream ID. Rebuilt from STREAM records.
    #[serde(skip)]
    pub streams: BTreeMap<u64, u64>,
}

impl InputInfo {
    pub fn new(id: impl Into<String>, entity: impl Into<String>, clock: Option<ClockMap>) -> Self {
        Self {
            id: id.into(),
            epoch: 0,
            entity: entity.into(),
            clock,
            segments: Vec::new(),
            references: BTreeMap::new(),
            streams: BTreeMap::new(),
            source_integrity: None,
            source_skipped: 0,
        }
    }

    pub fn validate(&self) -> Result<(), AnalysisError> {
        if self.id.trim().is_empty() || self.entity.trim().is_empty() {
            return Err("A recording input needs a nonempty ID and entity".into());
        }
        if let Some(clock) = self.clock {
            clock.validate()?;
        }
        let mut previous = self.clock;
        let mut start = 0;
        for segment in &self.segments {
            segment.clock.validate()?;
            let Some(clock) = previous else {
                return Err("Clock segments require an initial alignment".into());
            };
            if segment.start_elapsed_us <= start
                || clock
                    .session_us(segment.start_elapsed_us - 1)
                    .zip(segment.clock.session_us(segment.start_elapsed_us))
                    .is_none_or(|(before, after)| after < before)
            {
                return Err("Clock segments must advance in both domains".into());
            }
            start = segment.start_elapsed_us;
            previous = Some(segment.clock);
        }
        Ok(())
    }

    /// An anchor at zero establishes or revises initial alignment. Later
    /// segments are append-only so a pause never rewrites earlier observations.
    pub fn aligned(&self, segment: ClockSegment) -> Result<Self, AnalysisError> {
        let mut next = self.clone();
        if segment.start_elapsed_us == 0 {
            next.clock = Some(segment.clock);
        } else {
            next.segments.push(segment);
        }
        next.validate()?;
        Ok(next)
    }

    /// Convert a Field seek to input playback time, excluding discontinuities.
    pub fn elapsed_us(&self, session_us: i64) -> Option<f64> {
        let end = self.segments.partition_point(|segment| {
            segment
                .clock
                .session_us(segment.start_elapsed_us)
                .is_some_and(|start| start <= session_us)
        });
        let clock = self.segments[..end]
            .last()
            .map(|segment| segment.clock)
            .or(self.clock)?;
        let elapsed = clock.elapsed_us(session_us);
        if self
            .segments
            .get(end)
            .is_some_and(|next| elapsed >= next.start_elapsed_us as f64)
        {
            return None;
        }
        Some(elapsed)
    }

    pub fn clock_at(&self, elapsed_us: i64) -> Option<ClockMap> {
        let end = self
            .segments
            .partition_point(|segment| segment.start_elapsed_us <= elapsed_us);
        self.segments[..end]
            .last()
            .map(|segment| segment.clock)
            .or(self.clock)
    }
}

/// A borrowed input snapshot. Its original recording is never modified.
pub struct MixedInput<'a> {
    pub info: InputInfo,
    pub session: &'a Session,
}

impl<'a> MixedInput<'a> {
    pub fn new(
        id: impl Into<String>,
        entity: impl Into<String>,
        clock: ClockMap,
        session: &'a Session,
    ) -> Self {
        let mut info = InputInfo::new(id, entity, Some(clock));
        info.source_integrity = session.recording_integrity;
        info.source_skipped = session.skipped;
        Self { info, session }
    }

    pub fn with_epoch(mut self, epoch: u64) -> Self {
        self.info.epoch = epoch;
        self
    }
}
