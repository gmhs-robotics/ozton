use std::collections::BTreeMap;

use serde_json::{json, Value};

use super::{
    metadata::{self, Metadata},
    wrap,
};
use crate::{
    analysis,
    log::{FieldValue, Row, Session},
};

/// An independently selected canonical pose stream from a decoded recording.
pub struct Recording<'a> {
    pub path: &'a str,
    pub session_index: usize,
    pub session: &'a Session,
    /// robot, truth, fusion, camera, or camera:PUBLISHER[:TAG_ID].
    pub source: &'a str,
}

#[derive(Clone, Copy, PartialEq)]
pub(super) struct Pose {
    pub(super) x: f64,
    pub(super) y: f64,
    pub(super) heading: f64,
}

#[derive(Clone, Copy)]
pub(super) struct Sample {
    pub(super) time_us: i128,
    pub(super) pose: Pose,
    pub(super) segment: usize,
    pub(super) trusted: bool,
}

pub(super) struct Stream<'a> {
    pub(super) recording: Recording<'a>,
    source: &'a str,
    pub(super) samples: Vec<Sample>,
    pub(super) metadata: Metadata,
    pub(super) stream_id: ozton_log::StreamId,
    invalid_rows: usize,
    duplicate_rows: usize,
    untrusted_samples: usize,
}

impl<'a> Stream<'a> {
    pub(super) fn read(recording: Recording<'a>) -> Result<Self, crate::AnalysisError> {
        let (selector, requested_stream) = match recording.source.rsplit_once('@') {
            Some((selector, id)) => (
                selector,
                Some(
                    id.parse::<ozton_log::StreamId>()
                        .map_err(|_| "Invalid stream ID")?,
                ),
            ),
            None => (recording.source, None),
        };
        let (source, publisher, tag_id) = selector_parts(selector)?;
        let mut headers = BTreeMap::new();
        let mut selected = Vec::new();
        for row in recording.session.rows.iter().filter(|row| {
            row.pose_role() == Some(source)
                && requested_stream.is_none_or(|id| id == row.stream_id)
                && tag_id.is_none_or(|id| row.unsigned("tag_id") == Some(id))
        }) {
            let header = match headers.entry(row.stream_id) {
                std::collections::btree_map::Entry::Occupied(entry) => *entry.get(),
                std::collections::btree_map::Entry::Vacant(entry) => {
                    *entry.insert(metadata::header(recording.session, row.stream_id)?)
                }
            };
            if publisher.is_none_or(|id| metadata::label(row, header, "publisher") == Some(id)) {
                selected.push(row);
            }
        }
        selected.sort_unstable_by_key(|row| row.line);
        let mut rows = selected.into_iter();
        let first = rows.next().ok_or_else(|| {
            format!(
                "No canonical ROBOT_POSE rows with source={}",
                recording.source
            )
        })?;
        let stream_id = first.stream_id;
        let header = headers[&stream_id];
        let mut metadata = Metadata::read(first, header);
        let mut samples: Vec<Sample> = Vec::new();
        let (mut invalid_rows, mut duplicate_rows, mut untrusted_samples) = (0, 0, 0);
        let mut previous_segment = (first.value("lock_id"), first.value("segment"));
        let mut segment = 0;
        let mut registration_lines: Vec<_> = recording
            .session
            .rows
            .iter()
            .filter(|row| {
                source == "robot"
                    && row.stream_id == stream_id
                    && row.kind == "LOCALIZATION_REGISTER"
            })
            .map(|row| row.line)
            .collect();
        registration_lines.sort_unstable();
        let mut registration_lines = registration_lines.into_iter().peekable();
        for row in std::iter::once(first).chain(rows) {
            if row.stream_id != stream_id {
                return Err(format!(
                    "Pose selector {} spans multiple stream IDs",
                    recording.source
                )
                .into());
            }
            metadata.check(row, header)?;
            while registration_lines
                .next_if(|&line| line < row.line)
                .is_some()
            {
                segment += 1;
            }
            let row_segment = (row.value("lock_id"), row.value("segment"));
            if row_segment != previous_segment {
                segment += 1;
                previous_segment = row_segment;
            }
            let Some(sample) = sample(row, segment) else {
                invalid_rows += 1;
                continue;
            };
            if let Some(previous) = samples.last().filter(|p| p.time_us >= sample.time_us) {
                if previous.time_us == sample.time_us
                    && previous.pose == sample.pose
                    && previous.segment == sample.segment
                    && previous.trusted == sample.trusted
                {
                    duplicate_rows += 1;
                    continue;
                }
                return Err(format!(
                    "Conflicting or unordered pose timestamp at row {}",
                    row.line
                )
                .into());
            }
            untrusted_samples += usize::from(row.value("trusted") == Some(FieldValue::Bool(false)));
            samples.push(sample);
        }
        if samples.is_empty() {
            return Err("No timed, finite canonical pose samples".into());
        }
        if source == "robot" {
            if let Some(clock_id) = recording.session.shared_tracking_clock() {
                metadata.use_shared_clock(clock_id);
            }
        }
        Ok(Self {
            recording,
            source,
            samples,
            metadata,
            stream_id,
            invalid_rows,
            duplicate_rows,
            untrusted_samples,
        })
    }

    pub(super) fn session_origin_us(&self) -> i128 {
        let session = self.recording.session;
        let offset = if self.source == "robot" {
            session.tracking_offset_ms.unwrap_or_default()
        } else {
            0.0
        };
        ((session.origin - offset) * 1000.0).round() as i128
    }

    pub(super) fn shared_clock(
        &self,
        other: &Self,
    ) -> Result<([i128; 2], Value), crate::AnalysisError> {
        let origin = self.samples[0].time_us.min(other.samples[0].time_us);
        Ok((
            [origin; 2],
            self.metadata.shared_clock(&other.metadata, origin)?,
        ))
    }

    pub(super) fn check_field_frame(&self, other: &Self) -> Result<(), crate::AnalysisError> {
        self.metadata.check_field_frame(&other.metadata)
    }

    pub(super) fn report(
        &self,
        alignment_origin: i128,
        aligned_seconds: impl Fn(i128) -> f64,
    ) -> Value {
        let session = self.recording.session;
        let first_us = self.samples[0].time_us;
        let last_us = self.samples[self.samples.len() - 1].time_us;
        let provenance = session.rows.iter().filter(|row| {
            matches!(
                row.kind.as_str(),
                "SESSION" | "BUILD" | "STREAM_CONTEXT" | "FUSION_INPUT" | "STREAM_SOURCE"
            )
        });
        json!({
            "path": self.recording.path,
            "session_index": self.recording.session_index,
            "source": self.source,
            "selector": self.recording.source,
            "stream_id": self.stream_id,
            "source_category": session.stream_sources.get(&self.stream_id).and_then(|source| *source).map(ozton_log::Source::label),
            "identity": self.metadata.identity,
            "clock": self.metadata.clock,
            "session_origin_ms": session.origin,
            "first_packet_timestamp_us": first_us as u64,
            "last_packet_timestamp_us": last_us as u64,
            "first_aligned_s": aligned_seconds(first_us - alignment_origin),
            "last_aligned_s": aligned_seconds(last_us - alignment_origin),
            "invalid_pose_rows": self.invalid_rows,
            "duplicate_pose_rows": self.duplicate_rows,
            "reported_untrusted_samples": self.untrusted_samples,
            "invalid_or_truncated_recording_frames": session.skipped,
            "recording_integrity": session.recording_integrity,
            "usable_samples": self.samples.len(),
            "provenance": provenance.map(analysis::row).collect::<Vec<_>>()
        })
    }
}

fn selector_parts(value: &str) -> Result<(&str, Option<&str>, Option<u64>), crate::AnalysisError> {
    let mut parts = value.split(':');
    let source = parts.next().unwrap_or_default();
    let publisher = parts.next();
    let tag = parts.next();
    match (source, publisher, tag, parts.next()) {
        // Keep the original CLI selector usable with existing scripts.
        ("simulation", None, None, None) => Ok(("truth", None, None)),
        ("robot" | "camera" | "truth" | "fusion", None, None, None) => Ok((source, None, None)),
        ("camera", Some(id), tag, None) if !id.is_empty() => {
            let tag_id = tag
                .map(str::parse)
                .transpose()
                .map_err(|_| "Invalid camera tag ID")?;
            Ok((source, Some(id), tag_id))
        }
        _ => Err("source must be robot, truth, fusion, camera or camera:PUBLISHER[:TAG_ID]".into()),
    }
}

fn sample(row: &Row, segment: usize) -> Option<Sample> {
    let pose = row.robot_pose()?;
    if row.value("registered") == Some(FieldValue::Bool(false)) {
        return None;
    }
    Some(Sample {
        time_us: i128::from(row.timestamp_us?),
        segment,
        trusted: row.value("trusted") != Some(FieldValue::Bool(false)),
        pose: Pose {
            x: pose.x_m,
            y: pose.y_m,
            heading: wrap(pose.heading_rad),
        },
    })
}
