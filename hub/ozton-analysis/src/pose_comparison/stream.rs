use serde_json::{Value, json};

use super::{
    metadata::{self, Metadata},
    seconds, wrap,
};
use crate::{
    analysis,
    log::{Row, Session},
};

/// An independently selected canonical pose stream from a decoded recording.
pub struct Recording<'a> {
    pub path: &'a str,
    pub session_index: usize,
    pub session: &'a Session,
    /// robot, simulation, fusion, camera, or camera:PUBLISHER[:TAG_ID].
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
    invalid_rows: usize,
    duplicate_rows: usize,
    untrusted_samples: usize,
}

impl<'a> Stream<'a> {
    pub(super) fn read(recording: Recording<'a>) -> Result<Self, String> {
        let (source, publisher, tag_id) = selector(recording.source)?;
        let header = metadata::header(recording.session, source)?;
        let mut selected: Vec<_> = recording
            .session
            .rows
            .iter()
            .filter(|row| {
                row.kind == "ROBOT_POSE"
                    && row.text("source") == source
                    && publisher.is_none_or(|id| {
                        metadata::field(row, header, "publisher").and_then(Value::as_str)
                            == Some(id)
                    })
                    && tag_id.is_none_or(|id| {
                        row.typed_fields().get("tag_id").and_then(Value::as_u64) == Some(id)
                    })
            })
            .collect();
        selected.sort_unstable_by_key(|row| row.line);
        let mut rows = selected.into_iter();
        let first = rows.next().ok_or_else(|| {
            format!(
                "No canonical ROBOT_POSE rows with source={}",
                recording.source
            )
        })?;
        let metadata = Metadata::read(first, header);
        let mut samples: Vec<Sample> = Vec::new();
        let (mut invalid_rows, mut duplicate_rows, mut untrusted_samples) = (0, 0, 0);
        let mut previous_segment = (first.text("lock_id"), first.text("segment"));
        let mut segment = 0;
        let mut registration_lines: Vec<_> = recording
            .session
            .rows
            .iter()
            .filter(|row| source == "robot" && row.kind == "LOCALIZATION_REGISTER")
            .map(|row| row.line)
            .collect();
        registration_lines.sort_unstable();
        let mut registration_lines = registration_lines.into_iter().peekable();
        for row in std::iter::once(first).chain(rows) {
            metadata.check(row, header)?;
            while registration_lines
                .next_if(|&line| line < row.line)
                .is_some()
            {
                segment += 1;
            }
            let row_segment = (row.text("lock_id"), row.text("segment"));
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
                ));
            }
            untrusted_samples +=
                usize::from(row.typed_fields().get("trusted") == Some(&Value::Bool(false)));
            samples.push(sample);
        }
        if samples.is_empty() {
            return Err("No timed, finite canonical pose samples".into());
        }
        Ok(Self {
            recording,
            source,
            samples,
            metadata,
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

    pub(super) fn shared_clock(&self, other: &Self) -> Result<([i128; 2], Value), String> {
        let origin = self.samples[0].time_us.min(other.samples[0].time_us);
        Ok((
            [origin; 2],
            self.metadata.shared_clock(&other.metadata, origin)?,
        ))
    }

    pub(super) fn check_field_frame(&self, other: &Self) -> Result<(), String> {
        self.metadata.check_field_frame(&other.metadata)
    }

    pub(super) fn report(&self, alignment_origin: i128) -> Value {
        let session = self.recording.session;
        let first_us = self.samples[0].time_us;
        let last_us = self.samples[self.samples.len() - 1].time_us;
        let provenance = session.rows.iter().filter(|row| {
            matches!(
                row.kind.as_str(),
                "SESSION" | "BUILD" | "RECORDING_SOURCE" | "FUSION_INPUT"
            )
        });
        json!({
            "path": self.recording.path,
            "session_index": self.recording.session_index,
            "source": self.source,
            "selector": self.recording.source,
            "identity": self.metadata.identity,
            "clock": self.metadata.clock,
            "session_origin_ms": session.origin,
            "first_packet_timestamp_us": first_us as u64,
            "last_packet_timestamp_us": last_us as u64,
            "first_aligned_s": seconds(first_us - alignment_origin),
            "last_aligned_s": seconds(last_us - alignment_origin),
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

fn selector(value: &str) -> Result<(&str, Option<&str>, Option<u64>), &'static str> {
    let mut parts = value.split(':');
    let source = parts.next().unwrap_or_default();
    let publisher = parts.next();
    let tag = parts.next();
    match (source, publisher, tag, parts.next()) {
        ("robot" | "camera" | "simulation" | "fusion", None, None, None) => {
            Ok((source, None, None))
        }
        ("camera", Some(id), tag, None) if !id.is_empty() => {
            let tag_id = tag
                .map(str::parse)
                .transpose()
                .map_err(|_| "Invalid camera tag ID")?;
            Ok((source, Some(id), tag_id))
        }
        _ => Err("source must be robot, simulation, fusion, camera or camera:PUBLISHER[:TAG_ID]"),
    }
}

fn sample(row: &Row, segment: usize) -> Option<Sample> {
    let field = |key| {
        row.typed_fields()
            .get(key)?
            .as_f64()
            .filter(|v| v.is_finite())
    };
    if row.typed_fields().get("registered") == Some(&Value::Bool(false)) {
        return None;
    }
    Some(Sample {
        time_us: i128::from(row.timestamp_us?),
        segment,
        trusted: row.typed_fields().get("trusted") != Some(&Value::Bool(false)),
        pose: Pose {
            x: field("x_m")?,
            y: field("y_m")?,
            heading: wrap(field("heading_rad")?),
        },
    })
}
