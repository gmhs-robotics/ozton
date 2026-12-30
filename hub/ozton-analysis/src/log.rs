use std::collections::BTreeMap;

use ozton_log as wire;

mod blocks;
mod builder;
mod clock;
mod convert;
mod export;
mod follower;
pub use follower::Follower;
mod incremental;
mod index;
mod mixed;
mod reader;
mod row;
mod unindex;
mod writer;

pub(crate) use blocks::has_recording_header;
pub use blocks::RecordingReader;
pub use builder::SessionBuilder;
pub use convert::convert;
pub use export::export;
pub(crate) use export::json_value;
pub use reader::{parse, read, read_streaming, RecordingIntegrity, StreamProgress};
pub use row::{FieldValue, PacketKey, Row};
pub use writer::RecordingFile;

#[derive(Default, Clone)]
pub struct Session {
    /// Present only for a producer epoch restored from a mixed recording.
    pub input: Option<crate::recording::InputInfo>,
    pub rows: Vec<Row>,
    /// Declared provenance per recording-local stream. Conflicting declarations resolve to unknown.
    pub stream_sources: BTreeMap<wire::StreamId, Option<wire::Source>>,
    pub skipped: usize,
    /// Present for recordings read from disk.
    pub recording_integrity: Option<RecordingIntegrity>,
    pub origin: f64,
    /// Tracking sample clock to logger clock.
    pub tracking_offset_ms: Option<f64>,
    pub duration: f64,
    pub series: BTreeMap<String, Vec<[f64; 2]>>,
    pub streams: BTreeMap<String, Vec<usize>>,
    /// Ordered like each ROBOT_POSE stream, including gaps for invalid packets.
    pub pose_tracks: BTreeMap<String, Vec<PoseSample>>,
    pub planned_paths: BTreeMap<u64, Vec<usize>>,
    /// Pre-indexed row indices matching `analysis::event`, avoiding per-frame full scans.
    pub event_indices: Vec<usize>,
    /// Pre-indexed stream names per V5 Smart Port (1..=21).
    pub port_streams: BTreeMap<u8, Vec<String>>,
}

/// Ground-plane coordinates for replay. Timestamps and packet order are both
/// needed to respect registration boundaries, even at identical timestamps.
#[derive(Clone, Copy)]
pub struct PoseSample {
    pub time: f64,
    pub line: usize,
    pub position: Option<[f32; 2]>,
}

impl Session {
    pub fn pose_samples(&self, stream: &str, start: f64, end: f64) -> Option<&[PoseSample]> {
        let samples = self.pose_tracks.get(stream)?;
        let first = samples.partition_point(|p| p.time < start);
        let window = &samples[first..];
        Some(&window[..window.partition_point(|p| p.time <= end)])
    }

    pub fn active_path_id(&self, time: f64) -> Option<u64> {
        self.latest("PATH_PLAN", time)?.unsigned("path_id")
    }

    /// Reference preview samples, already sorted and deduplicated by firmware sample index.
    pub fn path_samples(&self, id: u64) -> Vec<&Row> {
        self.planned_paths
            .get(&id)
            .into_iter()
            .flatten()
            .filter_map(|&i| self.rows.get(i))
            .collect()
    }

    pub fn sample_time(&self, ms: f64) -> f64 {
        (ms + self.tracking_offset_ms.unwrap_or(0.0) - self.origin) / 1000.0
    }

    pub(crate) fn shared_tracking_clock(&self) -> Option<&str> {
        clock::shared_tracking_clock(self.rows.iter())
    }

    /// Prefer the field controller when firmware also reports its mode.
    pub fn competition_stream(&self) -> &'static str {
        const SIMULATION: &str = "COMPETITION_STATUS [source=simulation]";
        const FIELD: &str = "COMPETITION_STATUS [source=field]";
        if self.streams.contains_key(FIELD) {
            FIELD
        } else if self.streams.contains_key(SIMULATION) {
            SIMULATION
        } else {
            "COMPETITION_STATUS [source=robot]"
        }
    }

    pub fn latest(&self, stream: &str, time: f64) -> Option<&Row> {
        let indices = self.streams.get(stream)?;
        let (before, _) = self.split_at_time(indices, time);
        before.last().map(|&i| &self.rows[i])
    }

    /// Visits the timed rows in an inclusive elapsed-time range, in replay order.
    pub fn rows_between(&self, stream: &str, start: f64, end: f64) -> impl Iterator<Item = &Row> {
        let indices = self
            .streams
            .get(stream)
            .map(Vec::as_slice)
            .unwrap_or_default();
        let first = indices.partition_point(|&i| self.rows[i].time.is_some_and(|t| t < start));
        let (window, _) = self.split_at_time(&indices[first..], end);
        window.iter().map(|&i| &self.rows[i])
    }

    /// The rows at the neighboring timestamps. Keep the last row at each
    /// timestamp so interpolation and exact seeks agree on repeated times.
    pub(crate) fn surrounding(&self, indices: &[usize], time: f64) -> (Option<&Row>, Option<&Row>) {
        let (before, after) = self.split_at_time(indices, time);
        let next = after.first().and_then(|&i| {
            let (at_next_time, _) = self.split_at_time(after, self.rows[i].time?);
            at_next_time.last()
        });
        (
            before.last().map(|&i| &self.rows[i]),
            next.map(|&i| &self.rows[i]),
        )
    }

    fn split_at_time<'a>(&self, indices: &'a [usize], time: f64) -> (&'a [usize], &'a [usize]) {
        let next = indices.partition_point(|&i| self.rows[i].time.is_some_and(|t| t <= time));
        indices.split_at(next)
    }
}

#[cfg(test)]
mod tests;
