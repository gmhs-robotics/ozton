use std::{
    collections::BTreeMap,
    io::{self, Read},
    path::Path,
};

use ozton_log::{self as wire, Packet};

mod clock;
mod row;
mod writer;
pub use row::{FieldValue, Row};
pub use writer::RecordingFile;

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, serde::Serialize)]
pub struct RecordingIntegrity {
    pub rejected_frame_candidates: usize,
    pub discarded_bytes: u64,
    pub trailing_bytes: usize,
}

impl RecordingIntegrity {
    pub fn is_damaged(self) -> bool {
        self.rejected_frame_candidates != 0 || self.discarded_bytes != 0 || self.trailing_bytes != 0
    }
}

#[derive(Default)]
pub struct Session {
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
    pub planned_paths: BTreeMap<u64, Vec<usize>>,
    /// Pre-indexed row indices matching `analysis::event`, avoiding per-frame full scans.
    pub event_indices: Vec<usize>,
    /// Pre-indexed stream names per V5 Smart Port (1..=21).
    pub port_streams: BTreeMap<u8, Vec<String>>,
}
impl Session {
    /// Build the same indexed view used for recordings from a bounded live window.
    pub fn from_rows(rows: Vec<Row>, skipped: usize) -> Self {
        let mut session = Self {
            rows,
            skipped,
            ..Self::default()
        };
        session.finish();
        session
    }

    fn finish(&mut self) {
        for row in self
            .rows
            .iter()
            .filter(|row| row.kind == wire::Source::KIND)
        {
            let source = (row.timestamp_us.is_none())
                .then(|| wire::Source::from_fields(row.fields()))
                .flatten();
            self.stream_sources
                .entry(row.stream_id)
                .and_modify(|previous| {
                    if *previous != source {
                        *previous = None;
                    }
                })
                .or_insert(source);
        }
        self.tracking_offset_ms = if self.simulated_tracking_clock().is_some() {
            Some(0.0)
        } else {
            clock::infer_tracking_offset(&self.rows)
        };
        if let Some(offset) = self.tracking_offset_ms.filter(|offset| *offset != 0.0) {
            for row in &mut self.rows {
                if matches!(
                    row.kind.as_str(),
                    "LOCALIZATION"
                        | "LOCALIZATION_POSE"
                        | "LOCALIZATION_RANGE"
                        | "VELOCITY_UNCERTAINTY"
                        | "TRACKING_INPUT"
                        | "TRACKING_WHEEL"
                ) || row.pose_role() == Some("robot")
                {
                    row.time = row.time.map(|v| v + offset);
                }
            }
        }
        self.origin = self
            .rows
            .iter()
            .filter_map(|r| r.time)
            .min_by(f64::total_cmp)
            .unwrap_or(0.0);
        // Keep untimed metadata accessible without assigning it a fabricated clock.
        self.rows.sort_by(|a, b| match (a.time, b.time) {
            (Some(a), Some(b)) => a.total_cmp(&b),
            (None, None) => std::cmp::Ordering::Equal,
            (None, _) => std::cmp::Ordering::Less,
            (_, None) => std::cmp::Ordering::Greater,
        });
        self.event_indices.clear();
        self.port_streams.clear();
        let mut seen_port_streams: std::collections::BTreeSet<(u8, String)> =
            std::collections::BTreeSet::new();
        for (i, row) in self.rows.iter_mut().enumerate() {
            if crate::analysis::event(row) {
                self.event_indices.push(i);
            }
            if let Some(raw_time) = row.time {
                let time = (raw_time - self.origin) / 1000.0;
                row.time = Some(time);
                self.duration = self.duration.max(time);
                if row.kind == "PATH_SAMPLE" {
                    if let Some(id) = row.unsigned("path_id") {
                        self.planned_paths.entry(id).or_default().push(i);
                    }
                }
                let id = row.identity();
                if let Some(port) = row.num("port").filter(|&p| (1.0..=21.0).contains(&p)) {
                    let port = port as u8;
                    if seen_port_streams.insert((port, id.clone())) {
                        self.port_streams.entry(port).or_default().push(id.clone());
                    }
                }
                self.streams.entry(id.clone()).or_default().push(i);
                for (key, value) in row.fields() {
                    if [
                        "t_ms",
                        "sample_ms",
                        "sample_us",
                        "seq",
                        "sequence",
                        "port",
                        "index",
                        "path_id",
                        "sample_index",
                    ]
                    .contains(&key)
                    {
                        continue;
                    }
                    if let Some(v) = value.as_number() {
                        self.series
                            .entry(format!("{id}.{key}"))
                            .or_default()
                            .push([time, v]);
                    }
                }
            }
        }
        // Pre-sort and deduplicate planned path samples once so per-frame reads are O(k).
        for indices in self.planned_paths.values_mut() {
            indices.sort_by_key(|&i| self.rows[i].unsigned("sample_index").unwrap_or(u64::MAX));
            indices.dedup_by_key(|i| self.rows[*i].unsigned("sample_index"));
        }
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

    pub(crate) fn simulated_tracking_clock(&self) -> Option<&str> {
        clock::simulated_tracking_clock(&self.rows)
    }

    /// The simulator controls the field state when both producers are present.
    pub fn competition_stream(&self) -> &'static str {
        const SIMULATION: &str = "COMPETITION_STATUS [source=simulation]";
        if self.streams.contains_key(SIMULATION) {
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

pub fn read(path: &Path) -> io::Result<Vec<Session>> {
    parse(io::BufReader::new(std::fs::File::open(path)?))
}

pub fn parse(reader: impl Read) -> io::Result<Vec<Session>> {
    let mut session = Session::default();
    let integrity = scan(reader, |packet| {
        let ordinal = session.rows.len() + 1;
        session.rows.push(Row::from_packet(&packet, ordinal));
        Ok(())
    })?;
    session.skipped = integrity
        .rejected_frame_candidates
        .saturating_add(usize::from(integrity.trailing_bytes != 0));
    session.recording_integrity = Some(integrity);
    session.finish();
    Ok(vec![session])
}

fn scan(
    mut reader: impl Read,
    mut record: impl FnMut(Packet) -> io::Result<()>,
) -> io::Result<RecordingIntegrity> {
    let mut header = [0; wire::FILE_HEADER.len()];
    reader.read_exact(&mut header)?;
    if &header != wire::FILE_HEADER {
        return Err(io::Error::new(
            io::ErrorKind::InvalidData,
            format!("Expected an Ozton schema {} recording", wire::SCHEMA),
        ));
    }
    let mut decoder = wire::Decoder::default();
    let mut bytes = [0; 8192];
    loop {
        let count = match reader.read(&mut bytes) {
            Err(error) if error.kind() == io::ErrorKind::Interrupted => continue,
            result => result?,
        };
        if count == 0 {
            break;
        }
        decoder.push(&bytes[..count]);
        for packet in decoder.by_ref() {
            record(packet)?;
        }
    }
    decoder.end_input();
    for packet in decoder.by_ref() {
        record(packet)?;
    }
    Ok(RecordingIntegrity {
        rejected_frame_candidates: decoder.corrupt(),
        discarded_bytes: decoder.discarded_bytes(),
        trailing_bytes: decoder.trailing_bytes(),
    })
}

pub fn export(path: &Path, format: &str, mut out: impl io::Write) -> Result<(), String> {
    match format {
        "jsonl" => {
            let file = std::fs::File::open(path).map_err(|error| error.to_string())?;
            scan(io::BufReader::new(file), |packet| {
                serde_json::to_writer(&mut out, &json_record(&packet))?;
                writeln!(out)
            })
            .map_err(|error| error.to_string())?;
        }
        "text" => {
            let sessions = read(path).map_err(|error| error.to_string())?;
            for (index, session) in sessions.iter().enumerate() {
                let mut rows: Vec<_> = session.rows.iter().collect();
                rows.sort_by_key(|row| row.line);
                for row in rows {
                    let time = row
                        .time
                        .map(|time| format!("{time:.3}s"))
                        .unwrap_or_default();
                    let fields = if row.kind == "EVENT" {
                        crate::analysis::event_title(row)
                    } else {
                        let fields: BTreeMap<_, _> = row
                            .fields()
                            .map(|(key, value)| (key, value.to_string()))
                            .collect();
                        format!("{fields:?}")
                    };
                    writeln!(
                        out,
                        "session {}  {time:>9}  {:<20}  {fields}",
                        index + 1,
                        row.kind
                    )
                    .map_err(|error| error.to_string())?;
                }
            }
        }
        _ => return Err("Export format must be jsonl or text".into()),
    }
    Ok(())
}

pub(crate) fn json_value(value: wire::Value<'_>) -> serde_json::Value {
    use serde_json::json;
    match value {
        wire::Value::Text(v) => json!(v),
        wire::Value::Bytes(v) => json!(v),
        wire::Value::Bool(v) => json!(v),
        wire::Value::Number(v) => json!(v),
        wire::Value::Unsigned(v) => json!(v),
        wire::Value::Signed(v) => json!(v),
    }
}

fn json_record(packet: &Packet) -> serde_json::Value {
    use serde_json::json;
    let mut fields = serde_json::Map::new();
    for (key, value) in packet.fields() {
        let json = json_value(value);
        fields.insert(key.into(), json);
    }
    fields.insert("session".into(), json!(1));
    fields.insert("stream_id".into(), json!(packet.stream_id()));
    fields.insert("kind".into(), json!(packet.kind()));
    if let Some(us) = packet.micros() {
        fields.insert("t_ms".into(), json!(us as f64 / 1000.0));
    }
    fields.into()
}

#[cfg(test)]
mod tests {
    use std::time::Duration;

    use super::*;

    #[test]
    fn stream_range_includes_both_bounds_and_keeps_repeated_times() {
        let mut recording = wire::FILE_HEADER.to_vec();
        let mut frame = Vec::new();
        for (kind, time_ms) in [
            ("POSE", 30),
            ("POSE", 20),
            ("OTHER", 20),
            ("POSE", 20),
            ("POSE", 10),
        ] {
            wire::encode(
                &mut frame,
                kind,
                Some(Duration::from_millis(time_ms)),
                std::iter::empty::<(&str, wire::Value<'_>)>(),
            )
            .unwrap();
            recording.extend_from_slice(&frame);
        }
        let sessions = parse(recording.as_slice()).unwrap();
        let session = &sessions[0];
        let lines: Vec<_> = session
            .rows_between("POSE", 0.01, 0.02)
            .map(|row| row.line)
            .collect();
        assert_eq!(lines, [2, 4, 1]);
        assert_eq!(session.rows_between("POSE", 0.02, 0.01).count(), 0);
        assert_eq!(session.rows_between("MISSING", 0.0, 0.02).count(), 0);
    }

    #[test]
    fn reads_binary_frames_and_preserves_typed_json() {
        let mut recording = wire::FILE_HEADER.to_vec();
        let mut frame = Vec::new();
        wire::encode(
            &mut frame,
            "POSE",
            Some(Duration::from_micros(12345)),
            [
                ("serial", wire::Value::Text("0012")),
                ("trusted", wire::Value::Bool(true)),
            ],
        )
        .unwrap();
        recording.extend(&frame);
        let mut records = Vec::new();
        scan(recording.as_slice(), |packet| {
            records.push(json_record(&packet));
            Ok(())
        })
        .unwrap();
        assert_eq!(records[0]["serial"], "0012");
        assert_eq!(records[0]["trusted"], true);
        assert_eq!(records[0]["t_ms"], 12.345);
        let sessions = parse(recording.as_slice()).unwrap();
        assert_eq!(sessions[0].rows[0].text("serial"), "0012");
        assert_eq!(sessions[0].origin, 12.345);
        assert_eq!(
            sessions[0].recording_integrity,
            Some(RecordingIntegrity::default())
        );
        assert!(parse([wire::SCHEMA.wrapping_add(1)].as_slice()).is_err());
        assert_eq!(sessions[0].rows[0].num("trusted"), Some(1.0));
        assert_eq!(sessions[0].rows[0].num("serial"), None);
    }

    #[test]
    fn inspection_reports_damaged_sync_and_truncated_tail() {
        let mut recording = wire::FILE_HEADER.to_vec();
        let mut frame = Vec::new();
        wire::encode(
            &mut frame,
            "POSE",
            Some(Duration::from_millis(20)),
            [("x", wire::Value::Number(1.0))],
        )
        .unwrap();
        let mut damaged = frame.clone();
        damaged[0] ^= 0x20;
        let tail = &frame[..frame.len() - 1];
        recording.extend_from_slice(&frame);
        recording.extend_from_slice(&damaged);
        recording.extend_from_slice(&frame);
        recording.extend_from_slice(tail);

        let sessions = parse(recording.as_slice()).unwrap();
        assert_eq!(sessions[0].rows.len(), 2);
        assert!(sessions[0].recording_integrity.unwrap().is_damaged());
        let summary = crate::analysis::summary(&sessions[0]);
        assert_eq!(
            summary["recording_integrity"],
            serde_json::json!({
                "rejected_frame_candidates": 0,
                "discarded_bytes": damaged.len(),
                "trailing_bytes": tail.len(),
            })
        );
    }
}

#[cfg(test)]
#[test]
fn indexes_reference_by_path_and_sample_index() {
    let mut recording = wire::FILE_HEADER.to_vec();
    let mut frame = Vec::new();
    for (i, path_id, sample_index) in [(0, 3, 1), (1, 4, 0), (2, 3, 0)] {
        wire::encode(
            &mut frame,
            "PATH_SAMPLE",
            Some(std::time::Duration::from_millis(i)),
            [
                ("path_id", wire::Value::Unsigned(path_id)),
                ("sample_index", wire::Value::Unsigned(sample_index)),
                ("x_m", wire::Value::Number(sample_index as f64)),
            ],
        )
        .unwrap();
        recording.extend_from_slice(&frame);
    }
    let sessions = parse(recording.as_slice()).unwrap();
    let samples = sessions[0].path_samples(3);
    assert_eq!(samples.len(), 2);
    assert_eq!(samples[0].num("sample_index"), Some(0.0));
    assert_eq!(samples[1].num("sample_index"), Some(1.0));
}
