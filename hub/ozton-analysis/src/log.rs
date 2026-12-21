use std::{
    collections::BTreeMap,
    io::{self, Read},
    path::Path,
};

use ozton_diagnostics::wire::{self, Packet};

#[derive(Debug, Clone)]
pub struct Row {
    pub kind: String,
    pub fields: BTreeMap<String, String>,
    pub line: usize,
    pub timestamp_us: Option<u64>,
    typed: BTreeMap<String, serde_json::Value>,
    pub time: Option<f64>,
}
impl Row {
    pub fn text(&self, key: &str) -> &str {
        self.fields.get(key).map(String::as_str).unwrap_or("")
    }
    pub fn num(&self, key: &str) -> Option<f64> {
        self.typed.get(key).and_then(numeric)
    }
    pub fn typed_fields(&self) -> &BTreeMap<String, serde_json::Value> {
        &self.typed
    }
    pub fn identity(&self) -> String {
        let ids = ["source", "port", "index", "name", "axis", "stage"];
        let tags: Vec<_> = ids
            .iter()
            .filter_map(|k| {
                let v = self.text(k);
                (!v.is_empty()).then(|| format!("{k}={v}"))
            })
            .collect();
        if tags.is_empty() {
            self.kind.clone()
        } else {
            format!("{} [{}]", self.kind, tags.join(" "))
        }
    }
}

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
    pub skipped: usize,
    /// Present for recordings read from disk.
    pub recording_integrity: Option<RecordingIntegrity>,
    pub origin: f64,
    /// Tracking sample clock to logger clock, inferred only from paired observations.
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
        // Tracking snapshots can use separate clock origins from
        // log events. TRACKING_UPDATE reports both clocks on the same row.
        let mut offsets: Vec<f64> = self
            .rows
            .iter()
            .filter(|r| r.kind == "TRACKING_UPDATE")
            .filter_map(|r| Some(r.time? - r.num("snapshot_ms")?))
            .filter(|v| v.is_finite())
            .collect();
        offsets.sort_by(f64::total_cmp);
        if offsets.len() >= 2 {
            let median = offsets[offsets.len() / 2];
            // Only align a consistent offset; never silently invent timing.
            if offsets
                .iter()
                .filter(|&&v| (v - median).abs() <= 5.0)
                .count()
                * 4
                >= offsets.len() * 3
            {
                self.tracking_offset_ms = Some(median);
            }
        }
        if let Some(offset) = self.tracking_offset_ms {
            for row in &mut self.rows {
                if matches!(
                    row.kind.as_str(),
                    "LOCALIZATION"
                        | "LOCALIZATION_POSE"
                        | "LOCALIZATION_RANGE"
                        | "VELOCITY_UNCERTAINTY"
                        | "TRACKING_INPUT"
                        | "TRACKING_WHEEL"
                ) || (row.kind == "ROBOT_POSE" && row.text("source") == "robot")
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
                    if let Some(id) = row
                        .typed_fields()
                        .get("path_id")
                        .and_then(serde_json::Value::as_u64)
                    {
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
                for (key, value) in &row.typed {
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
                    .contains(&key.as_str())
                    {
                        continue;
                    }
                    if let Some(v) = numeric(value) {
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
            indices.sort_by_key(|&i| {
                self.rows[i]
                    .typed_fields()
                    .get("sample_index")
                    .and_then(serde_json::Value::as_u64)
                    .unwrap_or(u64::MAX)
            });
            indices.dedup_by_key(|i| {
                self.rows[*i]
                    .typed_fields()
                    .get("sample_index")
                    .and_then(serde_json::Value::as_u64)
            });
        }
    }
    pub fn active_path_id(&self, time: f64) -> Option<u64> {
        self.latest("PATH_PLAN", time)?
            .typed_fields()
            .get("path_id")?
            .as_u64()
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

impl Row {
    pub fn from_packet(packet: &Packet, ordinal: usize) -> Self {
        let timestamp_us = packet.micros();
        let time = timestamp_us.map(|t| t as f64 / 1000.0);
        let mut typed = BTreeMap::new();
        let mut fields = BTreeMap::new();
        for (key, value) in packet.fields() {
            typed.insert(key.to_owned(), json_value(value));
            fields.insert(key.to_owned(), value.to_string());
        }
        if let Some(ms) = time {
            fields.insert("t_ms".into(), ms.to_string());
            typed.insert("t_ms".into(), serde_json::json!(ms));
        }
        Self {
            kind: packet.kind().into(),
            fields,
            line: ordinal,
            time,
            timestamp_us,
            typed,
        }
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
                        format!("{:?}", row.fields)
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

fn numeric(value: &serde_json::Value) -> Option<f64> {
    value
        .as_f64()
        .or_else(|| value.as_bool().map(|v| if v { 1.0 } else { 0.0 }))
        .filter(|v| v.is_finite())
}

fn json_value(value: wire::Value<'_>) -> serde_json::Value {
    use serde_json::json;
    match value {
        wire::Value::Text(v) => json!(v),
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
