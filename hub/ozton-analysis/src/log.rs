use std::collections::BTreeMap;

use ozton_log as wire;

mod blocks;
mod builder {
    //! The same native frame consumer serves live producers and (decompressed) files.
    use std::io;

    use ozton_log::{Decoder, Packet, MAX_FRAME_LEN};

    use super::{incremental::IncrementalSession, RecordingIntegrity, Session};

    #[derive(Default)]
    pub struct SessionBuilder {
        decoder: Decoder,
        input: IncrementalSession,
        mixed: Option<super::mixed::Mixed>,
    }

    impl SessionBuilder {
        /// Supply native frames without a file header. A frame may span any number of calls.
        pub fn push_bytes(&mut self, bytes: &[u8]) -> io::Result<()> {
            for chunk in bytes.chunks(MAX_FRAME_LEN) {
                self.decoder.push(chunk);
                self.drain()?;
            }
            Ok(())
        }

        /// Supply a packet that a transport has already validated.
        pub fn push_packet(&mut self, packet: &Packet) -> io::Result<()> {
            if let Some(mixed) = &mut self.mixed {
                return mixed.push(packet);
            }
            if self.input.row_count() == 0
                && packet.stream_id() == 0
                && packet.kind() == ozton_log::mixed::SESSION
            {
                self.mixed = Some(super::mixed::Mixed::start(packet)?);
            } else {
                self.input.push_packet(packet);
            }
            Ok(())
        }

        fn drain(&mut self) -> io::Result<()> {
            while let Some(packet) = self.decoder.next() {
                self.push_packet(&packet)?;
            }
            Ok(())
        }

        pub fn row_count(&self) -> usize {
            self.mixed
                .as_ref()
                .map_or_else(|| self.input.row_count(), |mixed| mixed.rows)
        }

        fn integrity(&self) -> RecordingIntegrity {
            RecordingIntegrity {
                rejected_frame_candidates: self.decoder.corrupt(),
                discarded_bytes: self.decoder.discarded_bytes(),
                trailing_bytes: 0,
            }
        }

        /// Publish a prefix. Buffered bytes are only classified as trailing damage at EOF.
        pub fn snapshot(&mut self) -> Vec<Session> {
            self.snapshot_with_discarded(0)
        }

        pub(super) fn snapshot_with_discarded(&mut self, discarded: u64) -> Vec<Session> {
            let mut integrity = self.integrity();
            integrity.discarded_bytes += discarded;
            match &mut self.mixed {
                Some(mixed) => mixed.snapshot(integrity),
                None => vec![self.input.snapshot(integrity)],
            }
        }

        pub fn finish(self) -> io::Result<Vec<Session>> {
            self.finish_file(0, 0)
        }

        pub(super) fn finish_file(
            mut self,
            discarded: u64,
            trailing: usize,
        ) -> io::Result<Vec<Session>> {
            self.decoder.end_input();
            self.drain()?;
            let mut integrity = self.integrity();
            integrity.discarded_bytes += discarded;
            integrity.trailing_bytes = self.decoder.trailing_bytes() + trailing;
            match self.mixed {
                Some(mixed) => mixed.finish(integrity),
                None => Ok(vec![self.input.finish(integrity)]),
            }
        }
    }
}
mod clock {
    use ozton_log::{ELAPSED_CLOCK, TRACKING_CLOCK};

    use super::Row;

    // Rows have already been demultiplexed and use the producer's local IDs.
    // A legacy firmware declaration on zero only applies within this input.
    pub(super) fn shared_tracking_clock<'a>(
        rows: impl Iterator<Item = &'a Row>,
    ) -> Option<&'a str> {
        let mut tracking_declared = false;
        let mut clock_id = None;
        for row in rows.filter(|row| row.kind == "STREAM_CONTEXT") {
            match row.text("clock") {
                TRACKING_CLOCK if row.stream_id == 0 => {
                    tracking_declared = row.value("clock_id").is_none();
                }
                ELAPSED_CLOCK => {
                    let id = row.text("clock_id");
                    if row.text("firmware_clock") != TRACKING_CLOCK
                        || id.is_empty()
                        || clock_id.is_some_and(|first| first != id)
                    {
                        return None;
                    }
                    clock_id = Some(id);
                }
                _ => {}
            }
        }
        clock_id.filter(|_| tracking_declared)
    }

    pub(super) fn infer_tracking_offset<'a>(
        rows: impl Iterator<Item = &'a Row> + Clone,
    ) -> Option<f64> {
        if shared_tracking_clock(rows.clone()).is_some() {
            return Some(0.0);
        }
        // Physical tracking snapshots can have a different clock origin from log
        // events. TRACKING_UPDATE reports both clocks on the same row.
        let mut offsets: Vec<_> = rows
            .filter(|row| row.kind == "TRACKING_UPDATE")
            .filter_map(|row| Some(row.timestamp_us? as f64 / 1000.0 - row.num("snapshot_ms")?))
            .filter(|v| v.is_finite())
            .collect();
        if offsets.len() < 2 {
            return None;
        }
        let middle = offsets.len() / 2;
        let (_, median, _) = offsets.select_nth_unstable_by(middle, f64::total_cmp);
        let median = *median;
        (offsets
            .iter()
            .filter(|&&v| (v - median).abs() <= 5.0)
            .count()
            * 4
            >= offsets.len() * 3)
            .then_some(median)
    }
}
mod convert {
    //! Repackage an existing recording without re-encoding its packets.
    use std::{
        fs::File,
        io::{self, BufReader},
        path::Path,
    };

    use super::{reader::scan, RecordingFile};

    pub fn convert(input: &Path, destination: &Path, compact: bool) -> io::Result<u64> {
        let source = BufReader::new(File::open(input)?);
        let parent = destination
            .parent()
            .filter(|p| !p.as_os_str().is_empty())
            .unwrap_or(Path::new("."));
        let staging = tempfile::tempdir_in(parent)?;
        let path = staging.path().join("recording");
        let mut writer = if compact {
            RecordingFile::compact(&path, &[])?
        } else {
            RecordingFile::create(&path, &[])?
        };
        let integrity = scan(source, |packet| writer.append(packet.bytes()))?;
        if integrity.is_damaged() {
            return Err(io::Error::new(
                io::ErrorKind::InvalidData,
                "Input has incomplete or corrupt data. No copy was saved.",
            ));
        }
        writer.sync()?;
        let len = writer.committed_bytes();
        drop(writer);
        tempfile::TempPath::try_from_path(path)?
            .persist_noclobber(destination)
            .map_err(|e| e.error)?;
        Ok(len)
    }
}
mod export {
    use std::{collections::BTreeMap, io, path::Path};

    use ozton_log::{self as wire, Packet};

    use super::reader::{read, scan};

    pub fn export(
        path: &Path,
        format: &str,
        mut out: impl io::Write,
    ) -> Result<(), crate::AnalysisError> {
        match format {
            "jsonl" => {
                let file = std::fs::File::open(path)?;
                scan(io::BufReader::new(file), |packet| {
                    serde_json::to_writer(&mut out, &json_record(&packet))?;
                    writeln!(out)
                })?;
            }
            "text" => {
                let sessions = read(path)?;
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
                        )?;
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

    pub(super) fn json_record(packet: &Packet) -> serde_json::Value {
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
}
mod follower {
    //! Consume only published native bytes. A slow viewer can skip checkpoints,
    //! while both the inspector and recorder still see every committed packet.
    use std::{
        fs::File,
        io::{self, Read},
    };

    use ozton_log::{Decoder, Packet, FILE_HEADER};

    use super::RecordingReader;

    pub struct Follower {
        reader: RecordingReader<File>,
        decoded: u64,
        decoder: Decoder,
    }

    impl Follower {
        pub fn open(input: File) -> io::Result<Self> {
            Ok(Self {
                reader: RecordingReader::new(input)?,
                decoded: FILE_HEADER.len() as u64,
                decoder: Decoder::default(),
            })
        }

        /// The offset includes the native header, before compression. None drains a closed file.
        pub fn through<E: From<io::Error>>(
            &mut self,
            end: Option<u64>,
            mut consume: impl FnMut(&Packet) -> Result<(), E>,
        ) -> Result<(), E> {
            let mut buf = [0; 16 * 1024];
            loop {
                let remaining = match end {
                    Some(end) => end.checked_sub(self.decoded).ok_or_else(|| {
                        io::Error::new(
                            io::ErrorKind::InvalidData,
                            "OZLOG checkpoint moved backwards",
                        )
                    })?,
                    None => u64::MAX,
                };
                if remaining == 0 {
                    break;
                }
                let len = remaining.min(buf.len() as u64) as usize;
                let n = self.reader.read(&mut buf[..len])?;
                if n == 0 {
                    if end.is_some() {
                        return Err(io::Error::new(
                            io::ErrorKind::UnexpectedEof,
                            "OZLOG checkpoint missing",
                        )
                        .into());
                    }
                    break;
                }
                self.decoded += n as u64;
                self.decoder.push(&buf[..n]);
                for packet in self.decoder.by_ref() {
                    consume(&packet)?;
                }
            }
            if self.decoder.discarded_bytes() != 0
                || self.decoder.trailing()
                || self.reader.discarded != 0
                || self.reader.trailing != 0
            {
                return Err(
                    io::Error::new(io::ErrorKind::InvalidData, "Invalid OZLOG checkpoint").into(),
                );
            }
            Ok(())
        }
    }
}
pub use follower::Follower;
mod incremental;
mod index;
mod mixed;
mod reader;
mod row;
mod unindex {
    use std::collections::{BTreeMap, BTreeSet};

    use super::{index::SKIPPED_SERIES_FIELDS, Row, Session};

    pub(super) fn unindex_row(
        session: &mut Session,
        raw_planned_paths: &mut BTreeMap<u64, Vec<usize>>,
        row: &Row,
        id: &mut String,
        touched_paths: &mut BTreeSet<u64>,
    ) {
        if crate::analysis::event(row) {
            session.event_indices.pop();
        }
        if row.time.is_some() {
            if row.kind == "PATH_SAMPLE" {
                if let Some(path_id) = row.unsigned("path_id") {
                    if let Some(indices) = raw_planned_paths.get_mut(&path_id) {
                        indices.pop();
                        if indices.is_empty() {
                            raw_planned_paths.remove(&path_id);
                            session.planned_paths.remove(&path_id);
                        } else {
                            touched_paths.insert(path_id);
                        }
                    }
                }
            }
            row.write_identity(id);
            if row.kind == "ROBOT_POSE" {
                if let Some(samples) = session.pose_tracks.get_mut(id.as_str()) {
                    samples.pop();
                    if samples.is_empty() {
                        session.pose_tracks.remove(id.as_str());
                    }
                }
            }
            let port = row
                .num("port")
                .filter(|&p| (1.0..=21.0).contains(&p))
                .map(|p| p as u8);
            if let Some(indices) = session.streams.get_mut(id.as_str()) {
                indices.pop();
                if indices.is_empty() {
                    session.streams.remove(id.as_str());
                    if let Some(port) = port {
                        if let Some(names) = session.port_streams.get_mut(&port) {
                            if let Some(pos) = names.iter().rposition(|name| name == id) {
                                names.remove(pos);
                            }
                            if names.is_empty() {
                                session.port_streams.remove(&port);
                            }
                        }
                    }
                }
            }
            id.push('.');
            let prefix = id.len();
            for (key, value) in row.fields() {
                if SKIPPED_SERIES_FIELDS.contains(&key) {
                    continue;
                }
                if value.as_number().is_some() {
                    id.truncate(prefix);
                    id.push_str(key);
                    if let Some(points) = session.series.get_mut(id.as_str()) {
                        points.pop();
                        if points.is_empty() {
                            session.series.remove(id.as_str());
                        }
                    }
                }
            }
        }
    }
}
mod writer;

pub use blocks::RecordingReader;
pub use builder::SessionBuilder;
pub use convert::convert;
pub use export::export;
pub(crate) use export::json_value;
pub use reader::{
    parse, read, read_streaming, recorded_routes, RecordingIntegrity, StreamProgress,
};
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

    fn split_at_time<'a>(&self, indices: &'a [usize], time: f64) -> (&'a [usize], &'a [usize]) {
        let next = indices.partition_point(|&i| self.rows[i].time.is_some_and(|t| t <= time));
        indices.split_at(next)
    }
}

#[cfg(test)]
mod tests {
    use std::{
        sync::atomic::{AtomicBool, Ordering},
        time::Duration,
    };

    use ozton_log::{self as wire, Value};

    use super::*;

    fn frames() -> Vec<u8> {
        let mut bytes = Vec::new();
        for (kind, time, field) in [
            ("LOCALIZATION", 5, ("x_m", 2.5)),
            ("TRACKING_UPDATE", 104, ("snapshot_ms", 4.0)),
            ("TRACKING_UPDATE", 106, ("snapshot_ms", 6.0)),
            ("TRACKING_UPDATE", 103, ("snapshot_ms", 2.75)),
            ("TRACKING_UPDATE", 107, ("snapshot_ms", 6.75)),
            ("FUTURE_EVENT", 101, ("value", -1.0)),
        ] {
            let mut frame = Vec::new();
            wire::encode(
                &mut frame,
                kind,
                Some(Duration::from_millis(time)),
                [(field.0, Value::Number(field.1))],
            )
            .unwrap();
            if kind == "FUTURE_EVENT" {
                let mut damaged = frame.clone();
                damaged[9] ^= 1;
                bytes.extend_from_slice(&damaged);
            }
            bytes.extend(frame);
        }
        let mut header = Vec::new();
        wire::Source::PhysicalHardware
            .encode(&mut header, 0)
            .unwrap();
        bytes.extend(&header);
        bytes.extend(&header[..5]);
        bytes
    }

    fn equivalent(a: &Session, b: &Session) {
        let ordering = |s: &Session| {
            s.rows
                .iter()
                .map(|r| (r.line, r.timestamp_us, r.time))
                .collect::<Vec<_>>()
        };
        assert_eq!(ordering(a), ordering(b));
        assert_eq!(a.stream_sources, b.stream_sources);
        assert_eq!(a.streams, b.streams);
        assert_eq!(a.series, b.series);
        assert_eq!(a.planned_paths, b.planned_paths);
        assert_eq!(a.event_indices, b.event_indices);
        assert_eq!(a.tracking_offset_ms, b.tracking_offset_ms);
        assert_eq!(a.origin, b.origin);
        assert_eq!(a.duration, b.duration);
        assert_eq!(a.skipped, b.skipped);
        assert_eq!(a.recording_integrity, b.recording_integrity);
    }

    #[test]
    fn all_splits_preserve_late_anchors_and_only_report_truncation_at_eof() {
        let bytes = frames();
        let file = [wire::FILE_HEADER.as_slice(), &bytes].concat();
        let expected = &parse(&file[..]).unwrap()[0];
        assert_eq!(expected.tracking_offset_ms, Some(100.25));
        assert_eq!(expected.skipped, 2);
        assert_eq!(expected.recording_integrity.unwrap().trailing_bytes, 5);
        assert_eq!(expected.rows[1].kind, "FUTURE_EVENT");
        for split in 0..=bytes.len() {
            let mut builder = SessionBuilder::default();
            builder.push_bytes(&bytes[..split]).unwrap();
            let partial = builder.snapshot();
            assert_eq!(partial[0].recording_integrity.unwrap().trailing_bytes, 0);
            builder.push_bytes(&bytes[split..]).unwrap();
            equivalent(expected, &builder.finish().unwrap()[0]);
        }
        let rebuilt = Session::from_rows(expected.rows.clone(), 0);
        assert_eq!(rebuilt.series, expected.series);
    }

    #[test]
    fn streaming_and_file_import_agree_and_progress_can_cancel() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("large.log");
        let mut file = RecordingFile::compact(&path, &[]).unwrap();
        let bytes = frames();
        for _ in 0..400 {
            file.append(&bytes[..bytes.len() - 5]).unwrap();
        }
        file.sync().unwrap();
        let expected = read(&path).unwrap();
        let cancel = AtomicBool::new(false);
        let mut complete = false;
        read_streaming(&path, &cancel, |sessions, progress| {
            if progress.complete {
                equivalent(&expected[0], &sessions[0]);
                complete = true;
            }
        })
        .unwrap();
        assert!(complete);
        let mut emitted = 0;
        read_streaming(&path, &cancel, |_, progress| {
            emitted += 1;
            assert!(!progress.complete);
            cancel.store(true, Ordering::Relaxed);
        })
        .unwrap();
        assert_eq!(emitted, 1);
    }
}
