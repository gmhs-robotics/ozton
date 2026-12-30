use std::{
    collections::{BTreeMap, VecDeque},
    sync::Arc,
};

use ozton_log::Packet;

use super::{Checkpoint, View};
use crate::log::{Row, Session};

const VIEW_ROWS: usize = 120_000;
const PATH_ROWS: usize = 256;
const RANGE_STREAMS: usize = 24;

#[derive(Default)]
pub(super) struct Window {
    rows: VecDeque<Row>,
    registration: Option<Row>,
    path: Vec<Row>,
    range_setup: BTreeMap<String, Row>,
    clock_origin: Option<Row>,
    stream_sources: BTreeMap<ozton_log::StreamId, Vec<Row>>,
    other_recording_headers: BTreeMap<ozton_log::StreamId, Row>,
    total: usize,
}

impl Window {
    pub fn push(&mut self, packet: &Packet) {
        self.total += 1;
        let row = Row::from_packet(packet, self.total);
        if let Some(timestamp) = row.timestamp_us {
            if self
                .clock_origin
                .as_ref()
                .and_then(|first| first.timestamp_us)
                .is_none_or(|first| timestamp < first)
            {
                self.clock_origin = Some(row.clone());
            }
        }
        match row.kind.as_str() {
            ozton_log::Source::KIND => {
                let declarations = self.stream_sources.entry(row.stream_id).or_default();
                if declarations.len() < 2
                    && !declarations.iter().any(|decl| {
                        decl.text("category") == row.text("category")
                            && decl.timestamp_us == row.timestamp_us
                    })
                {
                    declarations.push(row.clone());
                }
            }
            "STREAM_CONTEXT" => {
                self.other_recording_headers
                    .entry(row.stream_id)
                    .or_insert_with(|| row.clone());
            }
            "LOCALIZATION_REGISTER" => {
                self.registration = Some(row.clone());
                self.path.clear();
            }
            "PATH_PLAN" | "MOTION_TARGET" => {
                self.path.clear();
                self.path.push(row.clone());
            }
            "PATH_SAMPLE" if self.path.len() < PATH_ROWS => self.path.push(row.clone()),
            "DISTANCE_PACKET" if self.range_setup.len() < RANGE_STREAMS => {
                self.range_setup
                    .entry(row.identity())
                    .or_insert_with(|| row.clone());
            }
            _ => {}
        }
        if self.rows.len() == VIEW_ROWS {
            self.rows.pop_front();
        }
        self.rows.push_back(row);
    }

    pub fn snapshot(&self, checkpoint: Checkpoint) -> View {
        let first_line = self.rows.front().map_or(0, |r| r.line);
        let mut rows: Vec<_> = self
            .registration
            .iter()
            .chain(&self.path)
            .chain(self.range_setup.values())
            .chain(&self.clock_origin)
            .chain(self.other_recording_headers.values())
            .chain(self.stream_sources.values().flatten())
            .filter(|r| r.line < first_line)
            .cloned()
            .collect();
        rows.sort_by_key(|r| r.line);
        rows.dedup_by_key(|r| r.line);
        rows.extend(self.rows.iter().cloned());
        let session = Arc::new(Session::from_rows(rows, checkpoint.rejected as usize));
        let report = Arc::new(ozton_analysis::analysis::summary(&session));
        View {
            rows: self.total as u64,
            bytes: checkpoint.stored,
            native_bytes: checkpoint.bytes,
            session,
            report,
            live_scene: None,
        }
    }
}
