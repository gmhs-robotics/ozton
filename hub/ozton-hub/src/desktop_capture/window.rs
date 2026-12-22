use std::{
    collections::{BTreeMap, VecDeque},
    sync::Arc,
};

use ozton_diagnostics::wire::Packet;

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
    simulation_source: Option<Row>,
    robot_source: Option<Row>,
    total: usize,
}

impl Window {
    pub fn push(&mut self, packet: &Packet) {
        self.total += 1;
        let row = Row::from_packet(packet, self.total);
        match row.kind.as_str() {
            "RECORDING_SOURCE" => {
                let source = match row.text("source") {
                    "simulation" => Some(&mut self.simulation_source),
                    "robot" => Some(&mut self.robot_source),
                    _ => None,
                };
                if let Some(source) = source {
                    source.get_or_insert_with(|| {
                        let mut declaration = row.clone();
                        declaration.time = None;
                        declaration
                    });
                }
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
            .chain(&self.simulation_source)
            .chain(&self.robot_source)
            .filter(|r| r.line < first_line)
            .cloned()
            .collect();
        rows.sort_by_key(|r| r.line);
        rows.extend(self.rows.iter().cloned());
        let session = Arc::new(Session::from_rows(rows, checkpoint.rejected as usize));
        let report = Arc::new(ozton_analysis::analysis::summary(&session));
        View {
            rows: self.total as u64,
            bytes: checkpoint.bytes,
            rejected: checkpoint.rejected,
            session,
            report,
        }
    }
}
