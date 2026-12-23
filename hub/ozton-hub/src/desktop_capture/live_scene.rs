//! The live edge needs current scene state, including complete sparse snapshots.
use std::collections::BTreeMap;

use ozton_log::{Packet, Source};

use crate::{
    log::{Row, Session},
    sim_events::{KIND_SIM_BODIES, KIND_SIM_DISPLAY, KIND_SIM_PIECES, KIND_SIM_SCORE},
};

#[derive(Default)]
pub(super) struct LiveScene {
    clock_origin: Option<Row>,
    clock_edge: Option<Row>,
    metadata: Vec<Row>,
    registration: Option<Row>,
    poses: BTreeMap<&'static str, Row>,
    snapshots: BTreeMap<&'static str, Snapshot>,
}

#[derive(Default)]
struct Snapshot {
    complete: Vec<Row>,
    pending: Vec<Row>,
}

impl Snapshot {
    fn push(&mut self, row: Row) {
        let (Some(chunk), Some(count)) = (row.unsigned("chunk"), row.unsigned("chunks")) else {
            return;
        };
        if chunk == 0 {
            self.pending.clear();
        } else if self.pending.len() as u64 != chunk
            || self.pending.first().is_none_or(|first| {
                first.timestamp_us != row.timestamp_us
                    || first.stream_id != row.stream_id
                    || first.unsigned("chunks") != Some(count)
            })
        {
            self.pending.clear();
            return;
        }
        if chunk >= count {
            return;
        }
        self.pending.push(row);
        if chunk + 1 == count {
            std::mem::swap(&mut self.pending, &mut self.complete);
            self.pending.clear();
        }
    }
}

impl LiveScene {
    pub fn push(&mut self, packet: &Packet, line: usize) {
        let timestamp = packet.micros();
        if timestamp.is_some() {
            if self
                .clock_origin
                .as_ref()
                .is_none_or(|row| timestamp < row.timestamp_us)
            {
                self.clock_origin = Some(Row::from_packet(packet, line));
            }
            if self
                .clock_edge
                .as_ref()
                .is_none_or(|row| timestamp > row.timestamp_us)
            {
                self.clock_edge = Some(Row::from_packet(packet, line));
            }
        }
        match packet.kind() {
            Source::KIND | "STREAM_CONTEXT" => {
                self.metadata.push(Row::from_packet(packet, line));
            }
            "LOCALIZATION_REGISTER"
                if self
                    .registration
                    .as_ref()
                    .is_none_or(|row| timestamp >= row.timestamp_us) =>
            {
                self.registration = Some(Row::from_packet(packet, line));
            }
            "ROBOT_POSE" => {
                let row = Row::from_packet(packet, line);
                if let Some(role) = row.pose_role() {
                    insert_latest(&mut self.poses, role, row);
                }
            }
            "MOTION_STEP" => insert_latest(
                &mut self.poses,
                "MOTION_STEP",
                Row::from_packet(packet, line),
            ),
            "PATH_TICK" => {
                insert_latest(&mut self.poses, "PATH_TICK", Row::from_packet(packet, line))
            }
            kind => {
                if let Some(kind) = [
                    KIND_SIM_BODIES,
                    KIND_SIM_DISPLAY,
                    KIND_SIM_PIECES,
                    KIND_SIM_SCORE,
                ]
                .into_iter()
                .find(|&scene_kind| scene_kind == kind)
                {
                    self.snapshots
                        .entry(kind)
                        .or_default()
                        .push(Row::from_packet(packet, line));
                }
            }
        }
    }

    pub fn session(&self) -> Session {
        let mut rows = self
            .clock_origin
            .iter()
            .chain(&self.clock_edge)
            .chain(&self.metadata)
            .chain(&self.registration)
            .chain(self.poses.values())
            .chain(
                self.snapshots
                    .values()
                    .flat_map(|snapshot| &snapshot.complete),
            )
            .cloned()
            .collect::<Vec<_>>();
        rows.sort_unstable_by_key(|row| row.line);
        rows.dedup_by_key(|row| row.line);
        Session::from_rows(rows, 0)
    }
}

fn insert_latest(poses: &mut BTreeMap<&'static str, Row>, key: &'static str, row: Row) {
    if poses
        .get(key)
        .is_none_or(|old| old.timestamp_us <= row.timestamp_us)
    {
        poses.insert(key, row);
    }
}
