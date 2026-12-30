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
