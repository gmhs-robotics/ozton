use std::collections::{BTreeMap, BTreeSet};

use super::metadata;
use crate::log::Session;

/// Discover the canonical robot pose streams available for explicit selection.
pub fn sources(session: &Session) -> Vec<String> {
    let mut headers = BTreeMap::new();
    let mut sources = BTreeMap::<String, BTreeSet<_>>::new();
    for row in session.rows.iter().filter(|row| row.kind == "ROBOT_POSE") {
        let Some(source) = row.pose_role() else {
            continue;
        };
        let (publisher, tag_id) = match source {
            "robot" | "simulation" | "fusion" => (None, None),
            "camera" => {
                let header = *headers
                    .entry(row.stream_id)
                    .or_insert_with(|| metadata::header(session, row.stream_id).ok().flatten());
                let publisher = metadata::label(row, header, "publisher")
                    .filter(|id| !id.is_empty() && !id.contains(':'));
                let tag_id = publisher.and_then(|_| row.unsigned("tag_id"));
                (publisher, tag_id)
            }
            _ => continue,
        };
        let name = match (publisher, tag_id) {
            (Some(id), Some(tag)) => format!("{source}:{id}:{tag}"),
            (Some(id), None) => format!("{source}:{id}"),
            (None, _) => source.into(),
        };
        sources.entry(name).or_default().insert(row.stream_id);
    }
    let mut selectors = Vec::new();
    for (name, ids) in sources {
        if ids.len() == 1 {
            selectors.push(name);
        } else {
            selectors.extend(ids.into_iter().map(|id| format!("{name}@{id}")));
        }
    }
    selectors
}
