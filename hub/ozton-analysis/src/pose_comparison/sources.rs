use std::collections::BTreeSet;

use super::metadata;
use crate::log::Session;

/// Discover the canonical robot pose streams available for explicit selection.
pub fn sources(session: &Session) -> Vec<String> {
    let camera_header = metadata::header(session, "camera").ok().flatten();
    let mut sources = BTreeSet::new();
    for row in session.rows.iter().filter(|row| row.kind == "ROBOT_POSE") {
        let source = row.text("source");
        let (publisher, tag_id) = match source {
            "robot" | "simulation" | "fusion" => (None, None),
            "camera" => {
                let publisher = metadata::label(row, camera_header, "publisher")
                    .filter(|id| !id.is_empty() && !id.contains(':'));
                let tag_id = publisher.and_then(|_| row.unsigned("tag_id"));
                (publisher, tag_id)
            }
            _ => continue,
        };
        sources.insert((source, publisher, tag_id));
    }
    sources
        .into_iter()
        .map(|(source, publisher, tag_id)| match (publisher, tag_id) {
            (Some(id), Some(tag)) => format!("{source}:{id}:{tag}"),
            (Some(id), None) => format!("{source}:{id}"),
            (None, _) => source.into(),
        })
        .collect()
}
