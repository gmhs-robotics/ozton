use std::path::Path;

use ozton_analysis::{
    analysis,
    pose_comparison::{self, Alignment, FusionOptions},
    synchronized::SynchronizedSession,
};
use serde_json::{json, Value};

pub(crate) fn dispatch(command: &str, args: &[String]) -> Result<Value, String> {
    match (command, args) {
        ("session", [manifest, start, end]) => {
            let combined = SynchronizedSession::open(Path::new(manifest))?;
            let start = start.parse().map_err(|_| "invalid start microseconds")?;
            let end = end.parse().map_err(|_| "invalid end microseconds")?;
            if start > end {
                return Err("Start must precede end".into());
            }
            Ok(json!({
                "inputs": combined.sources().map(|(id, source, clock)| json!({
                    "input": id, "clock": clock, "integrity": source.recording_integrity,
                    "provenance": source.rows.iter().filter(|row| row.timestamp_us.is_none())
                        .map(analysis::row).collect::<Vec<_>>()
                })).collect::<Vec<_>>(),
                "rows": combined.rows(start, end).into_iter().map(|entry| json!({
                    "input": entry.input, "session_us": entry.session_us,
                    "record": analysis::row(entry.row)
                })).collect::<Vec<_>>()
            }))
        }
        ("session-compare" | "session-fuse", [manifest, a, a_pose, b, b_pose, gap, rest @ ..]) => {
            let combined = SynchronizedSession::open(Path::new(manifest))?;
            let (left, left_clock) = combined.pose(a, a_pose)?;
            let (right, right_clock) = combined.pose(b, b_pose)?;
            let alignment = Alignment::Synchronized { left: left_clock, right: right_clock };
            let gap = gap.parse().map_err(|_| "invalid interpolation gap")?;
            match (command, rest) {
                ("session-compare", []) => pose_comparison::compare(left, right, alignment, gap),
                ("session-fuse", [opts, output]) => {
                    let options: FusionOptions = serde_json::from_str(opts).map_err(|e| e.to_string())?;
                    pose_comparison::fuse_to_recording(left, right, alignment, gap, options, Path::new(output))
                }
                _ => Err("session-fuse requires fusion options JSON and a new output path".into()),
            }
        }
        _ => Err("Usage: session MANIFEST START_US END_US, session-compare MANIFEST INPUT SOURCE INPUT SOURCE GAP_S, or session-fuse MANIFEST INPUT SOURCE INPUT SOURCE GAP_S OPTIONS_JSON NEW_LOG".into()),
    }
}
