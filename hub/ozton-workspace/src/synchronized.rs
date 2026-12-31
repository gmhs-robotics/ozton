use std::path::Path;

use ozton_analysis::{
    analysis,
    pose_comparison::{self, Alignment, FusionOptions},
    synchronized::SynchronizedSession,
};
use serde_json::{json, Value};

use crate::execute::Arguments;

pub(crate) fn dispatch(command: &str, input: &Value) -> Result<Value, crate::WorkspaceError> {
    let combined = SynchronizedSession::open(Path::new(input.arg::<&str>("log")?))?;
    match command {
        "session" => {
            let start: i64 = input.arg("start_us")?;
            let end: i64 = input.arg("end_us")?;
            if start > end {
                return Err("Start must precede end".into());
            }
            Ok(json!({
                "inputs": combined.inputs().map(|(info, source)| json!({
                    "input": info.id, "entity": info.entity, "epoch": info.epoch,
                    "clock": info.clock, "segments": info.segments, "streams": info.streams,
                    "references": info.references, "source_integrity": info.source_integrity,
                    "skipped": source.skipped, "integrity": source.recording_integrity,
                    "provenance": source.rows.iter().filter(|row| row.timestamp_us.is_none())
                        .map(analysis::row).collect::<Vec<_>>()
                })).collect::<Vec<_>>(),
                "rows": combined.rows(start, end).into_iter().map(|entry| json!({
                    "input": entry.input, "entity": entry.entity, "epoch": entry.epoch,
                    "session_us": entry.session_us, "uncertainty_us": entry.uncertainty_us,
                    "record": analysis::row(entry.row)
                })).collect::<Vec<_>>()
            }))
        }
        "session-compare" | "session-fuse" => {
            let (left, left_clock) = combined.pose_epoch(
                input.arg("left_input")?,
                input.arg("left_epoch")?,
                input.arg("left_source")?,
            )?;
            let (right, right_clock) = combined.pose_epoch(
                input.arg("right_input")?,
                input.arg("right_epoch")?,
                input.arg("right_source")?,
            )?;
            let alignment = Alignment::Synchronized {
                left: left_clock,
                right: right_clock,
            };
            let gap = input.arg("max_gap_s")?;
            if command == "session-compare" {
                Ok(pose_comparison::compare(left, right, alignment, gap)?)
            } else {
                let options: FusionOptions = input.arg("options")?;
                let output = Path::new(input.arg::<&str>("output_log")?);
                Ok(pose_comparison::fuse_to_recording(
                    left, right, alignment, gap, options, output,
                )?)
            }
        }
        _ => Err("Unknown synchronized session operation".into()),
    }
}
