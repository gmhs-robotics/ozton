use std::path::Path;

use ozton_analysis::pose_comparison::{self, Alignment, Recording};
use serde_json::{json, Value};

use crate::log::{self, Session};

pub(crate) const USAGE: &str = "compare-poses LEFT_LOG LEFT_SESSION LEFT_SOURCE RIGHT_LOG RIGHT_SESSION RIGHT_SOURCE MAX_GAP_S [LEFT_ORIGIN_S RIGHT_ORIGIN_S]";
pub(crate) const DESCRIPTION: &str = "Compare canonical ROBOT_POSE streams from two recordings. Select robot, simulation, camera, or camera:PUBLISHER[:TAG_ID]. Report left-minus-right residual distributions and coverage. max_gap_s bounds the right interpolation bracket. Provide both elapsed origins, the seconds from each session origin to the same event. Omit both only for recordings declaring the same clock instance.";

pub(crate) fn help() -> Value {
    json!({
        "description": DESCRIPTION,
        "sources": ["robot", "camera", "camera:PUBLISHER[:TAG_ID]", "simulation"],
        "elapsed_origin_relation": "aligned_time_s = session_elapsed_s - origin_s",
        "shared_clock": "Requires equal nonempty recorded clock and clock_id values identifying the same clock instance",
        "matching": "Exact or interpolated right observation at each left observation time",
        "mcp_tool": "compare_poses"
    })
}

pub(crate) fn dispatch(args: &[String]) -> Result<Value, String> {
    let [left_path, left_index, left_source, right_path, right_index, right_source, gap, origins @ ..] =
        args
    else {
        return Err(format!("Usage: {USAGE}"));
    };
    let alignment = match origins {
        [] => Alignment::SharedClock,
        [left, right] => Alignment::ElapsedOrigins {
            left_s: parse(left, "left_origin_s")?,
            right_s: parse(right, "right_origin_s")?,
        },
        _ => {
            return Err(format!(
                "Provide both elapsed origins or omit both. Usage: {USAGE}"
            ))
        }
    };
    let gap = parse(gap, "max_gap_s")?;
    let left_index = parse(left_index, "left_session")?;
    let right_index = parse(right_index, "right_session")?;
    let left = read(left_path, left_index)?;
    let right = read(right_path, right_index)?;
    pose_comparison::compare(
        Recording {
            path: left_path,
            session_index: left_index,
            session: &left,
            source: left_source,
        },
        Recording {
            path: right_path,
            session_index: right_index,
            session: &right,
            source: right_source,
        },
        alignment,
        gap,
    )
}

fn parse<T: std::str::FromStr>(value: &str, name: &str) -> Result<T, String> {
    value
        .parse()
        .map_err(|_| format!("Invalid {name}: {value}"))
}

fn read(path: &str, index: usize) -> Result<Session, String> {
    log::read(Path::new(path))
        .map_err(|error| format!("{path}: {error}"))?
        .into_iter()
        .nth(index)
        .ok_or_else(|| format!("{path}: session {index} does not exist"))
}
