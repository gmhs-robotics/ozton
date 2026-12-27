use std::path::Path;

use ozton_analysis::pose_comparison::{self, Alignment, FusionOptions, Recording};
use serde_json::{json, Value};

use crate::log::{self, Session};

pub(crate) const USAGE: &str = "compare-poses LEFT_LOG LEFT_SESSION LEFT_SOURCE RIGHT_LOG RIGHT_SESSION RIGHT_SOURCE MAX_GAP_S [LEFT_ORIGIN_S RIGHT_ORIGIN_S [LEFT_SECOND_S RIGHT_SECOND_S]]";
pub(crate) const FUSION_USAGE: &str = "fuse-poses LEFT_LOG LEFT_SESSION LEFT_SOURCE RIGHT_LOG RIGHT_SESSION RIGHT_SOURCE MAX_GAP_S OPTIONS_JSON [LEFT_ORIGIN_S RIGHT_ORIGIN_S [LEFT_SECOND_S RIGHT_SECOND_S]] [--out-log PATH]";
pub(crate) const FUSION_DESCRIPTION: &str = "Fuse two aligned canonical ROBOT_POSE streams with caller-supplied variance. options requires left_variance and right_variance arrays in m², m², rad², left_weight strictly between 0 and 1, offset and limit (1..1000). Set out_log to save all accepted fused poses as a replayable Ozton recording at a new path. Supply both elapsed origin times for a common event. Optionally supply both second event times to account for clock drift. Omit timing only when the streams declare the same clock instance.";

pub(crate) const DESCRIPTION: &str = "Compare two canonical ROBOT_POSE streams. Select robot, simulation, fusion, camera, or camera:PUBLISHER[:TAG_ID]. Report left-minus-right residual distributions, coverage, and the session times of the largest position and heading differences. max_gap_s bounds the right interpolation bracket. Provide both elapsed origins, the seconds from each session origin to the same event. Optionally provide both times of a second event to account for clock drift. Omit timing for streams sharing a recorded clock instance, such as robot and simulation from the same simulator recording.";

pub(crate) fn help() -> Value {
    json!({
        "description": DESCRIPTION,
        "sources": ["robot", "camera", "camera:PUBLISHER[:TAG_ID]", "truth", "simulation", "fusion"],
        "elapsed_origin_relation": "aligned_time_s = session_elapsed_s - origin_s",
        "shared_clock": "Requires a common recorded clock instance. A simulator recording declares this for its firmware and ground truth.",
        "matching": "Exact or interpolated right observation at each left observation time",
        "mcp_tools": ["compare_poses", "fuse_poses"]
    })
}

pub(crate) fn dispatch(args: &[String], fuse: bool) -> Result<Value, crate::CommandError> {
    let usage = if fuse { FUSION_USAGE } else { USAGE };
    let [left_path, left_index, left_source, right_path, right_index, right_source, gap, remaining @ ..] =
        args
    else {
        return Err(format!("Usage: {usage}").into());
    };
    let (options, origins, out) = if fuse {
        let (json, origins) = remaining
            .split_first()
            .ok_or_else(|| format!("Usage: {usage}"))?;
        let options: FusionOptions = serde_json::from_str(json)
            .map_err(|error| format!("Invalid fusion options: {error}"))?;
        let (origins, out) = match origins {
            [origins @ .., flag, path] if flag == "--out-log" => (origins, Some(Path::new(path))),
            _ => (origins, None),
        };
        (Some(options), origins, out)
    } else {
        (None, remaining, None)
    };
    let alignment = match origins {
        [] => Alignment::SharedClock,
        [left, right] => Alignment::ElapsedOrigins {
            left_s: parse(left, "left_origin_s")?,
            right_s: parse(right, "right_origin_s")?,
        },
        [left, right, left_second, right_second] => Alignment::TwoEvents {
            left_s: [
                parse(left, "left_origin_s")?,
                parse(left_second, "left_second_s")?,
            ],
            right_s: [
                parse(right, "right_origin_s")?,
                parse(right_second, "right_second_s")?,
            ],
        },
        _ => {
            return Err(format!(
                "Provide both elapsed origins or omit both. Second event times must also be paired. Usage: {usage}"
            ).into());
        }
    };
    let gap = parse(gap, "max_gap_s")?;
    let left_index = parse(left_index, "left_session")?;
    let right_index = parse(right_index, "right_session")?;
    let left = read(left_path, left_index)?;
    let right = read(right_path, right_index)?;
    let left_recording = Recording {
        path: left_path,
        session_index: left_index,
        session: &left,
        source: left_source,
    };
    let right_recording = Recording {
        path: right_path,
        session_index: right_index,
        session: &right,
        source: right_source,
    };
    match (options, out) {
        (Some(options), Some(out)) => Ok(pose_comparison::fuse_to_recording(
            left_recording,
            right_recording,
            alignment,
            gap,
            options,
            out,
        )?),
        (Some(options), None) => Ok(pose_comparison::fuse(
            left_recording,
            right_recording,
            alignment,
            gap,
            options,
        )?),
        (None, _) => Ok(pose_comparison::compare(
            left_recording,
            right_recording,
            alignment,
            gap,
        )?),
    }
}

fn parse<T: std::str::FromStr>(value: &str, name: &str) -> Result<T, crate::CommandError> {
    value
        .parse()
        .map_err(|_| format!("Invalid {name}: {value}"))
        .map_err(Into::into)
}

fn read(path: &str, index: usize) -> Result<Session, crate::CommandError> {
    Ok(log::read(Path::new(path))
        .map_err(|error| format!("{path}: {error}"))?
        .into_iter()
        .nth(index)
        .ok_or_else(|| format!("{path}: session {index} does not exist"))?)
}
