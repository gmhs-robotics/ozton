use std::path::Path;

use ozton_analysis::pose_comparison::{self, Alignment, FusionOptions, Recording};
use serde_json::Value;

use crate::{
    execute::Arguments,
    log::{self, Session},
};

pub(crate) const FUSION_DESCRIPTION: &str = "Fuse two aligned canonical ROBOT_POSE streams with caller-supplied variance. options requires left_variance and right_variance arrays in m², m², rad², left_weight strictly between 0 and 1, offset and limit (1..1000). Set out_log to save all accepted fused poses as a replayable Ozton recording at a new path. Supply both elapsed origin times for a common event. Optionally supply both second event times to account for clock drift. Omit timing only when the streams declare the same clock instance.";

pub(crate) const DESCRIPTION: &str = "Compare two canonical ROBOT_POSE streams. Select robot, simulation, fusion, camera, or camera:PUBLISHER[:TAG_ID]. Report left-minus-right residual distributions, coverage, and the session times of the largest position and heading differences. max_gap_s bounds the right interpolation bracket. Provide both elapsed origins, the seconds from each session origin to the same event. Optionally provide both times of a second event to account for clock drift. Omit timing for streams sharing a recorded clock instance, such as robot and simulation from the same simulator recording.";

fn alignment(input: &Value) -> Result<Alignment, crate::WorkspaceError> {
    let origins = (
        input["left_origin_s"].as_f64(),
        input["right_origin_s"].as_f64(),
    );
    let seconds = (
        input["left_second_s"].as_f64(),
        input["right_second_s"].as_f64(),
    );
    match (origins, seconds) {
        ((None, None), (None, None)) => Ok(Alignment::SharedClock),
        ((Some(left_s), Some(right_s)), (None, None)) => {
            Ok(Alignment::ElapsedOrigins { left_s, right_s })
        }
        ((Some(l), Some(r)), (Some(l2), Some(r2))) => Ok(Alignment::TwoEvents {
            left_s: [l, l2],
            right_s: [r, r2],
        }),
        ((Some(_), None) | (None, Some(_)), _) => {
            Err("Provide both elapsed origins or omit both".into())
        }
        _ => Err("Provide both second event times with both elapsed origins".into()),
    }
}

pub(crate) fn dispatch(input: &Value, fuse: bool) -> Result<Value, crate::WorkspaceError> {
    let alignment = alignment(input)?;
    let options = fuse
        .then(|| input.arg::<FusionOptions>("options"))
        .transpose()?;
    let out = input["out_log"].as_str().map(Path::new);
    let gap = input.arg("max_gap_s")?;
    let left_path = input.arg("left_log")?;
    let right_path = input.arg("right_log")?;
    let left_index = input.arg("left_session")?;
    let right_index = input.arg("right_session")?;
    let left = read(left_path, left_index)?;
    let right = read(right_path, right_index)?;
    let left_recording = Recording {
        path: left_path,
        session_index: left_index,
        session: &left,
        source: input.arg("left_source")?,
    };
    let right_recording = Recording {
        path: right_path,
        session_index: right_index,
        session: &right,
        source: input.arg("right_source")?,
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

fn read(path: &str, index: usize) -> Result<Session, crate::WorkspaceError> {
    Ok(log::read(Path::new(path))
        .map_err(|error| format!("{path}: {error}"))?
        .into_iter()
        .nth(index)
        .ok_or_else(|| format!("{path}: session {index} does not exist"))?)
}
