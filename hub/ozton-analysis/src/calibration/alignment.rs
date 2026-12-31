use ozton_log::RobotPose;

use super::{
    run::{wrap, MAX_START_M, MAX_START_RAD},
    MAX_GAP_S,
};
use crate::pose_comparison::PoseTrack;
pub(super) struct Errors {
    pub distance: f64,
    pub angle: f64,
    pub count: usize,
}

pub(super) fn residuals(
    poses: &[(f64, RobotPose)],
    track: &PoseTrack,
    start: f64,
) -> Option<Errors> {
    let mut distance = 0.;
    let mut angle = 0.;
    let mut count = 0;
    for (i, (t, p)) in poses.iter().enumerate() {
        let Some([x, y, h]) = track.pose(t + start) else {
            if i == 0 {
                return None;
            }
            continue;
        };
        let d = (x - p.x_m).hypot(y - p.y_m);
        let a = wrap(h - p.heading_rad).abs();
        if i == 0 && (d > MAX_START_M || a > MAX_START_RAD) {
            return None;
        }
        distance += d * d;
        angle += a * a;
        count += 1;
    }
    if count < 8 || count * 5 < poses.len() * 4 {
        return None;
    }
    Some(Errors {
        distance: (distance / count as f64).sqrt(),
        angle: (angle / count as f64).sqrt(),
        count,
    })
}

pub(super) fn estimate(poses: &[(f64, RobotPose)], track: &PoseTrack) -> Result<f64, String> {
    // Bound work for long captures. At most 512 evenly spaced pose samples
    // and two minutes of pre-roll. Refine a 20 ms search to millisecond resolution.
    let sample: Vec<_> = poses
        .iter()
        .step_by(poses.len().div_ceil(512).max(1))
        .copied()
        .collect();
    let &(t, first) = sample.first().ok_or("Missing registered robot poses")?;
    if !sample.iter().any(|(_, p)| {
        (p.x_m - first.x_m).hypot(p.y_m - first.y_m) > MAX_START_M
            || wrap(p.heading_rad - first.heading_rad).abs() > MAX_START_RAD
    }) {
        return Err("Need distinct motion to synchronize sessions.".into());
    }
    let [a, b] = track.bounds();
    let initial = a - t;
    let score = |offset: f64| {
        let e = residuals(&sample, track, offset)?;
        // Normalize angular and linear error by the same tolerances as pairing.
        Some((
            (e.distance / MAX_START_M).hypot(e.angle / MAX_START_RAD),
            offset,
        ))
    };
    let candidates: Vec<_> = (0..=((b - a).min(120.) / 0.02) as usize)
        .filter_map(|i| score(initial + 0.02 * i as f64))
        .collect();
    let best = candidates.iter().min_by(|a, b| a.0.total_cmp(&b.0)).ok_or(
        "No matching trajectory. Capture the whole route and start near the same field pose.",
    )?;
    let (error, start) = (-20..=20)
        .filter_map(|i| score(best.1 + 0.001 * f64::from(i)))
        .min_by(|a, b| a.0.total_cmp(&b.0))
        .unwrap_or(*best);
    // Reject high residuals or another start more than one interpolation
    // window away with a score within 10% of a pairing tolerance.
    if error > 2.
        || candidates
            .iter()
            .any(|(e, t)| (t - start).abs() > MAX_GAP_S && *e <= error + 0.1)
    {
        return Err("Ambiguous session timing or large trajectory mismatch. Use one distinct route per recording.".into());
    }
    Ok(start)
}

pub(super) fn motion(
    left: &crate::log::Session,
    right: &crate::log::Session,
) -> Result<String, String> {
    use crate::pose_comparison::{sources, Recording};
    let select = |session: &crate::log::Session| {
        sources(session)
            .into_iter()
            .filter(|name| !name.starts_with("fusion"))
            .min_by_key(|name| {
                if name.starts_with("truth") {
                    0
                } else if name.starts_with("robot") {
                    1
                } else {
                    2
                }
            })
            .ok_or("No independent registered pose stream")
    };
    let a = select(left)?;
    let b = select(right)?;
    let (poses, track) = PoseTrack::motion(
        Recording {
            session: left,
            session_index: 0,
            path: "left",
            source: &a,
        },
        Recording {
            session: right,
            session_index: 0,
            path: "right",
            source: &b,
        },
        MAX_GAP_S,
    )
    .map_err(|error| error.to_string())?;
    let start = estimate(&poses, &track)?;
    let check = residuals(&poses, &track, start).ok_or("Insufficient common coverage")?;
    Ok(format!(
        "offset {start:+.3} s · {} pairs · {:.1} mm RMS · {:.2}° RMS",
        check.count,
        check.distance * 1000.,
        check.angle.to_degrees()
    ))
}
