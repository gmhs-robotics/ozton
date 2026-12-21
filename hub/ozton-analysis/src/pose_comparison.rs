//! Compare independently recorded robot pose observations on an explicit time basis.
mod fusion;
mod metadata;
mod residuals;
mod stream;
mod timing;

use std::time::Duration;

use fusion::Fusion;
pub use fusion::FusionOptions;
use residuals::Errors;
use serde_json::{Value, json};
pub use stream::Recording;
use stream::{Pose, Sample, Stream};
pub use timing::Alignment;
use timing::Timing;

/// Calculate left-minus-right residuals at left sample times. The configured gap
/// bounds the full right-side interpolation bracket. Exact matches need no bracket.
pub fn compare(
    left: Recording<'_>,
    right: Recording<'_>,
    alignment: Alignment,
    max_gap_s: f64,
) -> Result<Value, String> {
    analyze(left, right, alignment, max_gap_s, None)
}

/// Estimate an offline planar pose from two aligned observations and supplied diagonal variances.
/// The variances must cover their observation and alignment error.
pub fn fuse(
    left: Recording<'_>,
    right: Recording<'_>,
    alignment: Alignment,
    max_gap_s: f64,
    options: FusionOptions,
) -> Result<Value, String> {
    analyze(
        left,
        right,
        alignment,
        max_gap_s,
        Some(Fusion::new(options)?),
    )
}

fn analyze(
    left: Recording<'_>,
    right: Recording<'_>,
    alignment: Alignment,
    max_gap_s: f64,
    mut fusion: Option<Fusion>,
) -> Result<Value, String> {
    let max_gap_us = Duration::try_from_secs_f64(max_gap_s)
        .ok()
        .map(|gap| gap.as_micros() as i128)
        .filter(|&gap| gap > 0)
        .ok_or("max_gap_s must be a finite duration of at least one microsecond")?;
    let left = Stream::read(left).map_err(|error| format!("Left recording: {error}"))?;
    let right = Stream::read(right).map_err(|error| format!("Right recording: {error}"))?;
    left.check_field_frame(&right)?;
    let timing = Timing::new(&left, &right, alignment)?;
    let [left_origin, right_origin] = timing.origins;

    let mut errors = Errors::default();
    let (mut exact, mut interpolated, mut outside, mut gap_exceeded, mut discontinuity) =
        (0, 0, 0, 0, 0);
    let mut next_right = 0;
    for sample in &left.samples {
        let aligned_time = sample.time_us - left_origin;
        let target = timing.right_time(aligned_time);
        while right
            .samples
            .get(next_right)
            .is_some_and(|r| r.time_us < target)
        {
            next_right += 1;
        }
        let (right_pose, right_trusted) =
            match bracket(&right.samples, next_right, target, max_gap_us) {
                Match::Exact(pose, trusted) => {
                    exact += 1;
                    (pose, trusted)
                }
                Match::Interpolated(pose, trusted) => {
                    interpolated += 1;
                    (pose, trusted)
                }
                Match::Outside => {
                    outside += 1;
                    continue;
                }
                Match::GapExceeded => {
                    gap_exceeded += 1;
                    continue;
                }
                Match::Discontinuity => {
                    discontinuity += 1;
                    continue;
                }
            };
        let time_s = seconds(aligned_time);
        errors.push(time_s, sample.pose, right_pose)?;
        if let Some(fusion) = &mut fusion {
            if sample.trusted && right_trusted {
                fusion.push(time_s, sample.pose, right_pose);
            } else {
                fusion.rejected += 1;
            }
        }
    }
    let matched = exact + interpolated;
    let left_count = left.samples.len();
    let eligible = left_count - outside;
    let eligible_fraction = if eligible == 0 {
        None
    } else {
        Some(matched as f64 / eligible as f64)
    };
    let mut report = json!({
        "alignment": timing.report,
        "left": left.report(left_origin),
        "right": right.report(right_origin),
        "coverage": {
            "max_gap_s": seconds(max_gap_us),
            "left_samples": left_count,
            "left_samples_in_right_time_range": eligible,
            "matched": matched,
            "exact": exact,
            "interpolated": interpolated,
            "outside_right_time_range": outside,
            "right_gap_exceeded": gap_exceeded,
            "right_lock_changed": discontinuity,
            "matched_fraction": matched as f64 / left_count as f64,
            "matched_fraction_in_right_time_range": eligible_fraction
        },
        "residuals": errors.report(),
        "interpretation": "Residuals quantify agreement between the selected observations under the reported time alignment and assumed common field coordinates."
    });
    if let Some(fusion) = fusion {
        report["fused"] = json!({
            "method": "diagonal_covariance_intersection",
            "left_weight": fusion.left_weight(),
            "variance_m2_m2_rad2": fusion.variance,
            "count": fusion.count,
            "rejected_untrusted_or_antipodal": fusion.rejected,
            "next_offset": fusion.next_offset(),
            "items": fusion.page
        });
    }
    Ok(report)
}

fn seconds(micros: i128) -> f64 {
    micros as f64 / 1e6
}

enum Match {
    Exact(Pose, bool),
    Interpolated(Pose, bool),
    Outside,
    GapExceeded,
    Discontinuity,
}

fn bracket(samples: &[Sample], next: usize, target: i128, max_gap: i128) -> Match {
    let Some(right) = samples.get(next) else {
        return Match::Outside;
    };
    if right.time_us == target {
        return Match::Exact(right.pose, right.trusted);
    }
    let Some(left) = next.checked_sub(1).map(|index| &samples[index]) else {
        return Match::Outside;
    };
    if left.segment != right.segment {
        return Match::Discontinuity;
    }
    let gap = right.time_us - left.time_us;
    if gap > max_gap {
        return Match::GapExceeded;
    }
    let t = (target - left.time_us) as f64 / gap as f64;
    Match::Interpolated(
        Pose {
            x: left.pose.x * (1.0 - t) + right.pose.x * t,
            y: left.pose.y * (1.0 - t) + right.pose.y * t,
            heading: left.pose.heading + wrap(right.pose.heading - left.pose.heading) * t,
        },
        left.trusted && right.trusted,
    )
}

// Same circular residual as the desktop camera reference.
fn wrap(angle: f64) -> f64 {
    angle.sin().atan2(angle.cos())
}

#[cfg(test)]
mod tests;
