//! Compare independently recorded robot pose observations on an explicit time basis.
mod metadata;
mod residuals;
mod stream;

use std::time::Duration;

use residuals::Errors;
use serde_json::{json, Value};
pub use stream::Recording;
use stream::{Pose, Sample, Stream};

/// The elapsed recording times of a common event, in seconds, or a recorded shared clock.
#[derive(Clone, Copy)]
pub enum Alignment {
    ElapsedOrigins { left_s: f64, right_s: f64 },
    SharedClock,
}

/// Calculate left-minus-right residuals at left sample times. The configured gap
/// bounds the full right-side interpolation bracket. Exact matches need no bracket.
pub fn compare(
    left: Recording<'_>,
    right: Recording<'_>,
    alignment: Alignment,
    max_gap_s: f64,
) -> Result<Value, String> {
    let max_gap_us = Duration::try_from_secs_f64(max_gap_s)
        .ok()
        .map(|gap| gap.as_micros() as i128)
        .filter(|&gap| gap > 0)
        .ok_or("max_gap_s must be a finite duration of at least one microsecond")?;
    let left = Stream::read(left).map_err(|error| format!("Left recording: {error}"))?;
    let right = Stream::read(right).map_err(|error| format!("Right recording: {error}"))?;
    left.check_field_frame(&right)?;
    let ([left_origin, right_origin], alignment_report) = match alignment {
        Alignment::ElapsedOrigins { left_s, right_s } => {
            let left_elapsed = elapsed_us(left_s)?;
            let right_elapsed = elapsed_us(right_s)?;
            (
                [
                    left.session_origin_us() + left_elapsed,
                    right.session_origin_us() + right_elapsed,
                ],
                json!({
                    "basis": "caller_selected_elapsed_origins",
                    "left_origin_s": seconds(left_elapsed),
                    "right_origin_s": seconds(right_elapsed),
                    "clock_synchronization_verified": false
                }),
            )
        }
        Alignment::SharedClock => left.shared_clock(&right)?,
    };

    let mut errors = Errors::default();
    let (mut exact, mut interpolated, mut outside, mut gap_exceeded, mut discontinuity) =
        (0, 0, 0, 0, 0);
    let mut next_right = 0;
    for sample in &left.samples {
        let aligned_time = sample.time_us - left_origin;
        let target = aligned_time + right_origin;
        while right
            .samples
            .get(next_right)
            .is_some_and(|r| r.time_us < target)
        {
            next_right += 1;
        }
        let right_pose = match bracket(&right.samples, next_right, target, max_gap_us) {
            Match::Exact(pose) => {
                exact += 1;
                pose
            }
            Match::Interpolated(pose) => {
                interpolated += 1;
                pose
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
        errors.push(seconds(aligned_time), sample.pose, right_pose)?;
    }
    let matched = exact + interpolated;
    let left_count = left.samples.len();
    let eligible = left_count - outside;
    let eligible_fraction = if eligible == 0 {
        None
    } else {
        Some(matched as f64 / eligible as f64)
    };
    Ok(json!({
        "alignment": alignment_report,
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
    }))
}

fn elapsed_us(seconds: f64) -> Result<i128, String> {
    let micros = (seconds * 1e6).round();
    if !micros.is_finite() || micros.abs() > u64::MAX as f64 {
        return Err(
            "Elapsed origins must be finite seconds within the recording clock range".into(),
        );
    }
    Ok(micros as i128)
}

fn seconds(micros: i128) -> f64 {
    micros as f64 / 1e6
}

enum Match {
    Exact(Pose),
    Interpolated(Pose),
    Outside,
    GapExceeded,
    Discontinuity,
}

fn bracket(samples: &[Sample], next: usize, target: i128, max_gap: i128) -> Match {
    let Some(right) = samples.get(next) else {
        return Match::Outside;
    };
    if right.time_us == target {
        return Match::Exact(right.pose);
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
    Match::Interpolated(Pose {
        x: left.pose.x * (1.0 - t) + right.pose.x * t,
        y: left.pose.y * (1.0 - t) + right.pose.y * t,
        heading: left.pose.heading + wrap(right.pose.heading - left.pose.heading) * t,
    })
}

// Same circular residual as the desktop camera reference.
fn wrap(angle: f64) -> f64 {
    angle.sin().atan2(angle.cos())
}

#[cfg(test)]
mod tests;
