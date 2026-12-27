//! Compare independently recorded robot pose observations on an explicit time basis.
mod camera;
pub use camera::CameraTrack;
mod fusion;
mod metadata;
mod recording;
mod residuals;
mod sources;
mod stream;
mod timing;

use std::{path::Path, time::Duration};

use fusion::Fusion;
pub use fusion::FusionOptions;
use recording::FusionRecording;
use residuals::Errors;
use serde_json::{json, Value};
pub use sources::sources;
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
) -> Result<Value, crate::AnalysisError> {
    analyze(left, right, alignment, max_gap_s, None, None)
}

/// Estimate an offline planar pose from two aligned observations and supplied diagonal variances.
/// The variances must cover their observation and alignment error.
pub fn fuse(
    left: Recording<'_>,
    right: Recording<'_>,
    alignment: Alignment,
    max_gap_s: f64,
    options: FusionOptions,
) -> Result<Value, crate::AnalysisError> {
    analyze(
        left,
        right,
        alignment,
        max_gap_s,
        Some(Fusion::new(options)?),
        None,
    )
}

/// Save all fused poses as a new recording and return the requested page and analysis.
pub fn fuse_to_recording(
    left: Recording<'_>,
    right: Recording<'_>,
    alignment: Alignment,
    max_gap_s: f64,
    options: FusionOptions,
    out: &Path,
) -> Result<Value, crate::AnalysisError> {
    analyze(
        left,
        right,
        alignment,
        max_gap_s,
        Some(Fusion::new(options)?),
        Some(out),
    )
}

fn analyze(
    left: Recording<'_>,
    right: Recording<'_>,
    alignment: Alignment,
    max_gap_s: f64,
    mut fusion: Option<Fusion>,
    out: Option<&Path>,
) -> Result<Value, crate::AnalysisError> {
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
    let right_gap_us = timing.right_gap_us(max_gap_us);
    let mut recording = out
        .zip(fusion.as_ref())
        .map(|(path, fusion)| {
            FusionRecording::create(path, &left, &right, alignment, max_gap_s, fusion)
        })
        .transpose()
        .map_err(|error| format!("Creating fusion recording: {error}"))?;

    let mut errors = Errors::default();
    let (mut exact, mut interpolated, mut outside, mut gap_exceeded, mut discontinuity) =
        (0, 0, 0, 0, 0);
    let mut next_right = 0;
    for (index, sample) in left.samples.iter().enumerate() {
        let aligned_time = sample.time_us - left_origin;
        let target = timing.right_time(aligned_time);
        while right
            .samples
            .get(next_right)
            .is_some_and(|r| r.time_us < target)
        {
            next_right += 1;
        }
        let matched = bracket(&right.samples, next_right, target, right_gap_us);
        let (right_sample, right_interpolated) = match matched {
            Match::Exact(sample) => {
                exact += 1;
                (sample, false)
            }
            Match::Interpolated(sample) => {
                interpolated += 1;
                (sample, true)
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
        let time_s = timing.elapsed_s(aligned_time);
        errors.push(time_s, [*sample, right_sample], right_interpolated)?;
        if let Some(fusion) = &mut fusion {
            if !sample.trusted || !right_sample.trusted {
                fusion.rejected += 1;
                continue;
            }
            let pose = fusion.push(time_s, sample.pose, right_sample.pose);
            if let (Some(pose), Some(recording)) = (pose, &mut recording) {
                recording
                    .append(index, *sample, right_sample, pose)
                    .map_err(|error| format!("Writing fusion recording: {error}"))?;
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
        "left": left.report(left_origin, |delta| timing.elapsed_s(delta)),
        "right": right.report(right_origin, |delta| seconds(delta) / timing.right_rate()),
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
        "residuals": errors.report([left.session_origin_us(), right.session_origin_us()]),
        "interpretation": "Residuals quantify agreement between the selected observations under the reported time alignment and assumed common field coordinates."
    });
    if let Some(fusion) = fusion {
        report["fused"] = json!({
            "method": fusion::METHOD,
            "left_weight": fusion.options().left_weight,
            "variance_m2_m2_rad2": fusion.variance,
            "count": fusion.count,
            "rejected_untrusted_or_antipodal": fusion.rejected,
            "next_offset": fusion.next_offset(),
            "items": fusion.page
        });
    }
    if let Some((recording, path)) = recording.zip(out) {
        recording
            .finish(path)
            .map_err(|error| format!("Saving {}: {error}", path.display()))?;
        report["fused"]["recording_path"] = json!(path);
    }
    Ok(report)
}

fn seconds(micros: i128) -> f64 {
    micros as f64 / 1e6
}

enum Match {
    Exact(Sample),
    Interpolated(Sample),
    Outside,
    GapExceeded,
    Discontinuity,
}

fn bracket(samples: &[Sample], next: usize, target: i128, max_gap: i128) -> Match {
    let Some(right) = samples.get(next) else {
        return Match::Outside;
    };
    if right.time_us == target {
        return Match::Exact(*right);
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
    Match::Interpolated(Sample {
        time_us: target,
        pose: Pose {
            x: left.pose.x * (1.0 - t) + right.pose.x * t,
            y: left.pose.y * (1.0 - t) + right.pose.y * t,
            heading: left.pose.heading + wrap(right.pose.heading - left.pose.heading) * t,
        },
        segment: left.segment,
        trusted: left.trusted && right.trusted,
    })
}

// Same circular residual as the desktop camera reference.
fn wrap(angle: f64) -> f64 {
    angle.sin().atan2(angle.cos())
}

#[cfg(test)]
mod tests;
