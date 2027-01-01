//! Compare independently recorded robot pose observations on an explicit time basis.
mod camera;
use std::collections::{BTreeMap, BTreeSet};

pub use camera::PoseTrack;

use crate::{analysis::stats, log::Session};
mod fusion {
    //! Offline covariance intersection on the matched planar poses.
    use serde::{Deserialize, Serialize};

    use super::{stream::Pose, wrap};

    #[derive(Clone, Copy, Deserialize)]
    #[serde(deny_unknown_fields)]
    pub struct FusionOptions {
        /// Marginal variances in m², m², and rad² on the common field axes.
        pub left_variance: [f64; 3],
        pub right_variance: [f64; 3],
        pub left_weight: f64,
        pub offset: usize,
        pub limit: usize,
    }

    pub(super) const METHOD: &str = "diagonal_covariance_intersection";

    #[derive(Clone, Copy, Serialize)]
    pub(super) struct FusedPose {
        pub time_s: f64,
        pub x_m: f64,
        pub y_m: f64,
        pub heading_rad: f64,
        pub variance: [f64; 3],
    }

    pub(super) struct Fusion {
        options: FusionOptions,
        pub variance: [f64; 3],
        coefficients: [f64; 3],
        pub count: usize,
        pub rejected: usize,
        pub page: Vec<FusedPose>,
    }

    impl Fusion {
        pub(super) fn new(options: FusionOptions) -> Result<Self, crate::AnalysisError> {
            let weight = options.left_weight;
            if !weight.is_finite() || weight <= 0.0 || weight >= 1.0 {
                return Err("left_weight must be strictly between zero and one".into());
            }
            if !(1..=1000).contains(&options.limit) {
                return Err("Fusion page limit must be 1..1000".into());
            }
            let mut variance = [0.0; 3];
            let mut coefficients = [0.0; 3];
            for axis in 0..3 {
                let left = options.left_variance[axis];
                let right = options.right_variance[axis];
                let left_information = weight / left;
                let information = left_information + (1.0 - weight) / right;
                let combined = information.recip();
                if left <= 0.0
                    || right <= 0.0
                    || !left.is_finite()
                    || !right.is_finite()
                    || !combined.is_finite()
                    || combined <= 0.0
                {
                    return Err(
                        "Each diagonal variance and combined variance must be positive and finite"
                            .into(),
                    );
                }
                variance[axis] = combined;
                coefficients[axis] = left_information / information;
            }
            Ok(Self {
                options,
                variance,
                coefficients,
                count: 0,
                rejected: 0,
                page: Vec::new(),
            })
        }

        pub(super) fn push(&mut self, time_s: f64, left: Pose, right: Pose) -> Option<FusedPose> {
            let angle = wrap(right.heading - left.heading);
            // A single linearized Gaussian heading is ambiguous at antipodal headings.
            if (angle.abs() - std::f64::consts::PI).abs() <= f64::EPSILON {
                self.rejected += 1;
                return None;
            }
            let pose = FusedPose {
                time_s,
                variance: self.variance,
                x_m: right.x * (1.0 - self.coefficients[0]) + left.x * self.coefficients[0],
                y_m: right.y * (1.0 - self.coefficients[1]) + left.y * self.coefficients[1],
                heading_rad: wrap(left.heading + angle * (1.0 - self.coefficients[2])),
            };
            if self.count >= self.options.offset && self.page.len() < self.options.limit {
                self.page.push(pose);
            }
            self.count += 1;
            Some(pose)
        }

        pub(super) fn next_offset(&self) -> Option<usize> {
            let next = self.options.offset.checked_add(self.page.len())?;
            (next < self.count).then_some(next)
        }

        pub(super) fn options(&self) -> FusionOptions {
            self.options
        }
    }
}
mod metadata;
mod recording;
mod stream;
mod timing;

use std::{path::Path, time::Duration};

use fusion::Fusion;
pub use fusion::FusionOptions;
use recording::FusionRecording;
use serde_json::{json, Value};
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

struct Peak {
    error: f64,
    timestamps_us: [i128; 2],
    untrusted: [bool; 2],
    right_interpolated: bool,
}

impl Peak {
    fn record(slot: &mut Option<Self>, error: f64, [left, right]: [Sample; 2], interpolated: bool) {
        if slot.as_ref().is_none_or(|peak| error > peak.error) {
            *slot = Some(Self {
                error,
                timestamps_us: [left.time_us, right.time_us],
                untrusted: [!left.trusted, !right.trusted],
                right_interpolated: interpolated,
            });
        }
    }

    fn report(&self, [left_origin, right_origin]: [i128; 2]) -> Value {
        json!({
            "left_time_s": seconds(self.timestamps_us[0] - left_origin),
            "right_time_s": seconds(self.timestamps_us[1] - right_origin),
            "left_untrusted": self.untrusted[0],
            "right_untrusted": self.untrusted[1],
            "right_interpolated": self.right_interpolated
        })
    }
}

#[derive(Default)]
struct Errors {
    x: Vec<[f64; 2]>,
    y: Vec<[f64; 2]>,
    translation: Vec<[f64; 2]>,
    heading: Vec<[f64; 2]>,
    sum_squared_translation: f64,
    translation_peak: Option<Peak>,
    heading_peak: Option<Peak>,
}

impl Errors {
    fn push(
        &mut self,
        time: f64,
        samples: [Sample; 2],
        right_interpolated: bool,
    ) -> Result<(), crate::AnalysisError> {
        let [left, right] = samples.map(|sample| sample.pose);
        let x = left.x - right.x;
        let y = left.y - right.y;
        let translation = x.hypot(y);
        let heading = wrap(left.heading - right.heading).abs();
        // Existing statistics square residuals and sum over all matches.
        self.sum_squared_translation += translation.powi(2);
        if !self.sum_squared_translation.is_finite() {
            return Err("Pose residual exceeds the numeric range for statistics".into());
        }
        self.x.push([time, x]);
        self.y.push([time, y]);
        self.translation.push([time, translation]);
        self.heading.push([time, heading]);
        Peak::record(
            &mut self.translation_peak,
            translation,
            samples,
            right_interpolated,
        );
        Peak::record(&mut self.heading_peak, heading, samples, right_interpolated);
        Ok(())
    }

    fn report(self, session_origins: [i128; 2]) -> Value {
        json!({
            "direction": "left_minus_right",
            "x_m": stats(&self.x),
            "y_m": stats(&self.y),
            "translation_m": stats(&self.translation),
            "absolute_heading_rad": stats(&self.heading),
            "peaks": {
                "translation_m": self.translation_peak.map(|peak| peak.report(session_origins)),
                "absolute_heading_rad": self.heading_peak.map(|peak| peak.report(session_origins))
            }
        })
    }
}

/// Discover the canonical robot pose streams available for explicit selection.
pub fn sources(session: &Session) -> Vec<String> {
    let mut headers = BTreeMap::new();
    let mut sources = BTreeMap::<String, BTreeSet<_>>::new();
    for row in session.rows.iter().filter(|row| row.kind == "ROBOT_POSE") {
        let Some(source) = row.pose_role() else {
            continue;
        };
        let (publisher, tag_id) = match source {
            "robot" | "truth" | "fusion" => (None, None),
            "camera" => {
                let header = *headers
                    .entry(row.stream_id)
                    .or_insert_with(|| metadata::header(session, row.stream_id).ok().flatten());
                let publisher = metadata::label(row, header, "publisher")
                    .filter(|id| !id.is_empty() && !id.contains(':'));
                let tag_id = publisher.and_then(|_| row.unsigned("tag_id"));
                (publisher, tag_id)
            }
            _ => continue,
        };
        let name = match (publisher, tag_id) {
            (Some(id), Some(tag)) => format!("{source}:{id}:{tag}"),
            (Some(id), None) => format!("{source}:{id}"),
            (None, _) => source.into(),
        };
        sources.entry(name).or_default().insert(row.stream_id);
    }
    let mut selectors = Vec::new();
    for (name, ids) in sources {
        if ids.len() == 1 {
            selectors.push(name);
        } else {
            selectors.extend(ids.into_iter().map(|id| format!("{name}@{id}")));
        }
    }
    selectors
}
