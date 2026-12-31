//! Live multi-iPhone pose fusion across simultaneous companion publishers.
use std::collections::{BTreeMap, HashSet};

use super::{Camera, RobotReference, MAX_CAMERAS};

/// Minimum reprojection RMSE (in pixels) used as a variance floor so zero-pixel
/// reports do not produce unbounded weights.
const RMSE_FLOOR_PX: f64 = 0.5;
const MIN_STD_M: f64 = 0.005;
const MIN_STD_RAD: f64 = 0.005;

/// Combined planar robot pose fused from one or more active iPhone publishers.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct FusedRobotPose {
    pub x_m: f32,
    pub y_m: f32,
    pub heading_rad: f32,
    pub confidence: f32,
    pub reprojection_rmse_px: f32,
    pub contributors: Vec<String>,
    pub total_selected: usize,
}

/// Deduplicate selected publisher names preserving order, capped at [`MAX_CAMERAS`].
pub(crate) fn normalize_selection(selected: &[String]) -> Vec<String> {
    let mut seen = HashSet::new();
    let mut out = Vec::new();
    for id in selected {
        if id.is_empty() || !seen.insert(id.as_str()) {
            continue;
        }
        out.push(id.clone());
        if out.len() >= MAX_CAMERAS {
            break;
        }
    }
    out
}

/// Fuse live, non-stale `RobotReference` observations from the selected iPhone
/// publishers using inverse-variance (confidence + reprojection RMSE, plus
/// reported per-axis uncertainty when available) weighting.
///
/// Heading is averaged via circular weighted mean (`atan2(sum(w*sin(h)), sum(w*cos(h)))`)
/// so ±π wraparound is always exact.
pub(crate) fn fuse_cameras(
    cameras: &BTreeMap<String, Camera>,
    selected: &[String],
) -> Option<FusedRobotPose> {
    let unique = normalize_selection(selected);
    let total_selected = unique.len();
    if total_selected == 0 {
        return None;
    }

    let entries: Vec<(&str, &RobotReference)> = unique
        .iter()
        .filter_map(|id| {
            let camera = cameras.get(id)?;
            // `current_reference()` enforces `received.elapsed() < STALE_AFTER`.
            let reference = camera.current_reference()?;
            is_usable(reference).then_some((id.as_str(), reference))
        })
        .collect();

    fuse_references(entries, total_selected)
}

/// Pure observation fusion over `(publisher_id, RobotReference)` pairs.
pub(crate) fn fuse_references<'a>(
    observations: impl IntoIterator<Item = (&'a str, &'a RobotReference)>,
    total_selected: usize,
) -> Option<FusedRobotPose> {
    let usable: Vec<(&'a str, &'a RobotReference)> = observations
        .into_iter()
        .filter(|(_, r)| is_usable(r))
        .take(MAX_CAMERAS)
        .collect();
    if usable.is_empty() {
        return None;
    }

    let use_xy_std = usable
        .iter()
        .all(|(_, r)| valid_std(r.uncertainty.x_std_m) && valid_std(r.uncertainty.y_std_m));
    let use_h_std = usable
        .iter()
        .all(|(_, r)| valid_std(r.uncertainty.heading_std_rad));

    let mut sum_wx = 0.0_f64;
    let mut sum_wy = 0.0_f64;
    let mut sum_wh = 0.0_f64;
    let mut sum_wq = 0.0_f64;

    let mut x_num = 0.0_f64;
    let mut y_num = 0.0_f64;
    let mut sin_num = 0.0_f64;
    let mut cos_num = 0.0_f64;
    let mut conf_num = 0.0_f64;
    let mut rmse_num = 0.0_f64;

    let mut best_heading = (0.0_f64, 0.0_f64);
    let mut contributors = Vec::with_capacity(usable.len());

    for (publisher, reference) in usable {
        let q = quality_weight(reference);
        let wx = if use_xy_std {
            let sx = reference.uncertainty.x_std_m.unwrap().max(MIN_STD_M);
            q / (sx * sx)
        } else {
            q
        };
        let wy = if use_xy_std {
            let sy = reference.uncertainty.y_std_m.unwrap().max(MIN_STD_M);
            q / (sy * sy)
        } else {
            q
        };
        let wh = if use_h_std {
            let sh = reference
                .uncertainty
                .heading_std_rad
                .unwrap()
                .max(MIN_STD_RAD);
            q / (sh * sh)
        } else {
            q
        };

        let h = f64::from(reference.heading_rad);
        x_num += wx * f64::from(reference.x_m);
        y_num += wy * f64::from(reference.y_m);
        sin_num += wh * h.sin();
        cos_num += wh * h.cos();
        conf_num += q * f64::from(reference.confidence);
        rmse_num += q * f64::from(reference.reprojection_rmse_px);

        sum_wx += wx;
        sum_wy += wy;
        sum_wh += wh;
        sum_wq += q;

        if wh >= best_heading.0 {
            best_heading = (wh, h);
        }
        contributors.push(publisher.to_owned());
    }

    if sum_wx <= 0.0 || sum_wy <= 0.0 || sum_wh <= 0.0 || sum_wq <= 0.0 {
        return None;
    }

    let x_m = (x_num / sum_wx) as f32;
    let y_m = (y_num / sum_wy) as f32;
    let heading_rad = if sin_num.hypot(cos_num) > 1e-9 {
        sin_num.atan2(cos_num) as f32
    } else {
        best_heading.1 as f32
    };
    let confidence = ((conf_num / sum_wq) as f32).clamp(0.0, 1.0);
    let reprojection_rmse_px = ((rmse_num / sum_wq) as f32).max(0.0);

    Some(FusedRobotPose {
        x_m,
        y_m,
        heading_rad,
        confidence,
        reprojection_rmse_px,
        contributors,
        total_selected: total_selected.max(1),
    })
}

fn is_usable(reference: &RobotReference) -> bool {
    reference.x_m.is_finite()
        && reference.y_m.is_finite()
        && reference.heading_rad.is_finite()
        && reference.confidence.is_finite()
        && reference.confidence > 0.0
        && reference.reprojection_rmse_px.is_finite()
        && reference.reprojection_rmse_px >= 0.0
}

fn valid_std(value: Option<f64>) -> bool {
    value.is_some_and(|v| v.is_finite() && v > 0.0)
}

fn quality_weight(reference: &RobotReference) -> f64 {
    let conf = f64::from(reference.confidence).clamp(1e-3, 1.0);
    let rmse = f64::from(reference.reprojection_rmse_px).max(0.0);
    conf / (rmse * rmse + RMSE_FLOOR_PX * RMSE_FLOOR_PX)
}
