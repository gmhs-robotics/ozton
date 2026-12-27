//! Live and offline multi-iPhone pose fusion across simultaneous companion publishers.
use std::{
    collections::{BTreeMap, HashSet},
    fs::File,
    path::{Path, PathBuf},
};

use ozton_analysis::{
    log,
    pose_comparison::{self, Alignment, FusionOptions, Recording},
};

use super::{Camera, RobotReference, MAX_CAMERAS};

/// Minimum reprojection RMSE (in pixels) used as a variance floor so zero-pixel
/// reports do not produce unbounded weights.
const RMSE_FLOOR_PX: f64 = 0.5;
const MIN_STD_M: f64 = 0.005;
const MIN_STD_RAD: f64 = 0.005;

/// Default diagonal measurement variance per single camera recording when
/// combining synchronized multi-iPhone `.log` recordings offline.
const CAMERA_POS_VAR_M2: f64 = 0.02 * 0.02;
const CAMERA_HEADING_VAR_RAD2: f64 = 0.035 * 0.035;
const OFFLINE_FUSION_MAX_GAP_S: f64 = 0.25;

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

/// Pairwise-fuse 2 or more synchronized iPhone `.log` recordings into a single
/// fused `.log` recording using [`ozton_analysis::pose_comparison::fuse_to_recording`].
pub(crate) fn fuse_recordings(
    paths: &[PathBuf],
    output_dir: &Path,
) -> Result<PathBuf, crate::HubError> {
    if paths.len() < 2 {
        return Err("At least two saved camera recordings are required to fuse".into());
    }
    std::fs::create_dir_all(output_dir)
        .map_err(|e| format!("Could not prepare output dir: {e}"))?;

    let mut current_path = paths[0].clone();
    let mut current_source = "camera";
    let mut temp_files: Vec<PathBuf> = Vec::new();

    for (idx, next_path) in paths.iter().enumerate().skip(1) {
        let is_final = idx + 1 == paths.len();
        let out_path = if is_final {
            output_dir.join(crate::workspaces::field::capture_name("fused"))
        } else {
            let tmp = output_dir.join(crate::workspaces::field::capture_name("fused-stage"));
            temp_files.push(tmp.clone());
            tmp
        };

        let left_sessions = log::parse(
            File::open(&current_path)
                .map_err(|e| format!("Could not open {}: {e}", current_path.display()))?,
        )
        .map_err(|e| format!("Could not parse {}: {e}", current_path.display()))?;
        let right_sessions = log::parse(
            File::open(next_path)
                .map_err(|e| format!("Could not open {}: {e}", next_path.display()))?,
        )
        .map_err(|e| format!("Could not parse {}: {e}", next_path.display()))?;

        let left_session = left_sessions
            .first()
            .ok_or_else(|| format!("Recording {} has no sessions", current_path.display()))?;
        let right_session = right_sessions
            .first()
            .ok_or_else(|| format!("Recording {} has no sessions", next_path.display()))?;

        let left_path_str = current_path.to_string_lossy();
        let right_path_str = next_path.to_string_lossy();
        let left_rec = Recording {
            path: &left_path_str,
            session_index: 0,
            session: left_session,
            source: current_source,
        };
        let right_rec = Recording {
            path: &right_path_str,
            session_index: 0,
            session: right_session,
            source: "camera",
        };

        let alignment = aligned_camera_origins(left_session, right_session);
        // Scale left variance & covariance-intersection weight by number of cameras already fused.
        let fused_count = idx as f64;
        let left_weight = fused_count / (fused_count + 1.0);
        let options = FusionOptions {
            left_variance: [
                CAMERA_POS_VAR_M2 / fused_count,
                CAMERA_POS_VAR_M2 / fused_count,
                CAMERA_HEADING_VAR_RAD2 / fused_count,
            ],
            right_variance: [
                CAMERA_POS_VAR_M2,
                CAMERA_POS_VAR_M2,
                CAMERA_HEADING_VAR_RAD2,
            ],
            left_weight,
            offset: 0,
            limit: 1,
        };

        if let Err(err) = pose_comparison::fuse_to_recording(
            left_rec,
            right_rec,
            alignment,
            OFFLINE_FUSION_MAX_GAP_S,
            options,
            &out_path,
        ) {
            for tmp in temp_files {
                let _ = std::fs::remove_file(tmp);
            }
            return Err(err.into());
        }

        current_path = out_path;
        current_source = "fusion";
    }

    for tmp in temp_files {
        let _ = std::fs::remove_file(tmp);
    }
    Ok(current_path)
}

/// Align two synchronized Unix-microsecond iPhone recordings to their common wall-clock epoch.
fn aligned_camera_origins(left: &log::Session, right: &log::Session) -> Alignment {
    let common_ms = left.origin.max(right.origin);
    let left_s = ((common_ms - left.origin) / 1000.0).max(0.0);
    let right_s = ((common_ms - right.origin) / 1000.0).max(0.0);
    Alignment::ElapsedOrigins { left_s, right_s }
}
