mod intent;
mod overlays;
mod recorded_pose;
mod trail;

pub use ozton_analysis::project::Config;
pub use ozton_scene::{field::Piece as DynamicPiece, simulation::TruthPose3D};
pub(crate) use trail::Trail;

use crate::{
    log::{Row, Session},
    render3d::*,
};
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FieldLayout {
    Match,
    Skills,
    Empty,
}
impl FieldLayout {
    pub fn label(self) -> &'static str {
        match self {
            Self::Match => "Match",
            Self::Skills => "Skills",
            Self::Empty => "Perimeter only",
        }
    }
}
#[derive(Clone, Copy)]
pub struct Pose {
    pub x: f32,
    pub y: f32,
    pub(crate) h: f32,
}
impl Pose {
    fn read(row: &Row) -> Option<Self> {
        ozton_scene::poses::Pose::read(row).map(Into::into)
    }
    fn read_start(row: &Row) -> Option<Self> {
        ozton_scene::poses::Pose::read_start(row).map(Into::into)
    }
    fn at(self, right: f32, forward: f32, height: f32, cfg: &Config) -> Vec3 {
        let a = if cfg.clockwise_heading {
            self.h
        } else {
            -self.h
        };
        let (s, c) = a.sin_cos();
        ground(
            self.x + right * c + forward * s,
            self.y - right * s + forward * c,
            height,
        )
    }
    fn world_transform(self, cfg: &Config) -> Mat4 {
        self.transform(cfg.clockwise_heading)
    }
    pub(crate) fn transform(self, clockwise_heading: bool) -> Mat4 {
        let yaw = if clockwise_heading { -self.h } else { self.h };
        Mat4::from_translation(ground(self.x, self.y, 0.0)) * Mat4::from_rotation_y(yaw)
    }
}
pub fn ground(x: f32, y: f32, h: f32) -> Vec3 {
    vec3(x, h, -y)
}
pub fn path_color(i: usize) -> Color {
    // Harmonized palette aligned with the Ozton design specification.
    [
        Color::new(0.96, 0.77, 0.09, 1.0), // Estimated position
        Color::new(0.95, 0.60, 0.23, 1.0), // Amber (odometry)
        Color::new(0.31, 0.75, 0.38, 1.0), // Green (prediction)
        Color::new(0.84, 0.42, 0.92, 1.0), // Orchid (candidate)
        Color::new(0.33, 0.80, 0.91, 1.0), // Cyan (path tick)
        Color::new(0.98, 0.49, 0.72, 1.0), // Rose
    ][i % 6]
}
pub const POSES: [&str; 5] = [
    "ROBOT_POSE [source=robot]",
    "LOCALIZATION_POSE [source=odometry]",
    "LOCALIZATION_POSE [source=prediction]",
    "LOCALIZATION_POSE [source=candidate]",
    "PATH_TICK",
];
pub const NAMES: [&str; 5] = [
    "Estimate",
    "Odometry",
    "Prediction",
    "Candidate",
    "Path tick",
];
fn field_latest<'a>(s: &'a Session, stream: &str, t: f64, registration: &Row) -> Option<&'a Row> {
    let indices = s.streams.get(stream)?;
    let end = indices.partition_point(|&i| s.rows[i].time.is_some_and(|v| v <= t));
    let next = s
        .streams
        .get("LOCALIZATION_REGISTER")
        .and_then(|rows| {
            rows.iter()
                .map(|&i| &s.rows[i])
                .find(|r| r.line > registration.line)
        })
        .map_or(usize::MAX, |r| r.line);
    indices[..end]
        .iter()
        .rev()
        .map(|&i| &s.rows[i])
        .find(|row| {
            row.line > registration.line
                && row.line < next
                && row
                    .time
                    .is_some_and(|v| v >= registration.time.unwrap_or(0.0))
        })
}
impl From<ozton_scene::poses::Pose> for Pose {
    fn from(p: ozton_scene::poses::Pose) -> Self {
        Self {
            x: p.x,
            y: p.y,
            h: p.h,
        }
    }
}
pub(crate) fn registered_estimate(s: &Session, t: f64) -> Option<Pose> {
    ozton_scene::poses::registered_estimate(s, t).map(Into::into)
}
pub fn estimate_at(s: &Session, t: f64) -> Option<Pose> {
    ozton_scene::poses::estimate_at(s, t).map(Into::into)
}
pub fn range_color(index: &str) -> Color {
    match index {
        "0" => Color::new(0.88, 0.29, 0.33, 1.0),
        "1" => Color::new(0.31, 0.75, 0.38, 1.0),
        "2" => Color::new(0.33, 0.80, 0.91, 1.0),
        "3" => Color::new(0.96, 0.77, 0.09, 1.0),
        _ => Color::new(0.84, 0.42, 0.92, 1.0),
    }
}
mod camera;
pub use camera::{set_camera_scale, wheel_zoom};
pub(crate) mod field_picking;
pub(crate) use field_picking::FieldPickTarget;
pub(crate) mod placement;
pub(crate) use placement::{draw_start_placement, PlacementPart, PlacementState};
mod field;
pub(crate) use field::draw_judgments;
#[cfg(test)]
mod tests;
pub use field::draw_field;
use field::{draw_field_maybe_dynamic, draw_moving_fixtures};
mod chassis;
use chassis::{chassis, outline};
mod world;
use world::{chassis_3d, draw_rotated_box};
mod simulation;
pub(crate) use simulation::draw_sim;
fn ellipse(p: Pose, xx: f64, xy: f64, yy: f64) {
    if xx < 0.0 || yy < 0.0 || xx * yy < xy * xy {
        return;
    }
    let a = 0.5 * (2.0 * xy).atan2(xx - yy);
    let d = ((xx - yy).powi(2) + 4.0 * xy * xy).sqrt();
    let r1 = 2.0 * ((xx + yy + d) / 2.0).max(0.0).sqrt();
    let r2 = 2.0 * ((xx + yy - d) / 2.0).max(0.0).sqrt();
    overlays::ellipse(
        ground(p.x, p.y, 0.016),
        r1 as f32,
        r2 as f32,
        a as f32,
        Color::new(0.84, 0.42, 0.92, 0.90),
    );
}
pub(crate) struct Overlays<'a> {
    pub layers: &'a [bool; 5],
    pub ranges: bool,
    pub reference: bool,
}

pub(crate) fn draw(
    s: &Session,
    cfg: &Config,
    trail: Trail,
    overlays: Overlays<'_>,
    assets: Option<&crate::models::Assets>,
    robot_model: Option<&crate::models::RobotModel>,
    layout: FieldLayout,
) {
    draw_inner(
        s,
        cfg,
        trail,
        overlays.layers,
        overlays.ranges,
        overlays.reference,
        assets,
        robot_model,
        layout,
        None,
        true,
        estimate_at(s, trail.cursor),
    );
}

fn range_mount_for_index<'a>(
    s: &Session,
    cfg: &'a Config,
    k: &str,
    t: f64,
    reg: &Row,
) -> Option<&'a ozton_analysis::project::Mount> {
    let suffix = format!(" index={k}]");
    let port = s
        .streams
        .keys()
        .filter(|name| name.starts_with("DISTANCE_PACKET [") && name.ends_with(&suffix))
        .find_map(|name| {
            field_latest(s, name, t, reg)
                .or_else(|| {
                    s.streams
                        .get(name)
                        .and_then(|ids| ids.first().map(|&i| &s.rows[i]))
                })
                .and_then(|row| row.num("port"))
                .map(|p| p.round() as u8)
        });
    if let Some(port) = port {
        if let Some(mount) = cfg.sensors.values().find(|m| m.port == Some(port)) {
            return Some(mount);
        }
    }
    cfg.sensors.get(k)
}

#[allow(clippy::too_many_arguments)]
fn draw_inner(
    s: &Session,
    cfg: &Config,
    trail: Trail,
    layers: &[bool; 5],
    ranges: bool,
    reference: bool,
    assets: Option<&crate::models::Assets>,
    robot_model: Option<&crate::models::RobotModel>,
    layout: FieldLayout,
    dynamic_pieces: Option<&[DynamicPiece]>,
    draw_estimate_chassis: bool,
    estimate: Option<Pose>,
) {
    let t = trail.cursor;
    let reg = s.latest("LOCALIZATION_REGISTER", t);
    if let Some(assets) = assets {
        draw_field_maybe_dynamic(cfg, assets, layout, dynamic_pieces);
    }
    // An unregistered pose is local odometry, not a position on the field.
    let Some(reg) = reg else {
        if layers[0] {
            recorded_pose::Source(ozton_scene::poses::Source::Camera).draw(
                s,
                cfg,
                trail,
                robot_model,
            );
            recorded_pose::Source(ozton_scene::poses::Source::Fusion).draw(
                s,
                cfg,
                trail,
                robot_model,
            );
        }
        return;
    };
    let registered_time = reg.time.unwrap_or(0.0);
    let next_registration = s
        .streams
        .get("LOCALIZATION_REGISTER")
        .and_then(|indices| {
            indices
                .iter()
                .map(|&i| &s.rows[i])
                .find(|r| r.line > reg.line)
        })
        .map_or(usize::MAX, |r| r.line);
    for (i, k) in POSES.iter().enumerate() {
        if !layers[i] {
            continue;
        }
        let stream = if i == 0 {
            [*k, "MOTION_STEP", "PATH_TICK"]
                .into_iter()
                .find(|key| field_latest(s, key, t, reg).is_some())
                .unwrap_or(k)
        } else {
            k
        };
        trail.draw_registered(s, stream, i, reg, next_registration);
        if i != 0 {
            if let Some(p) = field_latest(s, k, t, reg)
                .filter(|r| r.time.is_some_and(|v| t - v < 0.5))
                .and_then(Pose::read)
            {
                outline(p, cfg, 0.025 + i as f32 * 0.005, path_color(i), false);
            }
        }
    }
    if reference {
        intent::draw(s, t, reg);
        // Draw the firmware's reference, not a fit to the measured trace.
        if let Some(id) = s.active_path_id(t) {
            let samples = s.path_samples(id);
            let pts: Vec<Vec3> = samples
                .into_iter()
                .filter(|r| r.line > reg.line && r.line < next_registration)
                .filter_map(Pose::read)
                .map(|p| ground(p.x, p.y, 0.055))
                .collect();
            let ref_col = Color::new(0.95, 0.96, 0.98, 0.90);
            overlays::dashed_polyline(&pts, 0.048, 0.032, 2.2, ref_col);
            if let Some(&end) = pts.last() {
                overlays::target_ring(end, 0.036, ref_col);
            }
        }
    }
    let start = Pose::read_start(reg);
    if let Some(p) = start {
        let start_col = Color::new(0.31, 0.75, 0.38, 0.85);
        outline(p, cfg, 0.03, start_col, false);
        overlays::target_ring(ground(p.x, p.y, 0.03), 0.032, start_col);
    }
    if let Some(p) = estimate {
        if draw_estimate_chassis {
            if let Some(model) = robot_model {
                model.draw_recorded(
                    p.world_transform(cfg),
                    ozton_analysis::mechanism_playback::at(s, t),
                );
                chassis::center_markers(p, cfg);
            } else {
                chassis(p, cfg, None);
            }
            outline(p, cfg, 0.008, Color::new(0.95, 0.96, 0.98, 0.95), true);
        } else {
            outline(p, cfg, 0.018, Color::new(0.96, 0.77, 0.09, 0.90), false);
        }
        if let Some(r) = field_latest(s, "VELOCITY_UNCERTAINTY", t, reg)
            .filter(|r| r.time.is_some_and(|v| t - v < 0.5))
        {
            if let (Some(xx), Some(xy), Some(yy)) =
                (r.num("cov_xx_m2"), r.num("cov_xy_m2"), r.num("cov_yy_m2"))
            {
                ellipse(p, xx, xy, yy);
            }
        }
        if let Some(r) =
            field_latest(s, "LOCALIZATION", t, reg).filter(|r| r.time.is_some_and(|v| t - v < 0.5))
        {
            if let (Some(f), Some(v)) = (r.num("forward_mps"), r.num("lateral_mps")) {
                overlays::arrow(
                    p.at(0.0, 0.0, 0.045, cfg),
                    p.at(v as f32 * 0.25, f as f32 * 0.25, 0.045, cfg),
                    2.6,
                    0.068,
                    Color::new(0.96, 0.77, 0.09, 0.96),
                );
            }
        }
        if ranges {
            let mut indices: Vec<String> = (0..cfg.sensors.len()).map(|i| i.to_string()).collect();
            for k in cfg.sensors.keys() {
                if !indices.contains(k) {
                    indices.push(k.clone());
                }
            }
            for k in indices {
                let owned;
                let stream: &str = match k.as_str() {
                    "0" => "LOCALIZATION_RANGE [index=0]",
                    "1" => "LOCALIZATION_RANGE [index=1]",
                    "2" => "LOCALIZATION_RANGE [index=2]",
                    "3" => "LOCALIZATION_RANGE [index=3]",
                    other => {
                        owned = format!("LOCALIZATION_RANGE [index={other}]");
                        &owned
                    }
                };
                let Some(m) = range_mount_for_index(s, cfg, k.as_str(), t, reg) else {
                    continue;
                };
                let Some(r) = field_latest(s, stream, t, reg) else {
                    continue;
                };
                let Some(acquisition) = r
                    .num("sample_ms")
                    .map(|ms| s.sample_time(ms))
                    .filter(|v| *v >= registered_time && *v <= t && t - *v <= cfg.range_max_age_s)
                else {
                    continue;
                };
                let Some(sensor_pose) = estimate_at(s, acquisition) else {
                    continue;
                };
                let bearing = m.bearing_deg.to_radians();
                let origin = sensor_pose.at(m.right_m, m.forward_m, m.height_m, cfg);
                // Raw measured range only. No raycast, prediction, clipping or snapped endpoints.
                if let Some(d) = r.num("distance_m").filter(|d| *d > 0.0) {
                    let endpoint = sensor_pose.at(
                        m.right_m - bearing.sin() * d as f32,
                        m.forward_m + bearing.cos() * d as f32,
                        m.height_m,
                        cfg,
                    );
                    let c = range_color(&k);
                    overlays::range_beam(origin, endpoint, c);
                }
            }
        }
        if let Some(r) =
            field_latest(s, "MCL", t, reg).filter(|r| r.time.is_some_and(|v| t - v < 0.5))
        {
            if let (Some(x), Some(y)) = (r.num("candidate_x_m"), r.num("candidate_y_m")) {
                let mcl_col = Color::new(0.84, 0.42, 0.92, 0.92);
                let a = ground(p.x, p.y, 0.035);
                let b = ground(x as f32, y as f32, 0.035);
                overlays::dashed_polyline(&[a, b], 0.036, 0.024, 1.8, mcl_col);
                overlays::target_ring(b, 0.032, mcl_col);
            }
        }
    }
}

pub fn draw_live_robot(
    [x, y, h]: [f32; 3],
    cfg: &Config,
    robot_model: Option<&crate::models::RobotModel>,
) {
    chassis(Pose { x, y, h }, cfg, robot_model);
}

pub fn draw_setup(
    cfg: &Config,
    robot_model: Option<&crate::models::RobotModel>,
    highlight_occurrence: Option<&[String]>,
) {
    let p = Pose {
        x: 0.0,
        y: 0.0,
        h: 0.0,
    };
    if let (Some(model), Some(occ)) = (robot_model, highlight_occurrence) {
        model.draw_highlighted(p.world_transform(cfg), Some(occ));
        outline(p, cfg, 0.008, Color::new(0.95, 0.96, 0.98, 0.95), true);
        chassis::center_markers(p, cfg);
    } else {
        chassis(p, cfg, robot_model);
    }
    if robot_model.is_none() {
        outline(p, cfg, 0.008, Color::new(0.95, 0.96, 0.98, 0.95), true);
    }
    // Crisp 3D RGB Tracking Origin triad (Right = Red, Forward = Green, Up = Blue)
    let origin = ground(0.0, 0.0, 0.004);
    let axis_len = 0.14_f32;
    overlays::arrow(
        origin,
        ground(axis_len, 0.0, 0.004),
        2.0,
        0.028,
        Color::new(0.88, 0.25, 0.29, 0.92),
    );
    overlays::arrow(
        origin,
        ground(0.0, axis_len, 0.004),
        2.0,
        0.028,
        Color::new(0.31, 0.75, 0.38, 0.92),
    );
    overlays::arrow(
        origin,
        ground(0.0, 0.0, 0.004 + axis_len),
        2.0,
        0.028,
        Color::new(0.30, 0.48, 0.94, 0.92),
    );
    for (index, m) in &cfg.sensors {
        let a = m.bearing_deg.to_radians();
        let start = p.at(m.right_m, m.forward_m, m.height_m, cfg);
        let end = p.at(
            m.right_m - a.sin() * 0.18,
            m.forward_m + a.cos() * 0.18,
            m.height_m,
            cfg,
        );
        let c = range_color(index);
        overlays::arrow(start, end, 2.0, 0.044, c);
        overlays::dot(start, 7.0, c, true);
        overlays::dot(start, 2.8, Color::new(0.08, 0.09, 0.12, 0.92), false);
    }
}
