mod intent {
    //! Direct motion references. A point command specifies an endpoint, not a planned spline.
    use super::{floor, ground, overlays, Color, Row, Session};

    pub(super) fn draw(session: &Session, t: f64, registration: &Row) {
        for row in session.rows_between("MOTION_TARGET", registration.time.unwrap_or_default(), t) {
            if row.line > registration.line {
                draw_command(row);
            }
        }
    }

    fn draw_command(row: &Row) -> Option<()> {
        let x = row.num("start_x_m")? as f32;
        let y = row.num("start_y_m")? as f32;
        let start = floor(x, y);
        let h = row.num("target_heading_rad")? as f32;
        let ref_col = Color::new(0.95, 0.96, 0.98, 0.90);
        if matches!(row.text("command"), "turn" | "turn_to_point" | "swing") {
            overlays::arrow(
                start,
                start + ground(-h.sin(), h.cos(), 0.) * 0.20,
                2.2,
                0.056,
                ref_col,
            );
            return Some(());
        }
        let end = floor(row.num("target_x_m")? as f32, row.num("target_y_m")? as f32);
        let sweep = row.num("sweep_rad")? as f32;
        let radius = row.num("radius_m")? as f32 * sweep.signum();
        let h0 = row.num("start_heading_rad")? as f32;
        let point = |fraction: f32| {
            if radius == 0.0 {
                return start.lerp(end, fraction);
            }
            let angle = h0 + sweep * fraction;
            start + ground(angle.cos() - h0.cos(), angle.sin() - h0.sin(), 0.) * radius
        };
        let length = start.distance(end).max((sweep * radius).abs());
        let count = (length / 0.03).ceil().clamp(1., 512.) as usize;
        let pts: Vec<_> = (0..=count)
            .map(|i| point(i as f32 / count as f32))
            .collect();
        overlays::dashed_polyline(&pts, 0.048, 0.032, 2.2, ref_col);
        overlays::target_ring(end, 0.034, ref_col);
        Some(())
    }
}
mod overlays;
mod recorded_pose {
    //! Field poses from camera observations and offline fusion.
    use ozton_scene::poses::{Source as Stream, MAX_AGE_S};

    use super::{floor, overlays, Config, Pose, Session, Trail};
    use crate::render3d::Color;

    #[derive(Clone, Copy)]
    pub(super) struct Source(pub Stream);
    impl Source {
        fn color(self) -> Color {
            match self.0 {
                Stream::Camera => Color::new(0.33, 0.80, 0.91, 1.0),
                Stream::Fusion => Color::new(0.95, 0.60, 0.23, 1.0),
            }
        }

        pub(super) fn draw(
            self,
            session: &Session,
            cfg: &Config,
            trail: Trail,
            model: Option<&crate::models::RobotModel>,
            scene: &ozton_scene::resolution::Scene<'_>,
            gizmos: super::Gizmos,
        ) {
            if gizmos.layers[0] {
                let mut previous = None;
                for (at, row) in trail.rows(session, self.0.stream()) {
                    let Some(position) = self.0.pose(row).map(Pose::from) else {
                        previous = None;
                        continue;
                    };
                    let identity = (
                        row.value("lock_id"),
                        row.value("tag_id"),
                        row.value("segment"),
                    );
                    if let Some((prior_time, prior_identity, other)) = previous {
                        let other: Pose = other;
                        if at - prior_time <= MAX_AGE_S && identity == prior_identity {
                            let is_future = at > trail.cursor;
                            overlays::stroke(
                                floor(other.x, other.y),
                                floor(position.x, position.y),
                                if is_future { 1.4 } else { 2.2 },
                                trail.color(at, self.color()),
                                !is_future,
                            );
                        }
                    }
                    previous = Some((at, identity, position));
                }
            }
            if let Some(position) = scene
                .primary
                .as_ref()
                .ok()
                .filter(|s| s.evidence.channel == self.0.stream())
                .map(|s| Pose::from(s.value))
            {
                if let Some(model) = model {
                    model.draw_resolved(position.world_transform(cfg), scene);
                }
                if gizmos.centers {
                    super::chassis::center_markers(position, cfg);
                }
                if gizmos.outline {
                    super::outline(position, cfg, self.color(), false);
                }
            }
        }
    }
}
mod trail;

pub use ozton_analysis::project::Config;
pub use ozton_scene::{field::Piece as DynamicPiece, simulation::TruthPose3D};
pub use ozton_workspace::field::FieldLayout;
pub(crate) use trail::Trail;

use crate::{
    log::{Row, Session},
    render3d::*,
};
#[derive(Clone, Copy)]
pub struct Pose {
    pub x: f32,
    pub y: f32,
    pub(crate) h: f32,
}
impl Pose {
    fn from_truth(pose: TruthPose3D, clockwise: bool) -> Self {
        Self {
            x: pose.x,
            y: pose.y,
            h: if clockwise {
                -pose.heading
            } else {
                pose.heading
            },
        }
    }

    fn read(row: &Row) -> Option<Self> {
        ozton_scene::poses::Pose::read(row).map(Into::into)
    }
    fn at(self, right: f32, forward: f32, cfg: &Config) -> Vec3 {
        let a = if cfg.clockwise_heading {
            self.h
        } else {
            -self.h
        };
        let (s, c) = a.sin_cos();
        floor(
            self.x + right * c + forward * s,
            self.y - right * s + forward * c,
        )
    }
    fn world_transform(self, cfg: &Config) -> Mat4 {
        self.transform(cfg.clockwise_heading)
    }
    pub(crate) fn transform(self, clockwise_heading: bool) -> Mat4 {
        ozton_scene::poses::Pose {
            x: self.x,
            y: self.y,
            h: self.h,
        }
        .transform(clockwise_heading)
    }
}
// A millimetre clears the tile depth buffer without visible parallax between layers.
pub(crate) const FLOOR_Y: f32 = 0.001;

pub(crate) fn floor(x: f32, y: f32) -> Vec3 {
    ground(x, y, FLOOR_Y)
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
pub(crate) mod field_picking;
pub(crate) use field_picking::FieldPickTarget;
pub(crate) mod placement;
pub(crate) use placement::{draw_start_placement, PlacementPart, PlacementState};
mod field;
pub use field::draw_field;
pub(crate) use field::{draw_judgments, draw_obstacles, FieldState};
mod chassis {
    use super::*;

    pub(super) fn outline(p: Pose, cfg: &Config, c: Color, primary: bool) {
        overlays::footprint(
            |right, forward| p.at(right, forward, cfg),
            cfg.robot_center_right_m,
            cfg.robot_center_forward_m,
            cfg.robot_width_m / 2.0,
            cfg.robot_length_m / 2.0,
            c,
            primary,
        );
    }
    pub(super) fn center_markers(p: Pose, cfg: &Config) {
        let center = p.at(cfg.robot_center_right_m, cfg.robot_center_forward_m, cfg);
        let origin = p.at(0.0, 0.0, cfg);
        let show_offset =
            (cfg.robot_center_right_m.abs() > 1e-4) || (cfg.robot_center_forward_m.abs() > 1e-4);
        overlays::center_markers(origin, center, show_offset);
    }
    pub(super) fn chassis(
        p: Pose,
        cfg: &Config,
        robot_model: Option<&crate::models::RobotModel>,
        gizmos: Gizmos,
        motion: Option<&ozton_scene::reconstruction::Frame>,
    ) {
        if let Some(model) = robot_model {
            let world = p.world_transform(cfg);
            model.draw_sim_in_frame(world, motion.map(|f| &f.bodies), world, None);
            if gizmos.outline {
                outline(p, cfg, Color::new(0.95, 0.96, 0.98, 0.95), true);
            }
            if gizmos.centers {
                center_markers(p, cfg);
            }
        }
    }
}
use chassis::{chassis, outline};
mod world;
use world::draw_rotated_box;
mod simulation {
    use super::*;

    #[allow(clippy::too_many_arguments)]
    pub(crate) fn draw(
        s: Option<&Session>,
        cfg: &Config,
        trail: Trail,
        gizmos: Gizmos,
        assets: Option<&crate::models::Assets>,
        robot_model: Option<&crate::models::RobotModel>,
        field: &FieldState<'_>,
        scene: &ozton_scene::resolution::Scene<'_>,
        history: Option<&Session>,
    ) {
        let primary = scene.primary.as_ref().ok();
        let truth = scene
            .truth
            .as_ref()
            .ok()
            .filter(|_| {
                primary.is_some_and(|p| {
                    p.evidence.channel == ozton_scene::simulation::TRUTH_POSE_STREAM
                })
            })
            .map(|t| t.value);
        let estimate = if truth.is_some() {
            scene.estimate.as_ref().ok()
        } else {
            primary
        }
        .map(|e| Pose::from(e.value));
        if let Some(assets) = assets {
            field.draw(assets);
            draw_obstacles(cfg);
        }
        if let Some(session) = s {
            draw_inner(
                session,
                history.unwrap_or(session),
                cfg,
                trail,
                gizmos,
                robot_model.filter(|_| truth.is_none()),
                scene,
                truth.is_none(),
                estimate,
            );
        }
        if let Some(score) = field.score.filter(|_| gizmos.judgments) {
            field::draw_judgments(&score.referee.findings);
        }
        let Some(truth) = truth else {
            return;
        };
        // Draw true physics trail in bright cyan
        let trail_color = Color::new(0.15, 0.95, 0.85, 0.95);
        if let Some(session) = s.filter(|_| gizmos.layers[0]) {
            trail.draw_simulation(session, trail_color);
        }

        // Draw actual robot CAD model & articulated mechanisms at the TRUE simulated 3D pose
        {
            let pose_3d = truth.pose;
            let world = pose_3d.world_transform();
            if let Some(model) = robot_model {
                model.draw_resolved(world, scene);
            }
            let footprint = Pose::from_truth(pose_3d, cfg.clockwise_heading);
            if gizmos.centers {
                chassis::center_markers(footprint, cfg);
            }
            let contact = truth.colliding && gizmos.collisions;
            if gizmos.outline || contact {
                let ring = if contact {
                    Color::new(0.88, 0.25, 0.29, 0.95)
                } else {
                    trail_color
                };
                outline(footprint, cfg, ring, true);
            }
            if gizmos.estimate {
                if let (Some(model), Some(pose)) = (robot_model, estimate) {
                    // Only shift the planar pose. Keep the simulated height, tilt and joint angles.
                    let actual = Mat4::from_translation(ground(pose_3d.x, pose_3d.y, 0.0))
                        * Mat4::from_rotation_y(pose_3d.heading);
                    let shift = pose.world_transform(cfg) * actual.inverse();
                    let motion = scene.motion.as_ref().ok().map(|m| &m.value);
                    model.draw_sim_in_frame(
                        shift * world,
                        motion.map(|m| m.bodies.as_ref()),
                        motion.map_or(shift, |m| shift * world * m.to_chassis),
                        Some(Color { a: 0.22, ..YELLOW }),
                    );
                }
            }
        }
    }
}
pub(crate) use simulation::draw;
fn ellipse(p: Pose, xx: f64, xy: f64, yy: f64) {
    if xx < 0.0 || yy < 0.0 || xx * yy < xy * xy {
        return;
    }
    let a = 0.5 * (2.0 * xy).atan2(xx - yy);
    let d = ((xx - yy).powi(2) + 4.0 * xy * xy).sqrt();
    let r1 = 2.0 * ((xx + yy + d) / 2.0).max(0.0).sqrt();
    let r2 = 2.0 * ((xx + yy - d) / 2.0).max(0.0).sqrt();
    overlays::ellipse(
        floor(p.x, p.y),
        r1 as f32,
        r2 as f32,
        a as f32,
        Color::new(0.84, 0.42, 0.92, 0.90),
    );
}
mod gizmos {
    //! Per-viewport visual aids. The empty set keeps the scene and scoring intact.
    #[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
    pub(crate) struct Gizmos {
        pub outline: bool,
        pub collisions: bool,
        pub centers: bool,
        pub placement: bool,
        pub start: bool,
        pub estimate: bool,
        pub velocity: bool,
        pub uncertainty: bool,
        pub candidate: bool,
        pub particles: bool,
        pub ranges: bool,
        pub reference: bool,
        pub layers: [bool; 5],
        pub full_trail: bool,
        pub future: bool,
        pub judgments: bool,
        pub labels: bool,
        pub controls: bool,
        pub cube: bool,
        pub grid: bool,
    }

    impl Gizmos {
        pub fn simulation() -> Self {
            Self {
                outline: true,
                placement: true,
                controls: true,
                cube: true,
                grid: true,
                ..Self::default()
            }
        }

        pub fn replay() -> Self {
            Self {
                start: true,
                layers: [true, false, false, false, false],
                reference: true,
                ..Self::simulation()
            }
        }
    }

    #[cfg(test)]
    mod tests {
        use super::*;
        use crate::replay::Replay;

        #[test]
        fn simulated_footprints_ignore_chassis_height_and_tilt() {
            use super::super::{floor, Config, Pose, TruthPose3D};
            let truth = TruthPose3D {
                x: 1.,
                y: -0.5,
                z: 0.2,
                pitch: 0.4,
                roll: -0.2,
                heading: std::f32::consts::FRAC_PI_2,
            };
            for clockwise_heading in [true, false] {
                let cfg = Config {
                    clockwise_heading,
                    ..Default::default()
                };
                let pose = Pose::from_truth(truth, clockwise_heading);
                assert!(pose.at(0.1, 0.2, &cfg).distance(floor(0.8, -0.4)) < 1e-6);
            }
        }

        #[test]
        fn placement_and_picking_share_the_floor_plane() {
            use super::super::*;
            let cfg = Config::default();
            let pose = Pose {
                x: 0.1,
                y: -0.2,
                h: 0.3,
            };
            set_camera(&Camera3D::default(), Default::default());
            draw_start_placement(
                pose,
                &cfg,
                None,
                PlacementState::default(),
                Gizmos::simulation(),
            );
            let pass = take_scene_pass().unwrap();
            assert!(!pass.lines.is_empty() && !pass.overlay_tris.is_empty());
            for line in pass.lines.iter().chain(&pass.underlay_lines) {
                assert_eq!([line.a[1], line.b[1]], [FLOOR_Y; 2]);
            }
            assert!(pass
                .overlay_tris
                .iter()
                .all(|vertex| vertex.pos[1] == FLOOR_Y));
            let handle = placement::rotate_handle_pos(pose, &cfg);
            let eye = vec3(1.5, 0.4, 1.2);
            let [x, y] = placement::ray_ground_point(eye, (handle - eye) * 2.).unwrap();
            assert!(handle.distance(floor(x, y)) < 1e-6);
        }

        #[test]
        fn hiding_gizmos_preserves_choices_and_game_scoring() {
            let mut view = Replay::default();
            let mut settings = view.gizmo_settings.get();
            settings.choices = Gizmos::simulation();
            settings.choices.outline = false;
            settings.choices.collisions = true;
            view.gizmo_settings.set(settings);
            let chosen = view.gizmos();
            settings.visible = false;
            view.gizmo_settings.set(settings);
            assert_eq!(view.gizmos(), Gizmos::default());
            assert!(view.scoring);
            view.reset_simulation();
            settings.visible = true;
            view.gizmo_settings.set(settings);
            assert_eq!(view.gizmos(), chosen);
            assert!(!view.gizmos().outline && view.gizmos().collisions);
        }
    }
}
pub(crate) use gizmos::Gizmos;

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
    history: &Session,
    cfg: &Config,
    trail: Trail,
    gizmos: Gizmos,
    robot_model: Option<&crate::models::RobotModel>,
    scene: &ozton_scene::resolution::Scene<'_>,
    draw_estimate_chassis: bool,
    estimate: Option<Pose>,
) {
    let layers = gizmos.layers;
    let t = trail.cursor;
    let reg = s.latest("LOCALIZATION_REGISTER", t);

    // An unregistered pose is local odometry, not a position on the field.
    let Some(reg) = reg else {
        if layers[0] || draw_estimate_chassis {
            recorded_pose::Source(ozton_scene::poses::Source::Camera).draw(
                s,
                cfg,
                trail,
                robot_model,
                scene,
                gizmos,
            );
            recorded_pose::Source(ozton_scene::poses::Source::Fusion).draw(
                s,
                cfg,
                trail,
                robot_model,
                scene,
                gizmos,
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
        trail.draw_registered(history, s, stream, i, reg, next_registration);
        if i != 0 && gizmos.outline {
            if let Some(p) = field_latest(s, k, t, reg)
                .filter(|r| r.time.is_some_and(|v| t - v < 0.5))
                .and_then(Pose::read)
            {
                outline(p, cfg, path_color(i), false);
            }
        }
    }
    if gizmos.reference {
        intent::draw(history, t, reg);
        // Draw the firmware's reference, not a fit to the measured trace.
        if let Some(id) = history.active_path_id(t) {
            let samples = history.path_samples(id);
            let pts: Vec<Vec3> = samples
                .into_iter()
                .filter(|r| r.line > reg.line && r.line < next_registration)
                .filter_map(Pose::read)
                .map(|p| floor(p.x, p.y))
                .collect();
            let ref_col = Color::new(0.95, 0.96, 0.98, 0.90);
            overlays::dashed_polyline(&pts, 0.048, 0.032, 2.2, ref_col);
            if let Some(&end) = pts.last() {
                overlays::target_ring(end, 0.036, ref_col);
            }
        }
    }
    let start = scene
        .reference
        .as_ref()
        .ok()
        .filter(|_| gizmos.start)
        .map(|sample| Pose::from(sample.value));
    if let Some(p) = start {
        let start_col = Color::new(0.31, 0.75, 0.38, 0.85);
        outline(p, cfg, start_col, false);
        overlays::target_ring(floor(p.x, p.y), 0.032, start_col);
    }
    if let Some(p) = estimate {
        if draw_estimate_chassis {
            if let Some(model) = robot_model {
                model.draw_resolved(p.world_transform(cfg), scene);
                if gizmos.centers {
                    chassis::center_markers(p, cfg);
                }
            }
            if gizmos.outline {
                outline(p, cfg, Color::new(0.95, 0.96, 0.98, 0.95), true);
            }
        } else if gizmos.estimate {
            outline(p, cfg, Color::new(0.96, 0.77, 0.09, 0.90), false);
        }
        let recent = |enabled: bool, stream: &str| {
            if !enabled {
                return None;
            }
            field_latest(s, stream, t, reg).filter(|r| r.time.is_some_and(|v| t - v < 0.5))
        };
        if let Some(r) = recent(gizmos.uncertainty, "VELOCITY_UNCERTAINTY") {
            if let (Some(xx), Some(xy), Some(yy)) =
                (r.num("cov_xx_m2"), r.num("cov_xy_m2"), r.num("cov_yy_m2"))
            {
                ellipse(p, xx, xy, yy);
            }
        }
        if let Some(r) = recent(gizmos.velocity, "LOCALIZATION") {
            if let (Some(f), Some(v)) = (r.num("forward_mps"), r.num("lateral_mps")) {
                overlays::arrow(
                    p.at(0.0, 0.0, cfg),
                    p.at(v as f32 * 0.25, f as f32 * 0.25, cfg),
                    2.6,
                    0.068,
                    Color::new(0.96, 0.77, 0.09, 0.96),
                );
            }
        }
        if gizmos.ranges {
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
                let Some(m) = range_mount_for_index(history, cfg, k.as_str(), t, reg) else {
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
                let origin = sensor_pose.at(m.right_m, m.forward_m, cfg);
                // Raw measured range only. No raycast, prediction, clipping or snapped endpoints.
                if let Some(d) = r.num("distance_m").filter(|d| *d > 0.0) {
                    let endpoint = sensor_pose.at(
                        m.right_m - bearing.sin() * d as f32,
                        m.forward_m + bearing.cos() * d as f32,
                        cfg,
                    );
                    let c = range_color(&k);
                    overlays::range_beam(origin, endpoint, c);
                }
            }
        }
        if let Some(r) = recent(gizmos.candidate, "MCL") {
            if let (Some(x), Some(y)) = (r.num("candidate_x_m"), r.num("candidate_y_m")) {
                let mcl_col = Color::new(0.84, 0.42, 0.92, 0.92);
                let a = floor(p.x, p.y);
                let b = floor(x as f32, y as f32);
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
    gizmos: Gizmos,
    motion: Option<&ozton_scene::reconstruction::Frame>,
) {
    chassis(Pose { x, y, h }, cfg, robot_model, gizmos, motion);
}

pub(crate) fn draw_setup(
    cfg: &Config,
    robot_model: Option<&crate::models::RobotModel>,
    appearance: &crate::workspaces::robot::object::SetupAppearance<'_>,
) {
    let p = Pose {
        x: 0.0,
        y: 0.0,
        h: 0.0,
    };
    if let Some(model) = robot_model {
        model.draw_setup(p.world_transform(cfg), appearance);
    } else {
        outline(p, cfg, Color::new(0.95, 0.96, 0.98, 0.95), false);
    }
    if let Some(string) = appearance.string {
        crate::models::robot::rigging::draw_string(
            &string.segments,
            crate::models::robot::z_up_to_view(),
            string.diameter,
            Color::new(0.84, 0.87, 0.91, 1.),
        );
    }
    if !appearance.show_origins {
        return;
    }
    // Tracking origin (Right = Red, Forward = Green, Up = Blue)
    let origin = ground(0.0, 0.0, 0.004);
    let axis_len = 0.075_f32;
    overlays::arrow(
        origin,
        ground(axis_len, 0.0, 0.004),
        2.0,
        0.012,
        Color::new(0.88, 0.25, 0.29, 0.92),
    );
    overlays::arrow(
        origin,
        ground(0.0, axis_len, 0.004),
        2.0,
        0.012,
        Color::new(0.31, 0.75, 0.38, 0.92),
    );
    overlays::arrow(
        origin,
        ground(0.0, 0.0, 0.004 + axis_len),
        2.0,
        0.012,
        Color::new(0.30, 0.48, 0.94, 0.92),
    );
}

pub(crate) fn draw_comparison(
    cfg: &Config,
    robot: Option<&crate::models::RobotModel>,
    overlays: &[(String, [f64; 3])],
) {
    for (index, (_, [x, y, h])) in overlays.iter().enumerate() {
        let p = Pose {
            x: *x as f32,
            y: *y as f32,
            h: *h as f32,
        };
        let color = path_color(index + 1);
        if let Some(model) = robot {
            model.draw_sim_in_frame(
                p.world_transform(cfg),
                None,
                Mat4::IDENTITY,
                Some(Color { a: 0.22, ..color }),
            );
        }
        outline(p, cfg, color, false);
    }
}

/// Convert fractional wheel points to a cursor-centered zoom.
pub fn wheel_zoom(scroll: f32) -> f32 {
    (scroll * 0.35).clamp(-0.55, 0.55).exp()
}

pub fn set_camera_scale(_position: crate::render3d::Vec3, _ortho_distance: Option<f32>) {}
