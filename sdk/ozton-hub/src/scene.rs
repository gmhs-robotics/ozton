use macroquad::prelude::*;
pub use ozton_analysis::project::Config;

use crate::log::{Row, Session};

#[derive(Clone, Copy, Debug)]
pub struct DynamicPiece {
    pub is_cup: bool,
    pub variant: u8,
    pub x_m: f32,
    pub y_m: f32,
    pub z_m: f32,
    pub q: [f32; 4],
}

#[derive(Clone, Copy, Debug, Default)]
pub struct TruthPose3D {
    pub x: f32,
    pub y: f32,
    pub z: f32,
    pub heading: f32,
    pub pitch: f32,
    pub roll: f32,
}

impl TruthPose3D {
    pub fn world_transform(self) -> Mat4 {
        // Rapier is Z-up with +Y forward. The viewport is Y-up with -Z forward.
        Mat4::from_translation(ground(self.x, self.y, self.z))
            * Mat4::from_rotation_y(self.heading)
            * Mat4::from_rotation_z(-self.pitch)
            * Mat4::from_rotation_x(self.roll)
    }

    pub fn at_world(self, world: Mat4, right: f32, forward: f32, height: f32) -> Vec3 {
        world.transform_point3(vec3(right, height, -forward))
    }
}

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
            Self::Empty => "Empty",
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
        let get = |k: &str| row.num(k).map(|v| v as f32).filter(|v| v.is_finite());
        Some(Self {
            x: get("x_m")?,
            y: get("y_m")?,
            h: get("heading_rad")?,
        })
    }
    fn read_start(row: &Row) -> Option<Self> {
        let get = |k: &str| row.num(k).map(|v| v as f32).filter(|v| v.is_finite());
        Some(Self {
            x: get("start_x_m")?,
            y: get("start_y_m")?,
            h: get("start_heading_rad")?,
        })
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
        let yaw = if cfg.clockwise_heading {
            -self.h
        } else {
            self.h
        };
        Mat4::from_translation(ground(self.x, self.y, 0.0)) * Mat4::from_rotation_y(yaw)
    }
}
pub fn ground(x: f32, y: f32, h: f32) -> Vec3 {
    vec3(x, h, -y)
}
fn line(a: Vec3, b: Vec3, c: Color) {
    draw_line_3d(a, b, c);
}
pub fn path_color(i: usize) -> Color {
    [SKYBLUE, ORANGE, LIME, MAGENTA, YELLOW, PINK][i % 6]
}
pub const POSES: [&str; 5] = [
    "LOCALIZATION_POSE [source=estimate]",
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
fn field_interp(s: &Session, stream: &str, t: f64, registration: &Row) -> Option<Pose> {
    let indices = s.streams.get(stream)?;
    let next = s
        .streams
        .get("LOCALIZATION_REGISTER")
        .and_then(|rows| {
            rows.iter()
                .map(|&i| &s.rows[i])
                .find(|r| r.line > registration.line)
        })
        .map_or(usize::MAX, |r| r.line);
    let reg_t = registration.time.unwrap_or(0.0);
    let in_segment = |row: &Row| {
        row.line > registration.line && row.line < next && row.time.is_some_and(|v| v >= reg_t)
    };
    let end = indices.partition_point(|&i| s.rows[i].time.is_some_and(|v| v <= t));
    let before = indices[..end]
        .iter()
        .rev()
        .map(|&i| &s.rows[i])
        .find(|row| in_segment(row))
        .and_then(|row| Some((row.time?, Pose::read(row)?)));
    let after = indices[end..]
        .iter()
        .map(|&i| &s.rows[i])
        .take_while(|row| row.line < next)
        .find(|row| in_segment(row))
        .and_then(|row| Some((row.time?, Pose::read(row)?)));

    match (before, after) {
        (Some((t0, p0)), Some((t1, p1))) if t1 > t0 + 1e-6 => {
            let u = ((t - t0) / (t1 - t0)).clamp(0.0, 1.0) as f32;
            let mut dh = p1.h - p0.h;
            while dh > std::f32::consts::PI {
                dh -= std::f32::consts::TAU;
            }
            while dh < -std::f32::consts::PI {
                dh += std::f32::consts::TAU;
            }
            Some(Pose {
                x: p0.x + (p1.x - p0.x) * u,
                y: p0.y + (p1.y - p0.y) * u,
                h: p0.h + dh * u,
            })
        }
        (Some((_, p0)), _) => Some(p0),
        (None, _) => None,
    }
}

pub fn estimate_at(s: &Session, t: f64) -> Option<Pose> {
    let reg = s.latest("LOCALIZATION_REGISTER", t)?;
    field_interp(s, POSES[0], t, reg)
        .or_else(|| field_interp(s, "MOTION_STEP", t, reg))
        .or_else(|| field_interp(s, "PATH_TICK", t, reg))
        .or_else(|| Pose::read_start(reg))
}
pub fn range_color(index: &str) -> Color {
    match index {
        "0" => RED,
        "1" => LIME,
        "2" => SKYBLUE,
        "3" => YELLOW,
        _ => MAGENTA,
    }
}
/// Convert egui-macroquad's fractional wheel points to a cursor-centered zoom.
pub fn wheel_zoom(scroll: f32) -> f32 {
    (scroll * 0.35).clamp(-0.55, 0.55).exp()
}

#[cfg(test)]
#[test]
fn native_wheel_tick_gives_visible_zoom_and_inverts() {
    let scale = wheel_zoom(0.45);
    assert!(scale > 1.15 && scale < 1.25);
    assert!((scale * wheel_zoom(-0.45) - 1.0).abs() < 1e-6);
}

#[cfg(test)]
#[test]
fn range_mount_for_index_resolves_by_distance_packet_port_and_estimate_interpolates() {
    use std::time::Duration;

    use ozton_analysis::project::Mount;
    use ozton_diagnostics::wire::{self, Value};

    let mut recording = wire::FILE_HEADER.to_vec();
    let mut frame = Vec::new();
    let mut push = |us: u64, kind: &str, fields: Vec<(&str, Value<'_>)>| {
        wire::encode(&mut frame, kind, Some(Duration::from_micros(us)), fields).unwrap();
        recording.extend_from_slice(&frame);
    };
    push(
        1_000,
        "LOCALIZATION_REGISTER",
        vec![
            ("start_x_m", Value::measurement(0.0)),
            ("start_y_m", Value::measurement(0.0)),
            ("start_heading_rad", Value::measurement(0.0)),
        ],
    );
    push(
        1_500,
        "DISTANCE_PACKET",
        vec![
            ("index", Value::Unsigned(0)),
            ("port", Value::Unsigned(21)),
            ("read_ok", Value::Bool(true)),
            ("object", Value::Bool(true)),
            ("occluded", Value::Bool(false)),
        ],
    );
    push(
        2_000,
        "LOCALIZATION_POSE",
        vec![
            ("source", Value::Text("estimate")),
            ("x_m", Value::measurement(0.0)),
            ("y_m", Value::measurement(0.0)),
            ("heading_rad", Value::measurement(3.041_592_65)),
        ],
    );
    push(
        52_000,
        "LOCALIZATION_POSE",
        vec![
            ("source", Value::Text("estimate")),
            ("x_m", Value::measurement(1.0)),
            ("y_m", Value::measurement(0.0)),
            ("heading_rad", Value::measurement(-3.041_592_65)),
        ],
    );
    let sessions = crate::log::parse(recording.as_slice()).unwrap();
    let session = &sessions[0];
    let mut cfg = Config::default();
    // Alphabetical key order in robot.yaml puts front_range at "0" and right_range (port 21) at "3".
    cfg.sensors.insert(
        "0".into(),
        Mount {
            port: Some(10),
            right_m: 0.14,
            forward_m: 0.08,
            bearing_deg: 0.0,
            height_m: 0.09,
        },
    );
    cfg.sensors.insert(
        "3".into(),
        Mount {
            port: Some(21),
            right_m: 0.13,
            forward_m: 0.036,
            bearing_deg: -90.0,
            height_m: 0.20,
        },
    );

    let r0 = &session.rows[0];
    let mount = range_mount_for_index(session, &cfg, "0", 0.026, r0).expect("port-matched mount");
    assert_eq!(mount.port, Some(21));

    let mid = estimate_at(session, 0.026).expect("interpolated pose");
    assert!((mid.x - 0.5).abs() < 1e-3, "mid.x = {}", mid.x);
    assert!(
        mid.h.abs() > 3.10,
        "heading should wrap across pi, got {}",
        mid.h
    );
}

// Map the actual egui screen rectangle to the framebuffer on every frame.
static UI_SCREEN: std::sync::Mutex<Option<egui_macroquad::egui::Rect>> =
    std::sync::Mutex::new(None);
static CAMERA_SCALE: std::sync::Mutex<(Vec3, Option<f32>)> =
    std::sync::Mutex::new((Vec3::ZERO, None));

pub fn set_ui_screen(rect: egui_macroquad::egui::Rect) {
    *UI_SCREEN.lock().unwrap() = Some(rect);
}

pub fn set_camera_scale(position: Vec3, ortho_distance: Option<f32>) {
    *CAMERA_SCALE.lock().unwrap() = (position, ortho_distance);
}

fn screen_radius(point: Vec3, scale: f32, min_r: f32, max_r: f32) -> f32 {
    let (cam_pos, ortho) = *CAMERA_SCALE.lock().unwrap();
    let dist = ortho.unwrap_or_else(|| cam_pos.distance(point));
    (dist * scale).clamp(min_r, max_r)
}
fn framebuffer_viewport(
    rect: egui_macroquad::egui::Rect,
    screen: egui_macroquad::egui::Rect,
    width: f32,
    height: f32,
) -> (i32, i32, i32, i32) {
    let sx = width / screen.width().max(1.0);
    let sy = height / screen.height().max(1.0);
    let left = ((rect.min.x - screen.min.x) * sx).round() as i32;
    let right = ((rect.max.x - screen.min.x) * sx).round() as i32;
    let bottom = (height - (rect.max.y - screen.min.y) * sy).round() as i32;
    let top = (height - (rect.min.y - screen.min.y) * sy).round() as i32;
    (left, bottom, right - left, top - bottom)
}
pub fn viewport(rect: egui_macroquad::egui::Rect) -> (i32, i32, i32, i32) {
    let native = screen_dpi_scale();
    let screen = UI_SCREEN.lock().unwrap().unwrap_or_else(|| {
        egui_macroquad::egui::Rect::from_min_size(
            egui_macroquad::egui::Pos2::ZERO,
            egui_macroquad::egui::vec2(screen_width(), screen_height()),
        )
    });
    framebuffer_viewport(
        rect,
        screen,
        screen_width() * native,
        screen_height() * native,
    )
}

/// Convert Macroquad screen-space coordinates to egui logical coordinates.
pub fn mq_to_egui(pos: Vec2) -> egui_macroquad::egui::Pos2 {
    let screen = UI_SCREEN.lock().unwrap().unwrap_or_else(|| {
        egui_macroquad::egui::Rect::from_min_size(
            egui_macroquad::egui::Pos2::ZERO,
            egui_macroquad::egui::vec2(screen_width(), screen_height()),
        )
    });
    let sx = screen.width() / screen_width().max(1.0);
    let sy = screen.height() / screen_height().max(1.0);
    egui_macroquad::egui::pos2(screen.min.x + pos.x * sx, screen.min.y + pos.y * sy)
}

/// Reusable multi-touch tracker for touchscreen pinch-to-zoom and two-finger pan.
#[derive(Default)]
pub struct TouchTracker {
    prev_two: Option<(egui_macroquad::egui::Pos2, f32)>,
    prev_one: Option<(u64, egui_macroquad::egui::Pos2)>,
}

pub struct TouchFrame {
    pub active_count: usize,
    pub one_delta: egui_macroquad::egui::Vec2,
    pub pan_delta: egui_macroquad::egui::Vec2,
    pub zoom_ratio: f32,
    pub center: Option<egui_macroquad::egui::Pos2>,
}

impl TouchTracker {
    pub fn sample(&mut self, rect: egui_macroquad::egui::Rect) -> TouchFrame {
        use macroquad::input::{touches, TouchPhase};
        let mut active: Vec<(u64, egui_macroquad::egui::Pos2)> = touches()
            .into_iter()
            .filter(|t| !matches!(t.phase, TouchPhase::Ended | TouchPhase::Cancelled))
            .map(|t| (t.id, mq_to_egui(t.position)))
            .filter(|(_, p)| rect.contains(*p))
            .collect();
        active.sort_by_key(|(id, _)| *id);
        let mut frame = TouchFrame {
            active_count: active.len(),
            one_delta: egui_macroquad::egui::Vec2::ZERO,
            pan_delta: egui_macroquad::egui::Vec2::ZERO,
            zoom_ratio: 1.0,
            center: None,
        };
        if active.len() >= 2 {
            let a = active[0].1;
            let b = active[1].1;
            let center = egui_macroquad::egui::pos2((a.x + b.x) * 0.5, (a.y + b.y) * 0.5);
            let dist = a.distance(b).max(1.0);
            if let Some((prev_center, prev_dist)) = self.prev_two {
                frame.pan_delta = center - prev_center;
                frame.zoom_ratio = (dist / prev_dist.max(1.0)).clamp(0.5, 2.0);
            }
            frame.center = Some(center);
            self.prev_two = Some((center, dist));
            self.prev_one = None;
        } else if active.len() == 1 {
            let (id, pos) = active[0];
            if let Some((prev_id, prev_pos)) = self.prev_one {
                if prev_id == id {
                    frame.one_delta = pos - prev_pos;
                }
            }
            frame.center = Some(pos);
            self.prev_one = Some((id, pos));
            self.prev_two = None;
        } else {
            self.prev_one = None;
            self.prev_two = None;
        }
        frame
    }
}
#[test]
fn viewport_tracks_resize_and_ui_scale() {
    use egui_macroquad::egui::{pos2, Rect};
    let screen = Rect::from_min_max(pos2(0.0, 0.0), pos2(800.0, 600.0));
    let rect = Rect::from_min_max(pos2(100.0, 50.0), pos2(500.0, 450.0));
    assert_eq!(
        framebuffer_viewport(rect, screen, 1600.0, 1200.0),
        (200, 300, 800, 800)
    );
    let screen = Rect::from_min_max(pos2(0.0, 0.0), pos2(1280.0, 720.0));
    assert_eq!(
        framebuffer_viewport(screen, screen, 1920.0, 1080.0),
        (0, 0, 1920, 1080)
    );
}
pub fn draw_field(cfg: &Config, assets: &crate::models::Assets, layout: FieldLayout) {
    assets.draw_field(layout);
    for obstacle in &cfg.obstacles {
        draw_cube(
            ground(obstacle.x_m, obstacle.y_m, obstacle.height_m / 2.0),
            vec3(obstacle.width_m, obstacle.height_m, obstacle.length_m),
            None,
            BROWN,
        );
    }
}
fn draw_field_maybe_dynamic(
    cfg: &Config,
    assets: &crate::models::Assets,
    layout: FieldLayout,
    dynamic_pieces: Option<&[DynamicPiece]>,
) {
    if let Some(pieces) = dynamic_pieces {
        assets.draw_field_dynamic(pieces);
        for obstacle in &cfg.obstacles {
            draw_cube(
                ground(obstacle.x_m, obstacle.y_m, obstacle.height_m / 2.0),
                vec3(obstacle.width_m, obstacle.height_m, obstacle.length_m),
                None,
                BROWN,
            );
        }
    } else {
        draw_field(cfg, assets, layout);
    }
}
fn outline(p: Pose, cfg: &Config, h: f32, c: Color) {
    let a = cfg.robot_width_m / 2.0;
    let b = cfg.robot_length_m / 2.0;
    let corners = [(-a, -b), (a, -b), (a, b), (-a, b)];
    for i in 0..4 {
        let (x, y) = corners[i];
        let (u, v) = corners[(i + 1) % 4];
        line(
            p.at(
                x + cfg.robot_center_right_m,
                y + cfg.robot_center_forward_m,
                h,
                cfg,
            ),
            p.at(
                u + cfg.robot_center_right_m,
                v + cfg.robot_center_forward_m,
                h,
                cfg,
            ),
            c,
        );
    }
    line(
        p.at(0.0, 0.0, h, cfg),
        p.at(
            cfg.robot_center_right_m,
            b + cfg.robot_center_forward_m + 0.12,
            h,
            cfg,
        ),
        c,
    );
    line(
        p.at(0.0, b + 0.12, h, cfg),
        p.at(
            cfg.robot_center_right_m - 0.06,
            b + cfg.robot_center_forward_m + 0.03,
            h,
            cfg,
        ),
        c,
    );
    line(
        p.at(0.0, b + 0.12, h, cfg),
        p.at(
            cfg.robot_center_right_m + 0.06,
            b + cfg.robot_center_forward_m + 0.03,
            h,
            cfg,
        ),
        c,
    );
}
fn center_markers(p: Pose, cfg: &Config) {
    let center = p.at(
        cfg.robot_center_right_m,
        cfg.robot_center_forward_m,
        0.016,
        cfg,
    );
    let origin = p.at(0.0, 0.0, 0.016, cfg);
    draw_sphere(center, screen_radius(center, 0.0045, 0.0015, 0.022), None, WHITE);
    if (cfg.robot_center_right_m.abs() > 1e-4) || (cfg.robot_center_forward_m.abs() > 1e-4) {
        draw_sphere(origin, screen_radius(origin, 0.0045, 0.0015, 0.022), None, YELLOW);
        line(origin, center, YELLOW);
    }
}
fn chassis(p: Pose, cfg: &Config, robot_model: Option<&crate::models::RobotModel>) {
    if let Some(model) = robot_model {
        model.draw(p.world_transform(cfg));
        outline(p, cfg, 0.008, WHITE);
        center_markers(p, cfg);
        return;
    }
    let a = cfg.robot_width_m / 2.0;
    let b = cfg.robot_length_m / 2.0;
    let h = cfg.robot_height_m;
    let corners = [(-a, -b), (a, -b), (a, b), (-a, b)];
    let mut vertices = Vec::with_capacity(24);
    let mut indices = Vec::with_capacity(36);
    let point = |i: usize| {
        let (x, y) = corners[i % 4];
        p.at(
            x + cfg.robot_center_right_m,
            y + cfg.robot_center_forward_m,
            if i < 4 { 0.0 } else { h },
            cfg,
        )
    };
    let faces = [
        ([0, 1, 2, 3], Color::new(0.13, 0.26, 0.36, 1.0)),
        ([4, 7, 6, 5], Color::new(0.36, 0.72, 0.93, 1.0)),
        ([0, 4, 5, 1], Color::new(0.20, 0.43, 0.60, 1.0)),
        ([1, 5, 6, 2], Color::new(0.25, 0.52, 0.73, 1.0)),
        ([2, 6, 7, 3], Color::new(0.30, 0.62, 0.83, 1.0)),
        ([3, 7, 4, 0], Color::new(0.18, 0.39, 0.55, 1.0)),
    ];
    for (face, color) in faces {
        let i = vertices.len() as u16;
        for v in face {
            vertices.push(Vertex::new2(point(v), Vec2::ZERO, color));
        }
        indices.extend_from_slice(&[i, i + 1, i + 2, i, i + 2, i + 3]);
    }
    draw_mesh(&Mesh {
        vertices,
        indices,
        texture: None,
    });
    for i in 0..4 {
        line(point(i), point(i + 4), WHITE);
    }
    outline(p, cfg, h + 0.001, WHITE);
    center_markers(p, cfg);
}
fn ellipse(p: Pose, xx: f64, xy: f64, yy: f64) {
    if xx < 0.0 || yy < 0.0 || xx * yy < xy * xy {
        return;
    }
    let a = 0.5 * (2.0 * xy).atan2(xx - yy);
    let d = ((xx - yy).powi(2) + 4.0 * xy * xy).sqrt();
    let r1 = 2.0 * ((xx + yy + d) / 2.0).max(0.0).sqrt();
    let r2 = 2.0 * ((xx + yy - d) / 2.0).max(0.0).sqrt();
    let point = |i: i32| {
        let t = i as f64 * std::f64::consts::TAU / 64.0;
        ground(
            p.x + (r1 * t.cos() * a.cos() - r2 * t.sin() * a.sin()) as f32,
            p.y + (r1 * t.cos() * a.sin() + r2 * t.sin() * a.cos()) as f32,
            0.016,
        )
    };
    for i in 0..64 {
        line(point(i), point(i + 1), MAGENTA);
    }
}
pub fn draw(
    s: &Session,
    cfg: &Config,
    t: f64,
    layers: &[bool; 5],
    future: bool,
    ranges: bool,
    reference: bool,
    assets: Option<&crate::models::Assets>,
    robot_model: Option<&crate::models::RobotModel>,
    layout: FieldLayout,
) {
    draw_inner(
        s,
        cfg,
        t,
        layers,
        future,
        ranges,
        reference,
        assets,
        robot_model,
        layout,
        None,
        true,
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

fn draw_rotated_box(
    world: Mat4,
    local_center: Vec3,
    half_extents: Vec3,
    faces_color: Color,
    wire_color: Option<Color>,
) {
    let hx = half_extents.x;
    let hy = half_extents.y;
    let hz = half_extents.z;
    let local_corners = [
        vec3(-hx, -hy, -hz),
        vec3(hx, -hy, -hz),
        vec3(hx, -hy, hz),
        vec3(-hx, -hy, hz),
        vec3(-hx, hy, -hz),
        vec3(hx, hy, -hz),
        vec3(hx, hy, hz),
        vec3(-hx, hy, hz),
    ];
    let world_pts: [Vec3; 8] =
        std::array::from_fn(|i| world.transform_point3(local_center + local_corners[i]));

    let shades = [
        ([0, 3, 2, 1], 0.55),
        ([4, 5, 6, 7], 1.00),
        ([0, 1, 5, 4], 0.80),
        ([1, 2, 6, 5], 0.72),
        ([2, 3, 7, 6], 0.88),
        ([3, 0, 4, 7], 0.66),
    ];
    let mut vertices = Vec::with_capacity(24);
    let mut indices = Vec::with_capacity(36);
    for (face, shade) in shades {
        let base = vertices.len() as u16;
        let col = Color::new(
            (faces_color.r * shade).min(1.0),
            (faces_color.g * shade).min(1.0),
            (faces_color.b * shade).min(1.0),
            faces_color.a,
        );
        for idx in face {
            vertices.push(Vertex::new2(world_pts[idx], Vec2::ZERO, col));
        }
        indices.extend_from_slice(&[base, base + 1, base + 2, base, base + 2, base + 3]);
    }
    draw_mesh(&Mesh {
        vertices,
        indices,
        texture: None,
    });
    if let Some(wc) = wire_color {
        for (a, b) in [
            (0, 1),
            (1, 2),
            (2, 3),
            (3, 0),
            (4, 5),
            (5, 6),
            (6, 7),
            (7, 4),
            (0, 4),
            (1, 5),
            (2, 6),
            (3, 7),
        ] {
            line(world_pts[a], world_pts[b], wc);
        }
    }
}

fn outline_world(p: TruthPose3D, world: Mat4, cfg: &Config, h: f32, c: Color) {
    let a = cfg.robot_width_m / 2.0;
    let b = cfg.robot_length_m / 2.0;
    let corners = [(-a, -b), (a, -b), (a, b), (-a, b)];
    for i in 0..4 {
        let (x, y) = corners[i];
        let (u, v) = corners[(i + 1) % 4];
        line(
            p.at_world(
                world,
                x + cfg.robot_center_right_m,
                y + cfg.robot_center_forward_m,
                h,
            ),
            p.at_world(
                world,
                u + cfg.robot_center_right_m,
                v + cfg.robot_center_forward_m,
                h,
            ),
            c,
        );
    }
    line(
        p.at_world(world, 0.0, 0.0, h),
        p.at_world(
            world,
            cfg.robot_center_right_m,
            b + cfg.robot_center_forward_m + 0.12,
            h,
        ),
        c,
    );
    line(
        p.at_world(world, 0.0, b + 0.12, h),
        p.at_world(
            world,
            cfg.robot_center_right_m - 0.06,
            b + cfg.robot_center_forward_m + 0.03,
            h,
        ),
        c,
    );
    line(
        p.at_world(world, 0.0, b + 0.12, h),
        p.at_world(
            world,
            cfg.robot_center_right_m + 0.06,
            b + cfg.robot_center_forward_m + 0.03,
            h,
        ),
        c,
    );
}

fn center_markers_world(p: TruthPose3D, world: Mat4, cfg: &Config) {
    let center = p.at_world(
        world,
        cfg.robot_center_right_m,
        cfg.robot_center_forward_m,
        0.016,
    );
    let origin = p.at_world(world, 0.0, 0.0, 0.016);
    draw_sphere(
        center,
        screen_radius(center, 0.0045, 0.0015, 0.022),
        None,
        WHITE,
    );
    if (cfg.robot_center_right_m.abs() > 1e-4) || (cfg.robot_center_forward_m.abs() > 1e-4) {
        draw_sphere(
            origin,
            screen_radius(origin, 0.0045, 0.0015, 0.022),
            None,
            YELLOW,
        );
        line(origin, center, YELLOW);
    }
}

fn chassis_3d(
    p: TruthPose3D,
    cfg: &Config,
    robot_model: Option<&crate::models::RobotModel>,
    outline_only: bool,
) -> Mat4 {
    let world = p.world_transform();
    if let Some(model) = robot_model {
        model.draw(world);
        outline_world(p, world, cfg, 0.008, WHITE);
        center_markers_world(p, world, cfg);
        return world;
    }
    // The generic solid box can obscure components on snapshot imports without a GLB.
    if outline_only {
        outline_world(p, world, cfg, 0.008, WHITE);
        center_markers_world(p, world, cfg);
        return world;
    }
    let a = cfg.robot_width_m / 2.0;
    let b = cfg.robot_length_m / 2.0;
    let h = cfg.robot_height_m;
    let local_center = vec3(
        cfg.robot_center_right_m,
        h * 0.5,
        -cfg.robot_center_forward_m,
    );
    draw_rotated_box(
        world,
        local_center,
        vec3(a, h * 0.5, b),
        Color::new(0.28, 0.58, 0.78, 1.0),
        Some(WHITE),
    );
    outline_world(p, world, cfg, h + 0.001, WHITE);
    center_markers_world(p, world, cfg);
    world
}

fn draw_articulated_joints(
    robot_world: Mat4,
    cfg: &Config,
    joints: &[ozton_sim_core::WireJoint],
) {
    let lift_offset = joints
        .iter()
        .find(|j| {
            j.is_prismatic
                && (j.id.to_ascii_lowercase().contains("lift")
                    || j.id.to_ascii_lowercase().contains("elev"))
        })
        .map_or(0.0, |j| j.position as f32);

    let cx = cfg.robot_center_right_m;
    let cy = cfg.robot_center_forward_m;

    for joint in joints {
        let lower = joint.id.to_ascii_lowercase();
        let pos = joint.position as f32;
        if joint.is_prismatic {
            if lower.contains("clamp") || lower.contains("pneumatic") || lower.contains("jaw") {
                // Pneumatic clamp jaw sliding rearward/downward in 3D
                let jaw_center = vec3(cx, 0.11, -(cy - 0.17 - pos));
                draw_rotated_box(
                    robot_world,
                    jaw_center,
                    vec3(0.06, 0.025, 0.025),
                    ORANGE,
                    Some(WHITE),
                );
                let rod_a = robot_world.transform_point3(vec3(cx, 0.11, -(cy - 0.10)));
                let rod_b = robot_world.transform_point3(jaw_center);
                line(rod_a, rod_b, YELLOW);
            } else {
                // Prismatic elevator / lift carriage rising vertically in 3D
                for sx in [-0.075_f32, 0.075] {
                    let rail_bot = robot_world.transform_point3(vec3(cx + sx, 0.10, -(cy + 0.08)));
                    let rail_top = robot_world.transform_point3(vec3(cx + sx, 0.58, -(cy + 0.08)));
                    line(rail_bot, rail_top, Color::new(0.7, 0.75, 0.82, 0.9));
                }
                let carriage_center = vec3(cx, 0.14 + pos, -(cy + 0.08));
                draw_rotated_box(
                    robot_world,
                    carriage_center,
                    vec3(0.085, 0.024, 0.045),
                    Color::new(0.18, 0.90, 0.82, 0.92),
                    Some(WHITE),
                );
            }
        } else {
            // Revolute pivot arm rotating in 3D around local X (right) axis
            let anchor = vec3(cx, 0.18 + lift_offset, -(cy + 0.10));
            let arm_world = robot_world
                * Mat4::from_translation(anchor)
                * Mat4::from_rotation_x(pos);
            draw_rotated_box(
                arm_world,
                vec3(0.0, 0.0, -0.10),
                vec3(0.025, 0.022, 0.10),
                Color::new(0.95, 0.76, 0.18, 0.95),
                Some(WHITE),
            );
            let tip = arm_world.transform_point3(vec3(0.0, 0.0, -0.20));
            draw_sphere(tip, 0.022, None, ORANGE);
        }
    }
}

fn draw_toggle_indicators(score: &ozton_sim_core::ScoreBreakdown) {
    use ozton_sim_core::ToggleState;
    let toggles = [
        ("blue_north", vec3(0.0, 0.34, -1.815), true),
        ("red_south", vec3(0.0, 0.34, 1.815), true),
        ("blue_east", vec3(1.815, 0.34, 0.0), false),
        ("red_west", vec3(-1.815, 0.34, 0.0), false),
    ];
    for (quadrant, pos, along_x) in toggles {
        let Some(&state) = score.toggle_states.get(quadrant) else {
            continue;
        };
        let (color, tilt) = match state {
            ToggleState::Red => (Color::new(0.92, 0.22, 0.24, 0.95), -25.0_f32.to_radians()),
            ToggleState::Blue => (Color::new(0.22, 0.48, 0.96, 0.95), 25.0_f32.to_radians()),
            ToggleState::Neutral => (Color::new(0.96, 0.80, 0.16, 0.92), 0.0),
        };
        let world = if along_x {
            Mat4::from_translation(pos) * Mat4::from_rotation_x(tilt)
        } else {
            Mat4::from_translation(pos)
                * Mat4::from_rotation_y(std::f32::consts::FRAC_PI_2)
                * Mat4::from_rotation_x(tilt)
        };
        draw_rotated_box(
            world,
            Vec3::ZERO,
            vec3(0.32, 0.018, 0.035),
            color,
            Some(WHITE),
        );
    }
}

#[allow(clippy::too_many_arguments)]
pub fn draw_sim(
    s: Option<&Session>,
    cfg: &Config,
    t: f64,
    layers: &[bool; 5],
    ranges: bool,
    reference: bool,
    assets: Option<&crate::models::Assets>,
    robot_model: Option<&crate::models::RobotModel>,
    layout: FieldLayout,
    dynamic_pieces: Option<&[DynamicPiece]>,
    truth_3d: Option<TruthPose3D>,
    joints: Option<&[ozton_sim_core::WireJoint]>,
    score: Option<&ozton_sim_core::ScoreBreakdown>,
    show_screen: bool,
    colliding: bool,
    truth_trail: &[[f32; 3]],
) {
    if let Some(session) = s {
        draw_inner(
            session,
            cfg,
            t,
            layers,
            false,
            ranges,
            reference,
            assets,
            None,
            layout,
            dynamic_pieces,
            false,
        );
    } else if let Some(assets) = assets {
        draw_field_maybe_dynamic(cfg, assets, layout, dynamic_pieces);
    }

    if let Some(sc) = score {
        draw_toggle_indicators(sc);
    }

    // Draw true physics trail in bright cyan
    let trail_color = Color::new(0.15, 0.95, 0.85, 0.95);
    for pair in truth_trail.windows(2) {
        let a = ground(pair[0][0], pair[0][1], 0.022);
        let b = ground(pair[1][0], pair[1][1], 0.022);
        line(a, b, trail_color);
    }

    // Draw actual robot CAD model & articulated mechanisms at the TRUE simulated 3D pose
    if let Some(pose_3d) = truth_3d {
        let world = chassis_3d(pose_3d, cfg, robot_model, show_screen);
        let ring = if colliding { RED } else { trail_color };
        outline_world(pose_3d, world, cfg, 0.012, ring);
        if let Some(joint_list) = joints {
            if !joint_list.is_empty() {
                draw_articulated_joints(world, cfg, joint_list);
            }
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn draw_inner(
    s: &Session,
    cfg: &Config,
    t: f64,
    layers: &[bool; 5],
    future: bool,
    ranges: bool,
    reference: bool,
    assets: Option<&crate::models::Assets>,
    robot_model: Option<&crate::models::RobotModel>,
    layout: FieldLayout,
    dynamic_pieces: Option<&[DynamicPiece]>,
    draw_estimate_chassis: bool,
) {
    let reg = s.latest("LOCALIZATION_REGISTER", t);
    if let Some(assets) = assets {
        draw_field_maybe_dynamic(cfg, assets, layout, dynamic_pieces);
    }
    // An unregistered pose is local odometry, not a position on the field.
    let Some(reg) = reg else {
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
        if let Some(indices) = s.streams.get(*k) {
            let mut prior: Option<(f64, Pose)> = None;
            for &index in indices {
                let row = &s.rows[index];
                let Some(time) = row.time else { continue };
                if !future && time > t {
                    break;
                }
                if row.line <= reg.line || row.line >= next_registration || time < registered_time {
                    continue;
                }
                if let Some(p) = Pose::read(row) {
                    if let Some((pt, q)) = prior {
                        if time - pt < 0.5 {
                            let mut c = path_color(i);
                            if time > t {
                                c.a = 0.25;
                            }
                            line(
                                ground(q.x, q.y, 0.01 + i as f32 * 0.003),
                                ground(p.x, p.y, 0.01 + i as f32 * 0.003),
                                c,
                            );
                        }
                    }
                    prior = Some((time, p));
                }
            }
        }
        if i != 0 {
            if let Some(p) = field_latest(s, k, t, reg)
                .filter(|r| r.time.is_some_and(|v| t - v < 0.5))
                .and_then(Pose::read)
            {
                outline(p, cfg, 0.025 + i as f32 * 0.005, path_color(i));
            }
        }
    }
    if reference {
        // Draw the firmware's reference, not a fit to the measured trace.
        if let Some(id) = s.active_path_id(t) {
            let samples = s.path_samples(id);
            let mut prior = None;
            for row in samples
                .into_iter()
                .filter(|r| r.line > reg.line && r.line < next_registration)
            {
                if let Some(p) = Pose::read(row) {
                    if let Some(q) = prior {
                        let q: Pose = q;
                        // Two short dashes per span keep the reference visually distinct.
                        let a = ground(q.x, q.y, 0.055);
                        let b = ground(p.x, p.y, 0.055);
                        line(a, a.lerp(b, 0.7), WHITE);
                    }
                    prior = Some(p);
                }
            }
            if let Some(p) = prior {
                draw_sphere(ground(p.x, p.y, 0.055), 0.025, None, WHITE);
            }
        }
    }
    let start = Pose::read_start(reg);
    if let Some(p) = start {
        outline(p, cfg, 0.03, GREEN);
        draw_sphere(ground(p.x, p.y, 0.03), 0.03, None, GREEN);
    }
    if let Some(p) = estimate_at(s, t) {
        if draw_estimate_chassis {
            chassis(p, cfg, robot_model);
            outline(p, cfg, 0.008, WHITE);
        } else {
            outline(p, cfg, 0.018, YELLOW);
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
                line(
                    p.at(0.0, 0.0, 0.045, cfg),
                    p.at(v as f32 * 0.25, f as f32 * 0.25, 0.045, cfg),
                    YELLOW,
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
                    let axis = (endpoint - origin).normalize_or_zero();
                    let side = axis.cross(Vec3::Y).normalize_or_zero() * 0.0015;
                    for offset in [Vec3::ZERO, side, -side, Vec3::Y * 0.0015, -Vec3::Y * 0.0015] {
                        line(origin + offset, endpoint + offset, c);
                    }
                    draw_sphere(
                        endpoint,
                        screen_radius(endpoint, 0.0038, 0.0012, 0.018),
                        None,
                        c,
                    );
                }
            }
        }
        if let Some(r) =
            field_latest(s, "MCL", t, reg).filter(|r| r.time.is_some_and(|v| t - v < 0.5))
        {
            if let (Some(x), Some(y)) = (r.num("candidate_x_m"), r.num("candidate_y_m")) {
                line(
                    ground(p.x, p.y, 0.035),
                    ground(x as f32, y as f32, 0.035),
                    MAGENTA,
                );
                draw_sphere(ground(x as f32, y as f32, 0.035), 0.025, None, MAGENTA);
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

pub fn draw_setup(cfg: &Config, robot_model: Option<&crate::models::RobotModel>) {
    let p = Pose {
        x: 0.0,
        y: 0.0,
        h: 0.0,
    };
    chassis(p, cfg, robot_model);
    if robot_model.is_none() {
        outline(p, cfg, 0.008, WHITE);
    }
    for (index, m) in &cfg.sensors {
        let a = m.bearing_deg.to_radians();
        let start = p.at(m.right_m, m.forward_m, m.height_m, cfg);
        let end = p.at(
            m.right_m - a.sin() * 0.18,
            m.forward_m + a.cos() * 0.18,
            m.height_m,
            cfg,
        );
        draw_sphere(
            start,
            screen_radius(start, 0.0045, 0.0015, 0.022),
            None,
            range_color(index),
        );
        line(start, end, range_color(index));
    }
}
