//! Interactive replay controls, plots and native 3D viewport.
use std::{cell::Cell, collections::HashMap, rc::Rc};

pub(crate) use scene_view::SceneView;
pub(crate) use timeline::PLAYBACK_SPEEDS;
pub(crate) use view_cube::CubeHit;

use crate::{render3d::*, scene, Form};

const HALF_FOV: f32 = 22.5_f32.to_radians();
const DEFAULT_CAMERA_DISTANCE: f32 = 5.2;
const DEFAULT_CAMERA_AZIMUTH: f32 = 0.65;
const DEFAULT_CAMERA_PITCH: f32 = 0.88;
const FIELD_HALF_M: f32 = 1.83;
const FIELD_WALL_TOP_M: f32 = 0.30;
const FIELD_FIT_MARGIN: f32 = 0.84;

pub(crate) type SharedGizmos = Rc<Cell<GizmoSettings>>;

#[derive(Clone, Copy)]
pub(crate) struct GizmoSettings {
    pub visible: bool,
    pub choices: scene::Gizmos,
}

impl Default for GizmoSettings {
    fn default() -> Self {
        Self {
            visible: true,
            choices: scene::Gizmos::replay(),
        }
    }
}

impl GizmoSettings {
    pub fn active(self) -> scene::Gizmos {
        if self.visible {
            self.choices
        } else {
            scene::Gizmos::default()
        }
    }
}

pub struct Replay {
    pub(crate) gizmo_settings: SharedGizmos,
    pub(crate) policy: ozton_scene::resolution::Policy,
    pub t: f64,
    pub follow_live: bool,
    pub(crate) show_plots: bool,
    pub(crate) show_statistics: bool,
    pub(crate) brain_screen: crate::brain_screen::BrainScreen,
    pub(crate) effects: Effects,
    play: bool,
    pub(crate) speed: f64,
    pub(crate) top: bool,
    pub(crate) orthographic: bool,
    magnification: f32,
    lens_shift: Vec2,
    pub(crate) follow: bool,
    pub(crate) layout: std::rc::Rc<std::cell::Cell<scene::FieldLayout>>,
    pub(crate) scoring: bool,
    pub(crate) scene_view: Option<SceneView>,
    az: f32,
    pitch: f32,
    distance: f32,
    pub(crate) pan: Vec3,
    // Pose gaps must not snap a following camera to the field origin.
    follow_target: std::cell::Cell<Option<Vec3>>,
    user_adjusted: bool,
    view_transition: Option<navigation::ViewTransition>,

    filter: String,
    pinned: Vec<String>,
    init: bool,
    record_limit: usize,
    recording_stream: Option<usize>,
    plot_cache_key: (usize, u64),
    plot_cache: HashMap<String, Vec<[f64; 2]>>,
}
impl Default for Replay {
    fn default() -> Self {
        Self {
            gizmo_settings: Default::default(),
            policy: Default::default(),
            t: 0.0,
            follow_live: true,
            show_plots: false,
            show_statistics: false,
            brain_screen: Default::default(),
            effects: Default::default(),
            play: false,
            speed: 1.0,
            top: false,
            orthographic: true,
            magnification: 1.,
            lens_shift: Vec2::ZERO,
            follow: false,
            layout: Default::default(),
            scoring: true,
            scene_view: None,
            az: DEFAULT_CAMERA_AZIMUTH,
            pitch: DEFAULT_CAMERA_PITCH,
            distance: DEFAULT_CAMERA_DISTANCE,
            pan: Vec3::ZERO,
            follow_target: Default::default(),
            user_adjusted: false,
            view_transition: None,

            filter: String::new(),
            pinned: vec![],
            init: false,
            record_limit: 200,
            recording_stream: None,
            plot_cache_key: (0, 0),
            plot_cache: HashMap::new(),
        }
    }
}
impl Replay {
    pub fn play(&mut self, duration: f64) {
        if self.t >= duration {
            self.t = 0.0;
        }
        self.play = duration > 0.0;
    }
    pub fn seek(&mut self, time: f64) {
        self.t = time;
        self.play = false;
        self.follow_live = false;
    }
    pub(crate) fn gizmos(&self) -> scene::Gizmos {
        self.gizmo_settings.get().active()
    }

    pub(crate) fn show_gizmos(&self) -> bool {
        self.gizmo_settings.get().visible
    }

    pub(crate) fn reset_simulation(&mut self) {
        self.follow_target.set(None);
        self.t = 0.;
        self.follow_live = true;
        self.play = false;
        self.brain_screen = Default::default();
        self.plot_cache.clear();
        self.plot_cache_key = (0, 0);
        self.init = false;
        self.recording_stream = None;
    }

    pub fn reset(&mut self) {
        *self = Self {
            gizmo_settings: self.gizmo_settings.clone(),
            policy: self.policy,
            layout: self.layout.clone(),
            effects: self.effects,
            show_statistics: self.show_statistics,
            ..Self::default()
        };
    }
    pub(crate) fn apply_render_prefs(
        &mut self,
        orthographic: Option<bool>,
        effects: Effects,
        show_stats: bool,
    ) {
        if let Some(orthographic) = orthographic {
            self.orthographic = orthographic;
        }
        self.effects = effects;
        self.show_statistics = show_stats;
    }
    pub fn reset_camera(&mut self) {
        self.view_transition = None;
        self.az = DEFAULT_CAMERA_AZIMUTH;
        self.pitch = DEFAULT_CAMERA_PITCH;
        self.top = false;
        self.orthographic = true;
        self.fit_view();
    }

    /// Computes the camera distance required to fit the entire VEX field (walls included)
    /// inside a viewport of the given width/height aspect ratio with comfortable padding.
    pub(crate) fn fit_field_distance(&self, aspect: f32) -> f32 {
        let aspect = aspect.max(0.1);
        let tan_y = HALF_FOV.tan();
        let tan_x = tan_y * aspect;
        let (right, up) = self.axes();

        let mut needed = 0.5_f32;
        for sx in [-FIELD_HALF_M, FIELD_HALF_M] {
            for sy in [0.0, FIELD_WALL_TOP_M] {
                for sz in [-FIELD_HALF_M, FIELD_HALF_M] {
                    let corner = vec3(sx, sy, sz);
                    let cx = corner.dot(right).abs();
                    let cy = corner.dot(up).abs();
                    let z_toward_cam = corner.dot(right.cross(up));
                    let req_x = z_toward_cam + cx / (FIELD_FIT_MARGIN * tan_x);
                    let req_y = z_toward_cam + cy / (FIELD_FIT_MARGIN * tan_y);
                    needed = needed.max(req_x).max(req_y);
                }
            }
        }
        needed.clamp(0.5, 30.0)
    }

    pub(crate) fn transport(&mut self, duration: f64) {
        if self.play {
            self.play = false;
        } else {
            self.follow_live = false;
            self.play(duration);
        }
    }
    pub(crate) fn rate(&mut self) -> &mut f64 {
        &mut self.speed
    }
    pub fn is_playing(&self) -> bool {
        self.play
    }

    pub fn display_inspector_rows(&mut self, ui: &mut Form, default_view: Option<SceneView>) {
        if let Some(default_view) = default_view {
            crate::theme::inspector_control_row(ui, "Scene", |ui| {
                self.scene_menu(ui, default_view);
            });
        }
        let view_label = if self.top { "Top" } else { "3D Orbit" };
        crate::theme::inspector_control_row(ui, "View", |ui| {
            ui.menu(view_label, |ui| {
                self.driver_views(ui);
                if ui.action(true, self.top, "Top") {
                    self.top = true;
                }
                if ui.action(true, !self.top, "3D Orbit") {
                    self.top = false;
                }
                ui.separator();
                if ui.action(true, self.follow, "Follow robot") {
                    self.toggle_robot_follow();
                }
            });
        });
    }

    pub(crate) fn field_layout(&self) -> scene::FieldLayout {
        self.layout.get()
    }

    fn driver_views(&mut self, ui: &mut Form) {
        for side in DriverSide::ALL {
            if ui.button(side.label()) {
                self.driver_view(side);
            }
        }
    }
    pub(crate) fn fit_view(&mut self) {
        self.follow_target.set(None);
        self.pan = Vec3::ZERO;
        self.follow = false;
        self.distance = DEFAULT_CAMERA_DISTANCE;
        self.user_adjusted = false;
        self.magnification = 1.;
        self.lens_shift = Vec2::ZERO;
    }
    fn half_height_ratio(&self) -> f32 {
        HALF_FOV.tan() / self.magnification
    }
    fn pan_scale(&self, rect: emath::Rect) -> f32 {
        self.distance * 2. * self.half_height_ratio() / rect.height().max(1.)
    }

    pub fn orbit_from_camera(&mut self, eye: Vec3, forward: Vec3) {
        self.view_transition = None;
        self.orthographic = false;
        self.magnification = 1.;
        self.lens_shift = Vec2::ZERO;
        self.top = false;
        let distance_to_floor = -eye.y / forward.y;
        // A ray grazing the floor can hit far beyond the field. Pivot in front of
        // the camera in that case, preserving its position and viewing direction.
        let distance = if (0.5..=30.0).contains(&distance_to_floor) {
            distance_to_floor
        } else {
            eye.length().clamp(0.5, 30.0)
        };
        self.pan = eye + forward * distance;
        self.az = (-forward.x).atan2(-forward.z);
        self.pitch = (-forward.y).atan2(forward.x.hypot(forward.z));
        self.distance = distance;
        self.user_adjusted = true;
    }
    fn axes(&self) -> (Vec3, Vec3) {
        navigation::axes_for(self.az, self.pitch, self.top)
    }
}
pub(crate) mod capture;
pub(crate) mod diagnostics;
mod inspector;
mod joints {
    //! Mechanism observations from any canonical recording.
    use ozton_log::JointUnit;
    use ozton_scene::replay::Frame;

    use crate::Form;

    pub(super) fn show(ui: &mut Form, frame: Frame<'_>) {
        let mut samples = frame.joints().peekable();
        if samples.peek().is_none() {
            return;
        }
        ui.collapsing("Mechanisms", |ui| {
            ui.table("mechanism_positions", |ui| {
                for sample in samples {
                    let (scale, unit) = match sample.unit {
                        JointUnit::Metres => (1000.0, "mm"),
                        JointUnit::Radians => (180.0 / std::f64::consts::PI, "°"),
                    };
                    ui.label(sample.name);
                    ui.label(sample.source.label());
                    ui.monospace(format!("{:+.1} {unit}", sample.position * scale));
                    ui.monospace(sample.velocity.map_or_else(
                        || "—".to_owned(),
                        |velocity| format!("{:+.1} {unit}/s", velocity * scale),
                    ));
                    ui.end_row();
                }
            });
        });
    }
}
mod navigation;
mod recording_timing {
    use ozton_analysis::recording_timing::StreamTiming;

    use super::Replay;
    use crate::{theme, Form};

    impl Replay {
        pub(crate) fn recording_timing(
            &mut self,
            ui: &mut Form,
            streams: &[(String, StreamTiming)],
        ) {
            ui.collapsing("Recording timing", |ui| {
                if streams.is_empty() {
                    ui.label("No timestamped streams");
                    return;
                }

                let selected = self.recording_stream.get_or_insert_with(|| {
                    streams
                        .iter()
                        .position(|(name, _)| name.starts_with("ROBOT_POSE "))
                        .unwrap_or(0)
                });
                let name = &streams[*selected].0;
                ui.menu(name, |ui| {
                    for (index, (name, _)) in streams.iter().enumerate() {
                        ui.choice(selected, index, name);
                    }
                });

                let timing = &streams[*selected].1;
                theme::inspector_row(ui, "Records", &timing.records.to_string(), true);
                theme::inspector_row(
                    ui,
                    "Distinct sample times",
                    &timing.distinct_sample_times.to_string(),
                    true,
                );
                let rate = timing.observed_hz.map(|value| {
                    if value < 0.001 {
                        "<0.001 Hz".to_owned()
                    } else {
                        format!("{value:.3} Hz")
                    }
                });
                theme::inspector_row(
                    ui,
                    "Observed rate",
                    rate.as_deref().unwrap_or("—"),
                    rate.is_some(),
                );
                let gap = timing.largest_gap_s.map(|value| {
                    if value < 1.0 {
                        format!("{:.3} ms", value * 1000.0)
                    } else {
                        format!("{value:.3} s")
                    }
                });
                theme::inspector_row(
                    ui,
                    "Largest gap",
                    gap.as_deref().unwrap_or("—"),
                    gap.is_some(),
                );
                if let Some(missing) = timing.missing_sequences {
                    theme::inspector_row(ui, "Missing pose sequences", &missing.to_string(), true);
                }
            });
        }
    }
}
mod scene_view;
mod timeline;
mod view_cube;
mod viewport;

/// Restore the operator's framing after a focused edit without replacing the replay.
pub(crate) struct Navigation {
    direction: Vec3,
    pan: Vec3,
    shift: Vec2,
    distance: f32,
    zoom: f32,
    orthographic: bool,
    adjusted: bool,
}

impl Replay {
    pub(crate) fn align(&mut self, normal: Vec3) {
        self.fit_view();
        self.orthographic = true;
        self.animate_to(normal);
    }
    pub(crate) fn navigation(&self) -> Navigation {
        let (right, up) = self.axes();
        Navigation {
            direction: right.cross(up).normalize(),
            pan: self.pan,
            shift: self.lens_shift,
            distance: self.distance,
            zoom: self.magnification,
            orthographic: self.orthographic,
            adjusted: self.user_adjusted,
        }
    }
    pub(crate) fn restore_navigation(&mut self, view: Navigation) {
        self.pan = view.pan;
        self.lens_shift = view.shift;
        self.distance = view.distance;
        self.magnification = view.zoom;
        self.orthographic = view.orthographic;
        self.user_adjusted = view.adjusted;
        self.animate_to(view.direction);
    }
}

#[derive(Clone, Copy)]
pub(crate) enum DriverSide {
    West,
    East,
    South,
    North,
}

impl DriverSide {
    pub(crate) const ALL: [Self; 4] = [Self::West, Self::East, Self::South, Self::North];

    pub(crate) fn label(self) -> &'static str {
        match self {
            Self::West => "Red driver (west)",
            Self::East => "Blue driver (east)",
            Self::South => "Red driver (south)",
            Self::North => "Blue driver (north)",
        }
    }

    fn eye(self) -> Vec3 {
        // Standing eye height and clearance outside the field perimeter, in meters.
        let offset = FIELD_HALF_M + 0.52;
        let [x, y] = match self {
            Self::West => [-offset, 0.],
            Self::East => [offset, 0.],
            Self::South => [0., -offset],
            Self::North => [0., offset],
        };
        scene::ground(x, y, 1.6)
    }
}

impl Replay {
    pub(crate) fn field_overview(&mut self) {
        self.scene_view = Some(SceneView::Field);
        self.reset_camera();
    }

    pub(crate) fn driver_view(&mut self, side: DriverSide) {
        self.scene_view = Some(SceneView::Field);
        self.follow = false;
        let eye = side.eye();
        self.orbit_from_camera(eye, -eye.normalize());
    }

    pub(crate) fn toggle_robot_follow(&mut self) {
        let follow = !self.follow;
        self.field_overview();
        self.follow = follow;
        if follow {
            // Frame the robot and its immediate surroundings.
            self.distance = 2.6;
            self.user_adjusted = true;
        }
    }

    pub(crate) fn field_camera_target(&self, robot: Option<Vec3>) -> Vec3 {
        self.pan
            + if self.follow {
                if robot.is_some() {
                    self.follow_target.set(robot);
                }
                self.follow_target.get().unwrap_or_default()
            } else {
                Vec3::ZERO
            }
    }
}
