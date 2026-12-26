//! Interactive replay controls, plots and native 3D viewport.
use std::collections::HashMap;

pub(crate) use camera_presets::DriverSide;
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

pub struct Replay {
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
    future: bool,
    full_trail: bool,
    ranges: bool,
    reference: bool,
    layers: [bool; 5],
    layout: Option<scene::FieldLayout>,
    pub(crate) scoring: bool,
    pub(crate) judgments: bool,
    pub(crate) scene_view: Option<SceneView>,
    az: f32,
    pitch: f32,
    distance: f32,
    pub(crate) pan: Vec3,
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
            future: false,
            full_trail: false,
            ranges: true,
            reference: true,
            layers: [true, true, true, false, false],
            layout: None,
            scoring: true,
            judgments: true,
            scene_view: None,
            az: DEFAULT_CAMERA_AZIMUTH,
            pitch: DEFAULT_CAMERA_PITCH,
            distance: DEFAULT_CAMERA_DISTANCE,
            pan: Vec3::ZERO,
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
    pub(crate) fn use_simulation_overlays(&mut self) {
        self.layers.fill(false);
        self.reference = false;
        self.ranges = false;
        self.judgments = false;
    }

    pub(crate) fn reset_simulation(&mut self) {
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
            effects: self.effects,
            show_statistics: self.show_statistics,
            ..Self::default()
        };
    }
    pub(crate) fn apply_render_prefs(
        &mut self,
        orthographic: bool,
        effects: Effects,
        show_stats: bool,
    ) {
        self.orthographic = orthographic;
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
        let route_label = match (self.layers[0], self.reference) {
            (true, true) => "Both",
            (true, false) => "Traveled",
            (false, true) => "Planned",
            (false, false) => "Off",
        };
        crate::theme::inspector_control_row(ui, "Route", |ui| {
            ui.menu(route_label, |ui| {
                if ui.action(true, self.layers[0] && self.reference, "Both") {
                    self.layers[0] = true;
                    self.reference = true;
                }
                if ui.action(true, self.layers[0] && !self.reference, "Traveled") {
                    self.layers[0] = true;
                    self.reference = false;
                }
                if ui.action(true, !self.layers[0] && self.reference, "Planned") {
                    self.layers[0] = false;
                    self.reference = true;
                }
                if ui.action(true, !self.layers[0] && !self.reference, "Off") {
                    self.layers[0] = false;
                    self.reference = false;
                }
                ui.separator();
                self.trail_controls(ui);
                ui.toggle(&mut self.ranges, "Measured ranges");
            });
        });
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

    pub(crate) fn field_layout(&self, recorded: Option<scene::FieldLayout>) -> scene::FieldLayout {
        self.layout
            .or(recorded)
            .unwrap_or(scene::FieldLayout::Match)
    }

    pub(crate) fn field_picker(
        &mut self,
        ui: &mut Form,
        game: ozton_sim_core::games::ProjectGame,
        recorded: Option<scene::FieldLayout>,
    ) {
        crate::theme::inspector_control_row(ui, "Field", |ui| {
            ui.menu(self.field_layout(recorded).label(), |ui| {
                ui.choice(&mut self.layout, None, "Automatic");
                for layout in game.layouts() {
                    if let Some(mode) = crate::sim_events::field_layout(layout.id) {
                        ui.choice(&mut self.layout, Some(mode), layout.label);
                    }
                }
            });
        });
    }
    fn driver_views(&mut self, ui: &mut Form) {
        for side in DriverSide::ALL {
            if ui.button(side.label()) {
                self.driver_view(side);
            }
        }
    }
    pub fn overlay_menu(&mut self, ui: &mut Form) {
        ui.menu("Overlays", |ui| {
            for (layer, name) in self.layers.iter_mut().zip(scene::NAMES).skip(1) {
                ui.toggle(layer, name);
            }
        });
    }

    fn trail_controls(&mut self, ui: &mut Form) {
        ui.toggle(&mut self.full_trail, "Full trail");
        ui.toggle(&mut self.future, "Future trail");
    }
    pub(crate) fn fit_view(&mut self) {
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

mod camera_presets;
pub(crate) mod capture;
pub(crate) mod diagnostics;
mod inspector;
mod joints;
mod navigation;
mod recording_timing;
mod scene_view;
mod timeline;
mod view_cube;
mod viewport;
