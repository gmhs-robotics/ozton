//! Interactive replay controls, plots and native 3D viewport.
use std::collections::HashMap;

use eframe::egui as eg;
pub(crate) use scene_view::SceneView;

use crate::{render3d::*, scene};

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
    effects: Effects,
    play: bool,
    speed: f64,
    top: bool,
    follow: bool,
    future: bool,
    full_trail: bool,
    ranges: bool,
    reference: bool,
    layers: [bool; 5],
    layout: scene::FieldLayout,
    scene_view: Option<SceneView>,
    az: f32,
    pitch: f32,
    distance: f32,
    pan: Vec3,
    user_adjusted: bool,
    mouse: Option<(f32, f32)>,
    touch: scene::TouchTracker,
    tab: usize,
    filter: String,
    pinned: Vec<String>,
    init: bool,
    record_limit: usize,
    recording_stream: Option<usize>,
    plot_cache_key: (usize, u64),
    plot_cache: HashMap<String, Vec<egui_plot::PlotPoint>>,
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
            follow: false,
            future: false,
            full_trail: false,
            ranges: true,
            reference: true,
            layers: [true, true, true, false, false],
            layout: scene::FieldLayout::Match,
            scene_view: None,
            az: DEFAULT_CAMERA_AZIMUTH,
            pitch: DEFAULT_CAMERA_PITCH,
            distance: DEFAULT_CAMERA_DISTANCE,
            pan: Vec3::ZERO,
            user_adjusted: false,
            mouse: None,
            touch: scene::TouchTracker,
            tab: 0,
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
    pub fn jump_live(&mut self, duration: f64) {
        self.t = duration;
        self.play = false;
        self.follow_live = true;
    }
    pub fn reset(&mut self) {
        *self = Self::default();
    }
    pub fn reset_camera(&mut self) {
        self.az = DEFAULT_CAMERA_AZIMUTH;
        self.pitch = DEFAULT_CAMERA_PITCH;
        self.distance = DEFAULT_CAMERA_DISTANCE;
        self.pan = Vec3::ZERO;
        self.top = false;
        self.follow = false;
        self.user_adjusted = false;
    }

    /// Computes the camera distance required to fit the entire VEX field (walls included)
    /// inside a viewport of the given width/height aspect ratio with comfortable padding.
    pub(crate) fn fit_field_distance(&self, aspect: f32) -> f32 {
        let aspect = aspect.max(0.1);
        if self.top {
            let span = (2.0 * FIELD_HALF_M) / FIELD_FIT_MARGIN;
            return span.max(span / aspect).clamp(0.5, 30.0);
        }
        let tan_y = 22.5_f32.to_radians().tan();
        let tan_x = tan_y * aspect;
        let dir_to_cam = vec3(
            self.pitch.cos() * self.az.sin(),
            self.pitch.sin(),
            self.pitch.cos() * self.az.cos(),
        );
        let (right, up) = self.axes();

        let mut needed = 0.5_f32;
        for sx in [-FIELD_HALF_M, FIELD_HALF_M] {
            for sy in [0.0, FIELD_WALL_TOP_M] {
                for sz in [-FIELD_HALF_M, FIELD_HALF_M] {
                    let corner = vec3(sx, sy, sz);
                    let cx = corner.dot(right).abs();
                    let cy = corner.dot(up).abs();
                    let z_toward_cam = corner.dot(dir_to_cam);
                    let req_x = z_toward_cam + cx / (FIELD_FIT_MARGIN * tan_x);
                    let req_y = z_toward_cam + cy / (FIELD_FIT_MARGIN * tan_y);
                    needed = needed.max(req_x).max(req_y);
                }
            }
        }
        needed.clamp(0.5, 30.0)
    }

    pub fn is_playing(&self) -> bool {
        self.play
    }

    pub fn display_inspector_rows(
        &mut self,
        ui: &mut eg::Ui,
        default_view: Option<SceneView>,
        layout: Option<scene::FieldLayout>,
    ) {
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
            ui.menu_button(route_label, |ui| {
                if ui
                    .selectable_label(self.layers[0] && self.reference, "Both")
                    .clicked()
                {
                    self.layers[0] = true;
                    self.reference = true;
                    ui.close_menu();
                }
                if ui
                    .selectable_label(self.layers[0] && !self.reference, "Traveled")
                    .clicked()
                {
                    self.layers[0] = true;
                    self.reference = false;
                    ui.close_menu();
                }
                if ui
                    .selectable_label(!self.layers[0] && self.reference, "Planned")
                    .clicked()
                {
                    self.layers[0] = false;
                    self.reference = true;
                    ui.close_menu();
                }
                if ui
                    .selectable_label(!self.layers[0] && !self.reference, "Off")
                    .clicked()
                {
                    self.layers[0] = false;
                    self.reference = false;
                    ui.close_menu();
                }
                ui.separator();
                self.trail_controls(ui);
                ui.checkbox(&mut self.ranges, "Measured ranges");
            });
        });
        let view_label = if self.top { "Top" } else { "3D Orbit" };
        crate::theme::inspector_control_row(ui, "View", |ui| {
            ui.menu_button(view_label, |ui| {
                self.driver_views(ui);
                if ui.selectable_label(self.top, "Top").clicked() {
                    self.top = true;
                    ui.close_menu();
                }
                if ui.selectable_label(!self.top, "3D Orbit").clicked() {
                    self.top = false;
                    ui.close_menu();
                }
                ui.separator();
                if ui.checkbox(&mut self.follow, "Follow robot").changed() {
                    self.pan = Vec3::ZERO;
                }
            });
        });
        if let Some(layout) = layout {
            crate::theme::inspector_row(ui, "Field", layout.label(), false);
            return;
        }
        crate::theme::inspector_control_row(ui, "Field", |ui| {
            ui.menu_button(self.layout.label(), |ui| {
                for mode in [
                    scene::FieldLayout::Match,
                    scene::FieldLayout::Skills,
                    scene::FieldLayout::Empty,
                ] {
                    if ui
                        .selectable_value(&mut self.layout, mode, mode.label())
                        .clicked()
                    {
                        ui.close_menu();
                    }
                }
            });
        });
    }
    fn driver_views(&mut self, ui: &mut eg::Ui) {
        // Eye height and clearance beyond the 12 ft field are practice defaults.
        for (name, eye) in [
            ("Red driver · west", vec3(-2.35, 1.6, 0.0)),
            ("Blue driver · east", vec3(2.35, 1.6, 0.0)),
            ("Red driver · south", vec3(0.0, 1.6, 2.35)),
            ("Blue driver · north", vec3(0.0, 1.6, -2.35)),
        ] {
            if ui.button(name).clicked() {
                self.scene_view = Some(SceneView::Field);
                self.follow = false;
                self.top = false;
                self.orbit_from_camera(eye, -eye.normalize());
                ui.close_menu();
            }
        }
    }
    pub fn view_menus(
        &mut self,
        ui: &mut eg::Ui,
        default_view: Option<SceneView>,
        simulation: bool,
    ) {
        ui.menu_button("View", |ui| {
            if let Some(default_view) = default_view {
                self.scene_choices(ui, default_view);
                ui.separator();
            }
            self.driver_views(ui);
            ui.separator();
            ui.checkbox(&mut self.top, "Top view");
            if ui.checkbox(&mut self.follow, "Follow robot").changed() {
                self.pan = Vec3::ZERO;
            }
            ui.separator();
            if !simulation {
                for mode in [
                    scene::FieldLayout::Match,
                    scene::FieldLayout::Skills,
                    scene::FieldLayout::Empty,
                ] {
                    if ui
                        .selectable_value(&mut self.layout, mode, mode.label())
                        .clicked()
                    {
                        ui.close_menu();
                    }
                }
            }
        });
        ui.menu_button("Overlays", |ui| {
            self.trail_controls(ui);
            ui.checkbox(&mut self.reference, "Planned path");
            ui.checkbox(&mut self.ranges, "Measured ranges");
            for (i, name) in scene::NAMES.iter().enumerate() {
                ui.checkbox(&mut self.layers[i], *name);
            }
            ui.separator();
            ui.checkbox(&mut self.show_statistics, "Render statistics");
        });
    }

    fn trail_controls(&mut self, ui: &mut eg::Ui) {
        ui.checkbox(&mut self.full_trail, "Full trail")
            .on_hover_text("Show the whole traveled trail. The default shows the last 30 seconds.");
        ui.checkbox(&mut self.future, "Future trail")
            .on_hover_text("Show the next 30 seconds, or the rest of the run with Full trail.");
    }
    fn zoom_factor(&self) -> f32 {
        if self.top {
            1.
        } else {
            2. * 22.5f32.to_radians().tan()
        }
    }
    fn pan_scale(&self, rect: eg::Rect) -> f32 {
        self.distance * self.zoom_factor() / rect.height().max(1.)
    }
    pub fn camera_input(&mut self, ui: &eg::Ui, response: &eg::Response, rect: eg::Rect) -> bool {
        self.scene_camera_input(ui, response, rect, SceneView::Field)
    }

    pub fn scene_camera_input(
        &mut self,
        ui: &eg::Ui,
        response: &eg::Response,
        rect: eg::Rect,
        view: SceneView,
    ) -> bool {
        if view == SceneView::Field
            && !self.user_adjusted
            && rect.width() >= 2.0
            && rect.height() >= 2.0
        {
            self.distance = self.fit_field_distance(rect.width() / rect.height());
        }
        let before = self.orbit();
        let (right, up) = self.axes();
        let zoom_factor = self.zoom_factor();
        let scale = self.pan_scale(rect);

        // 1. Touchscreen multi-touch (Macroquad native touches: 1-finger orbit/pan, 2-finger pinch+pan).
        let touch = self.touch.sample(rect);
        if touch.active_count >= 2 {
            if touch.pan_delta != eg::Vec2::ZERO {
                self.pan += (-right * touch.pan_delta.x + up * touch.pan_delta.y) * scale;
            }
            if (touch.zoom_ratio - 1.0).abs() > 1e-4 {
                let before = self.distance;
                self.distance = (before / touch.zoom_ratio).clamp(0.5, 30.0);
                if let Some(center) = touch.center {
                    let delta = (before - self.distance) * zoom_factor / rect.height().max(1.0);
                    self.pan += (right * (center.x - rect.center().x)
                        + up * (rect.center().y - center.y))
                        * delta;
                }
            }
            self.mouse = None;
            let changed = self.orbit() != before;
            if changed {
                self.user_adjusted = true;
            }
            return changed;
        } else if touch.active_count == 1 && touch.one_delta != eg::Vec2::ZERO {
            if self.top {
                self.pan += (-right * touch.one_delta.x + up * touch.one_delta.y) * scale;
            } else {
                self.az -= touch.one_delta.x * 0.008;
                self.pitch = (self.pitch + touch.one_delta.y * 0.008)
                    .clamp(-std::f32::consts::FRAC_PI_2, std::f32::consts::FRAC_PI_2);
            }
            self.mouse = None;
            let changed = self.orbit() != before;
            if changed {
                self.user_adjusted = true;
            }
            return changed;
        }

        // 2. egui multi-touch / touchpad pinch-to-zoom + smooth scroll + mouse drag.
        let (current, primary, mid, right_button, shift, wheel, smooth_scroll, pinch, egui_touch) =
            ui.input(|i| {
                (
                    i.pointer.hover_pos().map(|p| (p.x, p.y)),
                    i.pointer.primary_down(),
                    i.pointer.middle_down(),
                    i.pointer.secondary_down(),
                    i.modifiers.shift,
                    i.raw_scroll_delta.y,
                    i.smooth_scroll_delta,
                    i.zoom_delta(),
                    i.multi_touch(),
                )
            });

        if response.hovered() || response.dragged() {
            if let Some(mt) = egui_touch {
                if mt.translation_delta != eg::Vec2::ZERO {
                    self.pan +=
                        (-right * mt.translation_delta.x + up * mt.translation_delta.y) * scale;
                }
                if (mt.zoom_delta - 1.0).abs() > 1e-4 {
                    let before = self.distance;
                    self.distance = (before / mt.zoom_delta).clamp(0.5, 30.0);
                    let delta = (before - self.distance) * zoom_factor / rect.height().max(1.0);
                    self.pan += (right * (mt.center_pos.x - rect.center().x)
                        + up * (rect.center().y - mt.center_pos.y))
                        * delta;
                }
            }
            if (pinch - 1.0).abs() > 1e-4 {
                let before = self.distance;
                self.distance = (before / pinch).clamp(0.5, 30.0);
                if let Some((x, y)) = current {
                    let delta = (before - self.distance) * zoom_factor / rect.height().max(1.0);
                    self.pan +=
                        (right * (x - rect.center().x) + up * (rect.center().y - y)) * delta;
                }
            }
            // Touchpad two-finger pan when Shift is held or scrolling horizontally.
            if (shift && smooth_scroll != eg::Vec2::ZERO) || smooth_scroll.x.abs() > 0.5 {
                self.pan += (-right * smooth_scroll.x + up * smooth_scroll.y) * scale;
            } else if wheel != 0.0 && (pinch - 1.0).abs() <= 1e-4 {
                let before = self.distance;
                self.distance = (before / scene::wheel_zoom(wheel)).clamp(0.5, 30.0);
                if let Some((x, y)) = current {
                    let delta = (before - self.distance) * zoom_factor / rect.height().max(1.0);
                    self.pan +=
                        (right * (x - rect.center().x) + up * (rect.center().y - y)) * delta;
                }
            }
        }

        if let (Some((x, y)), Some((px, py))) = (current, self.mouse) {
            if response.dragged() {
                let dx = x - px;
                let dy = y - py;
                if mid || ((right_button || primary) && shift) || (self.top && primary) {
                    self.pan += (-right * dx + up * dy) * scale;
                } else if (right_button || primary) && !self.top {
                    self.az -= dx * 0.008;
                    self.pitch = (self.pitch + dy * 0.008)
                        .clamp(-std::f32::consts::FRAC_PI_2, std::f32::consts::FRAC_PI_2);
                }
            }
        }
        self.mouse = current;
        let changed = self.orbit() != before;
        if changed {
            self.user_adjusted = true;
        }
        changed
    }

    fn orbit(&self) -> (f32, f32, f32, Vec3) {
        (self.az, self.pitch, self.distance, self.pan)
    }

    pub fn orbit_from_camera(&mut self, eye: Vec3, forward: Vec3) {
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
        if self.top {
            (Vec3::X, vec3(0.0, 0.0, -1.0))
        } else {
            (
                vec3(self.az.cos(), 0.0, -self.az.sin()),
                vec3(
                    -self.pitch.sin() * self.az.sin(),
                    self.pitch.cos(),
                    -self.pitch.sin() * self.az.cos(),
                ),
            )
        }
    }
}

mod inspector;
mod joints;
mod navigation;
mod recording_timing;
mod scene_view;
mod timeline;
mod viewport;

pub(crate) fn draw_fps_overlay(ui: &eg::Ui, rect: eg::Rect, stats: (usize, usize)) {
    let dt = ui.ctx().input(|i| i.stable_dt);
    let fps = if dt > 1e-4 {
        (1.0 / dt).round() as i32
    } else {
        0
    };
    let label = match stats {
        (tris, batches) if batches > 0 => {
            let tri_text = if tris >= 1_000 {
                format!("{:.0}k tris", tris as f32 / 1000.0)
            } else {
                format!("{tris} tris")
            };
            format!("{fps} FPS · {tri_text} · {batches} batches")
        }
        _ => format!("{fps} FPS"),
    };
    let pos = rect.left_top() + eg::vec2(10.0, 10.0);
    let font = eg::FontId::monospace(11.5);
    let galley = ui.painter().layout_no_wrap(label, font, eg::Color32::WHITE);
    let pad = eg::vec2(7.0, 4.0);
    let bg_rect = eg::Rect::from_min_size(pos, galley.size() + pad * 2.0);
    ui.painter().rect_filled(
        bg_rect,
        4.0,
        eg::Color32::from_rgba_unmultiplied(12, 14, 18, 190),
    );
    ui.painter().galley(pos + pad, galley, eg::Color32::WHITE);
}
