//! Interactive replay controls, plots and native 3D viewport.
use std::collections::HashMap;

use egui_macroquad::egui as eg;
use macroquad::prelude::*;

use crate::{log::Session, models, scene};
const DEFAULT_CAMERA_DISTANCE: f32 = 6.9;
pub struct Replay {
    pub t: f64,
    play: bool,
    speed: f64,
    top: bool,
    follow: bool,
    future: bool,
    ranges: bool,
    reference: bool,
    layers: [bool; 5],
    layout: scene::FieldLayout,
    az: f32,
    pitch: f32,
    distance: f32,
    pan: Vec3,
    mouse: Option<(f32, f32)>,
    touch: scene::TouchTracker,
    tab: usize,
    filter: String,
    pinned: Vec<String>,
    init: bool,
    record_limit: usize,
    plot_cache_key: (usize, u64),
    plot_cache: HashMap<String, Vec<egui_plot::PlotPoint>>,
}
impl Default for Replay {
    fn default() -> Self {
        Self {
            t: 0.0,
            play: false,
            speed: 1.0,
            top: false,
            follow: false,
            future: false,
            ranges: true,
            reference: true,
            layers: [true, true, true, false, false],
            layout: scene::FieldLayout::Match,
            az: 0.7,
            pitch: 0.95,
            distance: DEFAULT_CAMERA_DISTANCE,
            pan: Vec3::ZERO,
            mouse: None,
            touch: scene::TouchTracker::default(),
            tab: 0,
            filter: String::new(),
            pinned: vec![],
            init: false,
            record_limit: 200,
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
    }
    pub fn reset(&mut self) {
        *self = Self::default();
    }
    pub fn reset_camera(&mut self) {
        self.az = 0.7;
        self.pitch = 0.95;
        self.distance = DEFAULT_CAMERA_DISTANCE;
        self.pan = Vec3::ZERO;
        self.top = false;
        self.follow = false;
    }
    pub fn toolbar(&mut self, ui: &mut eg::Ui) {
        ui.toggle_value(&mut self.top, "Top")
            .on_hover_text("Switch to a top-down field view");
        if ui
            .toggle_value(&mut self.follow, "Follow")
            .on_hover_text("Center the camera on the estimated robot position")
            .changed()
        {
            self.pan = Vec3::ZERO;
        }
        ui.toggle_value(&mut self.future, "Future trail")
            .on_hover_text("Show recorded poses ahead of the playback cursor");
        ui.toggle_value(&mut self.reference, "Planned path")
            .on_hover_text("Show firmware-recorded reference as a dashed white line");
        ui.toggle_value(&mut self.ranges, "Measured ranges")
            .on_hover_text("Show range readings as rays on the field");
        eg::ComboBox::from_id_salt("field_mode")
            .selected_text(self.layout.label())
            .show_ui(ui, |ui| {
                for mode in [
                    scene::FieldLayout::Match,
                    scene::FieldLayout::Skills,
                    scene::FieldLayout::Empty,
                ] {
                    ui.selectable_value(&mut self.layout, mode, mode.label());
                }
            });
        if ui
            .button("Reset camera")
            .on_hover_text("Restore the default orbit and zoom")
            .clicked()
        {
            self.reset_camera();
        }
        ui.separator();
        for (i, name) in scene::NAMES.iter().enumerate() {
            ui.checkbox(&mut self.layers[i], *name);
        }
    }
    pub fn camera_input(&mut self, ui: &eg::Ui, response: &eg::Response, rect: eg::Rect) {
        let (right, up) = self.axes();
        let zoom_factor = if self.top {
            1.0
        } else {
            2.0 * (22.5_f32.to_radians()).tan()
        };
        let scale = self.distance * zoom_factor / rect.height().max(1.0);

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
            return;
        } else if touch.active_count == 1 && touch.one_delta != eg::Vec2::ZERO {
            if self.top {
                self.pan += (-right * touch.one_delta.x + up * touch.one_delta.y) * scale;
            } else {
                self.az -= touch.one_delta.x * 0.008;
                self.pitch = (self.pitch + touch.one_delta.y * 0.008).clamp(0.12, 1.54);
            }
            self.mouse = None;
            return;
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
            if response.hovered() || response.dragged() {
                let dx = x - px;
                let dy = y - py;
                if mid || ((right_button || primary) && shift) || (self.top && primary) {
                    self.pan += (-right * dx + up * dy) * scale;
                } else if (right_button || primary) && !self.top {
                    self.az -= dx * 0.008;
                    self.pitch = (self.pitch + dy * 0.008).clamp(0.12, 1.54);
                }
            }
        }
        self.mouse = current;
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
    pub fn render(
        &self,
        rect: eg::Rect,
        s: &Session,
        cfg: &scene::Config,
        assets: Option<&models::Assets>,
        setup: bool,
        field_preview: bool,
    ) {
        if rect.width() < 2.0 || rect.height() < 2.0 {
            return;
        }
        // egui points and Macroquad screen coordinates may differ on HiDPI screens.
        let target = if self.follow {
            scene::estimate_at(s, self.t).map_or(Vec3::ZERO, |p| scene::ground(p.x, p.y, 0.0))
        } else {
            Vec3::ZERO
        } + self.pan;
        if !self.activate_camera(rect, target) {
            return;
        }
        scene::draw(
            s,
            cfg,
            self.t,
            &self.layers,
            self.future,
            self.ranges,
            self.reference,
            assets,
            if setup {
                scene::FieldLayout::Empty
            } else if field_preview {
                scene::FieldLayout::Match
            } else {
                self.layout
            },
        );
        if setup {
            scene::draw_setup(cfg);
        }
        set_default_camera();
    }

    pub fn render_live(
        &self,
        rect: eg::Rect,
        cfg: &scene::Config,
        assets: Option<&models::Assets>,
        pose: Option<[f32; 3]>,
    ) {
        if self.activate_camera(rect, self.pan) {
            if let Some(assets) = assets {
                scene::draw_field(cfg, assets, scene::FieldLayout::Match);
            }
            if let Some(position) = pose {
                scene::draw_live_robot(position, cfg);
            }
            set_default_camera();
        }
    }

    fn activate_camera(&self, rect: eg::Rect, target: Vec3) -> bool {
        if rect.width() < 2.0 || rect.height() < 2.0 {
            return false;
        }
        let position = if self.top {
            target + vec3(0.0, self.distance, 0.0)
        } else {
            target
                + vec3(
                    self.distance * self.pitch.cos() * self.az.sin(),
                    self.distance * self.pitch.sin(),
                    self.distance * self.pitch.cos() * self.az.cos(),
                )
        };
        set_camera(&Camera3D {
            position,
            target,
            up: if self.top {
                vec3(0.0, 0.0, -1.0)
            } else {
                Vec3::Y
            },
            projection: if self.top {
                Projection::Orthographics
            } else {
                Projection::Perspective
            },
            fovy: if self.top {
                self.distance
            } else {
                45.0_f32.to_radians()
            },
            z_near: 0.05,
            z_far: 80.0,
            aspect: Some(rect.width() / rect.height()),
            viewport: Some(scene::viewport(rect)),
            ..Default::default()
        });
        true
    }
}

mod inspector;
mod timeline;

impl crate::App {
    pub(crate) fn replay_ui(&mut self, ctx: &eg::Context) {
        let run_path = self.recordings.loaded.as_ref().unwrap().path.clone();
        let run_name = run_path
            .file_name()
            .map(|name| name.to_string_lossy().into_owned())
            .unwrap_or_else(|| "Recording".into());
        let session_count = self.recordings.loaded.as_ref().unwrap().sessions.len();
        let old = self.session;
        eg::TopBottomPanel::top("replay_controls").show(ctx, |ui| {
            ui.horizontal_wrapped(|ui| {
                ui.strong(&run_name)
                    .on_hover_text(run_path.display().to_string());
                let save_copy = ui
                    .add_enabled(
                        !self.live.active() && run_path.is_file(),
                        eg::Button::new("Save copy…"),
                    )
                    .on_disabled_hover_text("Stop the active USB capture before saving a copy.");
                if save_copy.clicked() {
                    self.save_recording_copy(run_path.clone());
                }
                if ui.small_button("Copy path").clicked() {
                    if crate::clipboard::set_text(&run_path.display().to_string()) {
                        self.succeed("Log path copied");
                    } else {
                        self.fail("Clipboard unavailable");
                    }
                }
                if ui.small_button("Open folder").clicked() {
                    crate::clipboard::open_folder(&run_path);
                }
                if session_count > 1 {
                    eg::ComboBox::from_id_salt("replay_session")
                        .selected_text(format!("Session {}", self.session + 1))
                        .show_ui(ui, |ui| {
                            for i in 0..session_count {
                                ui.selectable_value(
                                    &mut self.session,
                                    i,
                                    format!("Session {}", i + 1),
                                );
                            }
                        });
                }
                self.replay.toolbar(ui);
            });
        });
        if old != self.session {
            self.replay.reset();
            self.tuning = Default::default();
        }
        let run = self.recordings.loaded.as_ref().unwrap();
        let session = &run.sessions[self.session];
        eg::SidePanel::right("replay_inspector")
            .resizable(true)
            .width_range(223.0..=(ctx.screen_rect().width() * 0.48).max(223.0))
            .default_width(345.0)
            .show(ctx, |ui| {
                self.replay
                    .inspector(ui, session, &run.reports[self.session])
            });
        let timeline_max = (ctx.screen_rect().height() * 0.42).max(115.0);
        eg::TopBottomPanel::bottom("timeline")
            .resizable(true)
            .height_range(115.0..=timeline_max)
            .default_height(190.0_f32.min(timeline_max))
            .show(ctx, |ui| self.replay.timeline(ui, session));
        eg::CentralPanel::default()
            .frame(eg::Frame::NONE)
            .show(ctx, |ui| {
                let rect = ui.available_rect_before_wrap();
                self.viewport = Some(rect);
                let response = ui.allocate_rect(rect, eg::Sense::click_and_drag());
                self.replay.camera_input(ui, &response, rect);
            });
    }
}
