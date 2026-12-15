//! Interactive replay controls, plots and native 3D viewport.
use std::collections::HashMap;

use egui_macroquad::egui as eg;
use macroquad::prelude::*;

use crate::{log::Session, models, scene};
const DEFAULT_CAMERA_DISTANCE: f32 = 6.9;
pub struct Replay {
    pub t: f64,
    pub follow_live: bool,
    brain_screen: crate::brain_screen::BrainScreen,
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
            follow_live: true,
            brain_screen: Default::default(),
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
        robot_model: Option<&models::RobotModel>,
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
            robot_model,
            if setup {
                scene::FieldLayout::Empty
            } else if field_preview {
                scene::FieldLayout::Match
            } else {
                self.layout
            },
        );
        if setup {
            scene::draw_setup(cfg, robot_model);
        }
        set_default_camera();
    }

    pub fn render_live(
        &self,
        rect: eg::Rect,
        cfg: &scene::Config,
        assets: Option<&models::Assets>,
        robot_model: Option<&models::RobotModel>,
        pose: Option<[f32; 3]>,
    ) {
        if self.activate_camera(rect, self.pan) {
            if let Some(assets) = assets {
                scene::draw_field(cfg, assets, scene::FieldLayout::Match);
            }
            if let Some(position) = pose {
                scene::draw_live_robot(position, cfg, robot_model);
            }
            set_default_camera();
        }
    }

    #[allow(clippy::too_many_arguments)]
    pub fn render_sim(
        &self,
        rect: eg::Rect,
        session: Option<&Session>,
        cfg: &scene::Config,
        assets: Option<&models::Assets>,
        robot_model: Option<&models::RobotModel>,
        field_layout: Option<scene::FieldLayout>,
        dynamic_pieces: Option<&[scene::DynamicPiece]>,
        truth_3d: Option<scene::TruthPose3D>,
        bodies: Option<&std::collections::BTreeMap<String, ozton_sim_core::protocol::BodyPose>>,
        score: Option<&ozton_sim_core::ScoreBreakdown>,
        screen_plane: Option<ozton_sim_core::protocol::ScreenPlane>,
        colliding: bool,
        truth_trail: &[[f32; 3]],
    ) {
        let target = if self.follow {
            truth_3d.map_or(Vec3::ZERO, |p| scene::ground(p.x, p.y, p.z))
        } else {
            Vec3::ZERO
        } + self.pan;
        if !self.activate_camera(rect, target) {
            return;
        }
        scene::draw_sim(
            session,
            cfg,
            self.t,
            &self.layers,
            self.ranges,
            self.reference,
            assets,
            robot_model,
            field_layout.unwrap_or(self.layout),
            dynamic_pieces,
            truth_3d,
            bodies,
            score,
            screen_plane.is_some(),
            colliding,
            truth_trail,
        );
        if let Some(plane) = screen_plane {
            self.brain_screen.draw(plane);
        }
        set_default_camera();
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
        scene::set_camera_scale(position, self.top.then_some(self.distance));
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
            z_near: 0.08,
            z_far: 35.0,
            aspect: Some(rect.width() / rect.height()),
            viewport: Some(scene::viewport(rect)),
            ..Default::default()
        });
        true
    }
}

mod inspector;
mod timeline;

pub(crate) fn draw_fps_overlay(
    ui: &eg::Ui,
    rect: eg::Rect,
    robot_model: Option<&models::RobotModel>,
) {
    let fps = macroquad::time::get_fps();
    let label = match robot_model {
        Some(m) => {
            let tris = m.triangles;
            let tri_text = if tris >= 1_000 {
                format!("{:.0}k tris", tris as f32 / 1000.0)
            } else {
                format!("{tris} tris")
            };
            format!("{fps} FPS · {tri_text} · {} batches", m.draw_calls())
        }
        None => format!("{fps} FPS"),
    };
    let pos = rect.left_top() + eg::vec2(10.0, 10.0);
    let font = eg::FontId::monospace(11.5);
    let galley = ui
        .painter()
        .layout_no_wrap(label, font, eg::Color32::WHITE);
    let pad = eg::vec2(7.0, 4.0);
    let bg_rect = eg::Rect::from_min_size(pos, galley.size() + pad * 2.0);
    ui.painter().rect_filled(
        bg_rect,
        4.0,
        eg::Color32::from_rgba_unmultiplied(12, 14, 18, 190),
    );
    ui.painter().galley(pos + pad, galley, eg::Color32::WHITE);
}

impl crate::App {
    pub(crate) fn field_workspace_ui(&mut self, ctx: &eg::Context) {
        use std::path::Path;

        use crate::{desktop_shell::Page, theme::Palette, FieldSource};

        if self.field_source == FieldSource::Live {
            self.live.ensure_scanned();
        }
        let live_view = self.live.view();
        #[cfg(unix)]
        let sim_view = self.sim.view();
        let root = self.root().map(Path::to_path_buf);
        let old_session = self.session;

        eg::TopBottomPanel::top("field_controls").show(ctx, |ui| {
            ui.horizontal_wrapped(|ui| {
                let prev_source = self.field_source;
                ui.selectable_value(&mut self.field_source, FieldSource::Live, "USB")
                    .on_hover_text("Stream live binary events from a connected V5 Brain or controller");
                ui.selectable_value(
                    &mut self.field_source,
                    FieldSource::Recording,
                    "Replay",
                )
                .on_hover_text("Replay a recorded binary .log file from USB, SD card, or Simulation");
                ui.selectable_value(&mut self.field_source, FieldSource::Sim, "Simulation")
                    .on_hover_text("Run robot firmware in the 3D physics simulator and scrub live");
                if self.field_source != prev_source {
                    self.replay.follow_live = self.field_source != FieldSource::Recording;
                }
                ui.separator();

                match self.field_source {
                    FieldSource::Sim => {
                        if let Some(path) = self.sim.toolbar(ui, root.as_deref()) {
                            self.load_run(path);
                        }
                    }
                    FieldSource::Live => {
                        self.live.toolbar(
                            ui,
                            self.deployment.busy() || self.terminal.busy(),
                            root.as_deref(),
                        );
                        if self.live.active() && ui.button("Stop & review").clicked() {
                            self.live.stop_and_review();
                        }
                        let capture = self.live.capture_path().map(Path::to_path_buf);
                        if ui
                            .add_enabled(
                                capture.is_some() && !self.recordings.busy(),
                                eg::Button::new("Review capture"),
                            )
                            .clicked()
                        {
                            if let Some(path) = capture.clone() {
                                self.load_run(path);
                            }
                        }
                        if let Some(path) = capture {
                            let active = self.live.active();
                            let connected = self.live.connected();
                            let finalizing = self.live.stopping();
                            let exists = path.is_file();
                            let p = Palette::from_ui(ui);
                            let (label, color) = if active && connected {
                                ("RECORDING · AUTO-SAVING", p.green)
                            } else if active && finalizing {
                                ("FINALIZING LOG", p.yellow)
                            } else if active {
                                ("OPENING LOG", p.yellow)
                            } else if exists {
                                ("SAVED", p.green)
                            } else {
                                ("LOG UNAVAILABLE", p.red)
                            };
                            ui.colored_label(color, label);
                            if ui.small_button("Copy path").clicked() {
                                if crate::clipboard::set_text(&path.display().to_string()) {
                                    self.succeed("Log path copied");
                                } else {
                                    self.fail("Clipboard unavailable");
                                }
                            }
                            if ui.small_button("Open folder").clicked() {
                                crate::clipboard::open_folder(&path);
                            }
                            let save_copy = ui
                                .add_enabled(!active && exists, eg::Button::new("Save copy…"))
                                .on_disabled_hover_text(
                                    "Stop the capture first; the original is already being saved automatically.",
                                );
                            if save_copy.clicked() {
                                self.save_recording_copy(path);
                            }
                        }
                        if let Some(view) = &live_view {
                            ui.label(format!(
                                "{} records · {:.1} KiB · {} corrupt",
                                view.rows,
                                view.bytes as f64 / 1024.0,
                                view.rejected
                            ));
                        }
                    }
                    FieldSource::Recording => {
                        if let Some(run) = &self.recordings.loaded {
                            let run_path = run.path.clone();
                            let run_name = run_path
                                .file_name()
                                .map(|name| name.to_string_lossy().into_owned())
                                .unwrap_or_else(|| "Recording".into());
                            let session_count = run.sessions.len();
                            ui.strong(&run_name)
                                .on_hover_text(run_path.display().to_string());
                            let save_copy = ui
                                .add_enabled(
                                    !self.live.active() && run_path.is_file(),
                                    eg::Button::new("Save copy…"),
                                )
                                .on_disabled_hover_text(
                                    "Stop the active USB capture before saving a copy.",
                                );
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
                        } else {
                            if crate::theme::primary(ui, "Open recording…").clicked() {
                                self.open_recording();
                            }
                            if ui.button("Browse run library").clicked() {
                                self.page = Page::Runs;
                            }
                        }
                    }
                }
            });
            ui.horizontal_wrapped(|ui| self.replay.toolbar(ui));
        });

        if old_session != self.session {
            self.replay.reset();
            self.tuning = Default::default();
        }
        #[cfg(unix)]
        if self.field_source == FieldSource::Sim {
            self.sim.poll_driver_input(ctx, true);
        }

        // Resolve ONE unified (Session, report, is_streaming) across USB, Replay, and Simulation.
        let (active_session, active_report, is_streaming): (
            Option<std::sync::Arc<crate::log::Session>>,
            Option<serde_json::Value>,
            bool,
        ) = match self.field_source {
            FieldSource::Live => (
                live_view.as_ref().map(|v| std::sync::Arc::clone(&v.session)),
                live_view.as_ref().map(|v| v.report.clone()),
                self.live.active(),
            ),
            FieldSource::Recording => (
                self.recordings
                    .loaded
                    .as_ref()
                    .map(|run| std::sync::Arc::clone(&run.sessions[self.session])),
                self.recordings
                    .loaded
                    .as_ref()
                    .map(|run| run.reports[self.session].clone()),
                false,
            ),
            FieldSource::Sim => {
                #[cfg(unix)]
                {
                    (
                        sim_view
                            .as_ref()
                            .filter(|v| v.rows > 0)
                            .map(|v| std::sync::Arc::clone(&v.session)),
                        sim_view.as_ref().map(|v| v.report.clone()),
                        self.sim.running(),
                    )
                }
                #[cfg(not(unix))]
                {
                    (None, None, false)
                }
            }
        };

        // ONE unified bottom timeline & scrubber panel across USB, Replay, and Simulation.
        let timeline_max = (ctx.screen_rect().height() * 0.42).max(115.0);
        if let Some(session) = &active_session {
            eg::TopBottomPanel::bottom("field_timeline")
                .resizable(true)
                .height_range(115.0..=timeline_max)
                .default_height(190.0_f32.min(timeline_max))
                .show(ctx, |ui| self.replay.timeline(ui, session, is_streaming));
        }

        // ONE unified right inspector panel across USB, Replay, and Simulation.
        eg::SidePanel::right("field_inspector")
            .resizable(true)
            .width_range(223.0..=(ctx.screen_rect().width() * 0.48).max(223.0))
            .default_width(345.0)
            .show(ctx, |ui| {
                match self.field_source {
                    FieldSource::Sim => {
                        self.sim.controls_panel(ui, active_session.is_some());
                        if self.sim.running() && active_session.is_some() {
                            ui.separator();
                        }
                    }
                    FieldSource::Live if active_session.is_none() => {
                        self.live.inspector(ui);
                    }
                    _ => {}
                }
                if let (Some(session), Some(report)) = (&active_session, &active_report) {
                    self.replay.brain_screen.update(ctx, session, self.replay.t);
                    let interactive = self.field_source == FieldSource::Sim
                        && is_streaming
                        && self.replay.follow_live;
                    if let Some((x, y)) = self.replay.brain_screen.panel(ui, interactive) {
                        self.sim.touch(x, y);
                    }
                    self.replay.inspector(ui, session, report);
                } else if self.field_source == FieldSource::Recording {
                    let p = Palette::from_ui(ui);
                    crate::theme::panel(ui).show(ui, |ui| {
                        ui.set_min_width(ui.available_width());
                        ui.heading("No recording open");
                        ui.label(
                            eg::RichText::new(
                                "Open a .log file from USB, SD card, or Simulation to inspect it.",
                            )
                            .color(p.dim),
                        );
                    });
                }
            });

        eg::CentralPanel::default()
            .frame(eg::Frame::NONE)
            .show(ctx, |ui| {
                let rect = ui.available_rect_before_wrap();
                self.viewport = Some(rect);
                let response = ui.allocate_rect(rect, eg::Sense::click_and_drag());
                self.replay.camera_input(ui, &response, rect);
                draw_fps_overlay(ui, rect, self.robot_model.as_ref());
            });
    }
}
