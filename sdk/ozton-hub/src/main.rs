//! Native Ozton engineering workspace.
pub use ozton_analysis::log;

mod brain_screen;
mod clipboard;
mod desktop_commands;
mod desktop_deploy;
mod desktop_description;
mod desktop_diagnostics;
mod desktop_editor;
mod desktop_feedback;
mod desktop_home;
mod desktop_journal;
mod desktop_live;
mod desktop_pages;
mod desktop_project;
mod desktop_replay;
mod desktop_robot;
mod desktop_shell;
mod desktop_sim;
mod desktop_sim_config;
mod desktop_tasks;
mod desktop_terminal;
mod desktop_theme;
mod desktop_tuning;
mod layout;
mod models;
mod scene;
mod sim_events;

use std::path::{Path, PathBuf};

use desktop_feedback::Feedback;
use desktop_project::{prefs_path, write_json, Preferences};
use desktop_shell::Page;
use desktop_tasks::Runs;
use desktop_theme as theme;
use egui_macroquad::egui as eg;
use macroquad::prelude::*;
use ozton_analysis::project::{self, Config, Project};
use serde_json::Value;

fn open_dialog(ext: &[&str]) -> Option<PathBuf> {
    rfd::FileDialog::new()
        .add_filter("Supported files", ext)
        .pick_file()
}

#[derive(Clone, Copy, Default, PartialEq, Eq)]
pub(crate) enum FieldSource {
    #[default]
    Live,
    Recording,
    Sim,
}

#[derive(Default)]
struct App {
    deployment: desktop_deploy::Deployment,
    terminal: desktop_terminal::Terminal,
    prefs: Preferences,
    page: Page,
    field_source: FieldSource,
    project: Option<Project>,
    manifest: Option<PathBuf>,
    dirty: bool,
    new_name: String,
    show_new: bool,
    pending_project: Option<PathBuf>,
    pending_quit: bool,
    exit: bool,
    command: Option<desktop_commands::QuickActions>,
    recordings: Runs,
    runs: Vec<desktop_tasks::RunEntry>,
    run_filter: String,
    confirm_clean_runs: bool,
    session: usize,
    feedback: Feedback,
    description: desktop_description::DescriptionEditor,
    editor: desktop_editor::Editor,
    replay: desktop_replay::Replay,
    live: desktop_live::Live,
    sim: desktop_sim::Sim,
    sim_config: desktop_sim_config::SimConfigPanel,
    tuning: desktop_tuning::Tuning,
    assets: Option<models::Assets>,
    assets_key: String,
    robot_model: Option<models::RobotModel>,
    robot_model_key: String,
    geometry_key: String,
    viewport: Option<eg::Rect>,
    effective: Config,
    diagnostic_filter: String,
    analysis_tab: usize,
    #[cfg(unix)]
    ipc: Option<ozton_cli::instance::HubServer>,
    ipc_sig: String,
}

impl App {
    fn fail(&mut self, error: impl ToString) {
        self.feedback.error(error.to_string());
    }

    fn succeed(&mut self, message: impl Into<String>) {
        self.feedback.success(message.into());
    }

    fn has_changes(&self) -> bool {
        self.dirty || self.description.has_changes()
    }

    fn busy(&self) -> bool {
        self.deployment.busy() || self.recordings.busy() || self.terminal.busy()
    }

    pub(crate) fn request_close(&mut self) {
        self.sim.stop();
        if self.live.active() {
            self.live.stop_and_review();
            self.fail("Closing USB capture; close again after it finishes");
        } else if self.busy() {
            self.fail("Wait for active tasks to finish before closing Ozton Hub");
        } else if self.has_changes() {
            self.pending_quit = true;
        } else {
            self.exit = true;
        }
    }

    fn select_session(&mut self, index: usize) {
        self.session = index;
        self.replay.reset();
        self.tuning = Default::default();
    }

    fn session(&self) -> Option<&log::Session> {
        self.recordings
            .loaded
            .as_ref()?
            .sessions
            .get(self.session)
            .map(std::sync::Arc::as_ref)
    }

    #[cfg(unix)]
    fn sync_ipc(&mut self) {
        let Some(ipc) = self.ipc.as_ref() else {
            return;
        };
        let live_view = self.live.view();
        let live_active = self.live.active();
        let live_connected = self.live.connected();
        let live_capture = self.live.capture_path().map(Path::to_path_buf);
        let live_pose = self.live.pose();
        let (live_rows, live_bytes) = live_view.as_ref().map_or((0, 0), |v| (v.rows, v.bytes));
        let (open_log, session_count, duration_s) = if let Some(run) = &self.recordings.loaded {
            (
                Some(run.path.clone()),
                run.sessions.len(),
                run.sessions.get(self.session).map_or(0.0, |s| s.duration),
            )
        } else if let Some(view) = &live_view {
            (live_capture.clone(), 1, view.session.duration)
        } else {
            (None, 0, 0.0)
        };
        let cursor_bucket = (self.replay.t * 20.0).round() as i64;
        let sig = format!(
            "{:?}|{:?}|{}|{:?}|{}|{}|{}|{}|{}",
            self.manifest,
            open_log,
            self.session,
            self.page.label(),
            cursor_bucket,
            live_active,
            live_connected,
            live_rows,
            live_bytes
        );
        if sig == self.ipc_sig {
            return;
        }
        self.ipc_sig = sig;
        let active_session = if self.page == Page::Field && self.field_source == FieldSource::Live {
            live_view
                .as_ref()
                .map(|v| std::sync::Arc::clone(&v.session))
                .or_else(|| {
                    self.recordings
                        .loaded
                        .as_ref()
                        .and_then(|r| r.sessions.get(self.session))
                        .map(std::sync::Arc::clone)
                })
        } else {
            self.recordings
                .loaded
                .as_ref()
                .and_then(|r| r.sessions.get(self.session))
                .map(std::sync::Arc::clone)
                .or_else(|| {
                    live_view
                        .as_ref()
                        .map(|v| std::sync::Arc::clone(&v.session))
                })
        };
        ipc.update(ozton_cli::instance::HubSnapshot {
            summary: ozton_cli::instance::WorkspaceSummary {
                project_dir: self.root().map(Path::to_path_buf),
                project_name: self.project.as_ref().map(|p| p.name.clone()),
                active_page: self.page.label().to_owned(),
                open_log,
                session_index: self.session,
                session_count,
                cursor_s: self.replay.t,
                duration_s,
                live_active,
                live_connected,
                live_capture,
                live_pose,
                live_rows,
                live_bytes,
            },
            active_session,
        });
    }

    fn refresh_geometry(&mut self) {
        let is_recording = self.page == Page::Field && self.field_source == FieldSource::Recording;
        let session_rows = if is_recording {
            self.session().map_or(0, |s| s.rows.len())
        } else {
            0
        };
        let sim_scene = self.page == Page::Field
            && (self.field_source == FieldSource::Sim
                || (is_recording
                    && self
                        .session()
                        .is_some_and(|s| s.streams.contains_key(sim_events::KIND_SIM_TRUTH))));
        let base = self.root().unwrap_or(Path::new(".")).to_path_buf();
        let align_to_spec = sim_scene || self.page == Page::Robot;
        let (spec, spec_revision) = if align_to_spec {
            self.sim_config.robot_spec(&base)
        } else {
            (None, 0)
        };
        let spec_cad = spec.and_then(|spec| spec.cad.as_ref());
        let cad = self.project.as_ref().and_then(|p| p.cad.as_ref());
        let sim_path = spec_cad.and_then(|cad| {
            if cad.glb_path.as_os_str().is_empty() {
                return None;
            }
            let path = base.join(&cad.glb_path);
            path.is_file().then_some(path)
        });
        let loaded_path = if is_recording {
            self.recordings.loaded.as_ref().map(|r| r.path.as_path())
        } else {
            None
        };
        let geom_key = format!(
            "{:?}|{}|{:?}|{}|{}|{}|{align_to_spec}|{spec_revision}|{sim_path:?}|{cad:?}",
            self.manifest,
            self.dirty,
            loaded_path,
            self.session,
            session_rows,
            self.assets.is_some(),
        );
        if self.geometry_key == geom_key {
            return;
        }
        let spec = spec.cloned();
        let cad = cad.cloned();
        self.geometry_key = geom_key;
        let mut cfg = self
            .project
            .as_ref()
            .map(|p| p.scene.clone())
            .unwrap_or_default();
        if is_recording {
            if let Some(s) = self.session() {
                cfg = cfg.for_session(s);
            }
        }
        let asset_dir = cfg
            .asset_dir
            .as_ref()
            .map(PathBuf::from)
            .map(|p| {
                if p.is_relative() {
                    self.root().unwrap_or(Path::new(".")).join(p)
                } else {
                    p
                }
            })
            .or_else(|| std::env::var_os("OZTON_HUB_ASSETS").map(PathBuf::from));
        let key = format!(
            "{:?}|{}|{}|{}",
            asset_dir, cfg.width_m, cfg.length_m, cfg.override_goals
        );
        if self.assets_key != key {
            self.assets_key = key;
            self.assets = self.load_field(&cfg, asset_dir.as_deref());
        }
        let cad_key = format!(
            "{base:?}|{align_to_spec}|{spec_revision}|{sim_path:?}|{cad:?}|{}|{}",
            cfg.robot_center_right_m, cfg.robot_center_forward_m
        );
        if self.robot_model_key != cad_key {
            self.robot_model_key = cad_key;
            let sim_path = cad.as_ref().map(|cad| base.join(&cad.path)).or(sim_path);
            let loaded = match (spec.as_ref(), sim_path) {
                (Some(spec), Some(path)) if spec.cad.is_some() => {
                    Some(models::RobotModel::load_sim(spec, &path))
                }
                _ => cad
                    .as_ref()
                    .map(|cad| models::RobotModel::load(cad, &cfg, &base)),
            };
            self.robot_model = match loaded {
                Some(Ok(model)) => Some(model),
                Some(Err(err)) => {
                    self.fail(format!("Could not load robot GLB: {err}"));
                    None
                }
                None => None,
            };
        }
        self.effective = cfg;
    }

    fn load_field(&mut self, cfg: &Config, directory: Option<&Path>) -> Option<models::Assets> {
        if ![cfg.width_m, cfg.length_m]
            .iter()
            .all(|&size| size.is_finite() && size > 0.0)
        {
            self.fail("CAD field dimensions must be positive and finite");
            return None;
        }
        if let Some(directory) = directory {
            match models::Assets::load(
                directory,
                cfg.width_m,
                cfg.length_m,
                cfg.override_goals,
                cfg.initial_objects,
            ) {
                Ok(assets) => return Some(assets),
                Err(error) => self.fail(format!("Using the bundled CAD field. {error}")),
            }
        }
        match models::Assets::bundled(cfg.width_m, cfg.length_m, cfg.override_goals) {
            Ok(assets) => Some(assets),
            Err(error) => {
                self.fail(format!("Could not load the bundled CAD field. {error}"));
                None
            }
        }
    }

    fn render(&mut self) {
        if self.project.is_none() {
            return;
        }
        if let Some(rect) = self.viewport {
            self.refresh_geometry();
            if self.page == Page::Field {
                // ONE unified session-driven 3D renderer for USB, Replay, and Simulation.
                let live_view = self.live.view();
                #[cfg(unix)]
                let sim_view = self.sim.view();
                let active_session: Option<std::sync::Arc<log::Session>> = match self.field_source {
                    FieldSource::Live => live_view
                        .as_ref()
                        .filter(|v| v.rows > 0)
                        .map(|v| std::sync::Arc::clone(&v.session)),
                    FieldSource::Recording => self
                        .recordings
                        .loaded
                        .as_ref()
                        .map(|r| std::sync::Arc::clone(&r.sessions[self.session])),
                    FieldSource::Sim => {
                        #[cfg(unix)]
                        {
                            sim_view
                                .as_ref()
                                .filter(|v| v.rows > 0)
                                .map(|v| std::sync::Arc::clone(&v.session))
                        }
                        #[cfg(not(unix))]
                        {
                            None
                        }
                    }
                };

                if let Some(session) = &active_session {
                    if let Some(tr) = sim_events::sim_truth_at(session, self.replay.t) {
                        let pieces = sim_events::sim_pieces_at(session, self.replay.t);
                        let bodies = sim_events::sim_bodies_at(session, self.replay.t);
                        let score = sim_events::sim_score_at(session, self.replay.t);
                        let trail = sim_events::sim_trail(session, self.replay.t, false);
                        let layout_override = if self.field_source == FieldSource::Sim {
                            Some(self.sim.field_layout())
                        } else {
                            None
                        };
                        self.replay.render_sim(
                            rect,
                            Some(session.as_ref()),
                            &self.effective,
                            self.assets.as_ref(),
                            self.robot_model.as_ref(),
                            layout_override,
                            pieces.as_deref(),
                            Some(tr.pose),
                            bodies.as_ref(),
                            score.as_ref(),
                            sim_events::screen_plane_at(session, self.replay.t),
                            tr.colliding,
                            &trail,
                        );
                    } else if scene::estimate_at(session, self.replay.t).is_some()
                        || self.field_source == FieldSource::Recording
                    {
                        self.replay.render(
                            rect,
                            session.as_ref(),
                            &self.effective,
                            self.assets.as_ref(),
                            self.robot_model.as_ref(),
                            false,
                            false,
                        );
                    } else {
                        self.replay.render_live(
                            rect,
                            &self.effective,
                            self.assets.as_ref(),
                            self.robot_model.as_ref(),
                            if self.field_source == FieldSource::Live {
                                self.live.pose()
                            } else {
                                None
                            },
                        );
                    }
                } else {
                    self.replay.render_live(
                        rect,
                        &self.effective,
                        self.assets.as_ref(),
                        self.robot_model.as_ref(),
                        if self.field_source == FieldSource::Live {
                            self.live.pose()
                        } else {
                            None
                        },
                    );
                }
            } else if self.page == Page::Robot {
                self.replay.render(
                    rect,
                    &log::Session::default(),
                    &self.effective,
                    self.assets.as_ref(),
                    self.robot_model.as_ref(),
                    true,
                    false,
                );
            } else if let Some(run) = self.recordings.loaded.as_ref() {
                self.replay.render(
                    rect,
                    &run.sessions[self.session],
                    &self.effective,
                    self.assets.as_ref(),
                    self.robot_model.as_ref(),
                    false,
                    false,
                );
            }
        }
    }
}
pub fn value_ui(ui: &mut eg::Ui, value: &Value) {
    let text = serde_json::to_string_pretty(value).unwrap_or_else(|_| "Invalid JSON".into());
    ui.horizontal(|ui| {
        if ui.small_button("Copy JSON").clicked() {
            ui.ctx().copy_text(text.clone());
        }
    });
    ui.add(eg::Label::new(eg::RichText::new(text).monospace()).wrap());
}
fn conf() -> Conf {
    Conf {
        window_title: "Ozton Robot Hub".into(),
        window_width: 1600,
        window_height: 1000,
        high_dpi: true,
        sample_count: 4,
        ..Default::default()
    }
}
#[macroquad::main(conf)]
async fn main() {
    desktop_journal::initialize();
    let mut app = App::new();
    egui_macroquad::cfg(|ctx| {
        theme::install_fonts(ctx);
        ctx.set_zoom_factor(app.prefs.ui_scale());
        theme::apply(ctx, app.prefs.light, app.prefs.accent);
    });
    prevent_quit();
    loop {
        app.poll();
        #[cfg(unix)]
        app.sync_ipc();
        if is_quit_requested() {
            app.request_close();
            if app.exit {
                break;
            }
        }
        clear_background(theme::scene_color(
            theme::Palette::new(app.prefs.light, app.prefs.accent).bg,
        ));
        egui_macroquad::ui(|ctx| {
            let paste_shortcut = (is_key_down(KeyCode::LeftControl)
                || is_key_down(KeyCode::RightControl)
                || is_key_down(KeyCode::LeftSuper)
                || is_key_down(KeyCode::RightSuper))
                && is_key_pressed(KeyCode::V);
            let shift_insert = (is_key_down(KeyCode::LeftShift)
                || is_key_down(KeyCode::RightShift))
                && is_key_pressed(KeyCode::Insert);
            if paste_shortcut || shift_insert {
                if let Some(text) = clipboard::get_text() {
                    ctx.input_mut(|i| i.events.push(eg::Event::Paste(text)));
                }
            }
            scene::set_ui_screen(ctx.screen_rect());
            app.ui(ctx);
            ctx.output_mut(|o| {
                for cmd in &o.commands {
                    if let eg::OutputCommand::CopyText(text) = cmd {
                        clipboard::set_text(text);
                    }
                }
            });
        });
        app.render();
        set_default_camera();
        egui_macroquad::draw();
        if app.exit {
            break;
        }
        next_frame().await;
    }
    desktop_journal::event("INFO", "hub", "closed normally");
}
