//! Native Ozton engineering workspace.
pub use ozton_analysis::log;

mod brain_screen;
mod clipboard;
mod companion;
mod desktop_commands;
mod desktop_deploy;
mod desktop_description;
mod desktop_diagnostics;
mod desktop_editor;
mod desktop_feedback;
mod desktop_field;
mod desktop_geometry;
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
mod field_map;
mod layout;
mod models;
mod scene;
mod sim_events;

use std::path::PathBuf;

use desktop_feedback::Feedback;
use desktop_project::{Preferences, prefs_path, write_json};
use desktop_shell::Page;
use desktop_tasks::Runs;
use desktop_theme as theme;
use egui_macroquad::egui as eg;
use macroquad::prelude::*;
use ozton_analysis::project::{self, Project};
use serde_json::Value;

fn open_dialog(ext: &[&str]) -> Option<PathBuf> {
    rfd::FileDialog::new()
        .add_filter("Supported files", ext)
        .pick_file()
}

#[derive(Default)]
struct App {
    deployment: desktop_deploy::Deployment,
    terminal: desktop_terminal::Terminal,
    prefs: Preferences,
    page: Page,
    field: desktop_field::Workspace,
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
    feedback: Feedback,
    description: desktop_description::DescriptionEditor,
    editor: desktop_editor::Editor,
    preview: desktop_replay::Replay,
    preview_field: bool,
    sim_config: desktop_sim_config::SimConfigPanel,
    tuning: desktop_tuning::Tuning,
    geometry_cache: desktop_geometry::Cache,
    preview_geometry: desktop_geometry::Geometry,
    viewport: Option<eg::Rect>,
    diagnostic_filter: String,
    analysis_tab: usize,
    #[cfg(unix)]
    ipc: Option<ozton_cli::instance::HubServer>,
    #[cfg(unix)]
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
            || self.field.tabs.iter().any(|tab| matches!(&tab.source, desktop_field::Source::Simulation(sim) if sim.building()))
    }

    pub(crate) fn request_close(&mut self) {
        if self.field.usb_active() {
            for tab in &mut self.field.tabs {
                if let desktop_field::Source::Usb(live) = &mut tab.source {
                    live.stop();
                }
            }
            self.fail("Closing USB capture; close again after it finishes");
        } else if self.busy() {
            self.fail("Wait for active tasks to finish before closing Ozton Hub");
        } else if self.has_changes() {
            self.pending_quit = true;
        } else {
            self.exit = true;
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
        window_width: 1280,
        window_height: 720,
        high_dpi: true,
        sample_count: 4,
        ..Default::default()
    }
}
fn main() -> std::process::ExitCode {
    let mut args = std::env::args_os().skip(1);
    if args.next().as_deref() == Some(std::ffi::OsStr::new("--export-practice-kit")) {
        let Some(path) = args.next().filter(|_| args.next().is_none()) else {
            eprintln!("Usage: ozton-hub --export-practice-kit OUTPUT.pdf");
            return std::process::ExitCode::FAILURE;
        };
        if let Err(error) = std::fs::write(&path, field_map::print::practice_kit()) {
            eprintln!("Could not save {}: {error}", PathBuf::from(path).display());
            return std::process::ExitCode::FAILURE;
        }
        return std::process::ExitCode::SUCCESS;
    }
    macroquad::Window::from_config(conf(), run());
    std::process::ExitCode::SUCCESS
}

async fn run() {
    desktop_journal::initialize();
    let mut app = App::new();
    app.field
        .pending_recordings
        .extend(std::env::args_os().skip(1).map(PathBuf::from));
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
            app.update_sim_input(ctx);
            app.field.publish();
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
