//! Native Ozton engineering workspace.
#![recursion_limit = "256"]
pub use ozton_analysis::log;

mod brain_screen;
mod clipboard;
mod companion;
mod desktop_capture;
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
mod render3d;
mod scene;
mod sim_events;

use std::{path::PathBuf, time::Instant};

use desktop_feedback::Feedback;
use desktop_project::{Preferences, prefs_path, write_json};
use desktop_shell::Page;
use desktop_tasks::Runs;
use desktop_theme as theme;
use eframe::egui as eg;
use ozton_analysis::project::{self, Project};
use serde_json::Value;

fn open_dialog(ext: &[&str]) -> Option<PathBuf> {
    rfd::FileDialog::new()
        .add_filter("Supported files", ext)
        .pick_file()
}

#[derive(Default)]
struct App {
    startup: Option<Instant>,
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
fn main() -> std::process::ExitCode {
    let startup = Instant::now();
    desktop_journal::initialize();
    let mut viewport = eg::ViewportBuilder::default()
        .with_title("Ozton Hub")
        .with_app_id("ozton-hub")
        .with_inner_size([1120.0, 680.0])
        .with_min_inner_size([640.0, 420.0]);
    match eframe::icon_data::from_png_bytes(include_bytes!(
        "../../../ios/OztonHub/Assets.xcassets/AppIcon.appiconset/AppIcon.png"
    )) {
        Ok(icon) => viewport = viewport.with_icon(icon),
        Err(error) => desktop_journal::event("WARN", "hub", &format!("app icon: {error}")),
    }
    let options = eframe::NativeOptions {
        viewport,
        renderer: eframe::Renderer::Wgpu,
        ..Default::default()
    };
    let result = eframe::run_native(
        "Ozton Hub",
        options,
        Box::new(move |cc| {
            if let Some(render_state) = cc.wgpu_render_state.as_ref() {
                render3d::init_renderer(render_state);
            }
            let mut app = App::new();
            app.startup = Some(startup);
            app.field
                .pending_recordings
                .extend(std::env::args_os().skip(1).map(PathBuf::from));
            theme::install_fonts(&cc.egui_ctx);
            cc.egui_ctx.set_zoom_factor(app.prefs.ui_scale());
            theme::apply(&cc.egui_ctx, app.prefs.light, app.prefs.accent);
            Ok(Box::new(app))
        }),
    );
    desktop_journal::event("INFO", "hub", "closed normally");
    match result {
        Ok(()) => std::process::ExitCode::SUCCESS,
        Err(error) => {
            desktop_journal::event(
                "ERROR",
                "hub",
                &format!("eframe exited with error: {error}"),
            );
            eprintln!("Ozton Hub failed to start: {error}");
            std::process::ExitCode::FAILURE
        }
    }
}

impl eframe::App for App {
    fn update(&mut self, ctx: &eg::Context, _frame: &mut eframe::Frame) {
        let dt = ctx.input(|i| i.stable_dt as f64);
        self.poll(dt);
        #[cfg(unix)]
        self.sync_ipc();

        if ctx.input(|i| i.viewport().close_requested()) && !self.exit {
            self.request_close();
            if !self.exit {
                ctx.send_viewport_cmd(eg::ViewportCommand::CancelClose);
            }
        }

        self.ui(ctx);
        if let Some(startup) = self.startup.take() {
            desktop_journal::event(
                "INFO",
                "hub",
                format!("first frame prepared in {} ms", startup.elapsed().as_millis()),
            );
        }
        self.update_sim_input(ctx);
        self.field
            .publish(self.project.as_ref().and_then(|project| project.robot_tag));

        ctx.output_mut(|o| {
            for cmd in &o.commands {
                if let eg::OutputCommand::CopyText(text) = cmd {
                    clipboard::set_text(text);
                }
            }
        });

        if self.exit {
            ctx.send_viewport_cmd(eg::ViewportCommand::Close);
        } else {
            ctx.request_repaint();
        }
    }
}
