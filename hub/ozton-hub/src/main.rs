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
mod desktop_journal;
mod desktop_live;
mod desktop_pages;
mod desktop_preferences;
mod desktop_project;
mod desktop_replay;
mod desktop_robot;
mod desktop_shell;
mod desktop_sim;
mod desktop_sim_config;
mod desktop_storage;
mod desktop_tasks;
mod desktop_terminal;
mod desktop_theme;
mod desktop_v5;
use ozton_scene::field_map;
mod models;
mod render3d;
mod scene;
mod sim_events;

use std::path::PathBuf;

use desktop_feedback::Feedback;
use desktop_preferences::{prefs_path, Preferences};
use desktop_shell::{form::Form, Page};
use desktop_storage::write_json;
use desktop_tasks::Runs;
use desktop_theme as theme;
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
    v5: desktop_v5::V5Monitor,
    terminal: desktop_terminal::Terminal,
    prefs: Preferences,
    themes: theme::ThemeCatalog,
    page: Page,
    field: desktop_field::Workspace,
    behaviors: desktop_sim::behaviors::Editor,
    project: Option<Project>,
    manifest: Option<PathBuf>,
    dirty: bool,
    new_name: String,
    show_new: bool,
    pending_project: Option<PathBuf>,
    pending_quit: bool,
    exit: bool,
    open_settings_requested: bool,
    command: Option<desktop_commands::QuickActions>,
    recordings: Runs,
    runs: Vec<desktop_tasks::RunEntry>,
    run_filter: String,
    feedback: Feedback,
    description: desktop_description::DescriptionEditor,
    editor: desktop_editor::Editor,
    robot_ui: desktop_robot::RobotInteraction,
    preview: desktop_replay::Replay,
    preview_field: bool,
    sim_config: desktop_sim_config::SimConfigPanel,
    geometry_cache: desktop_geometry::Cache,
    preview_geometry: desktop_geometry::Geometry,

    diagnostic_filter: String,
    diagnostic_tab: usize,
    ipc: Option<ozton_workspace::instance::HubServer>,
}

impl App {
    fn fail(&mut self, error: impl ToString) {
        self.feedback.error(error.to_string());
    }

    fn succeed(&mut self, message: impl Into<String>) {
        self.feedback.success(message.into());
    }

    fn has_changes(&self) -> bool {
        self.behaviors.dirty()
            || self.dirty
            || self.description.has_changes()
            || self.sim_config.has_changes()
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

pub(crate) fn value_ui(ui: &mut Form, value: &Value) {
    let text = serde_json::to_string_pretty(value).unwrap_or_else(|_| "Invalid JSON".into());
    if ui.button("Copy JSON") {
        clipboard::set_text(&text);
    }
    ui.monospace(text);
}
fn main() {
    desktop_journal::initialize();
    desktop_shell::run();
    desktop_journal::event("INFO", "hub", "closed normally");
}
