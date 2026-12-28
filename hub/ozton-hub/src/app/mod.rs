//! Core application state, persistence, project lifecycle, and background tasks.

pub(crate) mod commands;
pub(crate) mod controller;
pub(crate) mod deploy;
pub(crate) mod feedback;
pub(crate) mod journal;
pub(crate) mod keybindings;
pub(crate) mod live;
pub(crate) mod mouse;
pub(crate) mod preferences;
pub(crate) mod project;
pub(crate) mod storage;
pub(crate) mod tasks;
pub(crate) mod transition;
pub(crate) mod v5;

use std::path::PathBuf;

use ozton_analysis::project::Project;
use serde_json::Value;

use crate::{
    clipboard, geometry, replay,
    shell::{NewProject, Page},
    sim, terminal, theme,
    ui::Form,
    workspaces::{
        field::{self, Source},
        robot::{self, description, editor, sim_config},
    },
};

pub(crate) fn open_dialog(ext: &[&str]) -> Option<PathBuf> {
    rfd::FileDialog::new()
        .add_filter("Supported files", ext)
        .pick_file()
}

#[derive(Default)]
pub(crate) struct App {
    pub(crate) deployment: deploy::Deployment,
    pub(crate) v5: v5::V5Monitor,
    pub(crate) gamepads: sim::gamepad::Gamepads,
    pub(crate) terminal: terminal::Terminal,
    pub(crate) prefs: preferences::Preferences,
    pub(crate) themes: theme::ThemeCatalog,
    pub(crate) page: Page,
    pub(crate) field: field::Workspace,
    pub(crate) behaviors: sim::behaviors::Editor,
    pub(crate) project: Option<Project>,
    pub(crate) manifest: Option<PathBuf>,
    pub(crate) pending_project: Option<project::PendingProject>,
    pub(crate) dirty: bool,
    pub(crate) creation: Option<NewProject>,
    pub(crate) updating_sdk: bool,
    pub(crate) transition: Option<transition::Transition>,
    pub(crate) draining: bool,
    pub(crate) exit: bool,
    pub(crate) open_settings_requested: Option<crate::workspaces::settings::SettingsSection>,
    pub(crate) palette_open: bool,
    pub(crate) recordings: tasks::Runs,
    pub(crate) export: Option<tasks::export::Dialog>,
    pub(crate) runs: Vec<tasks::RunEntry>,
    pub(crate) run_filter: String,
    pub(crate) feedback: feedback::Feedback,
    pub(crate) description: description::DescriptionEditor,
    pub(crate) editor: editor::Editor,
    pub(crate) robot_ui: robot::RobotInteraction,
    pub(crate) preview: replay::Replay,
    pub(crate) preview_field: bool,
    pub(crate) sim_config: sim_config::SimConfigPanel,
    pub(crate) geometry_cache: geometry::Cache,
    pub(crate) preview_geometry: geometry::Geometry,

    pub(crate) diagnostic_filter: String,
    pub(crate) diagnostic_tab: usize,
    pub(crate) mcp_host: Option<Result<ozton_mcp::mcp::Host, String>>,
    pub(crate) ipc: Option<ozton_workspace::instance::HubServer>,
}

pub(crate) struct ActiveBuild {
    pub label: &'static str,
    pub stage: String,
    pub fraction: Option<f32>,
    pub sim_tab: Option<u64>,
}

pub(crate) struct ActiveTask {
    pub label: String,
    pub fraction: Option<f32>,
    pub sim_tab: Option<u64>,
    pub cancellable: bool,
    pub terminal_job: bool,
}

impl App {
    pub(crate) fn fail(&mut self, error: impl ToString) {
        let msg = error.to_string();
        if msg == "Operation cancelled" {
            self.feedback.info(msg);
        } else {
            self.feedback.error(msg);
        }
    }

    pub(crate) fn notify(&mut self, message: impl Into<String>) {
        self.feedback.info(message.into());
    }

    pub(crate) fn succeed(&mut self, message: impl Into<String>) {
        self.feedback.success(message.into());
    }

    pub(crate) fn sim_building(&self) -> bool {
        self.field
            .tabs
            .iter()
            .any(|tab| matches!(&tab.source, Source::Simulation(sim) if sim.building_host()))
    }

    pub(crate) fn active_build(&self) -> Option<ActiveBuild> {
        if let Some(label) = self.deployment.progress() {
            return Some(ActiveBuild {
                label,
                stage: self.deployment.stage_label(),
                fraction: self.deployment.fraction(),
                sim_tab: None,
            });
        }
        self.field.tabs.iter().find_map(|tab| match &tab.source {
            Source::Simulation(sim) => sim.build_progress().map(|label| ActiveBuild {
                label,
                stage: sim.build_stage_label(),
                fraction: sim.build_fraction(),
                sim_tab: Some(tab.id),
            }),
            _ => None,
        })
    }

    pub(crate) fn cancel_active_build(&mut self, sim_tab: Option<u64>) {
        if let Some(id) = sim_tab {
            if let Some(tab) = self.field.tab_mut(id) {
                if let Source::Simulation(sim) = &tab.source {
                    sim.cancel_build();
                }
            }
        } else {
            self.deployment.cancel();
        }
    }

    pub(crate) fn active_task(&self) -> Option<ActiveTask> {
        if let Some(build) = self.active_build() {
            return Some(ActiveTask {
                label: build.stage,
                fraction: build.fraction,
                sim_tab: build.sim_tab,
                cancellable: true,
                terminal_job: true,
            });
        }
        if self.terminal.busy() {
            return Some(ActiveTask {
                label: "Running terminal command…".into(),
                fraction: None,
                sim_tab: None,
                cancellable: false,
                terminal_job: true,
            });
        }
        if self.sim_config.importing() {
            return Some(ActiveTask {
                label: "Importing Onshape CAD…".into(),
                fraction: None,
                sim_tab: None,
                cancellable: false,
                terminal_job: false,
            });
        }
        if let Some((label, progress)) = self.recordings.progress() {
            let text = progress.map_or_else(
                || format!("{label}…"),
                |f| format!("{label} · {:.0}%", f * 100.),
            );
            return Some(ActiveTask {
                label: text,
                fraction: progress,
                sim_tab: None,
                cancellable: false,
                terminal_job: false,
            });
        }
        if self.field.tabs.iter().any(
            |tab| matches!(&tab.source, Source::Simulation(sim) if sim.behaviors.batch_running()),
        ) {
            return Some(ActiveTask {
                label: "Running behavior tests…".into(),
                fraction: None,
                sim_tab: None,
                cancellable: false,
                terminal_job: false,
            });
        }
        if (self.page == Page::Robot && self.preview_geometry.robot_loading())
            || self.field.tabs.iter().any(|tab| {
                Some(tab.id) == self.field.active
                    && self.page == Page::Field
                    && tab.geometry.robot_loading()
            })
        {
            return Some(ActiveTask {
                label: "Loading CAD…".into(),
                fraction: None,
                sim_tab: None,
                cancellable: false,
                terminal_job: false,
            });
        }
        if self.field.tabs.iter().any(|tab| match &tab.source {
            Source::Simulation(sim) => sim.finishing(),
            Source::Usb(live) => live.stopping(),
            Source::Camera(cam) => cam.saving(),
            Source::Replay { .. } => false,
        }) {
            return Some(ActiveTask {
                label: "Saving recording…".into(),
                fraction: None,
                sim_tab: None,
                cancellable: false,
                terminal_job: false,
            });
        }
        None
    }

    pub(crate) fn has_changes(&self) -> bool {
        self.behaviors.dirty()
            || self.dirty
            || self.description.has_changes()
            || self.sim_config.has_changes()
    }

    pub(crate) fn busy(&self) -> bool {
        self.loading_project()
            || self.creating_project()
            || self.updating_sdk
            || self.deployment.busy()
            || self.recordings.busy()
            || self.terminal.busy()
            || self.sim_building()
            || self
                .field
                .tabs
                .iter()
                .any(|tab| matches!(&tab.source, Source::Simulation(sim) if sim.building()))
    }

    pub(crate) fn request_close(&mut self) {
        self.request(transition::Transition::Quit);
    }
}

pub(crate) fn value_ui(ui: &mut Form, value: &Value) {
    let text = serde_json::to_string_pretty(value).unwrap_or_else(|_| "Invalid JSON".into());
    if ui.button("Copy JSON") {
        clipboard::set_text(ui.cx, &text);
    }
    ui.monospace(text);
}
