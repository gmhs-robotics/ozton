//! Core application state, persistence, project lifecycle, and background tasks.

pub(crate) mod commands {
    //! Workspace actions and dialogs, shared by the menus and the command palette.
    use crate::{App, Form};

    #[derive(Clone, Copy)]
    pub(crate) enum Action {
        New,
        Open,
        CloseProject,
        Save,
        OpenRecording,
        Import,
        Export,
        Build,
        Run,
    }

    impl Action {
        pub(crate) fn enabled(self, app: &App) -> bool {
            match self {
                Self::New => !app.busy() && !app.has_changes() && !app.recordings_active(),
                Self::Open => !app.busy(),
                Self::CloseProject => {
                    app.project.is_some() && !app.busy() && !app.sim_config.importing()
                }
                Self::Save => app.project.is_some() && app.has_changes() && !app.busy(),
                Self::OpenRecording => !app.recordings.busy(),
                Self::Import | Self::Run => app.project.is_some() && !app.recordings.busy(),
                Self::Export => app.project.is_some() && app.field.recording().is_some(),
                Self::Build => app.build_blocked().is_none(),
            }
        }

        pub(crate) fn run(self, app: &mut App) {
            match self {
                Self::New => app.new_project(),
                Self::CloseProject => app.close_project(),
                Self::Save => {
                    app.save_changes();
                }
                Self::Export => app.export_report(),
                Self::Build => app.start_build(),
                Self::Run => app.run_recording(),
                Self::Open | Self::OpenRecording | Self::Import => {}
            }
        }
    }

    impl App {
        pub(crate) fn open_quick_actions(&mut self) {
            self.palette_open = true;
        }

        pub(crate) fn new_project(&mut self) {
            if !Action::New.enabled(self) {
                self.fail("Save project changes and finish active tasks before creating a project");
                return;
            }
            self.creation = Some(Default::default());
        }

        pub(crate) fn creating_project(&self) -> bool {
            self.creation
                .as_ref()
                .is_some_and(|dialog| dialog.writing())
        }

        pub(crate) fn modal_open(&self) -> bool {
            self.loading_project()
                || self.creation.is_some()
                || self.transition.is_some()
                || self.palette_open
                || self.feedback.showing_details()
        }

        pub(crate) fn dialogs(&mut self, ui: &mut Form) {
            if self.loading_project() {
                ui.heading("Opening project…");
                ui.weak("Loading robot CAD.");
                crate::app::feedback::progress(ui, 0., None);
            } else if let Some(target) = self.transition.clone() {
                self.transition_dialog(target, ui);
            } else if let Some(dialog) = &mut self.creation {
                dialog.dialog(ui);
            } else {
                self.feedback.details(ui);
            }
        }
    }
}
pub(crate) mod controller;
pub(crate) mod deploy;
pub(crate) mod feedback;
pub(crate) mod jobs {
    //! Snapshot running work from the owners of the underlying tasks. Completion
    //! and cancellation never need a second registration or cleanup path.
    use super::{App, Source};

    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    pub(crate) enum JobId {
        Build(Option<u64>),
        Terminal,
        Agents,
        CadImport,
        Recordings,
        Behavior(u64),
        CadLoad,
        Replay(u64),
        Save(u64),
    }

    pub(crate) struct Job {
        pub id: JobId,
        pub label: String,
        pub fraction: Option<f32>,
    }

    impl Job {
        fn new(id: JobId, label: impl Into<String>, fraction: Option<f32>) -> Self {
            Self {
                id,
                label: label.into(),
                fraction: fraction.filter(|f| f.is_finite()).map(|f| f.clamp(0., 1.)),
            }
        }
    }

    impl App {
        pub(crate) fn jobs(&self) -> Vec<Job> {
            use JobId::*;
            let mut jobs = Vec::new();
            if self.deployment.busy() {
                jobs.push(Job::new(
                    Build(None),
                    self.deployment.stage_label(),
                    self.deployment.fraction(),
                ));
            }
            for tab in &self.field.tabs {
                if let Source::Simulation(sim) = &tab.source {
                    if sim.building_host() {
                        jobs.push(Job::new(
                            Build(Some(tab.id)),
                            format!("{} · {}", sim.build_stage_label(), tab.title()),
                            sim.build_fraction(),
                        ));
                    }
                    if sim.behaviors.batch_running() {
                        jobs.push(Job::new(
                            Behavior(tab.id),
                            format!("Testing behaviors · {}", tab.title()),
                            None,
                        ));
                    }
                }
                if let Some((read, total)) = tab.load_progress() {
                    jobs.push(Job::new(
                        Replay(tab.id),
                        format!("Opening {}", tab.title()),
                        (total > 0).then_some(read as f32 / total as f32),
                    ));
                }
                let saving = match &tab.source {
                    Source::Simulation(sim) => sim.finishing(),
                    Source::Usb(live) => live.stopping(),
                    Source::Camera(_) => false,
                    Source::Shared { .. } | Source::Replay { .. } => false,
                };
                if saving {
                    jobs.push(Job::new(
                        Save(tab.id),
                        format!("Stopping · {}", tab.title()),
                        None,
                    ));
                }
            }
            if self.terminal.busy() {
                jobs.push(Job::new(Terminal, "Running terminal command", None));
            }
            if self.sim_config.importing() {
                jobs.push(Job::new(CadImport, "Importing Onshape CAD", None));
            }
            if let Some((label, progress)) = self.recordings.progress() {
                jobs.push(Job::new(Recordings, label, progress));
            }
            // Robot and Field can share the same pending CAD asset.
            if self.preview_geometry.initial_robot_load()
                || self
                    .field
                    .tabs
                    .iter()
                    .any(|tab| tab.geometry.robot_loading())
            {
                jobs.push(Job::new(CadLoad, "Loading robot CAD", None));
            }
            if let Some(ipc) = &self.ipc {
                let count = ipc.agents.iter().filter(|agent| agent.working()).count();
                if count > 0 {
                    let noun = if count == 1 { "agent" } else { "agents" };
                    jobs.push(Job::new(Agents, format!("{count} {noun} working"), None));
                }
            }
            jobs
        }
    }
}
pub(crate) mod journal;
pub(crate) mod keybindings;
pub(crate) mod live;
pub(crate) mod mouse;
pub(crate) mod preferences;
pub(crate) mod project;
pub(crate) mod storage {
    //! Replace a JSON document only after the full write succeeds.
    use std::path::Path;

    use serde::Serialize;

    pub(crate) fn write_json(path: &Path, value: &impl Serialize) -> Result<(), crate::HubError> {
        let mut temp = tempfile::NamedTempFile::new_in(path.parent().unwrap_or(Path::new(".")))?;
        serde_json::to_writer_pretty(temp.as_file_mut(), value)?;
        temp.as_file().sync_all()?;
        temp.persist(path)?;
        Ok(())
    }
}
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
        robot::{self, description, sim_config},
    },
};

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
    pub(crate) calibration: crate::workspaces::calibration::Workspace,
    pub(crate) behaviors: sim::behaviors::Editor,
    pub(crate) project: Option<Project>,
    pub(crate) manifest: Option<PathBuf>,
    pub(crate) pending_project: Option<project::PendingProject>,
    pub(crate) dirty: bool,
    pub(crate) creation: Option<NewProject>,
    pub(crate) transition: Option<transition::Transition>,
    pub(crate) draining: bool,
    pub(crate) exit: bool,
    pub(crate) palette_open: bool,
    pub(crate) recordings: tasks::Runs,
    pub(crate) runs: Vec<tasks::RunEntry>,
    pub(crate) run_filter: String,
    pub(crate) feedback: feedback::Feedback,
    pub(crate) description: description::DescriptionEditor,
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

    pub(crate) fn has_changes(&self) -> bool {
        self.behaviors.dirty()
            || self.dirty
            || self.description.has_changes()
            || self.sim_config.has_changes()
    }

    pub(crate) fn busy(&self) -> bool {
        self.loading_project()
            || self.creating_project()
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
