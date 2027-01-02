//! Translate file commands into in-window choices. Desktop dialogs and
//! controller choices submit their results to the same project and job APIs.
use super::*;
use crate::{
    app::commands::Action, shell::commands::SessionCommand, sim::SimulationCommand,
    workspaces::field::Source,
};

#[derive(Clone, PartialEq, Eq)]
pub(in crate::shell) enum Purpose {
    Project,
    Create,
    Recording,
    Play,
    Import,
    Compare(Option<PathBuf>),
    MountSd(u64),
    RunSdCard(Option<String>),
}

impl Purpose {
    pub(in crate::shell) fn for_command(hub: &Hub, command: &Command) -> Option<Self> {
        match command {
            Command::Action(Action::Open) => Some(Self::Project),
            Command::Action(Action::OpenRecording) => Some(Self::Recording),
            Command::Action(Action::Run) if hub.model.field.recording().is_none() => {
                Some(Self::Play)
            }
            Command::Action(Action::Import) => Some(Self::Import),
            Command::CompareRecordings => Some(Self::Compare(None)),
            Command::ImportSdRuns(commit) if hub.model.recordings.sd_card.is_none() => {
                Some(Self::RunSdCard(Some(commit.clone())))
            }
            Command::ChooseRunSdCard => Some(Self::RunSdCard(None)),
            Command::Session(id, SessionCommand::Simulation(SimulationCommand::MountSd)) => {
                Some(Self::MountSd(*id))
            }
            Command::ChooseNewProjectFolder
                if hub
                    .model
                    .creation
                    .as_ref()
                    .is_some_and(|p| p.needs_folder()) =>
            {
                Some(Self::Create)
            }
            _ => None,
        }
    }

    pub(super) fn title(&self) -> &'static str {
        match self {
            Self::Project => "Open project",
            Self::Create => "Choose project folder",
            Self::Recording => "Open recordings",

            Self::Play => "Play recording",
            Self::Import => "Import recording",
            Self::Compare(None) => "Choose first recording",
            Self::Compare(Some(_)) => "Choose second recording",
            Self::MountSd(_) => "Mount simulation SD folder",
            Self::RunSdCard(_) => "Choose the robot SD card folder",
        }
    }

    pub(super) fn accepts_file(&self, path: &Path) -> bool {
        match self {
            Self::Project | Self::Create | Self::MountSd(_) | Self::RunSdCard(_) => false,
            Self::Compare(Some(first)) if first == path => false,
            _ => path
                .extension()
                .is_some_and(|ext| ext.eq_ignore_ascii_case("log")),
        }
    }

    pub(super) fn select(
        self,
        path: PathBuf,
        hub: &mut Hub,
        w: &mut Window,
        cx: &mut Context<Hub>,
    ) {
        if self == Self::Compare(None) {
            if let Some(parent) = path.parent() {
                hub.browse_folder(parent.to_owned(), Self::Compare(Some(path)), cx);
            }
            return;
        }
        hub.close_palette(w, cx);
        self.submit(vec![path], hub, w, cx);
    }

    async fn pick_native(&self, dialog: rfd::AsyncFileDialog) -> Vec<PathBuf> {
        let files = match self {
            Self::Project | Self::Create | Self::MountSd(_) => {
                dialog.pick_folder().await.into_iter().collect()
            }
            Self::RunSdCard(_) => dialog
                .set_title(self.title())
                .pick_folder()
                .await
                .into_iter()
                .collect(),
            Self::Play => dialog
                .add_filter("Supported files", &["log"])
                .pick_file()
                .await
                .into_iter()
                .collect(),
            _ => dialog
                .set_title(self.title())
                .add_filter("Ozton logs", &["log"])
                .pick_files()
                .await
                .unwrap_or_default(),
        };
        files
            .into_iter()
            .map(|file| file.path().to_owned())
            .collect()
    }

    fn submit(self, paths: Vec<PathBuf>, hub: &mut Hub, w: &mut Window, cx: &mut Context<Hub>) {
        let Some(path) = paths.first() else {
            return;
        };
        match self {
            Self::Project => {
                hub.dispatch(Command::OpenRecentProject(path.clone()), w, cx);
            }
            Self::Create => {
                if let Some(dialog) = hub.model.creation.as_mut() {
                    if dialog.needs_folder() {
                        dialog.create(path.clone(), cx);
                    }
                }
            }
            Self::Recording if Action::OpenRecording.enabled(&hub.model) => {
                if hub.model.loading_project() || hub.model.transition.is_some() {
                    hub.model.field.pending_recordings.extend(paths);
                } else if hub.model.open_recordings(paths, Vec::new()) > 0 && hub.settings.open {
                    hub.close_settings(w, cx);
                }
            }
            Self::Play if Action::Run.enabled(&hub.model) => {
                hub.model.start_streaming_run(path.clone(), true);
            }
            Self::Import => {
                if hub.model.import_recordings(paths) {
                    hub.dispatch(Command::Navigate(crate::shell::Page::Recordings), w, cx);
                }
            }
            Self::Compare(None) => hub.model.compare_recordings(paths),
            Self::RunSdCard(commit) if hub.model.can_import_sd() => {
                hub.model.recordings.sd_card = Some(path.clone());
                if let Some(commit) = commit {
                    hub.model.import_sd_runs(commit);
                }
            }
            Self::Compare(Some(first)) => hub.model.compare_recordings(vec![first, path.clone()]),
            Self::MountSd(id) => {
                let source = if id == 0 {
                    hub.model.field.draft.as_mut()
                } else {
                    hub.model.field.tab_mut(id).map(|tab| &mut tab.source)
                };
                if let Some(Source::Simulation(sim)) = source {
                    sim.mount_sd(path.clone());
                }
            }
            _ => {}
        }
        cx.notify();
    }
}

impl Hub {
    pub(in crate::shell) fn choose_native_path(
        &mut self,
        purpose: Purpose,
        command: Command,
        window: &Window,
        cx: &mut Context<Self>,
    ) {
        let dialog = rfd::AsyncFileDialog::new().set_parent(window);
        let manifest = self.model.manifest.clone();
        self.native_picker_open = true;
        cx.spawn_in(window, async move |hub, cx| {
            let paths = purpose.pick_native(dialog).await;
            let _ = hub.update_in(cx, |hub, window, cx| {
                hub.native_picker_open = false;
                if !paths.is_empty()
                    && command.enabled(hub)
                    && (!matches!(purpose, Purpose::Import | Purpose::RunSdCard(_))
                        || hub.model.manifest == manifest)
                {
                    purpose.submit(paths, hub, window, cx);
                }
                cx.notify();
            });
        })
        .detach();
    }
}
