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
            Self::Recording => "Open recording",
            Self::Play => "Play recording",
            Self::Import => "Import recording",
            Self::Compare(None) => "Choose first recording",
            Self::Compare(Some(_)) => "Choose second recording",
            Self::MountSd(_) => "Mount simulation SD folder",
        }
    }

    pub(super) fn accepts_file(&self, path: &Path) -> bool {
        match self {
            Self::Project | Self::Create | Self::MountSd(_) => false,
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
        match self {
            Self::Project => {
                hub.dispatch(Command::OpenRecentProject(path), w, cx);
            }
            Self::Create => {
                if let Some(dialog) = hub.model.creation.as_mut() {
                    dialog.create(path, cx);
                }
            }
            Self::Recording if Action::OpenRecording.enabled(&hub.model) => {
                hub.model.field.pending_recordings.push_back(path);
            }
            Self::Play if Action::Run.enabled(&hub.model) => {
                hub.model.start_streaming_run(path, true);
            }
            Self::Import => hub.model.import_recordings(vec![path]),
            Self::Compare(Some(first)) => hub.model.compare_recordings(vec![first, path]),
            Self::MountSd(id) => {
                if let Some(tab) = hub.model.field.tab_mut(id) {
                    if let Source::Simulation(sim) = &mut tab.source {
                        sim.mount_sd(path);
                    }
                }
            }
            _ => {}
        }
        cx.notify();
    }
}
