//! Keyboard equivalents for commands shared by menus and Quick Actions.

use super::{Action, BehaviorCommand, CameraCommand, Command, Hub, Page, ReplayCommand};
use crate::{app::keybindings::ShortcutAction, workspaces::settings::SettingsSection};

impl Command {
    pub(crate) fn shortcut(&self, hub: &Hub) -> Option<ShortcutAction> {
        use ShortcutAction as Key;

        let active_field = (hub.model.page == Page::Field)
            .then_some(hub.model.field.active)
            .flatten();
        Some(match self {
            Self::Action(Action::OpenRecording) => Key::OpenRecording,
            Self::Action(Action::Save) => Key::SaveChanges,
            Self::Action(Action::CloseProject) if active_field.is_none() => Key::CloseTabOrProject,
            Self::CloseTabOrProject => Key::CloseTabOrProject,
            Self::CloseTab(id) if active_field == Some(*id) => Key::CloseTabOrProject,
            Self::Action(Action::Build) => Key::BuildFirmware,
            Self::Action(Action::Run) => Key::RunRecording,
            Self::UploadFirmware => Key::UploadFirmware,
            Self::RunFirmware => Key::RunFirmware,
            Self::OpenSettings(SettingsSection::General) | Self::ToggleSettings => {
                Key::OpenSettings
            }
            Self::QuickActions => Key::QuickActions,
            Self::Quit => Key::Quit,
            Self::ToggleTerminal => Key::ToggleTerminal,
            Self::ToggleInspector => Key::ToggleInspector,
            Self::InspectRobot(_) => Key::InspectRobot,
            Self::ZoomIn => Key::UiZoomIn,
            Self::ZoomOut => Key::UiZoomOut,
            Self::ResetScale => Key::UiZoomReset,
            Self::ToggleDriverView => Key::FullscreenSimulation,
            Self::Camera(_, CameraCommand::Fit) | Self::Behavior(BehaviorCommand::Fit) => {
                Key::FitView
            }
            Self::Camera(_, CameraCommand::Reset) => Key::ResetCamera,
            Self::Behavior(BehaviorCommand::Add) => Key::AddNode,
            Self::Behavior(BehaviorCommand::Duplicate) => Key::DuplicateNode,
            Self::Behavior(BehaviorCommand::Delete) => Key::DeleteNode,
            Self::Behavior(BehaviorCommand::Undo) => Key::Undo,
            Self::Behavior(BehaviorCommand::Redo) => Key::Redo,
            Self::Replay(_, ReplayCommand::TogglePlay) => Key::PlayPause,
            _ => return None,
        })
    }
}
