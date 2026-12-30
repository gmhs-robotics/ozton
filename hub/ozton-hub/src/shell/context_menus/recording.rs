//! File actions resolve against the clicked recording, independent of focus.
use std::path::Path;

use gpui::{Context, Pixels, Point, Window};

use super::{command, danger, Command, Hub, MenuItem, ShortcutAction};
use crate::workspaces::field::{Source, SplitMode, Tab};

pub(crate) fn recording_actions(path: &Path) -> [(&'static str, &'static str, Command); 4] {
    [
        ("Copy Link", "link", Command::CopyRecordingLink(path.into())),
        ("Copy Path", "copy", Command::CopyRecordingPath(path.into())),
        (
            "Show in Folder",
            "folder",
            Command::RevealRecording(path.into()),
        ),
        (
            "Save Copy…",
            "save",
            Command::SaveRecordingCopy(path.into()),
        ),
    ]
}

fn file_items(path: &Path, allow_save: bool) -> impl Iterator<Item = MenuItem> {
    recording_actions(path)
        .into_iter()
        .filter(move |(_, _, action)| {
            allow_save || !matches!(action, Command::SaveRecordingCopy(_))
        })
        .map(|(name, glyph, action)| command(name, Some(glyph), None, action))
}

impl Hub {
    pub(crate) fn open_recording_menu(
        &mut self,
        path: &Path,
        position: Point<Pixels>,
        window: &mut Window,
        cx: &mut Context<Self>,
    ) {
        self.open_context_menu(
            position,
            file_items(path, !self.model.field.capture_active(path)).collect(),
            window,
            cx,
        );
    }

    pub(super) fn with_recording_link(&self, id: u64, mut items: Vec<MenuItem>) -> Vec<MenuItem> {
        if let Some(path) = self
            .model
            .field
            .tabs
            .iter()
            .find(|t| t.id == id)
            .and_then(Tab::recording_path)
        {
            items.insert(0, MenuItem::Separator);
            items.insert(
                0,
                command(
                    "Copy Recording Link",
                    Some("link"),
                    None,
                    Command::CopyRecordingLink(path.into()),
                ),
            );
        }
        items
    }

    pub(crate) fn tab_menu_items(&self, id: u64) -> Vec<MenuItem> {
        let field = &self.model.field;
        let Some(tab) = field.tabs.iter().find(|t| t.id == id) else {
            return vec![];
        };
        let mut items = Vec::new();
        let replay = matches!(tab.source, Source::Replay { .. });
        if let Some(path) = tab.recording_path() {
            items.extend(file_items(path, replay));
            items.push(MenuItem::Separator);
        }
        if !tab.detached && field.active != Some(id) {
            items.push(command(
                "Focus Tab",
                Some("eye"),
                None,
                Command::FocusTab(id),
            ));
        }
        items.push(command(
            "Inspect Robot…",
            Some("info"),
            Some(ShortcutAction::InspectRobot),
            Command::InspectRobot(Some(id)),
        ));
        if tab.has_route_history() {
            items.push(command(
                "Render MP4 in Blender…",
                Some("export"),
                None,
                Command::ExportBlender(Some(id)),
            ));
        }
        if replay {
            items.push(command(
                "Export Run Report…",
                Some("export"),
                None,
                Command::ExportRecordingReport(id),
            ));
        }
        items.push(MenuItem::Separator);
        if tab.detached {
            items.push(command(
                "Move to Main Window",
                Some("popout"),
                None,
                Command::DetachFieldTab(id, false),
            ));
        } else {
            if tab.can_duplicate() {
                items.push(
                    command(
                        "New view of session",
                        Some("split"),
                        None,
                        Command::DuplicateTab(id),
                    )
                    .enabled(tab.can_duplicate()),
                );
            }
            if field.can_split(id) {
                for (mode, label, glyph) in [
                    (SplitMode::SplitRight, "Split Right", "split"),
                    (SplitMode::SplitBelow, "Split Below", "split-below"),
                ] {
                    if field.split_mode() != mode {
                        items.push(command(
                            label,
                            Some(glyph),
                            None,
                            Command::SplitField(Some(id), mode),
                        ));
                    }
                }
            }
            if field.split_mode() != SplitMode::Single {
                items.push(command(
                    "Merge Panes",
                    Some("merge-panes"),
                    None,
                    Command::SplitField(Some(id), SplitMode::Single),
                ));
            }
            items.push(command(
                "Detach Window",
                Some("popout"),
                None,
                Command::DetachFieldTab(id, true),
            ));
        }
        items.extend([
            MenuItem::Separator,
            danger("Close Tab", Some("close"), Command::CloseTab(id)),
        ]);
        items
    }
}
