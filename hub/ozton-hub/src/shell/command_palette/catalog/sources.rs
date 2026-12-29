use super::{action, Command, Group, Hub, MenuItem};
mod devices;
mod session;
pub(super) use devices::devices;
pub(super) use session::session;

use crate::{
    shell::commands::DeviceCommand as D,
    workspaces::{
        field::{brain_overlay, Source},
        runs::LibraryCommand as L,
    },
};

pub(super) fn tabs(hub: &Hub) -> Vec<MenuItem> {
    let field = &hub.model.field;
    let mut items: Vec<_> = field
        .attached()
        .map(|tab| {
            action(
                format!("Focus Field tab: {} (#{})", tab.title(), tab.id),
                Command::FocusTab(tab.id),
            )
        })
        .collect();
    if let Some(tab) = field.tabs.iter().find(|tab| Some(tab.id) == field.active) {
        items.extend(
            crate::shell::header::FIELD_RAIL_TITLES
                .iter()
                .enumerate()
                .map(|(index, label)| {
                    action(
                        format!("Open Field {label}"),
                        Command::OpenFieldInspector(index),
                    )
                }),
        );
        if brain_overlay::tab_has_sim_brain(tab) {
            items.extend([
                action(
                    "Toggle simulated Brain overlay",
                    Command::ToggleBrainOverlay(tab.id),
                ),
                action(
                    "Toggle simulated Brain window",
                    Command::ToggleBrainPopOut(tab.id),
                ),
            ]);
        }
        if matches!(tab.source, Source::Camera(_)) {
            items.push(action(
                "Start iPhone recording for active tab",
                Command::Device(D::StartPhoneRecording(tab.id)),
            ));
        }
    }
    items
}

pub(super) fn recordings(hub: &Hub) -> Vec<MenuItem> {
    let model = &hub.model;
    let mut items = vec![
        action("Refresh recording library", Command::Recordings(L::Refresh))
            .enabled(model.project.is_some()),
        action(
            "Clean up recording library…",
            Command::Recordings(L::ConfirmCleanUp(true)),
        ),
    ];
    if model.recordings.comparison.is_some() {
        items.extend([
            action(
                "Toggle recording comparison overlay",
                Command::ToggleRecordingComparison,
            ),
            action(
                "Export recording comparison",
                Command::ExportRecordingComparison,
            ),
        ]);
    }
    let mut counts = std::collections::HashMap::new();
    for entry in &model.runs {
        *counts.entry(entry.path.file_name()).or_insert(0usize) += 1;
    }
    let active_recording = model.field.recording().map(|(run, _)| &run.path);
    for (path, in_library) in model.runs.iter().map(|entry| (&entry.path, true)).chain(
        active_recording
            .filter(|path| !model.runs.iter().any(|entry| &entry.path == *path))
            .map(|path| (path, false)),
    ) {
        let name = path
            .file_name()
            .unwrap_or(path.as_os_str())
            .to_string_lossy();
        let target = if counts.get(&path.file_name()).copied().unwrap_or(0) > 1 {
            path.display().to_string()
        } else {
            name.into_owned()
        };
        items.extend([
            action(
                format!("Open recording: {target}"),
                Command::LoadRecording(path.clone()),
            ),
            action(
                format!("Copy recording link: {target}"),
                Command::CopyRecordingLink(path.clone()),
            ),
            action(
                format!("Copy recording path: {target}"),
                Command::CopyRecordingPath(path.clone()),
            ),
            action(
                format!("Reveal recording: {target}"),
                Command::RevealRecording(path.clone()),
            ),
            action(
                format!("Save recording copy: {target}"),
                Command::SaveRecordingCopy(path.clone()),
            ),
        ]);
        if in_library && !model.field.capture_active(path) {
            items.push(action(
                format!("Delete recording: {target}…"),
                Command::Recordings(L::ConfirmDelete(Some(path.clone()))),
            ));
        }
    }
    items
}
