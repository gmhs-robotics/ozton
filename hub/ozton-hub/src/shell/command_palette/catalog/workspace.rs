use super::{action, Command, Hub, MenuItem};
use crate::{
    app::keybindings::ShortcutAction,
    shell::{commands::BehaviorCommand as B, Page},
    terminal::{panel::TerminalCommand as T, LogFilter},
    workspaces::{
        robot::{ImportCommand, RobotSection},
        settings::PreferenceCommand,
    },
};

pub(super) fn firmware(hub: &Hub) -> Vec<MenuItem> {
    let model = &hub.model;
    if model.project.is_none() {
        return Vec::new();
    }
    let slot = model.deployment.target_slot();
    let mut items = vec![
        action(
            "Turn off V5 logging requests",
            Command::SetFirmwareLogging(crate::app::deploy::LoggingChoice::Off),
        ),
        action(
            "Use project logging preset only",
            Command::SetFirmwareLogging(crate::app::deploy::LoggingChoice::Preset),
        ),
        action("Toggle cold firmware upload", Command::ToggleColdUpload),
        action(
            format!("Erase Brain slot {slot}…"),
            Command::ConfirmEraseSlot(slot),
        ),
    ];
    items.extend((1..=8).map(|slot| {
        action(
            format!("Target Brain slot {slot}"),
            Command::SetFirmwareSlot(slot),
        )
    }));
    items.extend(model.staged_firmware().map(|(title, id)| {
        action(
            format!("Upload {title} ({id}) to Brain slot {slot}"),
            Command::UploadStaged(Some(id)),
        )
    }));
    items
}

pub(super) fn robot(hub: &Hub) -> Vec<MenuItem> {
    if hub.model.project.is_none() {
        return Vec::new();
    }
    [
        ("Reload robot from project", Command::ReloadRobot),
        (
            "Fetch model from Onshape",
            Command::ImportModel(ImportCommand::Fetch),
        ),
        (
            "Reload CAD model from disk",
            Command::ImportModel(ImportCommand::Reload),
        ),
        (
            "Send live tuning to running simulations",
            Command::ApplySimulationPhysics,
        ),
    ]
    .into_iter()
    .map(|(label, command)| action(label, command))
    .chain(
        crate::workspaces::robot::Addition::ALL
            .map(|kind| action(format!("Add {}", kind.title()), Command::AddRobot(kind))),
    )
    .chain(RobotSection::ALL.map(|section| {
        action(
            format!("Open Robot {}", section.title()),
            Command::OpenRobotSection(section),
        )
    }))
    .collect()
}

pub(super) fn preferences() -> Vec<MenuItem> {
    PreferenceCommand::PALETTE
        .iter()
        .map(|&(label, command)| action(label, Command::Preference(command)))
        .collect()
}

pub(super) fn terminal(hub: &Hub) -> Vec<MenuItem> {
    let terminal = &hub.model.terminal;
    let mut items = [
        ("Open project shell", T::Shell),
        ("Show terminal output", T::Output),
        ("Run current terminal command", T::Run),
        ("Follow terminal output", T::Follow),
        ("Toggle floating terminal", T::Float),
        ("Toggle maximized terminal", T::Maximize),
        ("Hide terminal", T::Hide),
        ("Previous terminal history entry", T::History(true)),
        ("Next terminal history entry", T::History(false)),
    ]
    .into_iter()
    .map(|(label, command)| {
        let enabled = terminal.open || matches!(command, T::Shell | T::Output);
        action(label, Command::Terminal(command)).enabled(enabled)
    })
    .collect::<Vec<_>>();
    items.extend([
        action("Copy terminal output", Command::CopyTerminal),
        action("Clear terminal output", Command::ClearTerminal),
        action("Toggle terminal", Command::ToggleTerminal)
            .with_shortcut(ShortcutAction::ToggleTerminal),
    ]);
    items.extend(
        [
            ("all messages", LogFilter::All),
            ("errors", LogFilter::Errors),
            ("warnings", LogFilter::Warnings),
            ("build output", LogFilter::Build),
        ]
        .map(|(label, filter)| {
            action(
                format!("Filter terminal to {label}"),
                Command::Terminal(T::Filter(filter)),
            )
            .enabled(terminal.open)
        }),
    );
    items
}

pub(super) fn behaviors(hub: &Hub) -> Vec<MenuItem> {
    if hub.model.page != Page::Behaviors || hub.model.project.is_none() {
        return Vec::new();
    }
    let editor = &hub.model.behaviors;
    let has_profile = !editor.name.is_empty();
    let selected = !editor.selected.is_empty();
    let mut items = [
        ("New behavior profile", B::NewProfile, true),
        ("Reload behavior profiles", B::ReloadProfiles, true),
        (
            "Rename current behavior profile",
            B::RenameProfile(None),
            has_profile,
        ),
        (
            "Duplicate current behavior profile",
            B::DuplicateProfile(None),
            has_profile,
        ),
        ("Undo behavior edit", B::Undo, has_profile),
        ("Redo behavior edit", B::Redo, has_profile),
        ("Duplicate behavior node", B::Duplicate, selected),
        ("Delete behavior node", B::Delete, selected),
        ("Arrange behavior graph", B::Arrange, has_profile),
        ("Fit behavior graph", B::Fit, has_profile),
        ("Reset behavior zoom", B::ResetZoom, has_profile),
        ("Toggle behavior properties", B::ToggleProperties, true),
        (
            "Place behavior robot start",
            B::ToggleStartPlacement,
            has_profile,
        ),
    ]
    .into_iter()
    .map(|(label, command, enabled)| action(label, Command::Behavior(command)).enabled(enabled))
    .collect::<Vec<_>>();
    items.extend(editor.names().map(|name| {
        action(
            format!("Open behavior profile {name}"),
            Command::Behavior(B::SelectProfile {
                name: name.clone(),
                rename: false,
            }),
        )
    }));
    if has_profile {
        items.push(action(
            "Delete current behavior profile",
            Command::Behavior(B::DeleteProfile(editor.name.clone())),
        ));
        items.extend(
            crate::sim::behaviors::palette(editor.game, editor.preview.west)
                .into_iter()
                .map(|(title, op)| {
                    action(
                        format!("Add behavior node: {title}"),
                        Command::Behavior(B::InsertNode(title, op)),
                    )
                }),
        );
    }
    items
}
