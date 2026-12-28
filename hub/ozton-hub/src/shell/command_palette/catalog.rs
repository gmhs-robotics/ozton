use std::collections::HashSet;

use super::{Command, Group, Hub, PaletteItem};
use crate::{
    app::keybindings::ShortcutAction,
    shell::{context_menus::MenuItem, Page},
    workspaces::settings::NAV_GROUPS,
};

mod base;
mod sources;
mod workspace;

type Entry = (PaletteItem, bool, Option<ShortcutAction>);

fn action(label: impl Into<String>, command: Command) -> MenuItem {
    MenuItem::action(label, None, None, command)
}

pub(super) fn catalog(hub: &Hub) -> Vec<Entry> {
    let mut items: Vec<_> = base::build_items(hub)
        .into_iter()
        .map(|item| (item, true, None))
        .collect();
    let mut names: HashSet<_> = items
        .iter()
        .map(|(item, _, _)| item.title.to_lowercase())
        .collect();
    let mut add_menu = |group, menu: Vec<MenuItem>| {
        for item in menu {
            if let MenuItem::Action {
                label,
                glyph,
                enabled,
                shortcut,
                command,
                ..
            } = item
            {
                if names.insert(label.to_lowercase()) {
                    items.push((
                        PaletteItem {
                            group,
                            title: label,
                            glyph: glyph.unwrap_or("arrow_right"),
                            subtitle: None,
                            command,
                        },
                        enabled,
                        shortcut,
                    ));
                }
            }
        }
    };
    add_menu(
        Group::Navigate,
        vec![
            action(
                "Devices and inputs",
                Command::Device(crate::shell::commands::DeviceCommand::ShowInputs),
            ),
            action("Toggle simulation fullscreen", Command::ToggleDriverView),
        ],
    );
    add_menu(
        Group::Project,
        hub.model
            .prefs
            .recent
            .iter()
            .map(|path| {
                action(
                    format!("Open recent: {}", path.parent().unwrap_or(path).display()),
                    Command::OpenRecentProject(path.clone()),
                )
            })
            .collect(),
    );
    let mut navigation = Vec::new();
    let mut firmware = Vec::new();
    let mut in_firmware = false;
    for item in hub.navigation_menu_items() {
        if let MenuItem::Header(label) = &item {
            in_firmware = label == "Firmware";
        } else if matches!(item, MenuItem::Separator) {
            in_firmware = false;
        }
        if in_firmware {
            firmware.push(item);
        } else if !matches!(
            &item,
            MenuItem::Action {
                command: Command::Navigate(_) | Command::OpenSettings(_),
                ..
            }
        ) {
            navigation.push(item);
        }
    }
    add_menu(Group::Firmware, firmware);
    add_menu(Group::Navigate, navigation);
    add_menu(
        Group::Settings,
        NAV_GROUPS
            .iter()
            .flat_map(|group| group.sections.iter())
            .map(|section| {
                MenuItem::action(
                    format!("Open {} Settings", section.label()),
                    Some(section.icon()),
                    None,
                    Command::OpenSettings(*section),
                )
            })
            .collect(),
    );
    add_menu(
        Group::Project,
        [
            ("Quit Ozton Hub", Command::Quit),
            ("Close active tab or project", Command::CloseTabOrProject),
            ("Zoom UI in", Command::ZoomIn),
            ("Zoom UI out", Command::ZoomOut),
        ]
        .into_iter()
        .map(|(label, command)| MenuItem::action(label, None, None, command))
        .collect(),
    );
    add_menu(Group::Project, hub.project_menu_items());
    add_menu(
        Group::Project,
        hub.source_menu_items()
            .into_iter()
            .filter(|item| {
                !matches!(
                    item,
                    MenuItem::Action {
                        command: Command::SetupSimulation,
                        ..
                    }
                )
            })
            .collect(),
    );
    add_menu(
        Group::Viewport,
        vec![
            action("Toggle Inspector", Command::ToggleInspector)
                .with_shortcut(ShortcutAction::ToggleInspector),
            action("Inspect Robot…", Command::InspectRobot(None))
                .with_shortcut(ShortcutAction::InspectRobot),
        ],
    );

    let model = &hub.model;
    if model.page == Page::Robot && model.project.is_some() {
        add_menu(Group::Viewport, hub.viewport_view_dropdown_items(0));
    }
    if let Some(tab) = model
        .field
        .tabs
        .iter()
        .find(|tab| Some(tab.id) == model.field.active)
    {
        let (group, menu) = sources::session(hub, tab);
        add_menu(group, menu);
        add_menu(Group::Viewport, hub.layout_menu_items());
        if model.page == Page::Field {
            add_menu(Group::Viewport, hub.viewport_view_dropdown_items(tab.id));
            add_menu(Group::Viewport, hub.viewport_menu_items(tab.id));
        }
    }
    for (group, menu) in [
        (Group::Firmware, workspace::firmware(hub)),
        (Group::Robot, workspace::robot(hub)),
        (Group::Settings, workspace::preferences()),
        (Group::Terminal, workspace::terminal(hub)),
        (Group::Behaviors, workspace::behaviors(hub)),
        (Group::Viewport, sources::tabs(hub)),
        (Group::Recordings, sources::recordings(hub)),
        (Group::Devices, sources::devices(hub)),
    ] {
        add_menu(group, menu);
    }
    items
}
