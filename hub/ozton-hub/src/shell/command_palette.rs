//! GPUI Kit command palette with Ozton command metadata.
use std::collections::HashSet;

use gpui::{prelude::*, *};
use gpui_component::{
    command::{Command as KitCommand, CommandGroup, CommandItem, CommandState},
    Disableable as _,
};

use super::{
    commands::{BehaviorCommand, Command, DeviceCommand, SessionCommand},
    context_menus::MenuItem,
    icons::icon,
    Hub, Page,
};
use crate::{
    app::{commands::Action, keybindings::ShortcutAction},
    theme::{ui_px, ColorScheme, Palette},
    workspaces::{
        field::{Data, Source},
        settings::{SettingsSection, NAV_GROUPS},
    },
};

#[derive(Clone, Copy, PartialEq, Eq)]
enum Group {
    Navigate,
    Firmware,
    Project,
    Recordings,
    Appearance,
    Viewport,
    Behaviors,
    Devices,
    Terminal,
}

impl Group {
    fn label(self) -> &'static str {
        match self {
            Self::Navigate => "Navigate",
            Self::Firmware => "Firmware & Brain",
            Self::Project => "Project & workspace",
            Self::Recordings => "Recordings",
            Self::Appearance => "Appearance",
            Self::Viewport => "Viewport",
            Self::Behaviors => "Behaviors",
            Self::Devices => "Devices",
            Self::Terminal => "Terminal",
        }
    }
}

struct PaletteItem {
    group: Group,
    glyph: &'static str,
    title: String,
    subtitle: Option<String>,
    command: Command,
}

fn build_items(hub: &Hub) -> Vec<PaletteItem> {
    let m = &hub.model;
    let slot = m.deployment.target_slot();
    let build_blocked = m.build_blocked();
    let pipe_blocked = m.pipeline_blocked();
    let slot_blocked = m.slot_port().err();
    let scheme = m.prefs.scheme();

    vec![
        // Navigation
        PaletteItem {
            group: Group::Navigate,
            glyph: "robot",
            title: "Go to Robot".into(),
            subtitle: Some("Geometry, hardware devices, sensor mounts".into()),
            command: Command::Navigate(Page::Robot),
        },
        PaletteItem {
            group: Group::Navigate,
            glyph: "field",
            title: "Go to Field".into(),
            subtitle: Some("Live USB, camera, simulation, and replay".into()),
            command: Command::Navigate(Page::Field),
        },
        PaletteItem {
            group: Group::Navigate,
            glyph: "nodes",
            title: "Go to Behaviors".into(),
            subtitle: Some("Edit simulated teammate profiles and route assignments".into()),
            command: Command::Navigate(Page::Behaviors),
        },
        PaletteItem {
            group: Group::Navigate,
            glyph: "record",
            title: "Manage Recordings".into(),
            subtitle: Some("Browse, import, and clean up telemetry logs in Settings".into()),
            command: Command::OpenSettings(SettingsSection::Recordings),
        },
        PaletteItem {
            group: Group::Navigate,
            glyph: "chip",
            title: "Go to Firmware".into(),
            subtitle: Some("Brain slots, build profiles, and staged artifacts".into()),
            command: Command::Navigate(Page::Deploy),
        },
        PaletteItem {
            group: Group::Navigate,
            glyph: "gear",
            title: "Open Settings".into(),
            subtitle: Some("General, appearance, workspace, 3D, firmware, MCP".into()),
            command: Command::OpenSettings(SettingsSection::General),
        },
        // Firmware & Brain
        PaletteItem {
            group: Group::Firmware,
            glyph: "build",
            title: "Build and stage firmware".into(),
            subtitle: build_blocked
                .map(str::to_owned)
                .or_else(|| Some(format!("Target Slot {slot}"))),
            command: Command::Action(Action::Build),
        },
        PaletteItem {
            group: Group::Firmware,
            glyph: "upload",
            title: format!("Build and upload to Brain slot {slot}"),
            subtitle: pipe_blocked.map(str::to_owned),
            command: Command::UploadFirmware,
        },
        PaletteItem {
            group: Group::Firmware,
            glyph: "play",
            title: format!("Build, upload and run Brain slot {slot}"),
            subtitle: pipe_blocked.map(str::to_owned),
            command: Command::RunFirmware,
        },
        PaletteItem {
            group: Group::Firmware,
            glyph: "play",
            title: format!("Run Brain Slot {slot}"),
            subtitle: slot_blocked.map(str::to_owned),
            command: Command::RunBrainSlot,
        },
        PaletteItem {
            group: Group::Firmware,
            glyph: "stop",
            title: format!("Stop Brain Slot {slot}"),
            subtitle: slot_blocked.map(str::to_owned),
            command: Command::StopBrainSlot,
        },
        PaletteItem {
            group: Group::Firmware,
            glyph: "refresh",
            title: "Refresh connected V5 devices".into(),
            subtitle: Some("Re-scan USB ports, Brain slots, and batteries".into()),
            command: Command::RefreshV5,
        },
        // Project & Workspace
        PaletteItem {
            group: Group::Project,
            glyph: "plus",
            title: "New robot project…".into(),
            subtitle: None,
            command: Command::Action(Action::New),
        },
        PaletteItem {
            group: Group::Project,
            glyph: "folder",
            title: "Open project folder…".into(),
            subtitle: None,
            command: Command::Action(Action::Open),
        },
        PaletteItem {
            group: Group::Project,
            glyph: "check",
            title: "Save changes".into(),
            subtitle: (!m.has_changes()).then(|| "No unsaved changes".into()),
            command: Command::Action(Action::Save),
        },
        PaletteItem {
            group: Group::Project,
            glyph: "close",
            title: "Close project".into(),
            subtitle: None,
            command: Command::Action(Action::CloseProject),
        },
        PaletteItem {
            group: Group::Project,
            glyph: "terminal",
            title: "Toggle Terminal panel".into(),
            subtitle: None,
            command: Command::ToggleTerminal,
        },
        // Recordings
        PaletteItem {
            group: Group::Recordings,
            glyph: "record",
            title: "Open recording…".into(),
            subtitle: None,
            command: Command::Action(Action::OpenRecording),
        },
        PaletteItem {
            group: Group::Recordings,
            glyph: "plus",
            title: "Import recordings…".into(),
            subtitle: None,
            command: Command::Action(Action::Import),
        },
        PaletteItem {
            group: Group::Recordings,
            glyph: "compare",
            title: "Compare recordings…".into(),
            subtitle: None,
            command: Command::CompareRecordings,
        },
        PaletteItem {
            group: Group::Recordings,
            glyph: "play",
            title: "Play / Run recording".into(),
            subtitle: None,
            command: Command::Action(Action::Run),
        },
        PaletteItem {
            group: Group::Recordings,
            glyph: "export",
            title: "Export to Blender…".into(),
            subtitle: Some("Export the active Field recording as a .blend scene".into()),
            command: Command::ExportBlender(None),
        },
        PaletteItem {
            group: Group::Recordings,
            glyph: "export",
            title: "Export run report…".into(),
            subtitle: None,
            command: Command::Action(Action::Export),
        },
        // Appearance
        PaletteItem {
            group: Group::Appearance,
            glyph: "moon",
            title: "Switch to Dark theme".into(),
            subtitle: (scheme == ColorScheme::Dark).then(|| "Active".into()),
            command: Command::SetColorScheme(ColorScheme::Dark),
        },
        PaletteItem {
            group: Group::Appearance,
            glyph: "sun",
            title: "Switch to Light theme".into(),
            subtitle: (scheme == ColorScheme::Light).then(|| "Active".into()),
            command: Command::SetColorScheme(ColorScheme::Light),
        },
        PaletteItem {
            group: Group::Appearance,
            glyph: "display",
            title: "Follow System appearance".into(),
            subtitle: (scheme == ColorScheme::System).then(|| "Active".into()),
            command: Command::SetColorScheme(ColorScheme::System),
        },
        PaletteItem {
            group: Group::Appearance,
            glyph: "refresh",
            title: "Reset UI scale to 100%".into(),
            subtitle: None,
            command: Command::ResetScale,
        },
    ]
}

fn catalog(hub: &Hub) -> Vec<(PaletteItem, bool, Option<ShortcutAction>)> {
    let mut items: Vec<_> = build_items(hub)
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
        } else {
            navigation.push(item);
        }
    }
    add_menu(Group::Firmware, firmware);
    add_menu(Group::Navigate, navigation);
    add_menu(
        Group::Navigate,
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
    add_menu(Group::Project, hub.source_menu_items());
    add_menu(Group::Terminal, hub.terminal_menu_items());
    add_menu(
        Group::Viewport,
        hub.global_menu_items()
            .into_iter()
            .filter(|item| {
                !matches!(
                    item,
                    MenuItem::Action {
                        command: Command::QuickActions,
                        ..
                    }
                )
            })
            .collect(),
    );

    let model = &hub.model;
    if model.page == Page::Robot {
        add_menu(Group::Viewport, hub.viewport_view_dropdown_items(0));
        add_menu(Group::Viewport, hub.robot_viewport_menu_items_at(None));
    }
    if let Some(tab) = model
        .field
        .tabs
        .iter()
        .find(|tab| Some(tab.id) == model.field.active)
    {
        add_menu(Group::Viewport, hub.layout_menu_items());
        add_menu(Group::Viewport, hub.tab_menu_items(tab.id));
        add_menu(Group::Viewport, hub.viewport_view_dropdown_items(tab.id));
        add_menu(Group::Viewport, hub.viewport_menu_items(tab.id));
        let duration = match &tab.data {
            Some(Data::Telemetry(data)) => {
                data.session.as_ref().map_or(0., |session| session.duration)
            }
            _ => 0.,
        };
        add_menu(
            Group::Recordings,
            hub.transport_menu_items(tab.id, duration),
        );
        match &tab.source {
            Source::Simulation(sim) => {
                use crate::sim::SimulationCommand as S;
                add_menu(
                    Group::Viewport,
                    [
                        (
                            "Start active simulation",
                            S::Start,
                            !sim.locked() && model.project.is_some(),
                        ),
                        (
                            "Stop simulation and review",
                            S::Stop { setup_again: false },
                            sim.running(),
                        ),
                        (
                            "Cancel simulation build",
                            S::CancelBuild,
                            sim.building_host(),
                        ),
                        ("Mount simulation SD folder", S::MountSd, !sim.locked()),
                        ("Eject simulation SD folder", S::EjectSd, !sim.locked()),
                        ("Reset simulated robot", S::ResetRobot, sim.running()),
                        ("Reset simulated field", S::ResetField, sim.running()),
                        ("Recharge simulated robot", S::Recharge, sim.running()),
                        ("Cool simulated robot", S::Cool, sim.running()),
                    ]
                    .into_iter()
                    .map(|(label, command, enabled)| {
                        MenuItem::action(
                            label,
                            Some("sim"),
                            None,
                            Command::Session(tab.id, SessionCommand::Simulation(command)),
                        )
                        .enabled(enabled)
                    })
                    .collect(),
                );
            }
            Source::Replay { run, .. } => {
                add_menu(
                    Group::Recordings,
                    run.sessions
                        .iter()
                        .enumerate()
                        .map(|(index, _)| {
                            MenuItem::action(
                                format!("Open recording session {}", index + 1),
                                Some("record"),
                                None,
                                Command::SelectRecordingSession(tab.id, index),
                            )
                        })
                        .collect(),
                );
            }
            Source::Usb(live) => {
                use crate::app::live::UsbCaptureCommand as U;
                add_menu(
                    Group::Recordings,
                    [
                        (
                            "Refresh USB capture ports",
                            U::Refresh,
                            !live.connected() && !live.stopping(),
                        ),
                        (
                            "Start USB capture",
                            U::Connect,
                            !live.connected() && !live.stopping(),
                        ),
                        (
                            "Stop USB capture",
                            U::Stop,
                            live.connected() && !live.stopping(),
                        ),
                    ]
                    .into_iter()
                    .map(|(label, command, enabled)| {
                        MenuItem::action(
                            label,
                            Some("usb"),
                            None,
                            Command::Session(tab.id, SessionCommand::Usb(command)),
                        )
                        .enabled(enabled)
                    })
                    .collect(),
                );
            }
            _ => {}
        }
    }
    if model.page == Page::Behaviors && model.project.is_some() {
        use BehaviorCommand as B;
        let has_profile = !model.behaviors.name.is_empty();
        add_menu(
            Group::Behaviors,
            [
                ("New profile", B::NewProfile, true),
                ("Reload profiles", B::ReloadProfiles, true),
                ("Save profiles", B::Save, has_profile),
                ("Undo behavior edit", B::Undo, has_profile),
                ("Redo behavior edit", B::Redo, has_profile),
                ("Add behavior node", B::Add, has_profile),
                ("Duplicate behavior nodes", B::Duplicate, has_profile),
                ("Delete behavior nodes", B::Delete, has_profile),
                ("Arrange behavior graph", B::Arrange, has_profile),
                ("Fit behavior graph", B::Fit, has_profile),
                ("Reset behavior zoom", B::ResetZoom, has_profile),
                ("Toggle behavior properties", B::ToggleProperties, true),
                ("Place robot start", B::ToggleStartPlacement, has_profile),
            ]
            .into_iter()
            .map(|(label, command, enabled)| {
                MenuItem::action(label, Some("nodes"), None, Command::Behavior(command))
                    .enabled(enabled)
            })
            .collect(),
        );
    }
    let listening = model.field.listener().is_some();
    add_menu(
        Group::Devices,
        [
            (
                "Refresh controllers",
                DeviceCommand::RefreshControllers,
                true,
            ),
            (
                "Start iPhone companion listener",
                DeviceCommand::StartListener,
                !listening,
            ),
            (
                "Stop iPhone companion listener",
                DeviceCommand::StopListener,
                listening,
            ),
            (
                "Show iPhone pairing code",
                DeviceCommand::ShowPairingCode,
                listening,
            ),
        ]
        .into_iter()
        .map(|(label, command, enabled)| {
            MenuItem::action(label, Some("controller"), None, Command::Device(command))
                .enabled(enabled)
        })
        .collect(),
    );
    items
}

impl Hub {
    pub(super) fn command_palette(
        &mut self,
        p: Palette,
        window: &mut Window,
        cx: &mut Context<Self>,
    ) -> Div {
        let state = self
            .palette
            .get_or_insert_with(|| {
                let state = cx.new(|cx| CommandState::new(window, cx));
                state.update(cx, |state, cx| state.focus(window, cx));
                state
            })
            .clone();
        let query = state.read(cx).query(cx);
        let trimmed = query.trim_start();
        let actions_only = trimmed.starts_with('>');
        let filter = trimmed
            .strip_prefix('>')
            .unwrap_or(trimmed)
            .trim()
            .to_lowercase();
        let items = catalog(self);
        let owner = cx.weak_entity();
        let confirm_owner = owner.clone();
        let cancel_owner = owner.clone();
        let height = f32::from(window.viewport_size().height) / self.model.prefs.ui_scale();
        let top = (height * 0.10).min(88.);
        let mut palette = KitCommand::new(&state)
            .filterable(false)
            .placeholder("Search commands, or type > for actions…")
            .aria_label("Quick Actions")
            .on_cancel(move |window, cx| {
                cancel_owner
                    .update(cx, |hub, cx| {
                        hub.close_palette(window, cx);
                        cx.notify();
                    })
                    .ok();
            })
            .max_h(ui_px((height - top - 112.).clamp(48., 390.)))
            .on_query(move |_, _, cx| {
                owner.update(cx, |_, cx| cx.notify()).ok();
            });
        let mut commands = Vec::new();
        for group in [
            Group::Navigate,
            Group::Firmware,
            Group::Project,
            Group::Recordings,
            Group::Appearance,
            Group::Viewport,
            Group::Behaviors,
            Group::Devices,
            Group::Terminal,
        ] {
            if actions_only && group == Group::Navigate {
                continue;
            }
            let mut kit_group = CommandGroup::new().label(group.label());
            let mut group_commands = Vec::new();
            for (item, menu_enabled, shortcut) in
                items.iter().filter(|(item, _, _)| item.group == group)
            {
                if !item.title.to_lowercase().contains(&filter)
                    && !item
                        .subtitle
                        .as_ref()
                        .is_some_and(|subtitle| subtitle.to_lowercase().contains(&filter))
                    && !group.label().to_lowercase().contains(&filter)
                {
                    continue;
                }
                let title = item.title.clone();
                let subtitle = item.subtitle.clone();
                let glyph = item.glyph;
                let enabled = *menu_enabled && item.command.enabled(self);
                let shortcut =
                    shortcut.map(|action| self.model.prefs.keybindings.display_for(action));
                kit_group = kit_group.item(
                    CommandItem::new()
                        .label(title.clone())
                        .disabled(!enabled)
                        .child(move |_, _| {
                            div()
                                .flex()
                                .items_center()
                                .gap_2()
                                .min_w_0()
                                .text_color(if enabled { p.text } else { p.dim })
                                .child(icon(glyph, p.muted))
                                .child(div().flex_1().min_w_0().truncate().child(title.clone()))
                                .when_some(subtitle.clone(), |row, subtitle| {
                                    row.child(
                                        div()
                                            .max_w(ui_px(235.))
                                            .truncate()
                                            .text_color(p.dim)
                                            .child(subtitle),
                                    )
                                })
                                .when_some(
                                    shortcut.clone().filter(|hint| !hint.is_empty()),
                                    |row, hint| {
                                        row.child(
                                            crate::ui::KbdGroup::from_shortcut(&hint, p).compact(),
                                        )
                                    },
                                )
                        }),
                );
                group_commands.push(item.command.clone());
            }
            if !group_commands.is_empty() {
                palette = palette.group(kit_group);
                commands.push(group_commands);
            }
        }
        let palette = palette.on_confirm(move |index, window, cx| {
            let Some(command) = commands
                .get(index.section)
                .and_then(|group| group.get(index.row))
                .cloned()
            else {
                return;
            };
            confirm_owner
                .update(cx, |hub, cx| {
                    if hub.model.palette_open && command.enabled(hub) {
                        hub.close_palette(window, cx);
                        hub.dispatch(command, window, cx);
                    }
                })
                .ok();
        });

        div()
            .absolute()
            .inset_0()
            .bg(rgba(0x00000066))
            .flex()
            .justify_center()
            .items_start()
            .pt(ui_px(top))
            .occlude()
            .on_mouse_down(
                MouseButton::Left,
                cx.listener(|hub, _, window, cx| {
                    hub.close_palette(window, cx);
                    cx.notify();
                }),
            )
            .child(
                div()
                    .w(ui_px(620.))
                    .max_w_full()
                    .bg(p.panel)
                    .border_1()
                    .border_color(p.border)
                    .rounded_lg()
                    .shadow_lg()
                    .overflow_hidden()
                    .on_mouse_down(MouseButton::Left, |_, _, cx| cx.stop_propagation())
                    .child(palette),
            )
    }

    fn close_palette(&mut self, window: &mut Window, cx: &mut Context<Self>) {
        self.model.palette_open = false;
        self.palette = None;
        self.focus.focus(window, cx);
    }
}
