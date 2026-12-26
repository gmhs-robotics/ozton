//! Anchored command menus for the workspace controls.
use super::{
    commands::Command,
    context_menus::{command, toggle_command, MenuItem},
    *,
};
use crate::{app::commands::Action, theme::ui_px, workspaces::settings};
mod layout;

use gpui_component::{
    button::{Button, ButtonVariants},
    menu::{DropdownMenu, PopupMenuItem},
};

pub(crate) fn popup_button(
    trigger: Button,
    anchor: Anchor,
    build_items: impl Fn(&Hub) -> Vec<MenuItem> + 'static,
    p: Palette,
    cx: &Context<Hub>,
) -> impl IntoElement {
    let hub = cx.entity().downgrade();
    let focus_owner = hub.clone();
    trigger
        .ghost()
        .h(ui_px(32.))
        .dropdown_menu_with_anchor(anchor, move |mut menu, _, cx| {
            let Some(owner) = hub.upgrade() else {
                return menu;
            };
            let items = build_items(owner.read(cx));
            let scrollable = items.len() > 10;
            for item in items {
                let item = match item {
                    MenuItem::Header(label) => PopupMenuItem::label(label),
                    MenuItem::Separator => PopupMenuItem::separator(),
                    MenuItem::Action {
                        label,
                        glyph,
                        active,
                        enabled,
                        danger,
                        run,
                        ..
                    } => {
                        let item = match glyph {
                            Some(glyph) => {
                                let color = if active {
                                    p.accent
                                } else if enabled {
                                    p.muted
                                } else {
                                    p.dim
                                };
                                let accessible_label = label.clone();
                                PopupMenuItem::element(move |_, _| {
                                    div()
                                        .flex()
                                        .items_center()
                                        .gap_2()
                                        .child(icon(glyph, color))
                                        .child(label.clone())
                                })
                                .accessibility_label(accessible_label)
                            }
                            None => PopupMenuItem::new(label),
                        };
                        let hub = hub.clone();
                        item.disabled(!enabled)
                            .when(danger, PopupMenuItem::danger)
                            .on_click(move |_, w, cx| {
                                _ = hub.update(cx, |hub, cx| {
                                    run(hub, w, cx);
                                    cx.notify();
                                });
                            })
                    }
                };
                menu = menu.item(item);
            }
            menu.scrollable(scrollable)
        })
        .on_open_change(move |open, _, cx| {
            if *open {
                _ = focus_owner.update(cx, |hub, _| {
                    hub.keys.pressed.clear();
                    hub.fields.held = None;
                });
            }
        })
}

impl Hub {
    pub(crate) fn source_button(
        &self,
        id: &'static str,
        labeled: bool,
        p: Palette,
        cx: &Context<Self>,
    ) -> impl IntoElement {
        popup_button(
            Button::new(id)
                .child(icon("plus", p.muted))
                .tooltip("Add source")
                .when(labeled, |button| {
                    button.child("Source").child(icon("down", p.dim))
                }),
            Anchor::TopRight,
            Self::source_menu_items,
            p,
            cx,
        )
    }

    pub(crate) fn source_menu_items(&self) -> Vec<MenuItem> {
        [
            (
                "Open recording…",
                "record",
                Command::Action(Action::OpenRecording),
            ),
            ("USB robot", "usb", Command::AddUsb),
            ("Simulation", "sim", Command::SetupSimulation),
            ("Phone camera", "camera", Command::AddPhone),
        ]
        .into_iter()
        .map(|(label, glyph, value)| {
            let enabled = value.enabled(self);
            command(label, Some(glyph), None, value).enabled(enabled)
        })
        .collect()
    }

    pub(crate) fn project_menu_items(&self) -> Vec<MenuItem> {
        [
            ("New robot project…", Command::Action(Action::New)),
            ("Open project folder…", Command::Action(Action::Open)),
            ("Save changes", Command::Action(Action::Save)),
            ("Close project", Command::Action(Action::CloseProject)),
            ("Open recording…", Command::Action(Action::OpenRecording)),
            ("Import recordings…", Command::Action(Action::Import)),
            ("Export to Blender…", Command::ExportBlender(None)),
            ("Export run report…", Command::Action(Action::Export)),
        ]
        .into_iter()
        .map(|(label, value)| {
            let enabled = value.enabled(self);
            command(label, None, None, value).enabled(enabled)
        })
        .collect()
    }

    pub(crate) fn navigation_menu_items(&self) -> Vec<MenuItem> {
        let mut items = vec![MenuItem::header("Workspace")];
        items.extend(Page::ALL.into_iter().map(|page| {
            toggle_command(
                page.label(),
                page == self.model.page,
                Command::Navigate(page),
            )
        }));
        if !self.model.field.tabs.is_empty() {
            items.push(MenuItem::Separator);
            items.push(MenuItem::header("Sources"));
            items.extend(self.model.field.tabs.iter().map(|tab| {
                let id = tab.id;
                toggle_command(
                    tab.title(),
                    self.model.page == Page::Field && self.model.field.active == Some(id),
                    Command::FocusTab(id),
                )
            }));
        }
        items.push(MenuItem::Separator);
        items.extend(self.source_menu_items());
        items.push(MenuItem::Separator);
        items.push(command(
            "Connected devices",
            Some("usb"),
            None,
            Command::OpenV5,
        ));
        items.push(MenuItem::header("Firmware"));
        if let Some(build) = self.model.active_build() {
            let tab = build.sim_tab;
            items.push(command(
                "Cancel build or transfer",
                Some("stop"),
                None,
                Command::CancelBuild(tab),
            ));
        } else {
            let slot = self.model.deployment.target_slot();
            let pipeline = self.model.pipeline_blocked().is_none();
            items.push(
                command("Build", Some("build"), None, Command::Action(Action::Build))
                    .enabled(self.model.build_blocked().is_none()),
            );
            items.push(
                command(
                    format!("Upload to slot {slot}"),
                    Some("upload"),
                    None,
                    Command::UploadFirmware,
                )
                .enabled(pipeline),
            );
            items.push(
                command(
                    format!("Upload and run on Brain slot {slot}"),
                    Some("play"),
                    None,
                    Command::RunFirmware,
                )
                .enabled(pipeline),
            );
        }
        items.push(MenuItem::Separator);
        items.push(toggle_command(
            "Terminal",
            self.model.terminal.open,
            Command::ToggleTerminal,
        ));
        items.push(MenuItem::Separator);
        for (label, section) in [
            ("Settings", settings::SettingsSection::General),
            ("Recordings", settings::SettingsSection::Recordings),
            ("Keybindings", settings::SettingsSection::Keybindings),
        ] {
            items.push(command(label, None, None, Command::OpenSettings(section)));
        }
        items
    }
}
