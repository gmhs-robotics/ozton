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
    menu::DropdownMenu,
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
        .dropdown_menu_with_anchor(anchor, move |mut menu, window, cx| {
            let Some(owner) = hub.upgrade() else {
                return menu;
            };
            let max_height = (window.viewport_size().height - px(18.)).max(px(0.));
            let max_width = (window.viewport_size().width - px(16.)).max(px(0.));
            let owner = owner.read(cx);
            let keybindings = owner.model.prefs.keybindings.clone();
            let items: Vec<_> = build_items(owner)
                .into_iter()
                .map(|item| item.resolve(owner))
                .collect();
            for item in items {
                menu = menu.item(item.into_popup(p, &keybindings, hub.clone(), window, cx));
            }
            menu.scrollable(true).max_w(max_width).max_h(max_height)
        })
        .on_open_change(move |open, _, cx| {
            if *open {
                _ = focus_owner.update(cx, |hub, _| hub.release_held_input());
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
                .accessibility_label("Add source")
                .tooltip("Add source")
                .when_else(
                    labeled,
                    |button| button.label("Add source"),
                    |button| button.child(icon("plus", p.muted)),
                )
                .child(icon("down", p.dim)),
            Anchor::TopRight,
            |hub| {
                let mut items = hub.source_menu_items();
                items.insert(1, MenuItem::Separator);
                items
            },
            p,
            cx,
        )
    }

    pub(crate) fn source_menu_items(&self) -> Vec<MenuItem> {
        let mut items: Vec<_> = [
            (
                "Open recording…",
                "record",
                Command::Action(Action::OpenRecording),
            ),
            ("New live session", "field", Command::StartLive),
            ("USB robot", "usb", Command::AddUsb),
            ("Simulation", "sim", Command::SetupSimulation),
            ("Phone camera", "camera", Command::AddPhone),
        ]
        .into_iter()
        .map(|(label, glyph, value)| {
            let enabled = value.enabled(self);
            command(label, Some(glyph), None, value).enabled(enabled)
        })
        .collect();
        if let Some(id) = self.model.field.active {
            items.push(command(
                "Attach recording…",
                Some("record"),
                None,
                Command::AttachRecording(id),
            ));
        }
        for tab in self.model.field.tabs.iter().filter(|t| t.background) {
            items.push(command(
                format!("Show {}", tab.title()),
                Some("eye"),
                None,
                Command::FocusTab(tab.id),
            ));
        }
        items
    }

    pub(crate) fn project_menu_items(&self) -> Vec<MenuItem> {
        let home = if self.model.project.is_some() {
            Command::Action(Action::CloseProject)
        } else {
            Command::Navigate(Page::Robot)
        };
        let home = command("Return to Start Screen", Some("home"), None, home);
        if self.model.project.is_none() {
            return vec![home];
        }
        vec![
            command(
                "Save Project",
                Some("save"),
                None,
                Command::Action(Action::Save),
            ),
            MenuItem::Separator,
            home,
        ]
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
        if self.model.field.attached().next().is_some() {
            items.push(MenuItem::Separator);
            items.push(MenuItem::header("Sources"));
            items.extend(self.model.field.attached().map(|tab| {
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
        if let Some(tab) = self.model.jobs().into_iter().find_map(|job| match job.id {
            crate::app::jobs::JobId::Build(tab) => Some(tab),
            _ => None,
        }) {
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
                    format!("Build & upload to slot {slot}"),
                    Some("upload"),
                    None,
                    Command::UploadFirmware,
                )
                .enabled(pipeline),
            );
            items.push(
                command(
                    format!("{} on Brain slot {slot}", self.model.prefs.run_mode.label()),
                    Some("play"),
                    None,
                    Command::RunFirmware,
                )
                .enabled(self.model.run_blocked(self.model.prefs.run_mode).is_none()),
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
            ("Controller (UI)", settings::SettingsSection::Controller),
            ("Keyboard", settings::SettingsSection::Keybindings),
        ] {
            items.push(command(
                label,
                Some(section.icon()),
                None,
                Command::OpenSettings(section),
            ));
        }
        items
    }
}
