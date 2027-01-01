//! Anchored command menus for the workspace controls.
use gpui_component::{
    button::{Button, ButtonVariants},
    menu::DropdownMenu,
};

use super::{
    commands::Command,
    context_menus::{command, toggle_command, MenuItem},
    *,
};
use crate::{
    app::commands::Action,
    theme::ui_px,
    workspaces::{field::SplitMode, settings},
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
            Self::source_menu_items,
            p,
            cx,
        )
    }

    pub(crate) fn source_menu_items(&self) -> Vec<MenuItem> {
        let mut items: Vec<_> = crate::workspaces::field::capabilities::PROVIDERS
            .iter()
            .map(|provider| {
                let action = (provider.command)();
                let admission = self.model.field.admission(*provider);
                let label = match admission {
                    Ok(()) => provider.label.to_owned(),
                    Err(reason) => format!("{} · {reason}", provider.label),
                };
                let enabled = admission.is_ok() && action.enabled(self);
                command(label, Some(provider.icon), None, action).enabled(enabled)
            })
            .collect();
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
        let mut items = Vec::new();
        if self.model.root().is_some() {
            items.extend([
                command(
                    "Open Project Folder",
                    Some("folder"),
                    None,
                    Command::OpenProjectFolder,
                ),
                command(
                    "Copy Project Folder Path",
                    Some("copy"),
                    None,
                    Command::CopyProjectFolderPath,
                ),
                MenuItem::Separator,
            ]);
        }
        items.push(command("Return to Start Screen", Some("home"), None, home));
        items
    }

    pub(crate) fn navigation_menu_items(&self) -> Vec<MenuItem> {
        let mut items = vec![MenuItem::header("Workspace")];
        items.extend(
            Page::ALL
                .into_iter()
                .filter(|&page| page != Page::Recordings || Command::Navigate(page).enabled(self))
                .map(|page| {
                    toggle_command(
                        page.label(),
                        page == self.model.page,
                        Command::Navigate(page),
                    )
                }),
        );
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

impl Hub {
    pub(crate) fn layout_menu_items(&self) -> Vec<MenuItem> {
        let field = &self.model.field;
        let multiple = field.tabs.iter().filter(|tab| !tab.detached).count() > 1;
        let mut items = vec![MenuItem::header("Session layout")];
        for (mode, label) in [
            (SplitMode::Single, "Single view"),
            (SplitMode::SplitRight, "Split right"),
            (SplitMode::SplitBelow, "Split below"),
        ] {
            items.push(
                toggle_command(
                    label,
                    !field.is_tiled() && field.split_mode() == mode,
                    Command::SplitField(None, mode),
                )
                .enabled(
                    mode == SplitMode::Single || field.active.is_some_and(|id| field.can_split(id)),
                ),
            );
        }
        items.push(
            toggle_command("Tile pinned", field.is_tiled(), Command::ToggleFieldTiling)
                .enabled(multiple),
        );
        if let Some(tab) = field
            .active
            .and_then(|id| field.tabs.iter().find(|tab| tab.id == id))
        {
            let id = tab.id;
            items.push(toggle_command(
                "Pin for tiling",
                field.is_pinned(id),
                Command::ToggleFieldPin(id),
            ));
            items.push(MenuItem::Separator);
            items.push(command(
                if tab.detached {
                    "Attach to main window"
                } else {
                    "Detach window"
                },
                None,
                None,
                Command::DetachFieldTab(id, !tab.detached),
            ));
            if tab.can_duplicate() {
                items.push(command(
                    "New view of session",
                    None,
                    None,
                    Command::DuplicateTab(id),
                ));
            }
            items.push(command("Close session", None, None, Command::CloseTab(id)));
        }
        items.push(MenuItem::Separator);
        items.push(toggle_command(
            "Timeline",
            !field.hide_timeline,
            Command::ToggleTimeline,
        ));
        items.push(command("Compare poses", None, None, Command::ComparePoses));
        items.push(command(
            "Reset layout",
            None,
            None,
            Command::ResetFieldLayout,
        ));
        items
    }
}
