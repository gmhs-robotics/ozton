//! Anchored command menus for the workspace controls.
use super::{
    context_menus::{act, toggle, MenuItem},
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
        let source = |label, glyph, enabled, add: fn(&mut Model)| {
            act(label, Some(glyph), None, move |hub, _, _| {
                let m = &mut hub.model;
                add(m);
                m.page = Page::Field;
                m.field.inspector_open = Some(true);
            })
            .enabled(enabled)
        };
        vec![
            act("Open recording…", Some("record"), None, |hub, _, _| {
                hub.model.open_recording()
            })
            .enabled(!self.model.recordings.busy()),
            source("USB robot", "usb", true, |m| {
                m.field.add(Source::Usb(Default::default()));
            }),
            act("Simulation", Some("sim"), None, |hub, _, _| {
                hub.model.setup_simulation()
            })
            .enabled(self.model.project.is_some()),
            source("Phone camera", "camera", true, |m| {
                m.field.add_phone();
            }),
        ]
    }

    pub(crate) fn project_menu_items(&self) -> Vec<MenuItem> {
        Action::FILE
            .into_iter()
            .map(|action| {
                act(action.label(), None, None, move |hub, _, _| {
                    action.run(&mut hub.model)
                })
                .enabled(action.enabled(&self.model))
            })
            .collect()
    }

    pub(crate) fn navigation_menu_items(&self) -> Vec<MenuItem> {
        let mut items = vec![MenuItem::header("Workspace")];
        items.extend(Page::ALL.into_iter().map(|page| {
            toggle(page.label(), page == self.model.page, move |hub, _, _| {
                hub.model.page = page
            })
        }));
        if !self.model.field.tabs.is_empty() {
            items.push(MenuItem::Separator);
            items.push(MenuItem::header("Sources"));
            items.extend(self.model.field.tabs.iter().map(|tab| {
                let id = tab.id;
                toggle(
                    tab.title(),
                    self.model.page == Page::Field && self.model.field.active == Some(id),
                    move |hub, _, _| {
                        hub.model.page = Page::Field;
                        hub.model.field.focus(id);
                    },
                )
            }));
        }
        items.push(MenuItem::Separator);
        items.extend(self.source_menu_items());
        items.push(MenuItem::Separator);
        items.push(act("Connected devices", Some("usb"), None, |hub, _, _| {
            hub.model.v5.popover_open = true;
        }));
        items.push(MenuItem::header("Firmware"));
        if let Some(build) = self.model.active_build() {
            let tab = build.sim_tab;
            items.push(act(
                "Cancel build or transfer",
                Some("stop"),
                None,
                move |hub, _, _| {
                    hub.model.cancel_active_build(tab);
                },
            ));
        } else {
            let slot = self.model.deployment.target_slot();
            let pipeline = self.model.pipeline_blocked().is_none();
            items.push(
                act("Build", Some("build"), None, |hub, _, _| {
                    hub.model.start_build()
                })
                .enabled(self.model.build_blocked().is_none()),
            );
            items.push(
                act(
                    format!("Upload to slot {slot}"),
                    Some("upload"),
                    None,
                    |hub, _, _| hub.model.start_upload(),
                )
                .enabled(pipeline),
            );
            items.push(
                act(
                    format!("Upload and run on Brain slot {slot}"),
                    Some("play"),
                    None,
                    |hub, _, _| hub.model.start_run(),
                )
                .enabled(pipeline),
            );
        }
        items.push(MenuItem::Separator);
        items.push(toggle("Terminal", self.model.terminal.open, |hub, _, _| {
            hub.model.terminal.toggle();
        }));
        items.push(MenuItem::Separator);
        for (label, section) in [
            ("Settings", settings::SettingsSection::General),
            ("Recordings", settings::SettingsSection::Recordings),
            ("Keybindings", settings::SettingsSection::Keybindings),
        ] {
            items.push(act(label, None, None, move |hub, w, cx| {
                hub.open_settings(section, w, cx)
            }));
        }
        items
    }
}
