//! Hub-specific right-click context menu builders backed by [`crate::ui::context_menu`].

use crate::app::keybindings::ShortcutAction;
mod field;
pub(crate) mod hit_test;
mod robot;
#[cfg(test)]
mod tests;

use gpui::{Context, Div, Pixels, Point, SharedString, Stateful, Window};

use super::{Hub, Page};
use crate::{
    clipboard,
    theme::Palette,
    ui::context_menu::{ContextMenu, MenuItem as UiMenuItem},
    workspaces::{
        field::{
            brain_overlay::{BrainCorner, BrainDock},
            Data, Source, SplitMode, Tab,
        },
        settings::SettingsSection,
    },
};

pub(crate) type MenuItem = UiMenuItem<Hub, ShortcutAction>;

pub(crate) fn header(title: impl Into<SharedString>) -> MenuItem {
    UiMenuItem::header(title)
}

pub(crate) fn act(
    label: impl Into<String>,
    glyph: Option<&'static str>,
    shortcut: Option<ShortcutAction>,
    f: impl Fn(&mut Hub, &mut Window, &mut Context<Hub>) + 'static,
) -> MenuItem {
    UiMenuItem::action(label, glyph, shortcut, f)
}

pub(crate) fn toggle(
    label: impl Into<String>,
    active: bool,
    f: impl Fn(&mut Hub, &mut Window, &mut Context<Hub>) + 'static,
) -> MenuItem {
    UiMenuItem::toggle(label, active, f)
}

fn danger(
    label: impl Into<String>,
    glyph: Option<&'static str>,
    f: impl Fn(&mut Hub, &mut Window, &mut Context<Hub>) + 'static,
) -> MenuItem {
    UiMenuItem::danger(label, glyph, f)
}

pub(super) fn build_tab_menu(id: u64, can_dup: bool, has_route_history: bool) -> Vec<MenuItem> {
    let mut items = vec![
        act("Focus Tab", Some("eye"), None, move |hub, _, _| {
            hub.model.page = Page::Field;
            hub.model.field.focus(id);
        }),
        act(
            "Inspect Robot…",
            Some("info"),
            Some(ShortcutAction::InspectRobot),
            move |hub, _, cx| {
                hub.model.field.focus(id);
                hub.open_tech_inspector(cx);
            },
        ),
    ];
    if has_route_history {
        items.push(act(
            "Export to Blender…",
            Some("export"),
            None,
            move |hub, _, _| {
                hub.model.open_export(id);
            },
        ));
    }
    if can_dup {
        items.push(act(
            "Open Second View",
            Some("split"),
            None,
            move |hub, _, _| {
                hub.model.field.new_view_of(id);
            },
        ));
    }
    items.extend([
        UiMenuItem::Separator,
        act("Split Right", Some("split"), None, move |hub, _, _| {
            hub.model.field.focus(id);
            hub.model.field.set_split(SplitMode::SplitRight);
        }),
        act("Split Below", Some("split"), None, move |hub, _, _| {
            hub.model.field.focus(id);
            hub.model.field.set_split(SplitMode::SplitBelow);
        }),
        act("Detach Window", Some("popout"), None, move |hub, _, _| {
            if let Some(tab) = hub.model.field.tab_mut(id) {
                tab.detached = true;
            }
        }),
        UiMenuItem::Separator,
        danger("Close Tab", Some("close"), move |hub, _, _| {
            hub.model.field.close(id);
        })
        .with_shortcut(ShortcutAction::CloseTabOrProject),
    ]);
    items
}

pub(super) fn build_transport_menu(
    id: u64,
    duration: f64,
    is_replay: bool,
    playing: bool,
    speed: f64,
    has_route_history: bool,
) -> Vec<MenuItem> {
    let mut items = Vec::new();
    if is_replay {
        items.extend([
            header("PLAYBACK"),
            act(
                "Play / Pause",
                Some(if playing { "pause" } else { "play" }),
                Some(ShortcutAction::PlayPause),
                move |hub, _, _| {
                    if let Some(r) = hub.model.replay(id) {
                        r.transport(duration);
                    }
                },
            ),
            act(
                "Seek Back 5s",
                Some("back"),
                Some(ShortcutAction::SeekBack),
                move |hub, _, _| {
                    if let Some(r) = hub.model.replay(id) {
                        r.seek_by(-5.0, duration);
                    }
                    if let Some(view) = hub.views.get_mut(&id) {
                        view.dirty = true;
                    }
                },
            ),
            act(
                "Seek Forward 5s",
                Some("arrow_right"),
                Some(ShortcutAction::SeekForward),
                move |hub, _, _| {
                    if let Some(r) = hub.model.replay(id) {
                        r.seek_by(5.0, duration);
                    }
                    if let Some(view) = hub.views.get_mut(&id) {
                        view.dirty = true;
                    }
                },
            ),
            act(
                "Previous Sample",
                Some("rewind"),
                Some(ShortcutAction::StepPrev),
                move |hub, _, _| {
                    if let Some(tab) = hub.model.field.tab_mut(id) {
                        if let Some(Data::Telemetry(data)) = &tab.data {
                            if let Some(session) = data.session.as_deref() {
                                tab.replay.step_sample(false, session);
                            }
                        }
                    }
                    if let Some(view) = hub.views.get_mut(&id) {
                        view.dirty = true;
                    }
                },
            ),
            act(
                "Next Sample",
                Some("right"),
                Some(ShortcutAction::StepNext),
                move |hub, _, _| {
                    if let Some(tab) = hub.model.field.tab_mut(id) {
                        if let Some(Data::Telemetry(data)) = &tab.data {
                            if let Some(session) = data.session.as_deref() {
                                tab.replay.step_sample(true, session);
                            }
                        }
                    }
                    if let Some(view) = hub.views.get_mut(&id) {
                        view.dirty = true;
                    }
                },
            ),
            act(
                "Slower",
                Some("minus"),
                Some(ShortcutAction::SpeedSlower),
                move |hub, _, _| {
                    if let Some(r) = hub.model.replay(id) {
                        r.step_speed(false);
                    }
                },
            ),
            act(
                "Faster",
                Some("plus"),
                Some(ShortcutAction::SpeedFaster),
                move |hub, _, _| {
                    if let Some(r) = hub.model.replay(id) {
                        r.step_speed(true);
                    }
                },
            ),
            act(
                "Jump to Start",
                Some("rewind"),
                Some(ShortcutAction::JumpStart),
                move |hub, _, _| {
                    if let Some(r) = hub.model.replay(id) {
                        r.jump_to(0.0, duration);
                    }
                    if let Some(view) = hub.views.get_mut(&id) {
                        view.dirty = true;
                    }
                },
            ),
            act(
                "Jump to End",
                Some("arrow_right"),
                Some(ShortcutAction::JumpEnd),
                move |hub, _, _| {
                    if let Some(r) = hub.model.replay(id) {
                        r.jump_to(duration, duration);
                    }
                    if let Some(view) = hub.views.get_mut(&id) {
                        view.dirty = true;
                    }
                },
            ),
            UiMenuItem::Separator,
            header("SPEED"),
        ]);
        for rate in crate::replay::PLAYBACK_SPEEDS {
            items.push(toggle(
                format!("{rate}×"),
                (speed - rate).abs() < 0.01,
                move |hub, _, _| {
                    if let Some(r) = hub.model.replay(id) {
                        *r.rate() = rate;
                    }
                },
            ));
        }
        items.push(UiMenuItem::Separator);
    } else {
        items.push(header("TRANSPORT"));
    }

    if has_route_history {
        items.push(act(
            "Export to Blender…",
            Some("export"),
            None,
            move |hub, _, _| {
                hub.model.open_export(id);
            },
        ));
    }
    items.push(act(
        "Inspect Robot…",
        Some("info"),
        Some(ShortcutAction::InspectRobot),
        |hub, _, cx| {
            hub.open_tech_inspector(cx);
        },
    ));
    items
}

pub(super) fn build_terminal_menu() -> Vec<MenuItem> {
    vec![
        header("TERMINAL"),
        act("Copy Output", Some("copy"), None, |hub, _, _| {
            let text = hub.model.terminal.snapshot().text();
            if clipboard::set_text(&text) {
                hub.model.succeed("Terminal output copied");
            } else {
                hub.model.fail("Clipboard unavailable");
            }
        }),
        act("Clear Output", Some("trash"), None, |hub, _, _| {
            hub.model.terminal.clear();
        }),
        UiMenuItem::Separator,
        act(
            "Toggle Terminal",
            Some("terminal"),
            Some(ShortcutAction::ToggleTerminal),
            |hub, _, _| {
                hub.model.terminal.toggle();
            },
        ),
    ]
}

pub(super) fn build_global_menu(inspector_visible: bool, terminal_open: bool) -> Vec<MenuItem> {
    vec![
        act(
            "Quick Actions…",
            Some("search"),
            Some(ShortcutAction::QuickActions),
            |hub, _, _| {
                hub.model.open_quick_actions();
            },
        ),
        toggle("Toggle Inspector", inspector_visible, |hub, _, _| {
            hub.toggle_inspector();
        })
        .with_shortcut(ShortcutAction::ToggleInspector),
        toggle("Toggle Terminal", terminal_open, |hub, _, _| {
            hub.model.terminal.toggle();
        })
        .with_shortcut(ShortcutAction::ToggleTerminal),
        UiMenuItem::Separator,
        act(
            "Settings",
            Some("gear"),
            Some(ShortcutAction::OpenSettings),
            |hub, w, cx| {
                hub.open_settings(SettingsSection::General, w, cx);
            },
        ),
    ]
}

impl Hub {
    pub(crate) fn open_context_menu(
        &mut self,
        position: Point<Pixels>,
        items: Vec<MenuItem>,
        _w: &mut Window,
        cx: &mut Context<Self>,
    ) {
        self.context_menu = Some(ContextMenu::new(position, items));
        cx.notify();
    }

    pub(crate) fn render_context_menu(
        &self,
        p: Palette,
        w: &Window,
        cx: &Context<Self>,
    ) -> Option<Stateful<Div>> {
        let menu = self.context_menu.as_ref()?;
        Some(menu.render(
            p,
            w,
            cx,
            |hub| hub.context_menu = None,
            |action| self.model.prefs.keybindings.display_for(*action),
        ))
    }

    pub(crate) fn brain_menu_items(&self, id: u64) -> Vec<MenuItem> {
        let mut items = vec![
            header("V5 BRAIN"),
            act("Pop Out Window", Some("popout"), None, |hub, _, _| {
                hub.brain.dock = BrainDock::PopOut;
            }),
            act("Reset Position", Some("refresh"), None, |hub, _, _| {
                hub.brain.dock_corner(BrainCorner::BottomLeft);
            }),
        ];
        items.push(UiMenuItem::Separator);
        items.push(header("SNAP TO CORNER"));
        for corner in BrainCorner::ALL {
            items.push(toggle(
                corner.label(),
                self.brain.dock == BrainDock::Corner
                    && self.brain.position.is_none()
                    && self.brain.corner == corner,
                move |hub, _, _| {
                    hub.brain.dock_corner(corner);
                },
            ));
        }
        items.push(UiMenuItem::Separator);
        items.push(header("PIXEL SCALE"));
        let active_scale = self.brain.effective_scale(self.brain.last_display_scale);
        for k in 1..=4u32 {
            items.push(toggle(
                format!("{k}× ({}×{})", 480 * k, 272 * k),
                active_scale == k,
                move |hub, _, _| {
                    hub.brain.set_scale(k);
                },
            ));
        }
        items.push(UiMenuItem::Separator);
        items.push(act(
            "Hide V5 Brain",
            Some("close"),
            None,
            move |hub, _, _| {
                hub.brain.set_hidden(id, true);
            },
        ));
        items
    }

    pub(crate) fn tab_menu_items(&self, id: u64) -> Vec<MenuItem> {
        let tab = self.model.field.tabs.iter().find(|t| t.id == id);
        let can_dup = tab.is_some_and(|t| matches!(t.source, Source::Replay { .. }));
        let has_route_history = tab.is_some_and(Tab::has_route_history);
        build_tab_menu(id, can_dup, has_route_history)
    }

    pub(crate) fn transport_menu_items(&self, id: u64, duration: f64) -> Vec<MenuItem> {
        let tab = self.model.field.tabs.iter().find(|t| t.id == id);
        let is_replay = tab.is_some_and(|t| matches!(t.source, Source::Replay { .. }));
        let playing = tab.is_some_and(|t| t.replay.is_playing());
        let speed = tab.map_or(1.0, |t| t.replay.speed);
        let has_route_history = tab.is_some_and(Tab::has_route_history);
        build_transport_menu(id, duration, is_replay, playing, speed, has_route_history)
    }

    pub(crate) fn terminal_menu_items(&self) -> Vec<MenuItem> {
        build_terminal_menu()
    }

    pub(crate) fn global_menu_items(&self) -> Vec<MenuItem> {
        build_global_menu(self.panels.inspector_visible, self.model.terminal.open)
    }
}
