//! Hub-specific right-click context menu builders backed by [`crate::ui::context_menu`].

use crate::app::keybindings::ShortcutAction;
mod field;
pub(crate) mod hit_test;
mod robot;

use gpui::{
    px, Context, DismissEvent, Div, Focusable as _, Pixels, Point, SharedString, Stateful, Window,
};
use gpui_component::menu::PopupMenu;

use super::{
    commands::{Command, ReplayCommand},
    Hub,
};
use crate::{
    ui::context_menu::{ContextMenu, MenuItem as UiMenuItem},
    workspaces::{
        field::{
            brain_overlay::{BrainCorner, BrainDock},
            Source, SplitMode, Tab,
        },
        settings::SettingsSection,
    },
};

pub(crate) type MenuItem = UiMenuItem;

pub(crate) fn header(title: impl Into<SharedString>) -> MenuItem {
    UiMenuItem::header(title)
}

pub(crate) fn command(
    label: impl Into<String>,
    glyph: Option<&'static str>,
    shortcut: Option<ShortcutAction>,
    value: Command,
) -> MenuItem {
    UiMenuItem::action(label, glyph, shortcut, value)
}

pub(crate) fn toggle_command(label: impl Into<String>, selected: bool, value: Command) -> MenuItem {
    UiMenuItem::toggle(label, selected, value)
}

pub(crate) fn danger(
    label: impl Into<String>,
    glyph: Option<&'static str>,
    value: Command,
) -> MenuItem {
    UiMenuItem::danger(label, glyph, value)
}

pub(super) fn build_tab_menu(id: u64, can_dup: bool, has_route_history: bool) -> Vec<MenuItem> {
    let mut items = vec![
        command("Focus Tab", Some("eye"), None, Command::FocusTab(id)),
        command(
            "Inspect Robot…",
            Some("info"),
            Some(ShortcutAction::InspectRobot),
            Command::InspectRobot(Some(id)),
        ),
    ];
    if has_route_history {
        items.push(command(
            "Export to Blender…",
            Some("export"),
            None,
            Command::ExportBlender(Some(id)),
        ));
    }
    if can_dup {
        items.push(command(
            "Open Second View",
            Some("split"),
            None,
            Command::DuplicateTab(id),
        ));
    }
    items.extend([
        UiMenuItem::Separator,
        command(
            "Split Right",
            Some("split"),
            None,
            Command::SplitField(Some(id), SplitMode::SplitRight),
        ),
        command(
            "Split Below",
            Some("split"),
            None,
            Command::SplitField(Some(id), SplitMode::SplitBelow),
        ),
        command(
            "Detach Window",
            Some("popout"),
            None,
            Command::DetachFieldTab(id, true),
        ),
        UiMenuItem::Separator,
        danger("Close Tab", Some("close"), Command::CloseTab(id))
            .with_shortcut(ShortcutAction::CloseTabOrProject),
    ]);
    items
}

pub(super) fn build_transport_menu(
    id: u64,
    _duration: f64,
    is_replay: bool,
    playing: bool,
    speed: f64,
    has_route_history: bool,
) -> Vec<MenuItem> {
    let mut items = Vec::new();
    if is_replay {
        items.extend([
            header("PLAYBACK"),
            command(
                "Play / Pause",
                Some(if playing { "pause" } else { "play" }),
                Some(ShortcutAction::PlayPause),
                Command::Replay(id, ReplayCommand::TogglePlay),
            ),
            command(
                "Seek Back 5s",
                Some("back"),
                Some(ShortcutAction::SeekBack),
                Command::Replay(id, ReplayCommand::SeekBy(-5.0)),
            ),
            command(
                "Seek Forward 5s",
                Some("arrow_right"),
                Some(ShortcutAction::SeekForward),
                Command::Replay(id, ReplayCommand::SeekBy(5.0)),
            ),
            command(
                "Previous Sample",
                Some("rewind"),
                Some(ShortcutAction::StepPrev),
                Command::Replay(id, ReplayCommand::StepSample { forward: false }),
            ),
            command(
                "Next Sample",
                Some("right"),
                Some(ShortcutAction::StepNext),
                Command::Replay(id, ReplayCommand::StepSample { forward: true }),
            ),
            command(
                "Slower",
                Some("minus"),
                Some(ShortcutAction::SpeedSlower),
                Command::Replay(id, ReplayCommand::StepSpeed { faster: false }),
            ),
            command(
                "Faster",
                Some("plus"),
                Some(ShortcutAction::SpeedFaster),
                Command::Replay(id, ReplayCommand::StepSpeed { faster: true }),
            ),
            command(
                "Jump to Start",
                Some("rewind"),
                Some(ShortcutAction::JumpStart),
                Command::Replay(id, ReplayCommand::JumpStart),
            ),
            command(
                "Jump to End",
                Some("arrow_right"),
                Some(ShortcutAction::JumpEnd),
                Command::Replay(id, ReplayCommand::JumpEnd),
            ),
            UiMenuItem::Separator,
            header("SPEED"),
        ]);
        for rate in crate::replay::PLAYBACK_SPEEDS {
            items.push(toggle_command(
                format!("{rate}×"),
                (speed - rate).abs() < 0.01,
                Command::Replay(id, ReplayCommand::SetSpeed(rate)),
            ));
        }
        items.push(UiMenuItem::Separator);
    } else {
        items.push(header("TRANSPORT"));
    }

    if has_route_history {
        items.push(command(
            "Export to Blender…",
            Some("export"),
            None,
            Command::ExportBlender(Some(id)),
        ));
    }
    items.push(command(
        "Inspect Robot…",
        Some("info"),
        Some(ShortcutAction::InspectRobot),
        Command::InspectRobot(None),
    ));
    items
}

pub(super) fn build_terminal_menu() -> Vec<MenuItem> {
    vec![
        header("TERMINAL"),
        command("Copy Output", Some("copy"), None, Command::CopyTerminal),
        command("Clear Output", Some("trash"), None, Command::ClearTerminal),
        UiMenuItem::Separator,
        command(
            "Toggle Terminal",
            Some("terminal"),
            Some(ShortcutAction::ToggleTerminal),
            Command::ToggleTerminal,
        ),
    ]
}

pub(super) fn build_global_menu(inspector_visible: bool, terminal_open: bool) -> Vec<MenuItem> {
    vec![
        command(
            "Quick Actions…",
            Some("search"),
            Some(ShortcutAction::QuickActions),
            Command::QuickActions,
        ),
        toggle_command(
            "Toggle Inspector",
            inspector_visible,
            Command::ToggleInspector,
        )
        .with_shortcut(ShortcutAction::ToggleInspector),
        toggle_command("Toggle Terminal", terminal_open, Command::ToggleTerminal)
            .with_shortcut(ShortcutAction::ToggleTerminal),
        UiMenuItem::Separator,
        command(
            "Settings",
            Some("gear"),
            Some(ShortcutAction::OpenSettings),
            Command::OpenSettings(SettingsSection::General),
        ),
    ]
}

impl Hub {
    pub(crate) fn open_context_menu(
        &mut self,
        position: Point<Pixels>,
        items: Vec<MenuItem>,
        window: &mut Window,
        cx: &mut Context<Self>,
    ) {
        let p = self.last_palette.unwrap_or_else(|| {
            self.model
                .prefs
                .resolve_palette(&mut self.model.themes, self.system_light)
        });
        let owner = cx.weak_entity();
        let items = items
            .into_iter()
            .map(|item| {
                item.into_popup(
                    p,
                    &|shortcut| self.model.prefs.keybindings.display_for(shortcut),
                    owner.clone(),
                    window,
                    cx,
                )
            })
            .collect::<Vec<_>>();
        let viewport = window.viewport_size();
        let focus = self.focus.clone();
        let popup = PopupMenu::build(window, cx, |menu, _, _| {
            let menu = menu
                .action_context(focus)
                .scrollable(true)
                .max_w((viewport.width - px(16.)).max(px(0.)).min(px(420.)))
                .max_h((viewport.height - px(18.)).max(px(0.)));
            items.into_iter().fold(menu, PopupMenu::item)
        });
        if popup.read(cx).is_empty() {
            return;
        }
        let dismiss = cx.subscribe_in(&popup, window, |hub, popup, _: &DismissEvent, _, cx| {
            if hub
                .context_menu
                .as_ref()
                .is_some_and(|menu| &menu.popup == popup)
            {
                hub.context_menu = None;
                hub.model.behaviors.view.cancel();
                cx.notify();
            }
        });
        popup.focus_handle(cx).focus(window, cx);
        self.context_menu = Some(ContextMenu {
            position,
            popup,
            _dismiss: dismiss,
        });
        cx.notify();
    }

    pub(crate) fn render_context_menu(&self, cx: &Context<Self>) -> Option<Stateful<Div>> {
        Some(self.context_menu.as_ref()?.render(cx, |hub, window, cx| {
            hub.context_menu = None;
            hub.model.behaviors.view.cancel();
            hub.focus.focus(window, cx);
            cx.stop_propagation();
            cx.notify();
        }))
    }

    pub(crate) fn brain_menu_items(&self, id: u64) -> Vec<MenuItem> {
        let mut items = vec![
            header("V5 BRAIN"),
            command("Pop Out Window", Some("popout"), None, Command::PopOutBrain),
            command(
                "Reset Position",
                Some("refresh"),
                None,
                Command::DockBrain(BrainCorner::BottomLeft),
            ),
        ];
        items.push(UiMenuItem::Separator);
        items.push(header("SNAP TO CORNER"));
        for corner in BrainCorner::ALL {
            items.push(toggle_command(
                corner.label(),
                self.brain.dock == BrainDock::Corner
                    && self.brain.position.is_none()
                    && self.brain.corner == corner,
                Command::DockBrain(corner),
            ));
        }
        items.push(UiMenuItem::Separator);
        items.push(header("PIXEL SCALE"));
        let active_scale = self.brain.effective_scale(self.brain.last_display_scale);
        for k in 1..=4u32 {
            items.push(toggle_command(
                format!("{k}× ({}×{})", 480 * k, 272 * k),
                active_scale == k,
                Command::SetBrainScale(k),
            ));
        }
        items.push(UiMenuItem::Separator);
        items.push(command(
            "Hide V5 Brain",
            Some("close"),
            None,
            Command::HideBrain(id),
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
