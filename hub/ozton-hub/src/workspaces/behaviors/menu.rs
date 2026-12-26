//! Contextual right-click menu builders for the Behaviors workspace.

use crate::app::keybindings::ShortcutAction;
mod render;

use super::*;
use crate::{
    shell::{
        commands::Command,
        context_menus::{command, danger, MenuItem as HubMenuItem},
    },
    ui::context_menu::MenuItem as UiMenuItem,
};

const CATEGORIES: [&str; 5] = [
    "Conditions",
    "Game actions",
    "Logic",
    "Time & counters",
    "Controller & checks",
];

fn category(op: &Op) -> &'static str {
    use Op::*;
    match op {
        GameItem { .. } | Sequence { .. } | Curve { .. } | Op::Action { .. } => "Game actions",
        Group { .. } | All | Any | Not | Branch | Edge => "Logic",
        Stable { .. } | Count { .. } | Cooldown { .. } | Elapsed { .. } => "Time & counters",
        Partner { .. } | Assert { .. } | Fail { .. } => "Controller & checks",
        _ => "Conditions",
    }
}

fn socket_title(node: &Node, socket: Socket) -> String {
    match socket {
        Socket::Out => ports::output(node)
            .map(|(_, label)| label.to_owned())
            .unwrap_or_else(|| "Output".into()),
        Socket::In(i) => ports::inputs(node)
            .get(i)
            .map(|(_, label)| (*label).to_owned())
            .unwrap_or_else(|| "Input".into()),
    }
}

pub(super) enum CanvasEntry {
    Header {
        title: String,
        shortcut: Option<ShortcutAction>,
    },
    Separator,
    Action {
        label: String,
        glyph: Option<&'static str>,
        shortcut: Option<ShortcutAction>,
        danger: bool,
        enabled: bool,
        command: BehaviorCommand,
    },
    Submenu(&'static str),
    Back(&'static str),
    AddNode {
        title: &'static str,
        op: Op,
    },
}

impl CanvasEntry {
    fn action(
        label: impl Into<String>,
        glyph: Option<&'static str>,
        shortcut: Option<ShortcutAction>,
        command: BehaviorCommand,
    ) -> Self {
        Self::Action {
            label: label.into(),
            glyph,
            shortcut,
            danger: false,
            enabled: true,
            command,
        }
    }

    fn danger(
        label: impl Into<String>,
        glyph: Option<&'static str>,
        shortcut: Option<ShortcutAction>,
        command: BehaviorCommand,
    ) -> Self {
        Self::Action {
            label: label.into(),
            glyph,
            shortcut,
            danger: true,
            enabled: true,
            command,
        }
    }

    fn enabled(mut self, value: bool) -> Self {
        if let Self::Action { enabled, .. } = &mut self {
            *enabled = value;
        }
        self
    }

    pub(super) fn estimated_height(&self) -> f32 {
        match self {
            Self::Separator => 9.,
            Self::Header { .. } => 24.,
            _ => 28.,
        }
    }
}

impl Hub {
    /// Context menu items for right-clicking a Behavior profile tab.
    pub(super) fn behavior_tab_menu_items(&self, profile: String) -> Vec<HubMenuItem> {
        vec![
            command(
                "Rename",
                Some("edit"),
                None,
                Command::Behavior(BehaviorCommand::RenameProfile(Some(profile.clone()))),
            ),
            command(
                "Duplicate profile",
                Some("copy"),
                None,
                Command::Behavior(BehaviorCommand::DuplicateProfile(Some(profile.clone()))),
            ),
            command(
                "Reload profiles",
                Some("refresh"),
                None,
                Command::Behavior(BehaviorCommand::ReloadProfiles),
            ),
            UiMenuItem::separator(),
            danger(
                "Delete profile",
                Some("trash"),
                Command::Behavior(BehaviorCommand::DeleteProfile(profile)),
            ),
        ]
    }

    pub(super) fn add_menu(
        &self,
        menu: graph::Menu,
        p: Palette,
        cx: &Context<Self>,
    ) -> impl IntoElement {
        let e = &self.model.behaviors;
        let can_save = e.dirty() && !self.model.busy();
        let entries = build_canvas_entries(e, menu, can_save);
        render::render_menu(
            entries,
            menu.at,
            e.view.size(),
            p,
            &self.model.prefs.keybindings,
            cx,
        )
    }
}

fn build_canvas_entries(
    e: &behaviors::Editor,
    menu: graph::Menu,
    can_save: bool,
) -> Vec<CanvasEntry> {
    let mut entries = Vec::new();
    if menu.tab {
        let profile = e.name.clone();
        entries.extend([
            CanvasEntry::action(
                "Rename",
                Some("edit"),
                None,
                BehaviorCommand::RenameProfile(None),
            ),
            CanvasEntry::action(
                "Duplicate profile",
                Some("copy"),
                None,
                BehaviorCommand::DuplicateProfile(None),
            ),
            CanvasEntry::action(
                "Reload profiles",
                Some("refresh"),
                None,
                BehaviorCommand::ReloadProfiles,
            ),
            CanvasEntry::Separator,
            CanvasEntry::danger(
                "Delete profile",
                Some("trash"),
                None,
                BehaviorCommand::DeleteProfile(profile),
            ),
        ]);
        return entries;
    }

    if menu.context && !e.selected.is_empty() {
        if let Some(socket) = menu.socket {
            let title = e
                .nodes()
                .iter()
                .find(|n| n.id == e.selected)
                .map(|n| socket_title(n, socket))
                .unwrap_or_else(|| "Socket".into());
            entries.extend([
                CanvasEntry::Header {
                    title,
                    shortcut: None,
                },
                CanvasEntry::action(
                    "Disconnect socket",
                    Some("link"),
                    None,
                    BehaviorCommand::Disconnect,
                ),
                CanvasEntry::action(
                    "Add node…",
                    Some("plus"),
                    Some(ShortcutAction::AddNode),
                    BehaviorCommand::AddAtContext,
                ),
            ]);
            return entries;
        }

        entries.extend([
            CanvasEntry::Header {
                title: e.selected.clone(),
                shortcut: None,
            },
            CanvasEntry::action(
                "Edit properties",
                Some("sliders"),
                None,
                BehaviorCommand::ShowProperties,
            ),
            CanvasEntry::action(
                "Duplicate",
                Some("copy"),
                Some(ShortcutAction::DuplicateNode),
                BehaviorCommand::Duplicate,
            ),
            CanvasEntry::action(
                "Disconnect all",
                Some("link"),
                None,
                BehaviorCommand::Disconnect,
            ),
            CanvasEntry::Separator,
            CanvasEntry::danger(
                "Delete node",
                Some("trash"),
                Some(ShortcutAction::DeleteNode),
                BehaviorCommand::Delete,
            ),
        ]);
        return entries;
    }

    if let Some(cat) = menu.category {
        entries.push(CanvasEntry::Back(cat));
        entries.push(CanvasEntry::Separator);
        for (title, op) in behaviors::palette(e.game, e.preview.west)
            .into_iter()
            .filter(|(_, op)| category(op) == cat)
        {
            entries.push(CanvasEntry::AddNode { title, op });
        }
        return entries;
    }

    entries.push(CanvasEntry::Header {
        title: "ADD NODE".into(),
        shortcut: Some(ShortcutAction::AddNode),
    });
    entries.extend(CATEGORIES.into_iter().map(CanvasEntry::Submenu));
    if menu.context {
        entries.extend([
            CanvasEntry::Separator,
            CanvasEntry::action(
                "Undo",
                Some("rotate_ccw"),
                Some(ShortcutAction::Undo),
                BehaviorCommand::Undo,
            ),
            CanvasEntry::action(
                "Redo",
                Some("rotate_cw"),
                Some(ShortcutAction::Redo),
                BehaviorCommand::Redo,
            ),
            CanvasEntry::action(
                "Fit all",
                Some("corner"),
                Some(ShortcutAction::FitView),
                BehaviorCommand::Fit,
            ),
            CanvasEntry::action(
                "Arrange nodes",
                Some("nodes"),
                None,
                BehaviorCommand::Arrange,
            ),
            CanvasEntry::action(
                "Save profiles",
                Some("check"),
                Some(ShortcutAction::SaveChanges),
                BehaviorCommand::Save,
            )
            .enabled(can_save),
        ]);
    }
    entries
}

#[cfg(test)]
mod tests {
    use glam::Vec2;
    use ozton_sim_core::behavior::Op;

    use super::{build_canvas_entries, CanvasEntry, ShortcutAction};
    use crate::sim::behaviors::{
        self,
        graph::{self, Socket},
    };

    fn sample_editor_with_node() -> behaviors::Editor {
        let mut e = behaviors::Editor::default();
        e.new_tab(false);
        e.add(
            "Release",
            Op::Action {
                count: 0,
                interval_s: 1.,
                timeout_s: 2.,
                per_entry: false,
            },
        );
        e
    }

    fn entry_summary(entries: &[CanvasEntry]) -> Vec<(String, Option<ShortcutAction>)> {
        entries
            .iter()
            .map(|entry| match entry {
                CanvasEntry::Header { title, shortcut } => (format!("H:{title}"), *shortcut),
                CanvasEntry::Separator => ("---".into(), None),
                CanvasEntry::Action {
                    label, shortcut, ..
                } => (label.clone(), *shortcut),
                CanvasEntry::Submenu(cat) => (format!("C:{cat}"), None),
                CanvasEntry::Back(cat) => (format!("B:{cat}"), None),
                CanvasEntry::AddNode { title, .. } => (format!("N:{title}"), None),
            })
            .collect()
    }

    #[test]
    fn node_context_menu_shows_only_node_actions_with_shortcuts() {
        let e = sample_editor_with_node();
        let menu = graph::Menu {
            at: Vec2::ZERO,
            context: true,
            tab: false,
            socket: None,
            category: None,
        };
        let summary = entry_summary(&build_canvas_entries(&e, menu, false));
        assert_eq!(
            summary,
            vec![
                (format!("H:{}", e.selected), None),
                ("Edit properties".into(), None),
                ("Duplicate".into(), Some(ShortcutAction::DuplicateNode)),
                ("Disconnect all".into(), None),
                ("---".into(), None),
                ("Delete node".into(), Some(ShortcutAction::DeleteNode)),
            ]
        );
    }

    #[test]
    fn socket_context_menu_shows_socket_header_and_socket_actions() {
        let e = sample_editor_with_node();
        let menu = graph::Menu {
            at: Vec2::ZERO,
            context: true,
            tab: false,
            socket: Some(Socket::In(0)),
            category: None,
        };
        let summary = entry_summary(&build_canvas_entries(&e, menu, false));
        assert_eq!(
            summary,
            vec![
                ("H:When".into(), None),
                ("Disconnect socket".into(), None),
                ("Add node…".into(), Some(ShortcutAction::AddNode)),
            ]
        );
    }

    #[test]
    fn empty_canvas_context_menu_shows_categories_and_canvas_commands() {
        let mut e = sample_editor_with_node();
        e.selected.clear();
        let menu = graph::Menu {
            at: Vec2::ZERO,
            context: true,
            tab: false,
            socket: None,
            category: None,
        };
        let summary = entry_summary(&build_canvas_entries(&e, menu, true));
        assert_eq!(
            summary,
            vec![
                ("H:ADD NODE".into(), Some(ShortcutAction::AddNode)),
                ("C:Conditions".into(), None),
                ("C:Game actions".into(), None),
                ("C:Logic".into(), None),
                ("C:Time & counters".into(), None),
                ("C:Controller & checks".into(), None),
                ("---".into(), None),
                ("Undo".into(), Some(ShortcutAction::Undo)),
                ("Redo".into(), Some(ShortcutAction::Redo)),
                ("Fit all".into(), Some(ShortcutAction::FitView)),
                ("Arrange nodes".into(), None),
                ("Save profiles".into(), Some(ShortcutAction::SaveChanges)),
            ]
        );
    }
}
