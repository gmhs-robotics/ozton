//! Contextual right-click menu builders for the Behaviors workspace.

use super::*;
use crate::{
    app::keybindings::ShortcutAction,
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

    pub(crate) fn open_behavior_menu(&mut self, window: &mut Window, cx: &mut Context<Self>) {
        let editor = &self.model.behaviors;
        let Some(menu) = editor.view.menu else {
            self.context_menu = None;
            return;
        };
        let position = editor.view.bounds.origin + point(px(menu.at.x), px(menu.at.y));
        self.open_context_menu(position, canvas_items(editor, menu), window, cx);
    }
}

fn behavior_action(
    label: &str,
    glyph: &'static str,
    shortcut: Option<ShortcutAction>,
    action: BehaviorCommand,
) -> HubMenuItem {
    command(label, Some(glyph), shortcut, Command::Behavior(action))
}

fn node_categories(editor: &behaviors::Editor) -> Vec<HubMenuItem> {
    let nodes = behaviors::palette(editor.game, editor.preview.west);
    CATEGORIES
        .into_iter()
        .map(|group| {
            let items = nodes
                .iter()
                .filter(|(_, op)| category(op) == group)
                .map(|(title, op)| {
                    behavior_action(
                        title,
                        "nodes",
                        None,
                        BehaviorCommand::InsertNode(title, op.clone()),
                    )
                })
                .collect();
            UiMenuItem::Submenu(group, items)
        })
        .collect()
}

fn canvas_items(editor: &behaviors::Editor, menu: graph::Menu) -> Vec<HubMenuItem> {
    use BehaviorCommand as Action;
    if menu.context && !editor.selected.is_empty() {
        if let Some(socket) = menu.socket {
            let title = editor
                .nodes()
                .iter()
                .find(|node| node.id == editor.selected)
                .map(|node| socket_title(node, socket))
                .unwrap_or_else(|| "Socket".into());
            return vec![
                UiMenuItem::header(title),
                behavior_action("Disconnect socket", "link", None, Action::Disconnect),
                UiMenuItem::Submenu("Add node", node_categories(editor)),
            ];
        }
        return vec![
            UiMenuItem::header(editor.selected.clone()),
            behavior_action(
                "Duplicate",
                "copy",
                Some(ShortcutAction::DuplicateNode),
                Action::Duplicate,
            ),
            behavior_action("Disconnect all", "link", None, Action::Disconnect),
            UiMenuItem::separator(),
            danger(
                "Delete node",
                Some("trash"),
                Command::Behavior(Action::Delete),
            )
            .with_shortcut(ShortcutAction::DeleteNode),
        ];
    }
    let mut items = vec![UiMenuItem::header("ADD NODE")];
    items.extend(node_categories(editor));
    if menu.context {
        items.extend([
            UiMenuItem::separator(),
            behavior_action(
                "Undo",
                "rotate_ccw",
                Some(ShortcutAction::Undo),
                Action::Undo,
            ),
            behavior_action(
                "Redo",
                "rotate_cw",
                Some(ShortcutAction::Redo),
                Action::Redo,
            ),
            behavior_action(
                "Fit all",
                "corner",
                Some(ShortcutAction::FitView),
                Action::Fit,
            ),
            behavior_action("Arrange nodes", "nodes", None, Action::Arrange),
        ]);
    }
    items
}
