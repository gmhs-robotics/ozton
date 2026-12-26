//! GPUI Kit command palette with Ozton command metadata.
use gpui::{prelude::*, *};
use gpui_component::{
    command::{Command as KitCommand, CommandGroup, CommandItem, CommandState},
    Disableable as _,
};

use super::{commands::Command, icons::icon, Hub};
use crate::theme::{ui_px, Palette};

#[derive(Clone, Copy, PartialEq, Eq)]
enum Group {
    Navigate,
    Firmware,
    Project,
    Recordings,
    Appearance,
    Robot,
    Settings,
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
            Self::Robot => "Robot",
            Self::Settings => "Settings",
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

mod catalog;
use catalog::catalog;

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
        let mut groups = [
            Group::Navigate,
            Group::Firmware,
            Group::Project,
            Group::Recordings,
            Group::Appearance,
            Group::Robot,
            Group::Settings,
            Group::Viewport,
            Group::Behaviors,
            Group::Devices,
            Group::Terminal,
        ];
        groups.sort_by_key(|group| {
            items
                .iter()
                .filter(|(item, enabled, _)| {
                    item.group == *group && *enabled && item.command.enabled(self)
                })
                .filter_map(|(item, _, _)| {
                    match_rank(
                        &filter,
                        &item.title,
                        item.subtitle.as_deref(),
                        group.label(),
                    )
                })
                .min()
                .unwrap_or(u8::MAX)
        });
        for group in groups {
            if actions_only && group == Group::Navigate {
                continue;
            }
            let mut kit_group = CommandGroup::new().label(group.label());
            let mut group_commands = Vec::new();
            let mut matches: Vec<_> = items
                .iter()
                .filter_map(|(item, menu_enabled, shortcut)| {
                    if item.group != group {
                        return None;
                    }
                    let rank = match_rank(
                        &filter,
                        &item.title,
                        item.subtitle.as_deref(),
                        group.label(),
                    )?;
                    let enabled = *menu_enabled && item.command.enabled(self);
                    Some((rank, enabled, item, shortcut))
                })
                .collect();
            matches.sort_by_key(|(rank, enabled, _, _)| (!enabled, *rank));
            for (_, enabled, item, shortcut) in matches {
                let title = item.title.clone();
                let subtitle = item.subtitle.clone();
                let glyph = item.glyph;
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
                        if hub.settings.open
                            && !matches!(
                                command,
                                Command::Preference(_)
                                    | Command::OpenSettings(_)
                                    | Command::ToggleSettings
                                    | Command::SetColorScheme(_)
                                    | Command::ZoomIn
                                    | Command::ZoomOut
                                    | Command::ResetScale
                            )
                        {
                            hub.close_settings(window, cx);
                        }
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

fn match_rank(query: &str, title: &str, subtitle: Option<&str>, group: &str) -> Option<u8> {
    let title = title.to_lowercase();
    if title.starts_with(query) {
        return Some(0);
    }
    if title.contains(query) {
        return Some(1);
    }
    let subtitle = subtitle.unwrap_or_default().to_lowercase();
    let group = group.to_lowercase();
    query
        .split_whitespace()
        .all(|word| title.contains(word) || subtitle.contains(word) || group.contains(word))
        .then_some(2)
}

#[cfg(test)]
mod tests {
    use super::match_rank;

    #[test]
    fn ranks_command_phrases_before_split_matches() {
        assert_eq!(
            match_rank("inspect robot", "Inspect Robot…", None, "Viewport"),
            Some(0)
        );
        assert_eq!(
            match_rank("inspect robot", "Open Robot Inspection", None, "Robot"),
            Some(2)
        );
        assert_eq!(
            match_rank("robot cad", "Reload CAD model", None, "Robot"),
            Some(2)
        );
        assert_eq!(
            match_rank("robot logging", "Reload CAD model", None, "Robot"),
            None
        );
    }
}
