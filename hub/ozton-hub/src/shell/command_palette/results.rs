//! Match, rank and render the enabled commands in a palette group.
use super::*;

impl Hub {
    pub(super) fn action_results(
        &self,
        mut palette: KitCommand,
        selected: Option<Group>,
        filter: &str,
        actions_only: bool,
        p: Palette,
    ) -> (KitCommand, Vec<Vec<Command>>) {
        let items = catalog(self);
        let mut commands = Vec::new();
        let mut groups = Group::ALL;
        if !filter.is_empty() {
            groups.sort_by_key(|group| {
                items
                    .iter()
                    .filter(|(item, enabled, _)| {
                        item.group == *group && *enabled && item.command.enabled(self)
                    })
                    .filter_map(|(item, _, _)| {
                        match_rank(filter, &item.title, item.subtitle.as_deref(), group.label())
                    })
                    .min()
                    .unwrap_or(u8::MAX)
            });
        }
        for group in groups {
            if (actions_only && group == Group::Navigate) || selected.is_some_and(|g| g != group) {
                continue;
            }
            let mut kit_group = CommandGroup::new();
            if selected.is_none() {
                kit_group = kit_group.label(group.label());
            }
            let mut group_commands = Vec::new();
            let mut matches: Vec<_> = items
                .iter()
                .filter_map(|(item, menu_enabled, shortcut)| {
                    if item.group != group {
                        return None;
                    }
                    let rank =
                        match_rank(filter, &item.title, item.subtitle.as_deref(), group.label())?;
                    let enabled = *menu_enabled && item.command.enabled(self);
                    (selected.is_none() || enabled).then_some((rank, enabled, item, shortcut))
                })
                .collect();
            // Keep controls for the current session above library and setup actions.
            matches.sort_by_key(|(rank, enabled, item, _)| {
                let session = selected.is_some()
                    && matches!(
                        item.command,
                        Command::Replay(..) | Command::Session(..) | Command::SimField(..)
                    );
                (!enabled, !session, *rank)
            });
            for (_, enabled, item, shortcut) in matches {
                let title = item.title.clone();
                let subtitle = item.subtitle.clone();
                let glyph = item.glyph;
                let shortcut = shortcut
                    .or_else(|| item.command.shortcut(self))
                    .filter(|_| !self.using_gamepad())
                    .map(|action| self.model.prefs.keybindings.display_for(action));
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

        (palette, commands)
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
