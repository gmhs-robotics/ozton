use super::*;
use crate::workspaces::field::SplitMode;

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
