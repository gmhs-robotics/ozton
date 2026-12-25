use super::*;
use crate::desktop_field::SplitMode;

impl Hub {
    pub(in crate::desktop_shell) fn layout_menu_items(&self) -> Vec<MenuItem> {
        let field = &self.model.field;
        let multiple = field.tabs.iter().filter(|tab| !tab.detached).count() > 1;
        let mut items = vec![MenuItem::Header("Session layout")];
        for (mode, label) in [
            (SplitMode::Single, "Single view"),
            (SplitMode::SplitRight, "Split right"),
            (SplitMode::SplitBelow, "Split below"),
        ] {
            items.push(
                toggle(
                    label,
                    !field.is_tiled() && field.split_mode == mode,
                    move |hub, _, _| {
                        hub.model.field.set_split(mode);
                    },
                )
                .enabled(multiple || mode == SplitMode::Single),
            );
        }
        items.push(
            toggle("Tile pinned", field.is_tiled(), |hub, _, _| {
                hub.model.field.toggle_tiling()
            })
            .enabled(multiple),
        );
        if let Some(tab) = field
            .active
            .and_then(|id| field.tabs.iter().find(|tab| tab.id == id))
        {
            let id = tab.id;
            items.push(toggle(
                "Pin for tiling",
                field.is_pinned(id),
                move |hub, _, _| hub.model.field.toggle_pin(id),
            ));
            items.push(MenuItem::Separator);
            items.push(act(
                if tab.detached {
                    "Attach to main window"
                } else {
                    "Detach window"
                },
                None,
                None,
                move |hub, _, _| {
                    if let Some(tab) = hub.model.field.tab_mut(id) {
                        tab.detached = !tab.detached;
                    }
                },
            ));
            if matches!(tab.source, Source::Replay { .. }) {
                items.push(act("New view of session", None, None, move |hub, _, _| {
                    hub.model.field.new_view_of(id);
                }));
            }
            items.push(act("Close session", None, None, move |hub, _, _| {
                hub.model.field.close(id)
            }));
        }
        items.push(MenuItem::Separator);
        items.push(toggle("Timeline", !field.hide_timeline, |hub, _, _| {
            hub.model.field.hide_timeline = !hub.model.field.hide_timeline;
        }));
        items.push(act("Compare poses", None, None, |hub, _, _| {
            hub.model.field.open_comparison()
        }));
        items.push(act("Reset layout", None, None, |hub, _, _| {
            hub.model.field.reset_layout()
        }));
        items
    }
}
