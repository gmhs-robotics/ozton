//! Choose a physical button for a Hub action without dropping the old binding.
use super::*;
use crate::app::controller::PadButton::{self, *};

impl Hub {
    pub(super) fn binding_editor(&self, prompts: Prompts, cx: &Context<Self>) -> Div {
        let p = prompts.p;
        let prefs = self.model.prefs.controller;
        let mut rows = Vec::new();
        for (action, title, detail) in [
            (
                South,
                "Select",
                "Activate the focused control, or click and drag with the pointer.",
            ),
            (East, "Back", "Dismiss a menu, dialog or keyboard."),
            (
                West,
                "Keyboard",
                "Open or close text entry for a focused field.",
            ),
            (
                North,
                "Quick actions",
                "Search Hub commands. Toggles Shift while typing.",
            ),
            (
                LeftBumper,
                "Previous tab",
                "Move back one tab or settings section. Delete while typing.",
            ),
            (
                RightBumper,
                "Next tab",
                "Move forward one tab or settings section. Insert a space while typing.",
            ),
            (LeftTrigger, "Previous control", "Move focus backward."),
            (RightTrigger, "Next control", "Move focus forward."),
        ] {
            let editing = self.settings.editing_button == Some(action);
            let button = prefs.bindings.button(action);
            let edit = Button::Secondary
                .component(("pad-edit", action as usize), true, p)
                .accessibility_label(format!(
                    "Change {title}, currently {}",
                    prompts.label(button)
                ))
                .child(prompts.glyph(action))
                .child(if editing { "Cancel" } else { "Change" })
                .on_click(cx.listener(move |hub, _, _, cx| {
                    hub.settings.editing_button = (!editing).then_some(action);
                    cx.notify();
                }));
            let mut row = div()
                .flex()
                .flex_col()
                .child(setting_row(title, detail, editing, edit, p));
            if editing {
                row = row.child(div().px_4().pb_3().flex().gap_2().flex_wrap().children(
                    PadButton::ALL.map(|next| {
                        Button::Quiet
                            .component(("pad-option", next as usize), button != next, p)
                            .accessibility_label(prompts.label(next))
                            .child(prompts.physical(next))
                            .on_click(cx.listener(move |hub, _, _, cx| {
                                hub.model.prefs.controller.bindings.swap(action, next);
                                hub.settings.editing_button = None;
                                hub.model.persist_preferences();
                                cx.notify();
                            }))
                    }),
                ));
            }
            rows.push(row.into_any_element());
        }
        rows.push(
            setting_row(
                "Default buttons",
                "Restore the original Hub button assignments.",
                false,
                Button::Quiet
                    .component("pad-reset", prefs.bindings != Default::default(), p)
                    .child("Reset buttons")
                    .on_click(cx.listener(|hub, _, _, cx| {
                        hub.model.prefs.controller.bindings = Default::default();
                        hub.settings.editing_button = None;
                        hub.model.persist_preferences();
                        cx.notify();
                    })),
                p,
            )
            .into_any_element(),
        );
        section_block(
            "Navigation",
            Some("Choose Change, then select a button to swap the two assignments."),
            rows,
            p,
        )
    }
}
