//! Interactive editable Keybindings section in Settings.

use gpui::{prelude::*, *};

use super::primitives::{outline_btn, section_block, setting_row};
use crate::{
    app::keybindings::{KeyCombo, ShortcutAction, ShortcutGroup},
    shell::Hub,
    theme::{ui_px, Palette},
    ui::{self as controls, icons::icon_sized, tooltip, Button, KbdGroup},
};

#[derive(Clone, Debug)]
pub(crate) struct KeybindingConflict {
    pub(crate) action: ShortcutAction,
    pub(crate) combo: KeyCombo,
    pub(crate) conflicts: Vec<ShortcutAction>,
}

impl Hub {
    pub(super) fn render_keybindings_settings(&self, p: Palette, cx: &Context<Self>) -> Div {
        let hi = self.settings.highlighted_id == Some("keybindings-list");
        let kb = &self.model.prefs.keybindings;
        let customized = kb.customized_count();
        let capturing = self.settings.capturing_shortcut;
        let conflict = self.settings.shortcut_conflict.as_ref();

        let summary_desc = if customized == 0 {
            "Click any shortcut to record a new key combination. Press Esc to cancel.".to_owned()
        } else {
            format!("Click any shortcut to record a new key combination · {customized} customized.")
        };

        let header_section = section_block(
            "Keyboard shortcuts",
            None,
            vec![setting_row(
                "Custom keybindings",
                summary_desc,
                hi,
                outline_btn(
                    "kb-reset-all",
                    Some("rotate_ccw"),
                    "Reset all keybindings",
                    customized > 0,
                    p,
                    cx,
                    |hub, _, _| {
                        hub.settings.capturing_shortcut = None;
                        hub.settings.shortcut_conflict = None;
                        hub.model.prefs.keybindings.reset_all();
                        hub.model.persist_preferences();
                        hub.model.succeed("All keybindings reset to defaults");
                    },
                ),
                p,
            )
            .into_any_element()],
            p,
        );

        let mut container = div()
            .flex()
            .flex_col()
            .w_full()
            .gap_7()
            .child(header_section);

        for group in ShortcutGroup::iter() {
            let mut rows: Vec<AnyElement> = ShortcutAction::iter()
                .filter(|action| action.group() == group)
                .map(|action| {
                    let combo = kb.get(action);
                    let default_combo = action.default_combo();
                    let is_default = combo == default_combo;
                    let is_capturing = capturing == Some(action);
                    let row_conflict = conflict.filter(|c| c.action == action);

                    let binding_control = if is_capturing {
                        div()
                            .id(("kb-capture", action as usize))
                            .map(|el| controls::interactive(el, p))
                            .px_2p5()
                            .py_1()
                            .rounded_md()
                            .bg(p.raised)
                            .border_1()
                            .border_color(p.accent)
                            .text_size(ui_px(12.))
                            .font_weight(FontWeight::MEDIUM)
                            .text_color(p.accent)
                            .child("Press keys… · Esc to cancel")
                            .on_click(cx.listener(|hub, _, _, cx| {
                                hub.settings.capturing_shortcut = None;
                                cx.notify();
                            }))
                            .into_any_element()
                    } else {
                        let display = combo.display_string();
                        let default_tip = format!("Reset to {}", default_combo.display_string());
                        div()
                            .flex()
                            .items_center()
                            .gap_1p5()
                            .child(
                                div()
                                    .id(("kb-bind", action as usize))
                                    .map(|el| controls::interactive(el, p))
                                    .role(Role::Button)
                                    .aria_label(format!("Edit shortcut for {}", action.label()))
                                    .px_2()
                                    .py_1()
                                    .rounded_md()
                                    .bg(p.bg)
                                    .border_1()
                                    .border_color(if is_default { p.border } else { p.accent })
                                    .hover(move |s| s.border_color(p.accent).bg(p.raised))
                                    .tooltip(tooltip("Click to record shortcut"))
                                    .child(KbdGroup::from_shortcut(&display, p))
                                    .on_click(cx.listener(move |hub, _, w, cx| {
                                        hub.settings.capturing_shortcut = Some(action);
                                        hub.settings.shortcut_conflict = None;
                                        if let Some((_, focus)) = &hub.overlay_focus {
                                            focus.focus(w, cx);
                                        } else {
                                            hub.focus.focus(w, cx);
                                        }
                                        cx.notify();
                                    })),
                            )
                            .when(!is_default, |el| {
                                el.child(
                                    Button::Quiet
                                        .component(("kb-reset", action as usize), true, p)
                                        .w(ui_px(28.))
                                        .px_0()
                                        .accessibility_label("Reset shortcut")
                                        .tooltip(default_tip)
                                        .child(icon_sized("rotate_ccw", p.dim, 12.5))
                                        .on_click(cx.listener(move |hub, _, _, cx| {
                                            hub.settings.shortcut_conflict = None;
                                            hub.model.prefs.keybindings.reset(action);
                                            hub.model.persist_preferences();
                                            cx.notify();
                                        })),
                                )
                            })
                            .into_any_element()
                    };

                    let mut row = div().flex().flex_col().w_full().child(setting_row(
                        action.label(),
                        action.description(),
                        is_capturing || row_conflict.is_some(),
                        binding_control,
                        p,
                    ));

                    if let Some(conf) = row_conflict {
                        let names: Vec<&'static str> =
                            conf.conflicts.iter().map(|a| a.label()).collect();
                        let combo_str = conf.combo.display_string();
                        let new_combo = conf.combo.clone();
                        let msg =
                            format!("{combo_str} is already assigned to {}.", names.join(", "));
                        row = row.child(
                            div()
                                .mx_4()
                                .mb_3()
                                .px_3()
                                .py_2()
                                .rounded_lg()
                                .bg(p.bg)
                                .border_1()
                                .border_color(p.yellow)
                                .flex()
                                .flex_wrap()
                                .items_center()
                                .justify_between()
                                .gap_2()
                                .child(
                                    div()
                                        .flex()
                                        .items_center()
                                        .gap_2()
                                        .child(icon_sized("alert", p.yellow, 14.))
                                        .child(
                                            div()
                                                .text_size(ui_px(12.))
                                                .text_color(p.text)
                                                .child(msg),
                                        ),
                                )
                                .child(
                                    div()
                                        .flex()
                                        .items_center()
                                        .gap_1p5()
                                        .child(
                                            Button::Primary
                                                .component(
                                                    ("kb-reassign", action as usize),
                                                    true,
                                                    p,
                                                )
                                                .label("Reassign")
                                                .on_click(cx.listener(move |hub, _, _, cx| {
                                                    hub.model
                                                        .prefs
                                                        .keybindings
                                                        .reassign(action, new_combo.clone());
                                                    hub.settings.shortcut_conflict = None;
                                                    hub.model.persist_preferences();
                                                    hub.model.succeed(format!(
                                                        "Reassigned {} to {}",
                                                        action.label(),
                                                        new_combo.display_string()
                                                    ));
                                                    cx.notify();
                                                })),
                                        )
                                        .child(
                                            Button::Quiet
                                                .component(
                                                    ("kb-cancel-conf", action as usize),
                                                    true,
                                                    p,
                                                )
                                                .label("Cancel")
                                                .on_click(cx.listener(|hub, _, _, cx| {
                                                    hub.settings.shortcut_conflict = None;
                                                    cx.notify();
                                                })),
                                        ),
                                ),
                        );
                    }

                    row.into_any_element()
                })
                .collect();

            if group == ShortcutGroup::ViewportReplay {
                rows.push(
                    setting_row(
                        "Orbit camera",
                        "Rotate camera in 15° steps (Ctrl: 5°, Shift: 90°).",
                        false,
                        KbdGroup::from_shortcut("Arrows", p),
                        p,
                    )
                    .into_any_element(),
                );
                rows.push(
                    setting_row(
                        "Pan camera",
                        "Slide the viewport focus laterally.",
                        false,
                        KbdGroup::from_shortcut("Ctrl+Shift+Arrows", p),
                        p,
                    )
                    .into_any_element(),
                );
            }

            container = container.child(section_block(group.label(), None, rows, p));
        }

        container
    }
}

use strum::IntoEnumIterator;
