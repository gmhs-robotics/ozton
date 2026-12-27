use gpui_component::{
    input::{Input, InputState},
    menu::{DropdownMenu, PopupMenuItem},
};

use super::*;
use crate::theme::ui_px;

pub(super) struct Field {
    pub(super) editor: Entity<InputState>,
    pub(super) model: String,
    pub(super) observed: String,
}

impl Form<'_, '_> {
    #[track_caller]
    pub fn select<T: Clone + PartialEq + Hash>(
        &mut self,
        label: &str,
        value: &mut T,
        options: impl IntoIterator<Item = (T, String)>,
    ) {
        let id = self.key(label);
        let owner = self.cx.weak_entity();
        let options: Vec<_> = options
            .into_iter()
            .map(|(option, caption)| (hash((id, &option)), option, caption))
            .collect();
        for (key, option, _) in &options {
            if self.consume_action(*key, self.enabled) {
                *value = option.clone();
                break;
            }
        }
        let items: Vec<_> = options
            .into_iter()
            .map(|(key, option, caption)| (key, caption, option == *value))
            .collect();
        let selected = items
            .iter()
            .find(|(_, _, selected)| *selected)
            .map_or_else(|| "Select…".to_owned(), |(_, name, _)| name.clone());
        self.push(
            Button::Secondary
                .component(
                    ("form-select", id),
                    self.enabled && !items.is_empty(),
                    self.p,
                )
                .w_full()
                .accessibility_label(label.to_owned())
                .label(format!("{label} · {selected}"))
                .dropdown_menu(move |mut menu, window, _| {
                    menu = menu
                        .scrollable(true)
                        .max_h((window.viewport_size().height - px(18.)).max(px(0.)));
                    for (key, caption, selected) in &items {
                        let owner = owner.clone();
                        let key = *key;
                        menu = menu.item(
                            PopupMenuItem::new(caption.clone())
                                .checked(*selected)
                                .on_click(move |_, _, cx| {
                                    let _ = owner.update(cx, |hub, cx| {
                                        hub.fields.action = Some(key);
                                        cx.notify();
                                    });
                                }),
                        );
                    }
                    menu
                }),
        );
    }

    #[track_caller]
    pub fn text(&mut self, value: &mut String, hint: &str) -> bool {
        let id = self.key(hint);
        self.edit(id, value, hint, false)
    }

    #[track_caller]
    /// Synchronize a GPUI `InputState` entity with `value` and return `(changed, editor)`.
    pub(super) fn sync_input(
        &mut self,
        id: u64,
        value: &mut String,
        hint: &str,
    ) -> (bool, Entity<InputState>) {
        self.fields.used.insert(id);
        let entry = self.fields.inputs.entry(id).or_insert_with(|| {
            let editor = self.cx.new(|cx| {
                InputState::new(self.window, cx)
                    .default_value(value.clone())
                    .placeholder(hint.to_owned())
            });
            self.cx.observe(&editor, |_, _, cx| cx.notify()).detach();
            Field {
                editor,
                model: value.clone(),
                observed: value.clone(),
            }
        });
        let editor = entry.editor.clone();
        let text = editor.read(self.cx).value().to_string();
        let changed = self.enabled && text != entry.observed;
        if changed {
            self.fields.changed = true;
            value.clone_from(&text);
            entry.observed = text;
        } else if entry.model != *value
            || (!editor.focus_handle(self.cx).is_focused(self.window) && entry.observed != *value)
        {
            editor.update(self.cx, |state, cx| {
                state.set_value(value.clone(), self.window, cx)
            });
            entry.observed = value.clone();
        }
        entry.model = value.clone();
        (changed, editor)
    }

    pub(super) fn set_input_model(&mut self, id: u64, model: String) {
        if let Some(entry) = self.fields.inputs.get_mut(&id) {
            entry.model = model;
        }
    }

    pub(super) fn force_input_value(&mut self, id: u64, value: String) {
        if let Some(entry) = self.fields.inputs.get_mut(&id) {
            entry.model.clone_from(&value);
            entry.observed.clone_from(&value);
            entry.editor.update(self.cx, |state, cx| {
                state.set_value(value, self.window, cx);
            });
        }
    }

    fn edit(&mut self, id: u64, value: &mut String, hint: &str, numeric: bool) -> bool {
        let (changed, editor) = self.sync_input(id, value, hint);
        self.push(
            div()
                .when_else(
                    numeric,
                    |el| el.w(ui_px(86.)).font_family(crate::theme::mono_font()),
                    |el| el.flex_1().min_w(ui_px(120.)),
                )
                .max_w_full()
                .child(Input::new(&editor).h(ui_px(28.)).disabled(!self.enabled)),
        );
        changed
    }

    #[track_caller]
    pub fn number<T>(
        &mut self,
        value: &mut T,
        limits: Option<std::ops::RangeInclusive<T>>,
        unit: &str,
    ) -> bool
    where
        T: Copy + PartialOrd + std::fmt::Display + std::str::FromStr,
    {
        let id = self.key(unit);
        let mut text = value.to_string();
        let (edited, editor) = self.sync_input(id, &mut text, "");
        let valid = text.trim().parse::<f64>().is_ok_and(f64::is_finite);
        let previous = *value;
        if edited && valid {
            if let Ok(v) = text.trim().parse::<T>() {
                if limits.is_none_or(|range| range.contains(&v)) {
                    *value = v;
                }
            }
        }
        self.set_input_model(id, value.to_string());
        let unit_clean = unit.trim();
        let p = self.p;
        let field = if unit_clean.is_empty() {
            div()
                .w(ui_px(84.))
                .max_w_full()
                .font_family(crate::theme::mono_font())
                .text_size(ui_px(12.))
                .child(Input::new(&editor).h(ui_px(26.)).disabled(!self.enabled))
        } else {
            div()
                .flex()
                .items_center()
                .h(ui_px(26.))
                .w(ui_px(108.))
                .max_w_full()
                .rounded_md()
                .border_1()
                .border_color(p.border)
                .bg(p.bg)
                .overflow_hidden()
                .child(
                    div()
                        .flex_1()
                        .min_w_0()
                        .font_family(crate::theme::mono_font())
                        .text_size(ui_px(12.))
                        .child(
                            Input::new(&editor)
                                .appearance(false)
                                .bordered(false)
                                .h(ui_px(24.))
                                .disabled(!self.enabled),
                        ),
                )
                .child(
                    div()
                        .flex_none()
                        .h_full()
                        .px_1p5()
                        .flex()
                        .items_center()
                        .border_l_1()
                        .border_color(p.border)
                        .bg(p.panel)
                        .font_family(crate::theme::mono_font())
                        .text_size(ui_px(10.))
                        .text_color(p.dim)
                        .child(unit_clean.to_owned()),
                )
        };
        self.push(field);
        previous != *value
    }
}
